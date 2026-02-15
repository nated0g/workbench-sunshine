/**
 * @file src/platform/linux/sockgrab.cpp
 * @brief Definitions for sockgrab capture backend.
 *
 * Receives raw BGRA frames from wb-frame-sender running inside a Firecracker VM
 * via a virtio-vsock Unix domain socket.
 *
 * Wire protocol (from wb-frame-sender):
 *   Handshake: [4B magic "WBFR"] [4B version LE]
 *   Per frame: [4B width LE] [4B height LE] [4B stride LE]
 *              [8B timestamp_ns LE] [4B data_len LE]
 *              [data_len bytes of XRGB8888 pixels]
 */

// standard includes
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <thread>

// platform includes
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

// local includes
#include "sockgrab.h"
#include "sockinput.h"
#include "src/config.h"
#include "src/logging.h"
#include "src/platform/common.h"
#include "src/video.h"

using namespace std::literals;

// Self-pipe for cross-thread SIGUSR1 notification.
// The signal handler writes a byte; the capture thread polls the read end
// alongside the socket fd so it wakes up regardless of which thread
// receives the signal.
static int switch_pipe[2] = {-1, -1};
static std::atomic<bool> switch_requested{false};

static void sigusr1_handler(int) {
  switch_requested.store(true, std::memory_order_relaxed);
  // Write a byte to wake the capture thread (write is async-signal-safe)
  char c = 1;
  (void)::write(switch_pipe[1], &c, 1);
}

static void install_switch_signal() {
  if (switch_pipe[0] < 0) {
    if (::pipe(switch_pipe) < 0) {
      return;
    }
    // Make both ends non-blocking
    ::fcntl(switch_pipe[0], F_SETFL, O_NONBLOCK);
    ::fcntl(switch_pipe[1], F_SETFL, O_NONBLOCK);
  }
  struct sigaction sa {};
  sa.sa_handler = sigusr1_handler;
  sigemptyset(&sa.sa_mask);
  sa.sa_flags = 0;
  sigaction(SIGUSR1, &sa, nullptr);

  // Ignore SIGPIPE globally — broken vsock sockets are handled via
  // send() return codes, not signals.
  signal(SIGPIPE, SIG_IGN);
}

/// Drain any pending bytes from the switch pipe.
static void drain_switch_pipe() {
  char buf[16];
  while (::read(switch_pipe[0], buf, sizeof(buf)) > 0) {}
}

namespace sockgrab {

  // Wire protocol constants
  static constexpr uint8_t MAGIC[4] = {'W', 'B', 'F', 'R'};
  static constexpr uint32_t PROTOCOL_VERSION = 1;
  static constexpr size_t FRAME_HEADER_SIZE = 24;  // 4+4+4+8+4

  struct frame_header_t {
    uint32_t width;
    uint32_t height;
    uint32_t stride;
    uint64_t timestamp_ns;
    uint32_t data_len;
  };

  struct img_t: public platf::img_t {
    ~img_t() override {
      delete[] data;
      data = nullptr;
    }
  };

  // 5x7 bitmap font: A-Z (0-25), 0-9 (26-35), ':' (36), '-' (37), ' ' (38)
  // Each byte is one row, bits 4..0 = pixels left to right.
  static constexpr int GLYPH_W = 5;
  static constexpr int GLYPH_H = 7;
  static constexpr int GLYPH_GAP = 2;  // gap between chars in unscaled pixels
  static constexpr uint8_t FONT_GLYPHS[39][7] = {
    {0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11},  // A
    {0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E},  // B
    {0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E},  // C
    {0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E},  // D
    {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F},  // E
    {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10},  // F
    {0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0E},  // G
    {0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11},  // H
    {0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E},  // I
    {0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C},  // J
    {0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11},  // K
    {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F},  // L
    {0x11, 0x1B, 0x15, 0x11, 0x11, 0x11, 0x11},  // M
    {0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11},  // N
    {0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E},  // O
    {0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10},  // P
    {0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D},  // Q
    {0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11},  // R
    {0x0E, 0x11, 0x10, 0x0E, 0x01, 0x11, 0x0E},  // S
    {0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04},  // T
    {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E},  // U
    {0x11, 0x11, 0x11, 0x11, 0x0A, 0x0A, 0x04},  // V
    {0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11},  // W
    {0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11},  // X
    {0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04},  // Y
    {0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F},  // Z
    {0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E},  // 0
    {0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E},  // 1
    {0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F},  // 2
    {0x0E, 0x11, 0x01, 0x06, 0x01, 0x11, 0x0E},  // 3
    {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02},  // 4
    {0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E},  // 5
    {0x0E, 0x10, 0x10, 0x1E, 0x11, 0x11, 0x0E},  // 6
    {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08},  // 7
    {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E},  // 8
    {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x01, 0x0E},  // 9
    {0x00, 0x04, 0x04, 0x00, 0x04, 0x04, 0x00},  // :
    {0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00},  // -
    {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},  // (space)
  };

  static const uint8_t *get_glyph(char c) {
    if (c >= 'A' && c <= 'Z') return FONT_GLYPHS[c - 'A'];
    if (c >= 'a' && c <= 'z') return FONT_GLYPHS[c - 'a'];
    if (c >= '0' && c <= '9') return FONT_GLYPHS[26 + c - '0'];
    if (c == ':') return FONT_GLYPHS[36];
    if (c == '-') return FONT_GLYPHS[37];
    if (c == ' ') return FONT_GLYPHS[38];
    return nullptr;
  }

  static int text_pixel_width(const std::string &text, int scale) {
    int n = 0;
    for (char c : text) {
      if (get_glyph(c)) n++;
    }
    if (n == 0) return 0;
    return n * GLYPH_W * scale + (n - 1) * GLYPH_GAP * scale;
  }

  /**
   * @brief Read exactly `len` bytes from fd into buf.
   * @return true on success, false on EOF or error.
   */
  static bool read_exact(int fd, void *buf, size_t len) {
    auto *p = static_cast<uint8_t *>(buf);
    size_t remaining = len;
    while (remaining > 0) {
      // Poll: wait for data on socket OR a wake-up on the switch pipe
      struct pollfd fds[2];
      fds[0].fd = fd;
      fds[0].events = POLLIN;
      fds[1].fd = switch_pipe[0];
      fds[1].events = POLLIN;

      int ret = ::poll(fds, 2, 3000);  // 3s timeout to detect VM pause
      if (ret < 0) {
        if (errno == EINTR) continue;
        BOOST_LOG(error) << "sockgrab: poll error: " << strerror(errno);
        return false;
      }
      if (ret == 0) {
        BOOST_LOG(warning) << "sockgrab: poll timeout (no data for 3s)";
        return false;
      }

      // Check switch pipe first
      if (fds[1].revents & POLLIN) {
        BOOST_LOG(info) << "sockgrab: read interrupted by VM switch signal (pipe)";
        return false;
      }

      if (!(fds[0].revents & (POLLIN | POLLHUP | POLLERR))) {
        continue;
      }

      ssize_t n = ::read(fd, p, remaining);
      if (n < 0) {
        if (errno == EINTR) continue;
        BOOST_LOG(error) << "sockgrab: read error: " << strerror(errno);
        return false;
      }
      if (n == 0) {
        BOOST_LOG(warning) << "sockgrab: connection closed (EOF)";
        return false;
      }
      p += n;
      remaining -= n;
    }
    return true;
  }

  /**
   * @brief Connect to the Firecracker vsock UDS and perform the CONNECT handshake.
   * @param uds_path Path to the vsock UDS.
   * @param port The vsock port to connect to.
   * @return File descriptor on success, -1 on failure.
   */
  static int connect_vsock(const std::string &uds_path, uint32_t port) {
    int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) {
      BOOST_LOG(error) << "sockgrab: socket() failed: " << strerror(errno);
      return -1;
    }

    struct sockaddr_un addr {};
    addr.sun_family = AF_UNIX;
    if (uds_path.size() >= sizeof(addr.sun_path)) {
      BOOST_LOG(error) << "sockgrab: UDS path too long: " << uds_path;
      ::close(fd);
      return -1;
    }
    std::strncpy(addr.sun_path, uds_path.c_str(), sizeof(addr.sun_path) - 1);

    if (::connect(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
      BOOST_LOG(error) << "sockgrab: connect() to " << uds_path << " failed: " << strerror(errno);
      ::close(fd);
      return -1;
    }

    // Firecracker vsock UDS handshake: send "CONNECT <port>\n"
    std::string connect_msg = "CONNECT " + std::to_string(port) + "\n";
    if (::send(fd, connect_msg.c_str(), connect_msg.size(), MSG_NOSIGNAL) != static_cast<ssize_t>(connect_msg.size())) {
      BOOST_LOG(error) << "sockgrab: failed to send CONNECT handshake";
      ::close(fd);
      return -1;
    }

    // Read response: expect "OK <local_port>\n"
    char resp[64] = {};
    size_t resp_len = 0;
    while (resp_len < sizeof(resp) - 1) {
      ssize_t n = ::read(fd, &resp[resp_len], 1);
      if (n <= 0) {
        BOOST_LOG(error) << "sockgrab: vsock handshake read failed";
        ::close(fd);
        return -1;
      }
      if (resp[resp_len] == '\n') {
        resp[resp_len] = '\0';
        break;
      }
      resp_len++;
    }

    if (std::strncmp(resp, "OK ", 3) != 0) {
      BOOST_LOG(error) << "sockgrab: vsock handshake failed, response: " << resp;
      ::close(fd);
      return -1;
    }

    BOOST_LOG(info) << "sockgrab: connected to vsock port " << port << " via " << uds_path;
    return fd;
  }

  /**
   * @brief Read and validate the wb-frame-sender handshake.
   */
  static bool read_handshake(int fd) {
    uint8_t buf[8];
    if (!read_exact(fd, buf, 8)) {
      BOOST_LOG(error) << "sockgrab: failed to read handshake";
      return false;
    }
    if (std::memcmp(buf, MAGIC, 4) != 0) {
      BOOST_LOG(error) << "sockgrab: invalid magic bytes in handshake";
      return false;
    }
    uint32_t version;
    std::memcpy(&version, buf + 4, 4);
    // Assume little-endian (x86_64)
    if (version != PROTOCOL_VERSION) {
      BOOST_LOG(error) << "sockgrab: unsupported protocol version " << version;
      return false;
    }
    BOOST_LOG(info) << "sockgrab: handshake OK, protocol version " << version;
    return true;
  }

  /**
   * @brief Read a frame header from the wire.
   */
  static bool read_frame_header(int fd, frame_header_t &hdr) {
    uint8_t buf[FRAME_HEADER_SIZE];
    if (!read_exact(fd, buf, FRAME_HEADER_SIZE)) {
      return false;
    }
    std::memcpy(&hdr.width, buf + 0, 4);
    std::memcpy(&hdr.height, buf + 4, 4);
    std::memcpy(&hdr.stride, buf + 8, 4);
    std::memcpy(&hdr.timestamp_ns, buf + 12, 8);
    std::memcpy(&hdr.data_len, buf + 20, 4);
    return true;
  }

  class sock_display_t: public platf::display_t {
  public:
    int init(const std::string &display_name, const ::video::config_t &config) {
      install_switch_signal();
      delay = std::chrono::nanoseconds {1s} / config.framerate;

      // Read config values for vsock UDS path and port
      vsock_uds_path = "/tmp/firecracker-vsock.sock";
      vsock_frame_port = 5900;

      // Check for environment variable overrides
      if (auto *p = std::getenv("WB_VSOCK_UDS")) {
        vsock_uds_path = p;
      }
      if (auto *p = std::getenv("WB_VSOCK_FRAME_PORT")) {
        vsock_frame_port = std::stoul(p);
      }

      BOOST_LOG(info) << "sockgrab: uds_path=" << vsock_uds_path
                       << " frame_port=" << vsock_frame_port;

      // Connect to vsock
      sock_fd = connect_vsock(vsock_uds_path, vsock_frame_port);
      if (sock_fd < 0) {
        return -1;
      }

      // Read protocol handshake
      if (!read_handshake(sock_fd)) {
        ::close(sock_fd);
        sock_fd = -1;
        return -1;
      }

      // Read the first frame to determine dimensions
      frame_header_t first_hdr;
      if (!read_frame_header(sock_fd, first_hdr)) {
        BOOST_LOG(error) << "sockgrab: failed to read first frame header";
        ::close(sock_fd);
        sock_fd = -1;
        return -1;
      }

      width = first_hdr.width;
      height = first_hdr.height;
      env_width = width;
      env_height = height;
      current_stride = first_hdr.stride;

      BOOST_LOG(info) << "sockgrab: first frame " << width << "x" << height
                       << " stride=" << current_stride
                       << " data_len=" << first_hdr.data_len;

      // Read the first frame's pixel data into our buffer
      first_frame_data.resize(first_hdr.data_len);
      if (!read_exact(sock_fd, first_frame_data.data(), first_hdr.data_len)) {
        BOOST_LOG(error) << "sockgrab: failed to read first frame data";
        ::close(sock_fd);
        sock_fd = -1;
        return -1;
      }
      have_first_frame = true;

      update_vm_name();
      overlay_show_until = std::chrono::steady_clock::now() + 3s;

      return 0;
    }

    /**
     * @brief Reconnect frame and input sockets through the (possibly updated) symlink.
     * Called after SIGUSR1 indicates a VM switch.
     * @return true on success, false on failure.
     */
    bool reconnect() {
      BOOST_LOG(info) << "sockgrab: reconnecting to " << vsock_uds_path
                       << " port " << vsock_frame_port;

      if (sock_fd >= 0) {
        ::close(sock_fd);
        sock_fd = -1;
      }

      // Retry connection — the VM may still be resuming after a pause
      for (int attempt = 0; attempt < 30; attempt++) {
        sock_fd = connect_vsock(vsock_uds_path, vsock_frame_port);
        if (sock_fd >= 0) break;
        std::this_thread::sleep_for(200ms);
      }
      if (sock_fd < 0) {
        BOOST_LOG(error) << "sockgrab: reconnect failed (frame socket)";
        return false;
      }

      if (!read_handshake(sock_fd)) {
        BOOST_LOG(error) << "sockgrab: reconnect handshake failed";
        ::close(sock_fd);
        sock_fd = -1;
        return false;
      }

      // Reconnect input socket too
      if (sockinput::reconnect() != 0) {
        BOOST_LOG(error) << "sockgrab: reconnect failed (input socket)";
        ::close(sock_fd);
        sock_fd = -1;
        return false;
      }

      // Clear the buffered first frame — we'll read fresh from the new VM
      have_first_frame = false;
      first_frame_data.clear();

      BOOST_LOG(info) << "sockgrab: reconnect succeeded, streaming from new VM";
      update_vm_name();
      overlay_show_until = std::chrono::steady_clock::now() + 3s;
      return true;
    }

    /**
     * @brief Read the active VM name from the vsock symlink target.
     */
    void update_vm_name() {
      char buf[256];
      ssize_t len = ::readlink(vsock_uds_path.c_str(), buf, sizeof(buf) - 1);
      std::string path;
      if (len > 0) {
        buf[len] = '\0';
        path = buf;
      } else {
        path = vsock_uds_path;
      }
      // Extract VM name from: .../vms/<name>/...
      auto pos = path.find("/vms/");
      if (pos == std::string::npos) {
        active_vm_name = "";
        return;
      }
      auto start = pos + 5;
      auto end = path.find('/', start);
      active_vm_name = (end == std::string::npos)
        ? path.substr(start)
        : path.substr(start, end - start);
      BOOST_LOG(info) << "sockgrab: active VM = " << active_vm_name;
    }

    /**
     * @brief Dim a rectangle of the output image to ~50% brightness.
     */
    void dim_rect(platf::img_t *img, int rx, int ry, int rw, int rh) {
      auto stride = static_cast<int>(img->row_pitch);
      auto iw = static_cast<int>(img->width);
      auto ih = static_cast<int>(img->height);
      for (int py = std::max(0, ry); py < std::min(ih, ry + rh); py++) {
        uint8_t *row = img->data + py * stride;
        for (int px = std::max(0, rx); px < std::min(iw, rx + rw); px++) {
          row[px * 4 + 0] >>= 1;
          row[px * 4 + 1] >>= 1;
          row[px * 4 + 2] >>= 1;
        }
      }
    }

    /**
     * @brief Draw a text string onto the image at (x, y) with given scale and color.
     */
    void draw_text(platf::img_t *img, const std::string &text,
                   int x, int y, int scale, uint8_t r, uint8_t g, uint8_t b) {
      auto stride = static_cast<int>(img->row_pitch);
      auto iw = static_cast<int>(img->width);
      auto ih = static_cast<int>(img->height);
      int cx = x;
      for (char c : text) {
        const uint8_t *glyph = get_glyph(c);
        if (!glyph) continue;
        for (int gr = 0; gr < GLYPH_H; gr++) {
          uint8_t row_bits = glyph[gr];
          for (int gc = 0; gc < GLYPH_W; gc++) {
            if (!((row_bits >> (4 - gc)) & 1)) continue;
            for (int sy = 0; sy < scale; sy++) {
              int py = y + gr * scale + sy;
              if (py < 0 || py >= ih) continue;
              for (int sx = 0; sx < scale; sx++) {
                int px = cx + gc * scale + sx;
                if (px < 0 || px >= iw) continue;
                uint8_t *p = img->data + py * stride + px * 4;
                p[0] = b; p[1] = g; p[2] = r; p[3] = 0xFF;
              }
            }
          }
        }
        cx += (GLYPH_W + GLYPH_GAP) * scale;
      }
    }

    /**
     * @brief Draw small VM name watermark in the bottom-right corner.
     */
    void draw_watermark(platf::img_t *img) {
      if (active_vm_name.empty()) return;
      constexpr int S = 3;
      constexpr int PAD = 6;
      constexpr int MARGIN = 12;
      int tw = text_pixel_width(active_vm_name, S);
      int th = GLYPH_H * S;
      int bx = static_cast<int>(img->width) - tw - PAD * 2 - MARGIN;
      int by = static_cast<int>(img->height) - th - PAD * 2 - MARGIN;
      dim_rect(img, bx, by, tw + PAD * 2, th + PAD * 2);
      draw_text(img, active_vm_name, bx + PAD, by + PAD, S, 0xCC, 0xCC, 0xCC);
    }

    /**
     * @brief Draw brief VM name overlay (centered, large) if timer is active.
     */
    void draw_switch_overlay(platf::img_t *img) {
      if (active_vm_name.empty()) return;
      auto now = std::chrono::steady_clock::now();
      if (now >= overlay_show_until) return;
      constexpr int S = 8;
      constexpr int PAD = 20;
      int tw = text_pixel_width(active_vm_name, S);
      int th = GLYPH_H * S;
      int bx = (static_cast<int>(img->width) - tw - PAD * 2) / 2;
      int by = (static_cast<int>(img->height) - th - PAD * 2) / 2;
      dim_rect(img, bx, by, tw + PAD * 2, th + PAD * 2);
      draw_text(img, active_vm_name, bx + PAD, by + PAD, S, 0xFF, 0xFF, 0xFF);
    }

    /**
     * @brief Render dimmed last frame with "PAUSED" text for pause overlay mode.
     */
    void render_paused_overlay(platf::img_t *img) {
      auto img_w = static_cast<uint32_t>(img->width);
      auto img_h = static_cast<uint32_t>(img->height);
      auto out_stride = static_cast<uint32_t>(img->row_pitch);

      if (!frame_buf.empty() && last_hdr.width > 0) {
        auto src_stride = last_hdr.stride;
        auto pixels = std::min(img_w, last_hdr.width);
        auto rows = std::min(img_h, last_hdr.height);
        for (uint32_t y = 0; y < rows; y++) {
          const uint8_t *src_row = frame_buf.data() + y * src_stride;
          uint8_t *dst_row = img->data + y * out_stride;
          for (uint32_t x = 0; x < pixels; x++) {
            dst_row[x * 4 + 0] = src_row[x * 4 + 2] >> 1;
            dst_row[x * 4 + 1] = src_row[x * 4 + 1] >> 1;
            dst_row[x * 4 + 2] = src_row[x * 4 + 0] >> 1;
            dst_row[x * 4 + 3] = 0xFF;
          }
        }
        for (uint32_t y = rows; y < img_h; y++) {
          std::memset(img->data + y * out_stride, 0, out_stride);
        }
      } else {
        for (uint32_t y = 0; y < img_h; y++) {
          uint8_t *dst_row = img->data + y * out_stride;
          for (uint32_t x = 0; x < img_w; x++) {
            dst_row[x * 4 + 0] = 0x1A;
            dst_row[x * 4 + 1] = 0x1A;
            dst_row[x * 4 + 2] = 0x1A;
            dst_row[x * 4 + 3] = 0xFF;
          }
        }
      }

      constexpr int S = 10;
      std::string label = "PAUSED";
      int tw = text_pixel_width(label, S);
      int tx = (static_cast<int>(img_w) - tw) / 2;
      int ty = (static_cast<int>(img_h) - GLYPH_H * S) / 2;
      draw_text(img, label, tx, ty, S, 0xFF, 0xFF, 0xFF);
    }

    /**
     * @brief Enter pause overlay mode when vsock connection is lost.
     *
     * Shows the last captured frame dimmed with "PAUSED" text at ~1fps
     * while continuously attempting to reconnect. Returns when:
     * - Reconnected (sock_fd >= 0)
     * - Session ended (push_captured_image_cb returned false)
     * - Interrupted (pull_free_image_cb returned false)
     * - Switch signal received and handled
     *
     * Caller checks sock_fd >= 0 to distinguish reconnect from session end.
     */
    platf::capture_e enter_pause_mode(
      const push_captured_image_cb_t &push_captured_image_cb,
      const pull_free_image_cb_t &pull_free_image_cb) {

      BOOST_LOG(info) << "sockgrab: entering pause overlay mode";

      if (sock_fd >= 0) {
        ::close(sock_fd);
        sock_fd = -1;
      }

      while (true) {
        // Check for switch signal
        if (switch_requested.load(std::memory_order_relaxed)) {
          switch_requested.store(false, std::memory_order_relaxed);
          drain_switch_pipe();
          BOOST_LOG(info) << "sockgrab: VM switch during pause mode";
          if (reconnect()) {
            return platf::capture_e::ok;
          }
          return platf::capture_e::reinit;
        }

        // Push a paused overlay frame
        std::shared_ptr<platf::img_t> img_out;
        if (!pull_free_image_cb(img_out)) {
          return platf::capture_e::interrupted;
        }
        render_paused_overlay(img_out.get());
        img_out->frame_timestamp = std::chrono::steady_clock::now();
        if (!push_captured_image_cb(std::move(img_out), true)) {
          return platf::capture_e::ok;  // session ended
        }

        // Try a single reconnect attempt
        sock_fd = connect_vsock(vsock_uds_path, vsock_frame_port);
        if (sock_fd >= 0) {
          if (read_handshake(sock_fd)) {
            sockinput::reconnect();
            have_first_frame = false;
            first_frame_data.clear();
            BOOST_LOG(info) << "sockgrab: reconnected after pause";
            update_vm_name();
            overlay_show_until = std::chrono::steady_clock::now() + 3s;
            return platf::capture_e::ok;
          }
          ::close(sock_fd);
          sock_fd = -1;
        }

        // Wait ~1s, checking for switch signal every 200ms
        for (int i = 0; i < 5; i++) {
          std::this_thread::sleep_for(200ms);
          if (switch_requested.load(std::memory_order_relaxed)) break;
        }
      }
    }

    ~sock_display_t() override {
      if (sock_fd >= 0) {
        ::close(sock_fd);
      }
    }

    platf::capture_e capture(
      const push_captured_image_cb_t &push_captured_image_cb,
      const pull_free_image_cb_t &pull_free_image_cb,
      bool *cursor) override {

      auto next_frame = std::chrono::steady_clock::now();

      while (true) {
        // Frame pacing
        auto now = std::chrono::steady_clock::now();
        if (next_frame > now) {
          std::this_thread::sleep_for(next_frame - now);
        }
        next_frame += delay;
        if (next_frame < now) {
          next_frame = now + delay;
        }

        frame_header_t hdr;
        const uint8_t *pixel_data = nullptr;
        uint32_t pixel_data_len = 0;

        if (have_first_frame) {
          // Use the buffered first frame — copy to frame_buf for pause overlay
          frame_buf = first_frame_data;
          hdr.width = width;
          hdr.height = height;
          hdr.stride = current_stride;
          hdr.data_len = frame_buf.size();
          pixel_data = frame_buf.data();
          pixel_data_len = frame_buf.size();
          have_first_frame = false;
        } else {
          // Read next frame from vsock
          if (!read_frame_header(sock_fd, hdr)) {
            // Check if this was a VM switch signal
            if (switch_requested.load(std::memory_order_relaxed)) {
              switch_requested.store(false, std::memory_order_relaxed);
              drain_switch_pipe();
              BOOST_LOG(info) << "sockgrab: VM switch requested, reconnecting...";
              if (!reconnect()) {
                BOOST_LOG(error) << "sockgrab: VM switch reconnect failed";
                return platf::capture_e::reinit;
              }
              // Reset frame pacing after switch
              next_frame = std::chrono::steady_clock::now() + delay;
              continue;
            }
            // Connection lost (e.g. VM paused) — show pause overlay
            {
              auto r = enter_pause_mode(push_captured_image_cb, pull_free_image_cb);
              if (sock_fd < 0) return r;  // session ended or reinit needed
            }
            next_frame = std::chrono::steady_clock::now() + delay;
            continue;
          }

          // Check for resolution change
          if (hdr.width != static_cast<uint32_t>(width) ||
              hdr.height != static_cast<uint32_t>(height)) {
            BOOST_LOG(info) << "sockgrab: resolution changed from "
                            << width << "x" << height << " to "
                            << hdr.width << "x" << hdr.height;
            // Need to drain the frame data before reinit
            frame_buf.resize(hdr.data_len);
            read_exact(sock_fd, frame_buf.data(), hdr.data_len);
            return platf::capture_e::reinit;
          }

          // Read pixel data
          frame_buf.resize(hdr.data_len);
          if (!read_exact(sock_fd, frame_buf.data(), hdr.data_len)) {
            // Could also be a switch signal during frame data read
            if (switch_requested.load(std::memory_order_relaxed)) {
              switch_requested.store(false, std::memory_order_relaxed);
              drain_switch_pipe();
              BOOST_LOG(info) << "sockgrab: VM switch during frame read, reconnecting...";
              if (!reconnect()) {
                return platf::capture_e::reinit;
              }
              next_frame = std::chrono::steady_clock::now() + delay;
              continue;
            }
            // Connection lost during frame read — frame_buf may be corrupt
            last_hdr.width = 0;  // force dark gray background for overlay
            {
              auto r = enter_pause_mode(push_captured_image_cb, pull_free_image_cb);
              if (sock_fd < 0) return r;
            }
            next_frame = std::chrono::steady_clock::now() + delay;
            continue;
          }
          pixel_data = frame_buf.data();
          pixel_data_len = hdr.data_len;
        }

        // Get a free image from the pool
        std::shared_ptr<platf::img_t> img_out;
        if (!pull_free_image_cb(img_out)) {
          return platf::capture_e::interrupted;
        }

        // Copy pixel data into the image, swapping R and B channels.
        // Source is XBGR8888 (RGBX byte order in memory: R,G,B,X per pixel).
        // Sunshine's software encoder expects AV_PIX_FMT_BGR0 (BGRX: B,G,R,X).
        // So we swap byte[0] and byte[2] for each pixel.
        auto dst_stride = static_cast<uint32_t>(img_out->row_pitch);
        auto src_stride = hdr.stride;
        auto pixels_per_row = std::min(
          static_cast<uint32_t>(img_out->width), hdr.width);
        auto rows = std::min(static_cast<uint32_t>(img_out->height), hdr.height);

        for (uint32_t y = 0; y < rows; y++) {
          const uint8_t *src_row = pixel_data + y * src_stride;
          uint8_t *dst_row = img_out->data + y * dst_stride;
          for (uint32_t x = 0; x < pixels_per_row; x++) {
            dst_row[x * 4 + 0] = src_row[x * 4 + 2];  // B <- src B (byte 2)
            dst_row[x * 4 + 1] = src_row[x * 4 + 1];  // G <- src G
            dst_row[x * 4 + 2] = src_row[x * 4 + 0];  // R <- src R (byte 0)
            dst_row[x * 4 + 3] = 0xFF;                 // X / alpha
          }
        }

        // Save frame header for pause overlay rendering
        last_hdr = hdr;

        // Draw VM name indicators
        draw_watermark(img_out.get());
        draw_switch_overlay(img_out.get());

        img_out->frame_timestamp = std::chrono::steady_clock::now();

        if (!push_captured_image_cb(std::move(img_out), true)) {
          return platf::capture_e::ok;
        }
      }

      return platf::capture_e::ok;
    }

    std::shared_ptr<platf::img_t> alloc_img() override {
      auto img = std::make_shared<img_t>();
      img->width = width;
      img->height = height;
      img->pixel_pitch = 4;
      img->row_pitch = img->pixel_pitch * width;
      img->data = new std::uint8_t[height * img->row_pitch];
      return img;
    }

    int dummy_img(platf::img_t *img) override {
      // Fill with black
      std::memset(img->data, 0, img->height * img->row_pitch);
      return 0;
    }

    std::unique_ptr<platf::avcodec_encode_device_t> make_avcodec_encode_device(platf::pix_fmt_e pix_fmt) override {
      // Use software encoding only
      return std::make_unique<platf::avcodec_encode_device_t>();
    }

  private:
    std::chrono::nanoseconds delay;
    std::string vsock_uds_path;
    uint32_t vsock_frame_port;
    int sock_fd = -1;
    uint32_t current_stride = 0;

    // Buffer for reading frame data
    std::vector<uint8_t> frame_buf;

    // Last successfully read frame header (for pause overlay rendering)
    frame_header_t last_hdr = {};

    // VM name overlay state
    std::string active_vm_name;
    std::chrono::steady_clock::time_point overlay_show_until;

    // Buffered first frame (read during init to determine dimensions)
    bool have_first_frame = false;
    std::vector<uint8_t> first_frame_data;
  };

}  // namespace sockgrab

namespace platf {

  std::shared_ptr<display_t> sock_display(
    mem_type_e hwdevice_type,
    const std::string &display_name,
    const video::config_t &config) {

    if (hwdevice_type != platf::mem_type_e::system) {
      BOOST_LOG(error) << "sockgrab: only system memory type is supported";
      return nullptr;
    }

    auto disp = std::make_shared<sockgrab::sock_display_t>();
    if (disp->init(display_name, config)) {
      return nullptr;
    }

    return disp;
  }

  std::vector<std::string> sock_display_names() {
    return {"vsock"};
  }

}  // namespace platf
