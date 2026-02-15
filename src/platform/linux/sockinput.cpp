/**
 * @file src/platform/linux/sockinput.cpp
 * @brief Definitions for vsock input forwarding.
 *
 * Wire protocol (to wb-input-receiver):
 *   [1B event_type] [2B payload_len LE] [payload bytes]
 *
 *   Event types:
 *     0x01 MOUSE_MOVE_REL  { i16 dx, i16 dy }
 *     0x02 MOUSE_BUTTON    { u8 button, u8 pressed }
 *     0x03 MOUSE_SCROLL    { i16 dx, i16 dy }
 *     0x04 KEY             { u16 keycode, u8 pressed }
 *     0x05 MOUSE_MOVE_ABS  { u16 x, u16 y, u16 width, u16 height }
 */

// standard includes
#include <cerrno>
#include <cstring>
#include <mutex>

// platform includes
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

// local includes
#include "sockinput.h"
#include "src/logging.h"

using namespace std::literals;

namespace sockinput {

  static int sock_fd = -1;
  static std::mutex write_mutex;
  static std::string saved_uds_path;
  static uint32_t saved_port = 0;

  // Forward declaration
  static int connect_vsock(const std::string &uds_path, uint32_t port);

  // Event type constants matching wb-input-receiver protocol
  static constexpr uint8_t EVT_MOUSE_MOVE_REL = 0x01;
  static constexpr uint8_t EVT_MOUSE_BUTTON = 0x02;
  static constexpr uint8_t EVT_MOUSE_SCROLL = 0x03;
  static constexpr uint8_t EVT_KEY = 0x04;
  static constexpr uint8_t EVT_MOUSE_MOVE_ABS = 0x05;

  static bool write_all(int fd, const void *buf, size_t len) {
    auto *p = static_cast<const uint8_t *>(buf);
    size_t remaining = len;
    while (remaining > 0) {
      ssize_t n = ::send(fd, p, remaining, MSG_NOSIGNAL);
      if (n < 0) {
        if (errno == EINTR) continue;
        BOOST_LOG(error) << "sockinput: write error: " << strerror(errno);
        return false;
      }
      p += n;
      remaining -= n;
    }
    return true;
  }

  /**
   * @brief Send a raw event message over vsock.
   */
  static bool send_event(uint8_t type, const void *payload, uint16_t payload_len) {
    std::lock_guard<std::mutex> lock(write_mutex);

    // Socket down — try to reconnect (e.g. after VM pause/resume)
    if (sock_fd < 0) {
      if (saved_uds_path.empty()) return false;
      sock_fd = connect_vsock(saved_uds_path, saved_port);
      if (sock_fd < 0) return false;
      BOOST_LOG(info) << "sockinput: reconnected";
    }

    uint8_t header[3];
    header[0] = type;
    std::memcpy(header + 1, &payload_len, 2);  // LE on x86_64

    if (!write_all(sock_fd, header, 3) ||
        (payload_len > 0 && !write_all(sock_fd, payload, payload_len))) {
      BOOST_LOG(warning) << "sockinput: connection lost, dropping input until reconnect";
      ::close(sock_fd);
      sock_fd = -1;
      return false;
    }
    return true;
  }

  /**
   * @brief Connect to the Firecracker vsock UDS for input forwarding.
   */
  static int connect_vsock(const std::string &uds_path, uint32_t port) {
    int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) {
      BOOST_LOG(error) << "sockinput: socket() failed: " << strerror(errno);
      return -1;
    }

    struct sockaddr_un addr {};
    addr.sun_family = AF_UNIX;
    if (uds_path.size() >= sizeof(addr.sun_path)) {
      BOOST_LOG(error) << "sockinput: UDS path too long: " << uds_path;
      ::close(fd);
      return -1;
    }
    std::strncpy(addr.sun_path, uds_path.c_str(), sizeof(addr.sun_path) - 1);

    if (::connect(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
      BOOST_LOG(error) << "sockinput: connect() to " << uds_path << " failed: " << strerror(errno);
      ::close(fd);
      return -1;
    }

    // Firecracker vsock UDS handshake: send "CONNECT <port>\n"
    std::string connect_msg = "CONNECT " + std::to_string(port) + "\n";
    if (::send(fd, connect_msg.c_str(), connect_msg.size(), MSG_NOSIGNAL) != static_cast<ssize_t>(connect_msg.size())) {
      BOOST_LOG(error) << "sockinput: failed to send CONNECT handshake";
      ::close(fd);
      return -1;
    }

    // Read response: expect "OK <local_port>\n"
    char resp[64] = {};
    size_t resp_len = 0;
    while (resp_len < sizeof(resp) - 1) {
      ssize_t n = ::read(fd, &resp[resp_len], 1);
      if (n <= 0) {
        BOOST_LOG(error) << "sockinput: vsock handshake read failed";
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
      BOOST_LOG(error) << "sockinput: vsock handshake failed, response: " << resp;
      ::close(fd);
      return -1;
    }

    BOOST_LOG(info) << "sockinput: connected to vsock port " << port << " via " << uds_path;
    return fd;
  }

  int init(const std::string &uds_path, uint32_t port) {
    saved_uds_path = uds_path;
    saved_port = port;
    sock_fd = connect_vsock(uds_path, port);
    if (sock_fd < 0) {
      return -1;
    }
    return 0;
  }

  void cleanup() {
    if (sock_fd >= 0) {
      ::close(sock_fd);
      sock_fd = -1;
    }
  }

  bool is_connected() {
    return sock_fd >= 0;
  }

  void move_mouse_rel(int dx, int dy) {
    int16_t sdx = static_cast<int16_t>(std::max(-32768, std::min(32767, dx)));
    int16_t sdy = static_cast<int16_t>(std::max(-32768, std::min(32767, dy)));
    uint8_t payload[4];
    std::memcpy(payload + 0, &sdx, 2);
    std::memcpy(payload + 2, &sdy, 2);
    send_event(EVT_MOUSE_MOVE_REL, payload, 4);
  }

  void move_mouse_abs(float x, float y, int w, int h) {
    uint16_t ux = static_cast<uint16_t>(std::max(0.0f, std::min(static_cast<float>(w), x)));
    uint16_t uy = static_cast<uint16_t>(std::max(0.0f, std::min(static_cast<float>(h), y)));
    uint16_t uw = static_cast<uint16_t>(w);
    uint16_t uh = static_cast<uint16_t>(h);
    uint8_t payload[8];
    std::memcpy(payload + 0, &ux, 2);
    std::memcpy(payload + 2, &uy, 2);
    std::memcpy(payload + 4, &uw, 2);
    std::memcpy(payload + 6, &uh, 2);
    send_event(EVT_MOUSE_MOVE_ABS, payload, 8);
  }

  void button_mouse(int button, bool release) {
    // Moonlight button numbers: 1=left, 2=middle, 3=right, 4=X1, 5=X2
    uint8_t payload[2];
    payload[0] = static_cast<uint8_t>(button);
    payload[1] = release ? 0 : 1;  // pressed = !release
    send_event(EVT_MOUSE_BUTTON, payload, 2);
  }

  void scroll(int distance) {
    // Vertical scroll. distance is in 120ths of a detent.
    // Normalize to -1/+1 per detent for wb-input-receiver.
    int16_t dx = 0;
    int16_t dy = 0;
    if (distance > 0) {
      dy = 1;
    } else if (distance < 0) {
      dy = -1;
    }
    uint8_t payload[4];
    std::memcpy(payload + 0, &dx, 2);
    std::memcpy(payload + 2, &dy, 2);
    send_event(EVT_MOUSE_SCROLL, payload, 4);
  }

  void hscroll(int distance) {
    int16_t dx = 0;
    int16_t dy = 0;
    if (distance > 0) {
      dx = 1;
    } else if (distance < 0) {
      dx = -1;
    }
    uint8_t payload[4];
    std::memcpy(payload + 0, &dx, 2);
    std::memcpy(payload + 2, &dy, 2);
    send_event(EVT_MOUSE_SCROLL, payload, 4);
  }

  void key_update(uint16_t keycode, bool release) {
    uint8_t payload[3];
    std::memcpy(payload + 0, &keycode, 2);
    payload[2] = release ? 0 : 1;  // pressed = !release
    send_event(EVT_KEY, payload, 3);
  }

  int reconnect() {
    std::lock_guard<std::mutex> lock(write_mutex);
    if (sock_fd >= 0) {
      ::close(sock_fd);
      sock_fd = -1;
    }
    BOOST_LOG(info) << "sockinput: reconnecting to " << saved_uds_path << " port " << saved_port;
    sock_fd = connect_vsock(saved_uds_path, saved_port);
    if (sock_fd < 0) {
      BOOST_LOG(error) << "sockinput: reconnect failed";
      return -1;
    }
    BOOST_LOG(info) << "sockinput: reconnect succeeded";
    return 0;
  }

}  // namespace sockinput
