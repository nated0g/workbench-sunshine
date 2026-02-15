/**
 * @file src/platform/linux/sockinput.h
 * @brief Declarations for vsock input forwarding.
 *
 * Forwards input events over a Unix domain socket (Firecracker vsock UDS)
 * to wb-input-receiver running inside a Firecracker VM, instead of using
 * local uinput/inputtino.
 */
#pragma once

#include <cstdint>
#include <string>

namespace sockinput {

  /**
   * @brief Initialize the vsock input connection.
   * @param uds_path Path to the Firecracker vsock UDS.
   * @param port vsock port for input (default 5901).
   * @return 0 on success, -1 on failure.
   */
  int init(const std::string &uds_path, uint32_t port);

  /**
   * @brief Close the vsock input connection.
   */
  void cleanup();

  /**
   * @brief Check if the vsock input connection is active.
   */
  bool is_connected();

  // Input event forwarding functions.
  // These match the signatures expected by the Sunshine input dispatch.

  void move_mouse_rel(int dx, int dy);
  void move_mouse_abs(float x, float y, int width, int height);
  void button_mouse(int button, bool release);
  void scroll(int distance);
  void hscroll(int distance);
  void key_update(uint16_t keycode, bool release);

  /**
   * @brief Reconnect the input socket through the (possibly updated) symlink.
   * Thread-safe: acquires write_mutex internally.
   * @return 0 on success, -1 on failure.
   */
  int reconnect();

}  // namespace sockinput
