/**
 * @file src/platform/linux/sockgrab.h
 * @brief Declarations for sockgrab capture backend.
 *
 * Receives frames over a Unix domain socket (Firecracker vsock UDS) from
 * wb-frame-sender running inside a Firecracker VM.
 */
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "src/platform/common.h"

namespace video {
  struct config_t;
}

namespace platf {
  /**
   * @brief Create a sockgrab display instance.
   * @param hwdevice_type The hardware device type (only system supported).
   * @param display_name Not used for sockgrab.
   * @param config Stream configuration.
   * @return Shared pointer to the display instance, or nullptr on failure.
   */
  std::shared_ptr<display_t> sock_display(
    mem_type_e hwdevice_type,
    const std::string &display_name,
    const video::config_t &config);

  /**
   * @brief Return display names for sockgrab (always returns one entry).
   */
  std::vector<std::string> sock_display_names();
}  // namespace platf
