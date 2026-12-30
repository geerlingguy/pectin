#pragma once
/* RP1 Cadence GEM Gigabit Ethernet (0x1f00100000) driver for macOS 27.2.1. */

#include <stdint.h>

namespace pectin::eth {

void prepare_boot_mac() noexcept;
bool register_ethernet() noexcept;
/* Called by the controller stub when the system powers off or restarts. */
void shutdown() noexcept;
/* Called by the controller stub before the board sleeps and after it woke, also if the screen stays off. */
void set_power(bool on) noexcept;
/* "Wake for network access" in System Settings */
void set_wake_on_lan(bool on) noexcept;
/* Publish the en0 IOEthernetInterface stub during early bring-up for IOTimeSyncClockManager.
 * Include a MAC if one was already read from firmware or hardware. */
bool register_timesync_stub() noexcept;
void update_timesync_mac(const uint8_t mac[6]) noexcept;
void update_timesync_link(bool up, uint32_t speed_mbps) noexcept;
void update_timesync_mtu(uint32_t mtu) noexcept;
bool get_mac_address(uint8_t out_mac[6]) noexcept;
void *get_ifnet() noexcept;

}  // namespace pectin::eth
