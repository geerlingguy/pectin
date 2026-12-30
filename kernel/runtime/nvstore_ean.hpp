#pragma once
// The startup keystore stores xART images in a journaled partition on
// NVMe, microSD or USB. Without a verified provider it operates in memory.
// The board identity binds the store to the device and is public.

#include <stdint.h>

#include "vma2_kpi.hpp"

namespace pectin::nvstore {

// Read board identity and boot arguments before storage discovery.
void init() noexcept;

// Start a single probe of the selected root provider.
void on_startup_disk_attached() noexcept;

/* After IOFindBSDRoot: logs whether the persistent store was opened on the startup disk of the
 * IOMedia that actually became root (registry entry ID from bootdev::root_resolved). */
void verify_root(uint64_t root_media_id, const char *root_name) noexcept;

/* A few bytes in the store's header, apart from the keystore's images so that they take none of its
 * slots. Reading waits until the startup drive is open. Both fail without a persistent store. */
bool read_note(void *out, uint32_t size) noexcept;
bool write_note(const void *note, uint32_t size) noexcept;

}  // namespace pectin::nvstore

/* Entry points that the kext builder branches to from the kernelcache
 * (AppleNVMeEAN::ean*, see kernel/interfaces/build.py). */
extern "C" {
uint32_t pectin_nv_ean_get_size(void *self, uint32_t key) noexcept;
uint32_t pectin_nv_ean_get_update_count(void *self, uint32_t key) noexcept;
pectin::IOReturn pectin_nv_ean_read(void *self, uint32_t key, void *buf, uint32_t len) noexcept;
pectin::IOReturn pectin_nv_ean_read_md(void *self, uint32_t key, pectin::IOMemoryDescriptor *md,
                                     uint32_t len) noexcept;
pectin::IOReturn pectin_nv_ean_write(void *self, uint32_t key, void *buf, uint32_t len) noexcept;
pectin::IOReturn pectin_nv_ean_write_md(void *self, uint32_t key, pectin::IOMemoryDescriptor *md,
                                      uint32_t len) noexcept;
pectin::IOReturn pectin_nv_ean_swap(void *self, uint32_t key_a, uint32_t key_b) noexcept;
pectin::IOReturn pectin_nv_ean_erase(void *self, uint32_t key) noexcept;
}
