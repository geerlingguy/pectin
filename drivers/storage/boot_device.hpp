#pragma once
/* Startup drive selection for Raspberry Pi 5 (macOS 27.2.1 vma2).
 *
 * The Pi firmware loads config.txt, cmdline.txt and kernel_2712.img from the FAT boot partition
 * of the drive it booted from and hands its flattened device tree (FDT) to Stage-1 in x0.
 * Stage-1 records that FDT's address in the Apple device tree (/chosen "firmware-fdt" =
 * <u64 pa, u64 size>, pectin_pack). This module reads two facts from it:
 *
 *   1. /chosen "bootargs": the firmware copies cmdline.txt from that same boot partition into it.
 *      The installer writes `root=PARTUUID=<GPT unique partition GUID>` there, naming the macOS
 *      partition of the same drive. When present it is installed as /chosen "root-matching"
 *      ({IOProviderClass=IOMedia, IOPropertyMatch={UUID=<GUID>}}), which XNU's IOFindBSDRoot
 *      evaluates before rd=, so root is chosen by GPT identity instead of BSD unit order.
 *   2. /chosen/bootloader "boot-mode" (Raspberry Pi BOOT_ORDER codes: 1 SD, 4 USB-MSD, 6 NVMe):
 *      the transport the firmware booted from. Without a recorded partition this keeps disks on
 *      other transports from being published before root, so the legacy rd=disk0sN still names
 *      the boot drive (single-drive installs without a recorded partition).
 *
 * Nothing here depends on partition or volume names.
 */

#include <stddef.h>
#include <stdint.h>

namespace pectin {
struct OSDictionary;
namespace fan { struct Config; }
namespace header { struct Config; }
}

namespace pectin::bootdev {

enum class Transport : uint8_t { Unknown = 0, Sd, Usb, Nvme, Other };

/* Stage 1 (before any storage driver publishes a disk): read the firmware FDT and, if the boot
 * partition records the startup partition, install /chosen "root-matching". */
void init() noexcept;

// Resolved cooling configuration. No pointers into the temporary FDT copy.
const header::Config &ports() noexcept;
const fan::Config &cooling() noexcept;

/* Read an HDMI controller's compatible string and DMA40 request from the firmware FDT. */
const char *hdmi_audio_route(uint32_t port, uint32_t &dma_request) noexcept;

/* Read the factory Ethernet MAC patched by Pi 5 / CM5 EEPROM into firmware FDT ethernet@100000. */
bool ethernet_mac(uint8_t out_mac[6]) noexcept;

/* PCIe1 link speed limit (1..3) from max-link-speed on /axi/pcie@1000110000 in the firmware FDT,
 * which config.txt sets with dtparam=pciex1_gen. Gen 2 when the tree does not say. */
uint32_t pcie1_link_speed() noexcept;

/* True if cmdline.txt on the boot partition named the startup partition (root=PARTUUID=...). */
bool has_recorded_root() noexcept;
bool booted_from_sd() noexcept;

/* True if this 128-byte-or-larger GPT partition entry is the recorded startup partition
 * (same unique partition GUID, Apple APFS partition type). */
bool entry_is_recorded_root(const uint8_t *gpt_entry) noexcept;

/* Pre-root publication policy for a storage driver. `has_apfs`: the disk's GPT has an Apple
 * APFS partition; `holds_recorded_root`: one of its entries satisfies entry_is_recorded_root().
 * Returns true if the disk may be published before IOFindBSDRoot resolves root (as the startup
 * disk); false means the driver publishes it only after root is resolved. Logs the reason. */
bool publish_before_root(Transport transport, bool has_apfs, bool holds_recorded_root,
                         const char *who) noexcept;

/* The same IOMedia matching dictionary that was installed as /chosen "root-matching" (retained,
 * caller releases), or nullptr if no startup partition is recorded. `label` gets a printable
 * description ("PARTUUID=<GUID>"). */
OSDictionary *copy_root_media_matching(char *label, size_t label_len) noexcept;

/* After root is resolved (`root_id`: root_resolved()): wait on an own thread until APFS has mounted the startup volume, then
 * set /chosen "boot-uuid" to its volume group UUID, as iBoot does on a Mac. XNU serves it as
 * kern.bootuuid; AppSSODaemon aborts without it, and WebKit waits for that daemon. Set late on
 * purpose: before IOFindBSDRoot it would select the root device. */
void publish_boot_uuid(uint64_t root_id) noexcept;

/* After IOFindBSDRoot: looks up the IOMedia that became root (`root_name`, e.g. "disk1s3"),
 * logs it and checks it against the recorded partition. Returns its registry entry ID (0 if not
 * found). */
uint64_t root_resolved(const char *root_name) noexcept;

}  // namespace pectin::bootdev
