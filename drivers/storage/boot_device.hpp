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
 *      defer microSD publication on USB and NVMe boots, even if the card is a clone.
 *
 * Nothing here depends on partition or volume names.
 */

#include <stddef.h>
#include <stdint.h>

namespace pectin {
struct OSDictionary;
namespace fan { struct Config; }
namespace led { struct Config; }
namespace header { struct Config; }
namespace sd { enum class Queueing : uint8_t; }
namespace xhci::host { struct Tuning; }
namespace supply { struct Supply; }
}

namespace pectin::bootdev {

/* Stage 1 (before any storage driver publishes a disk): read the firmware FDT and, if the boot
 * partition records the startup partition, install /chosen "root-matching". */
void init() noexcept;

// Bit i identifies an enabled RP1 host with verified MSI-X wiring.
// tuning[i] receives that host's DWC3 core settings.
unsigned usb_interrupts(xhci::host::Tuning (&tuning)[2]) noexcept;

// True when the firmware tree routes PCIe1's MSIs to MIP1.
bool pcie1_msi() noexcept;

// True when the firmware tree wires the RP1 Ethernet controller's interrupt.
bool ethernet_interrupt() noexcept;

// Resolved cooling configuration. No pointers into the temporary FDT copy.
const header::Config &ports() noexcept;
const fan::Config &cooling() noexcept;
// ACT LED wiring and trigger; not valid when the tree describes another layout.
const led::Config &activity_led() noexcept;
// Which microSD cards may queue commands. Off without a readable tree.
sd::Queueing sd_queueing() noexcept;

// True when config.txt makes the USB-C port a USB device.
bool usb_c_device() noexcept;
// True when it makes the port a USB host.
bool usb_c_host() noexcept;
// Whether cmdline.txt loads snd-dummy.
bool dummy_audio() noexcept;

// The power supply as the bootloader describes it.
const supply::Supply &power_supply() noexcept;

/* Read an HDMI controller's compatible string and DMA40 request from the firmware FDT. */
const char *hdmi_audio_route(uint32_t port, uint32_t &dma_request) noexcept;

/* Read the factory Ethernet MAC patched by Pi 5 / CM5 EEPROM into firmware FDT ethernet@100000. */
bool ethernet_mac(uint8_t out_mac[6]) noexcept;

/* PCIe1 link speed limit (1..3) from max-link-speed on /axi/pcie@1000110000 in the firmware FDT,
 * which config.txt sets with dtparam=pciex1_gen. Gen 2 when the tree does not say. */
uint32_t pcie1_link_speed() noexcept;

/* Backup battery charging voltage from trickle-charge-microvolt on the firmware's rpi_rtc node,
 * which config.txt sets with dtparam=rtc_bbat_vchg. False when the tree does not say. */
bool rtc_charge_microvolts(uint32_t &microvolts) noexcept;

/* Seconds macOS has to start, from kernel_watchdog_timeout in config.txt. The firmware puts it on the
 * command line. 0: no limit. */
uint32_t watchdog_open_timeout() noexcept;

/* True if cmdline.txt on the boot partition named the startup partition (root=PARTUUID=...). */
bool has_recorded_root() noexcept;
bool booted_from_sd() noexcept;
bool booted_from_usb() noexcept;

/* True if this 128-byte-or-larger GPT partition entry is the recorded startup partition
 * (same unique partition GUID, Apple APFS partition type). */
bool entry_is_recorded_root(const uint8_t *gpt_entry) noexcept;

// Only the built-in SD slot defers publication until XNU has selected root.
bool publish_sd_before_root(bool has_apfs, bool holds_recorded_root) noexcept;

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
