/* BCM2712 PCIe1 x1 Root Complex & NVMe 1.4+ Storage Driver.
 *
 * Implements native PCIe1 link/ECAM bring-up, proven BCM2712 RC_BAR4+UBUS inbound DMA,
 * NVMe Admin & I/O queues, Identify/SMART telemetry, PRP1/PRP2/PRP-List 64-bit DMA with
 * explicit ARM64 cache maintenance, TRIM/DSM, Flush, CSTS.CFS/timeout reset recovery,
 * and macOS IOBlockStorageDevice registration.
 */

#include "nvme_bcm2712.hpp"
#include "controller.hpp"
#include "host_memory.hpp"
#include "boot_device.hpp"
#include "smart.hpp"
#include "platform.hpp"
#include "nvstore_ean.hpp"
#include "storage_props.hpp"
#include "vma2_kpi.hpp"
#include "block_io.hpp"
#include "power_plane.hpp"
#include "media.hpp"
#include "rp1_msi.hpp"
#include "pcie1_devices.hpp"

namespace pectin::nvme {

namespace {

extern "C" uint32_t kpi_OSMetaClass_getClassSize(const OSMetaClass *);
extern "C" void kpi_IOService_detach(IOService *, IOService *);

inline constexpr uint32_t kBlkInstanceSize = 0x400u;
inline constexpr uint32_t kProvInstanceSize = 0x200u;

inline constexpr uint32_t kPcieStatusPhylinkup = (1u << 4);
inline constexpr uint32_t kPcieStatusDlActive = (1u << 5);
inline constexpr uint32_t kPcieStatusPortMode = (1u << 7);
inline constexpr uint32_t kPcieCapLinkStatusOff = 0xBCu;
inline constexpr uint32_t kPcieCapRtCtlOff = 0xC8u;
inline constexpr uint32_t kPcieCapLnkCtl2Off = 0xDCu;

/* BCM2712 PCIe1 (pcie@1000110000) bring-up registers (Linux drivers/pci/controller/pcie-brcmstb.c) */
inline constexpr uint64_t kBrcmSwInitPagePhys = 0x1001504000ULL;
inline constexpr uint32_t kBrcmSwInitBaseOff = 0x318u;   /* reset-controller@1504318 */
inline constexpr uint32_t kPcie1BridgeResetId = 0x2Bu;   /* bank 1 (+0x18), bit 11 */
inline constexpr uint32_t kPcieVendorSpec1 = 0x0188u;
inline constexpr uint32_t kPciePriv1IdVal3 = 0x043Cu;
inline constexpr uint32_t kPciePriv1LinkCap = 0x04DCu;
inline constexpr uint32_t kPcieMdioAddr = 0x1100u;
inline constexpr uint32_t kPcieMdioWrData = 0x1104u;
inline constexpr uint32_t kPciePhyCtl15 = 0x184Cu;
inline constexpr uint32_t kPcieMiscMemWin0Lo = 0x400Cu;
inline constexpr uint32_t kPcieMiscMemWin0Hi = 0x4010u;
inline constexpr uint32_t kPcieMiscRcRetryTo = 0x405Cu;
inline constexpr uint32_t kPcieMiscPcieCtrl = 0x4064u;
inline constexpr uint32_t kPcieMiscWin0BaseLim = 0x4070u;
inline constexpr uint32_t kPcieMiscWin0BaseHi = 0x4080u;
inline constexpr uint32_t kPcieMiscWin0LimHi = 0x4084u;
inline constexpr uint32_t kPcieMiscCtrl1 = 0x40A0u;
inline constexpr uint32_t kPcieMiscUbusCtrl = 0x40A4u;
inline constexpr uint32_t kPcieMiscUbusTo = 0x40A8u;
inline constexpr uint32_t kPcieMiscAxiIntfCtrl = 0x416Cu;
inline constexpr uint32_t kPcieMiscAxiRdErr = 0x4170u;
inline constexpr uint32_t kPcieHardDebug = 0x4304u;

inline constexpr uint64_t kPcie1Win0CpuBase = 0x1B80000000ULL;
inline constexpr uint64_t kPcie1Win0PciBase = 0x0080000000ULL;
inline constexpr uint64_t kPcie1Win0Size = 0x0080000000ULL;
inline constexpr uint64_t kPcie1Win1CpuBase = 0x1800000000ULL;
inline constexpr uint64_t kPcie1Win1PciBase = 0x0400000000ULL;
inline constexpr uint64_t kPcie1Win1Size = 0x0380000000ULL;

struct QueuePair {
    platform::UncachedDmaRegion sq_dma, cq_dma;
    protocol::Cursor cursor;
    uint32_t depth;
    uint16_t qid;

    void release() noexcept {
        sq_dma.release();
        cq_dma.release();
        depth = 0;
    }

    void reset() noexcept {
        mem_zero(sq_dma.as<void>(), sq_dma.size_bytes);
        mem_zero(cq_dma.as<void>(), cq_dma.size_bytes);
        cursor.reset();
        platform::dsb_sy();
    }

    bool allocate(uint16_t id) noexcept {
        const auto slots = id ? protocol::io_depth : protocol::admin_depth;
        if (!sq_dma.alloc(slots * sizeof(protocol::Command))) return false;
        if (!cq_dma.alloc(slots * sizeof(protocol::Completion))) {
            sq_dma.release();
            return false;
        }
        qid = id;
        depth = slots;
        reset();
        return true;
    }

    protocol::QueueAddresses prepare() noexcept {
        reset();
        return {platform::phys_to_bcm2712_dma(sq_dma.phys), platform::phys_to_bcm2712_dma(cq_dma.phys)};
    }
};

// Host memory buffer chunks stay allocated for the life of the driver.
// Free them only while the controller is not using them.
struct HostMemory {
    platform::UncachedDmaRegion list;
    platform::DeviceDmaRegion chunks[protocol::host_memory_entries];
    uint32_t count;
    uint64_t bytes;
    bool enabled;

    void release() noexcept {
        for (uint32_t i = 0; i < count; ++i) chunks[i].release();
        list.release();
        count = 0;
        bytes = 0;
        enabled = false;
    }
};

struct NvmeDriver {
    static constexpr uint32_t kMaxIoSlots = 32u;
    struct IoSlot {
        bool in_use;
        bool done;
        protocol::Outcome result;
        uint16_t tag;
    };

    bool online;
    bool io_online;       /* io_q is live and safe for ISR reaping (irq_lock) */
    bool resetting;
    bool trim_busy;
    bool admin_waiting;
    IOSimpleLock *irq_lock;
    bool irq_pending;     /* an interrupt arrived since the waiter last looked (irq_lock) */
    uint64_t interrupts;
    bool needs_reset; /* a command timed out or completed out of order: queues are out of sync */
    IOLock *lock;
    uint32_t slot_mask;
    uint32_t free_waiters;
    uint32_t drain_waiters;
    uint16_t io_tag_gen;
    uint32_t io_free_wait;
    uint32_t io_drain_wait;
    IoSlot io_slots[kMaxIoSlots];
    MmioRegion rc;
    MmioRegion bar0;
    uint32_t db_stride_bytes;
    uint32_t timeout_ms;
    QueuePair admin_q;
    QueuePair io_q;
    platform::UncachedDmaRegion scratch_dma;
    platform::UncachedDmaRegion prp_list_dma;
    HostMemory hmb;
    ControllerInfo info;
    // Keep Identify responses from initial discovery. The DMA buffer is
    // subsequently reused for disk I/O and must never be exposed to a client.
    uint8_t controller_id[smart::identify_size];
    uint8_t namespace_id[smart::identify_size];
    smart::HealthLog health;
    CustomMetaClass client_meta;
    uint64_t *client_methods;
    uint32_t client_size;
    uint64_t read_ops;
    uint64_t write_ops;
    uint64_t trim_ops;
    uint64_t io_errors;
    uint32_t resets;
    bool write_cache; /* the drive's volatile write cache is enabled */
};

NvmeDriver *g_nvme = nullptr;
NvmeDriver *g_nvme_irq = nullptr;   /* the driver whose completions the interrupt signals */
CustomMetaClass g_pci_meta{};
CustomMetaClass g_prov_meta{};
CustomMetaClass g_blk_meta{};
uint64_t *g_pci_vptr = nullptr;
uint64_t *g_prov_vptr = nullptr;
uint64_t *g_blk_vptr = nullptr;
void *g_pci_inst = nullptr;
void *g_prov_inst = nullptr;
void *g_blk_inst = nullptr;

inline constexpr uint32_t kNvmeRawDiskMagic = 0x4E564D45u; /* 'NVME' */
inline constexpr uint32_t kNvmeRawAttachGen = 1u;

struct IOBlockStorageDeviceExtent {
    uint64_t blockStart;
    uint64_t blockCount;
};

void set_prop_data(void *obj, const char *key, const void *bytes, uint32_t len) noexcept {
    if (!obj || !key || !bytes || len == 0u) return;
    if (OSData *d = kpi_OSData_withBytes(bytes, len)) {
        kpi_IORegistryEntry_setPropObj(obj, key, reinterpret_cast<OSObject *>(d));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(d));
    }
}

void set_prop_u64_data(void *obj, const char *key, uint64_t val) noexcept {
    set_prop_data(obj, key, &val, static_cast<uint32_t>(sizeof(val)));
}

void dict_set_bool(OSDictionary *d, const char *key, bool val) noexcept {
    if (!d || !key) return;
    if (OSObject *b = kpi_OSBoolean_withBoolean(val)) {
        kpi_OSDictionary_setObject(d, key, b);
        kpi_OSObject_release(b);
    }
}

void format_nvme_rev(uint32_t vs, char out[16]) noexcept {
    const uint32_t maj = (vs >> 16) & 0xFFFFu;
    const uint32_t min = (vs >> 8) & 0xFFu;
    const uint32_t ter = vs & 0xFFu;
    auto put_u = [](char *p, uint32_t v) noexcept -> char * {
        char tmp[12];
        uint32_t n = 0u;
        do {
            tmp[n++] = static_cast<char>('0' + (v % 10u));
            v /= 10u;
        } while (v != 0u && n < sizeof(tmp));
        while (n > 0u) *p++ = tmp[--n];
        return p;
    };
    char *p = out;
    p = put_u(p, maj);
    *p++ = '.';
    p = put_u(p, min);
    if (ter != 0u) {
        *p++ = '.';
        p = put_u(p, ter);
    }
    *p = '\0';
}

uint32_t pcie1_cfg_rd32(MmioRegion &rc, uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off) noexcept {
    const uint32_t idx = (static_cast<uint32_t>(bus) << 20) | (static_cast<uint32_t>(dev) << 15) |
                         (static_cast<uint32_t>(fn) << 12);
    rc.wr32(platform::kPcieExtCfgIndex, idx);
    platform::dsb_sy();
    return rc.rd32(platform::kPcieExtCfgData + (off & 0xFFCu));
}

void pcie1_cfg_wr32(MmioRegion &rc, uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off,
                    uint32_t val) noexcept {
    const uint32_t idx = (static_cast<uint32_t>(bus) << 20) | (static_cast<uint32_t>(dev) << 15) |
                         (static_cast<uint32_t>(fn) << 12);
    rc.wr32(platform::kPcieExtCfgIndex, idx);
    platform::dsb_sy();
    rc.wr32(platform::kPcieExtCfgData + (off & 0xFFCu), val);
    platform::dsb_sy();
}

struct QueuePort {
    NvmeDriver &driver;
    QueuePair &pair;
    uint64_t timeout;

    void store(uint16_t slot, const protocol::Command &cmd) noexcept {
        mem_copy(pair.sq_dma.as<protocol::Command>() + slot, &cmd, sizeof cmd);
        platform::dsb_st();
    }

    void ring(protocol::Queue kind, uint16_t position) noexcept {
        driver.bar0.wr32(protocol::doorbell(pair.qid, kind, driver.db_stride_bytes), position);
        platform::dsb_st();
    }

    // The polled path looks without waiting.
    const volatile protocol::Completion *peek(uint16_t slot, bool phase) noexcept {
        auto *entry = pair.cq_dma.as<volatile protocol::Completion>() + slot;
        platform::dsb_ld();
        if (bool(entry->status & 1u) != phase) return nullptr;
        platform::dsb_ld();   // read the entry only after its phase bit
        return entry;
    }

    // The caller sleeps until the completion interrupt, as IONVMeController does.
    const volatile protocol::Completion *wait(uint16_t slot, bool phase) noexcept {
        auto *entry = pair.cq_dma.as<volatile protocol::Completion>() + slot;
        // The queue is normal non-cacheable memory: read the entry only after its phase bit.
        const auto ready = [&]() noexcept {
            platform::dsb_ld();
            const bool posted = bool(entry->status & 1u) == phase;
            if (posted) platform::dsb_ld();
            return posted;
        };
        uint64_t now = 0, span = 0;
        kpi_clock_get_uptime(&now);
        kpi_nanoseconds_to_absolutetime(timeout * 1000ULL, &span);
        const uint64_t deadline = now + span;
        for (;;) {
            if (ready()) return entry;
            int wait = kThreadAwakened;
            const bool prev = kpi_ml_set_interrupts_enabled(false);
            kpi_IOSimpleLockLock(driver.irq_lock);
            if (!driver.irq_pending && !ready()) {
                driver.admin_waiting = true;
                wait = kpi_assert_wait_deadline(&driver.irq_pending, kThreadUnint, deadline);
            }
            driver.irq_pending = false;
            kpi_IOSimpleLockUnlock(driver.irq_lock);
            kpi_ml_set_interrupts_enabled(prev);
            if (wait == kThreadWaiting) (void)kpi_thread_block(nullptr);
            driver.admin_waiting = false;
            if (ready()) return entry;
            kpi_clock_get_uptime(&now);
            if (now >= deadline) return nullptr;
        }
    }
};

void cleanup_driver(NvmeDriver *drv) noexcept {
    if (!drv) return;
    if (g_nvme_irq == drv) __atomic_store_n(&g_nvme_irq, nullptr, __ATOMIC_RELEASE);
    drv->io_q.release();
    drv->admin_q.release();
    drv->prp_list_dma.release();
    drv->scratch_dma.release();
    // Callers clean up only before the buffer is offered to the controller.
    if (!drv->hmb.enabled) drv->hmb.release();
    if (drv->lock) {
        kpi_IOLockFree(drv->lock);
        drv->lock = nullptr;
    }
    kpi_IOFreeData(drv, sizeof(NvmeDriver));
}

protocol::Outcome issue_locked(NvmeDriver &d, QueuePair &q, const protocol::Command &cmd,
                               uint64_t timeout_us, uint32_t *value = nullptr) noexcept {
    QueuePort port{d, q, timeout_us};
    const auto result = q.cursor.execute(port, q.depth, cmd, value);
    if (result != protocol::Outcome::success) ++d.io_errors;
    if (protocol::lost_queue(result)) d.needs_reset = true;
    return result;
}

bool admin_command(NvmeDriver &d, const protocol::Command &cmd, uint64_t timeout_us,
                   uint32_t *value = nullptr) noexcept {
    return issue_locked(d, d.admin_q, cmd, timeout_us, value) == protocol::Outcome::success;
}

/* Offer the allocated host memory buffer. After a controller reset, MR tells
 * the controller that the same buffer returns with its contents intact. */
bool enable_host_memory(NvmeDriver &d, bool returning) noexcept {
    auto &hmb = d.hmb;
    if (!hmb.count) return false;
    const uint32_t flags = protocol::host_memory_enable | (returning ? protocol::host_memory_return : 0u);
    const auto list = platform::phys_to_bcm2712_dma(hmb.list.phys);
    const auto pages = static_cast<uint32_t>(hmb.bytes / protocol::page_size);
    hmb.enabled = admin_command(d, protocol::host_memory(flags, pages, list, hmb.count), 1000000ULL);
    return hmb.enabled;
}

/* Allocate up to the planned size in the largest chunks available, halving
 * the chunk size when contiguous memory runs short. */
void setup_host_memory(NvmeDriver &d) noexcept {
    const auto &info = d.info;
    uint32_t cap_mb = static_cast<uint32_t>(protocol::host_memory_default_cap >> 20);
    (void)kpi_PE_parse_boot_argn("pectin_nvme_hmb_mb", &cap_mb, sizeof(cap_mb));
    const auto plan = protocol::plan_host_memory(info.hmpre_pages, info.hmmin_pages, info.hmminds_pages,
                                                 info.hmmaxd, uint64_t(cap_mb) << 20);
    if (!plan.target) {
        if (info.hmpre_pages)
            klog("[pectin:nvme] HMB not offered (preferred %u pages, minimum %u, cap %u MiB)\n",
                 info.hmpre_pages, info.hmmin_pages, cap_mb);
        return;
    }
    auto &hmb = d.hmb;
    if (!hmb.list.alloc(protocol::page_size, protocol::page_size)) return;
    for (uint64_t chunk = plan.largest; chunk >= plan.smallest; chunk /= 2) {
        while (hmb.bytes < plan.target && hmb.count < plan.entries) {
            const uint64_t remaining = plan.target - hmb.bytes;
            const uint64_t size = remaining < chunk ? remaining : chunk;
            if (size < plan.smallest) break;
            auto &region = hmb.chunks[hmb.count];
            if (!region.alloc(static_cast<size_t>(size), protocol::page_size)) break;
            auto *entry = hmb.list.as<volatile protocol::HostMemoryEntry>() + hmb.count;
            entry->address = platform::phys_to_bcm2712_dma(region.phys);
            entry->pages = static_cast<uint32_t>(size / protocol::page_size);
            entry->reserved = 0;
            hmb.bytes += size;
            ++hmb.count;
        }
        if (hmb.bytes >= plan.target || protocol::host_memory_usable(hmb.bytes, plan)) break;
        for (uint32_t i = 0; i < hmb.count; ++i) hmb.chunks[i].release();
        hmb.count = 0;
        hmb.bytes = 0;
    }
    platform::dsb_st();
    if (!protocol::host_memory_usable(hmb.bytes, plan) || !enable_host_memory(d, false)) {
        klog("[pectin:nvme] HMB unavailable (%llu of %llu MiB allocated)\n", hmb.bytes >> 20, plan.target >> 20);
        hmb.release();
        return;
    }
    d.info.hmb_bytes = hmb.bytes;
    klog("[pectin:nvme] HMB enabled: %llu MiB in %u descriptors (preferred %llu MiB)\n", hmb.bytes >> 20,
         hmb.count, (uint64_t(info.hmpre_pages) * protocol::page_size) >> 20);
}

void set_io_online(NvmeDriver &d, bool on) noexcept {
    const bool prev = kpi_ml_set_interrupts_enabled(false);
    kpi_IOSimpleLockLock(d.irq_lock);
    d.io_online = on;
    kpi_IOSimpleLockUnlock(d.irq_lock);
    kpi_ml_set_interrupts_enabled(prev);
}

void reap_io_cq_locked(NvmeDriver &d) noexcept {
    if (!d.io_online) return;
    auto &q = d.io_q;
    bool reaped = false;
    for (;;) {
        auto *entry = q.cq_dma.as<volatile protocol::Completion>() + q.cursor.head;
        platform::dsb_ld();
        if (bool(entry->status & 1u) != q.cursor.phase) break;
        platform::dsb_ld();
        const uint16_t cid = entry->id;
        const auto outcome = protocol::decode_status(entry->status);
        if (++q.cursor.head == q.depth) {
            q.cursor.head = 0;
            q.cursor.phase = !q.cursor.phase;
        }
        reaped = true;
        auto &slot = d.io_slots[cid & (NvmeDriver::kMaxIoSlots - 1u)];
        if (slot.in_use && slot.tag == cid && !slot.done) {
            slot.result = outcome;
            __atomic_store_n(&slot.done, true, __ATOMIC_RELEASE);
            (void)kpi_thread_wakeup_prim(&slot.done, true, kThreadAwakened);
        }
    }
    if (reaped) {
        d.bar0.wr32(protocol::doorbell(q.qid, protocol::Queue::completion, d.db_stride_bytes), q.cursor.head);
        platform::dsb_st();
    }
}

void nvme_interrupt(OSObject *, void *, IOService *, int) noexcept {
    auto *d = __atomic_load_n(&g_nvme_irq, __ATOMIC_ACQUIRE);
    if (!d) return;
    kpi_IOSimpleLockLock(d->irq_lock);
    d->irq_pending = true;
    ++d->interrupts;
    reap_io_cq_locked(*d);
    const bool wake_admin = d->admin_waiting;
    kpi_IOSimpleLockUnlock(d->irq_lock);
    if (wake_admin) (void)kpi_thread_wakeup_prim(&d->irq_pending, false, kThreadAwakened);
}

int64_t el2_spi_relay(uint32_t intid) noexcept {
    register uint64_t x0 __asm__("x0") = 0x77770008ULL;
    register uint64_t x1 __asm__("x1") = intid;
    register uint64_t x2 __asm__("x2") = 1;
    __asm__ volatile("hvc #0" : "+r"(x0) : "r"(x1), "r"(x2) : "memory");
    return static_cast<int64_t>(x0);
}

// Give the drive one MSI-X vector through MIP1, as Raspberry Pi OS does and as Apple's
// NVMe driver uses MSI-X. The admin and I/O queues share it, one command at a time.
bool setup_msix(NvmeDriver &d) noexcept {
    namespace msi = rp1::msi;
    if (!bootdev::pcie1_msi()) return false;
    // MSI-X capability (ID 0x11) of the drive at 1:0.0.
    if (!(pcie1_cfg_rd32(d.rc, 1u, 0u, 0u, 0x04u) & (1u << 20))) return false;
    uint32_t cap = pcie1_cfg_rd32(d.rc, 1u, 0u, 0u, 0x34u) & 0xFCu, header = 0;
    for (unsigned hops = 0; cap && hops < 48; ++hops) {
        header = pcie1_cfg_rd32(d.rc, 1u, 0u, 0u, uint16_t(cap));
        if ((header & 0xFFu) == 0x11u) break;
        cap = (header >> 8) & 0xFCu;
    }
    if (!cap || (header & 0xFFu) != 0x11u) return false;
    const uint32_t table = pcie1_cfg_rd32(d.rc, 1u, 0u, 0u, uint16_t(cap + 4));
    const uint32_t entry = table & ~7u;
    if ((table & 7u) != 0 || entry > 0x10000u - 16u) return false;   // in BAR0, inside the mapping

    // MIP1 vector: edge-triggered for the host, kept from the VPU.
    MmioRegion mip;
    if (!mip.map(msi::mip1Base, msi::mipSize)) return false;
    const uint32_t bit = 1u << msi::nvmeVector;
    mip.wr32(msi::mip0::vpuMask, mip.rd32(msi::mip0::vpuMask) | bit);
    mip.wr32(msi::mip0::hostConfig, mip.rd32(msi::mip0::hostConfig) | bit);
    mip.wr32(msi::mip0::hostMask, mip.rd32(msi::mip0::hostMask) & ~bit);
    if (!msi::map_message_window(d.rc, msi::mip1Base)) {
        constexpr platform::pcie::Window page{7, msi::messageAddress, msi::mip1Base, 12};
        if ((d.rc.rd32(page.remap()) & ~0xFFFu) != uint32_t(msi::mip1Base) || !(d.rc.rd32(page.remap()) & 1u))
            return false;   // the firmware left a different window there
    }

    d.irq_lock = kpi_IOSimpleLockAlloc();
    auto *node = kpi_IOBSDRegistryEntryForDeviceTree("/arm-io/nvme-msi");
    auto *nub = node ? static_cast<IOService *>(kpi_OSMetaClassBase_metaCast(node, "IOService")) : nullptr;
    g_nvme_irq = &d;
    if (!d.irq_lock || !nub || kpi_IOService_registerInterrupt(nub, 0, reinterpret_cast<OSObject *>(nub), nvme_interrupt, nullptr)) {
        if (node) kpi_OSObject_release(reinterpret_cast<const OSObject *>(node));
        return false;
    }
    if (kpi_IOService_enableInterrupt(nub, 0) || el2_spi_relay(msi::nvmeIntid) != 0) {
        kpi_IOService_disableInterrupt(nub, 0);
        kpi_IOService_unregisterInterrupt(nub, 0);
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(node));
        return false;
    }

    d.bar0.wr32(entry + 0, uint32_t(msi::messageAddress));
    d.bar0.wr32(entry + 4, uint32_t(msi::messageAddress >> 32));
    d.bar0.wr32(entry + 8, msi::nvmeVector);
    d.bar0.wr32(entry + 12, 0);   // unmasked
    constexpr uint32_t enable = 1u << 31, function_mask = 1u << 30;
    pcie1_cfg_wr32(d.rc, 1u, 0u, 0u, uint16_t(cap), (header | enable) & ~function_mask);
    return (pcie1_cfg_rd32(d.rc, 1u, 0u, 0u, uint16_t(cap)) & (enable | function_mask)) == enable;
}

bool enable_controller_and_create_ioq(NvmeDriver &driver) noexcept {
    const auto wait = [&](bool enabled) {
        return platform::wait_us_until(uint64_t(driver.timeout_ms) * 1000, 100, [&] {
            return protocol::settled(driver.bar0.rd32(protocol::status), enabled);
        });
    };
    const auto prepare = [&](unsigned id) {
        return (id ? driver.io_q : driver.admin_q).prepare();
    };
    const auto submit = [&](const protocol::Command &cmd) {
        return admin_command(driver, cmd, 1000000);
    };
    set_io_online(driver, false);
    if (!protocol::start(driver.bar0, wait, prepare, platform::dsb_st, submit)) return false;
    driver.needs_reset = false;
    set_io_online(driver, true);
    return true;
}

bool nvme_recover_controller_locked(NvmeDriver &d) noexcept {
    ++d.resets;
    klog("[pectin:nvme] Controller timeout/CFS detected; executing reset recovery #%u\n", d.resets);
    // A controller reset disables the host memory buffer. Return the same one.
    const bool ok = enable_controller_and_create_ioq(d) && (!d.hmb.count || enable_host_memory(d, true));
    if (!ok) {
        set_io_online(d, false);
        d.online = false;
        d.info.online = false;
        klog("[pectin:nvme] Controller reset recovery failed; marking offline\n");
    }
    return ok;
}

void drain_io_locked(NvmeDriver &d) noexcept {
    __atomic_add_fetch(&d.drain_waiters, 1u, __ATOMIC_ACQ_REL);
    while (__atomic_load_n(&d.slot_mask, __ATOMIC_ACQUIRE) != 0u) {
        (void)kpi_IOLockSleep(d.lock, &d.io_drain_wait, kThreadUnint);
    }
    __atomic_sub_fetch(&d.drain_waiters, 1u, __ATOMIC_ACQ_REL);
}

int try_claim_slot(NvmeDriver &d) noexcept {
    if (!__atomic_load_n(&d.online, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&d.resetting, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&d.needs_reset, __ATOMIC_ACQUIRE)) return -1;
    uint32_t mask = __atomic_load_n(&d.slot_mask, __ATOMIC_ACQUIRE);
    while (mask != 0xFFFFFFFFu) {
        const uint32_t bit = static_cast<uint32_t>(__builtin_ctz(~mask));
        if (__atomic_compare_exchange_n(&d.slot_mask, &mask, mask | (1u << bit),
                                        true, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            d.io_slots[bit] = {true, false, protocol::Outcome::timeout, 0};
            return static_cast<int>(bit);
        }
    }
    return -1;
}

[[clang::noinline]] int acquire_io_slot(NvmeDriver &d) noexcept {
    if (const int fast = try_claim_slot(d); fast >= 0) return fast;
    platform::ScopedIoLock guard(d.lock);
    for (;;) {
        if (!d.online) return -1;
        if (d.needs_reset && !d.resetting) {
            __atomic_store_n(&d.resetting, true, __ATOMIC_RELEASE);
            drain_io_locked(d);
            const bool ok = nvme_recover_controller_locked(d);
            __atomic_store_n(&d.resetting, false, __ATOMIC_RELEASE);
            kpi_IOLockWakeup(d.lock, &d.io_free_wait, false);
            if (!ok) return -1;
        }
        __atomic_add_fetch(&d.free_waiters, 1u, __ATOMIC_ACQ_REL);
        if (const int s = try_claim_slot(d); s >= 0) {
            __atomic_sub_fetch(&d.free_waiters, 1u, __ATOMIC_ACQ_REL);
            return s;
        }
        (void)kpi_IOLockSleep(d.lock, &d.io_free_wait, kThreadUnint);
        __atomic_sub_fetch(&d.free_waiters, 1u, __ATOMIC_ACQ_REL);
    }
}

[[clang::noinline]] bool submit_io_slots(NvmeDriver &d, const uint32_t *slots, protocol::Command *cmds, uint32_t count) noexcept {
    const bool prev = kpi_ml_set_interrupts_enabled(false);
    kpi_IOSimpleLockLock(d.irq_lock);
    if (!d.io_online) {
        kpi_IOSimpleLockUnlock(d.irq_lock);
        kpi_ml_set_interrupts_enabled(prev);
        return false;
    }
    auto &q = d.io_q;
    auto *sq = q.sq_dma.as<protocol::Command>();
    for (uint32_t i = 0u; i < count; ++i) {
        const uint32_t s = slots[i];
        if (++d.io_tag_gen == 0u || (d.io_tag_gen & 0x3FFu) == 0u) d.io_tag_gen = 1u;
        const uint16_t tag = static_cast<uint16_t>(((d.io_tag_gen & 0x3FFu) << 5) | s);
        d.io_slots[s].tag = tag;
        d.io_slots[s].done = false;
        cmds[i].tag(tag);
        mem_copy(sq + q.cursor.tail, &cmds[i], sizeof(protocol::Command));
        q.cursor.tail = (q.cursor.tail + 1u == q.depth) ? 0u : static_cast<uint16_t>(q.cursor.tail + 1u);
    }
    platform::dsb_st();
    d.bar0.wr32(protocol::doorbell(q.qid, protocol::Queue::submission, d.db_stride_bytes), q.cursor.tail);
    platform::dsb_st();
    kpi_IOSimpleLockUnlock(d.irq_lock);
    kpi_ml_set_interrupts_enabled(prev);
    return true;
}

[[clang::noinline]] protocol::Outcome wait_io_slot(NvmeDriver &d, uint32_t slot_idx, uint64_t deadline) noexcept {
    auto &slot = d.io_slots[slot_idx];
    if (__atomic_load_n(&slot.done, __ATOMIC_ACQUIRE)) return slot.result;
    for (;;) {
        const bool prev = kpi_ml_set_interrupts_enabled(false);
        kpi_IOSimpleLockLock(d.irq_lock);
        if (!slot.done) reap_io_cq_locked(d);
        const bool finished = slot.done;
        int wres = kThreadAwakened;
        if (!finished) wres = kpi_assert_wait_deadline(&slot.done, kThreadUnint, deadline);
        kpi_IOSimpleLockUnlock(d.irq_lock);
        kpi_ml_set_interrupts_enabled(prev);
        if (finished) return slot.result;
        if (wres == kThreadWaiting) (void)kpi_thread_block(nullptr);
        if (__atomic_load_n(&slot.done, __ATOMIC_ACQUIRE)) return slot.result;
        uint64_t now = 0;
        kpi_clock_get_uptime(&now);
        if (now >= deadline) return protocol::Outcome::timeout;
    }
}

protocol::Outcome execute_io_slot(NvmeDriver &d, uint32_t slot_idx, protocol::Command cmd) noexcept {
    if (!submit_io_slots(d, &slot_idx, &cmd, 1u)) return protocol::Outcome::out_of_sync;
    uint64_t now = 0, span = 0;
    kpi_clock_get_uptime(&now);
    kpi_nanoseconds_to_absolutetime(5000000ULL * 1000ULL, &span);
    return wait_io_slot(d, slot_idx, now + span);
}

[[clang::noinline]] void release_io_slot(NvmeDriver &d, uint32_t slot_idx, protocol::Outcome outcome) noexcept {
    if (outcome != protocol::Outcome::success) {
        platform::ScopedIoLock guard(d.lock);
        ++d.io_errors;
        if (protocol::lost_queue(outcome) || protocol::fatal(d.bar0.rd32(protocol::status))) {
            __atomic_store_n(&d.needs_reset, true, __ATOMIC_RELEASE);
        }
    }
    d.io_slots[slot_idx].in_use = false;
    d.io_slots[slot_idx].done = false;
    const uint32_t prev = __atomic_fetch_and(&d.slot_mask, ~(1u << slot_idx), __ATOMIC_ACQ_REL);
    const uint32_t remaining = prev & ~(1u << slot_idx);
    if (__atomic_load_n(&d.free_waiters, __ATOMIC_ACQUIRE) != 0u) {
        platform::ScopedIoLock guard(d.lock);
        kpi_IOLockWakeup(d.lock, &d.io_free_wait, false);
    }
    if (remaining == 0u && __atomic_load_n(&d.drain_waiters, __ATOMIC_ACQUIRE) != 0u) {
        platform::ScopedIoLock guard(d.lock);
        kpi_IOLockWakeup(d.lock, &d.io_drain_wait, false);
    }
}

bool submit_io_cmd(NvmeDriver &d, const protocol::Command &cmd) noexcept {
    bool may_repeat = (cmd.word[0] & 0xffu) == 2u;
    for (;;) {
        const int slot = acquire_io_slot(d);
        if (slot < 0) return false;
        const auto outcome = execute_io_slot(d, static_cast<uint32_t>(slot), cmd);
        release_io_slot(d, static_cast<uint32_t>(slot), outcome);
        if (outcome == protocol::Outcome::success) return true;
        if (!may_repeat || outcome == protocol::Outcome::no_retry) return false;
        may_repeat = false;
    }
}

bool sample_health_locked(NvmeDriver &d, uint64_t timeout_us) noexcept {
    if (d.needs_reset) return false;
    const uint64_t now = now_usec();
    const bool refresh = now >= d.health.next_us;
    if (!d.health.sample(now, d.info.smart, [&]() -> const uint8_t * {
        const auto dma = platform::phys_to_bcm2712_dma(d.scratch_dma.phys);
        if (!admin_command(d, protocol::health(dma), timeout_us)) return nullptr;
        platform::dsb_ld();
        return d.scratch_dma.as<const uint8_t>();
    })) return false;
    if (refresh && g_prov_inst) {
        const auto &h = d.info.smart;
        if (h.temperature_k > 273 && h.temperature_k < 400)
            kpi_IORegistryEntry_setPropU64(g_prov_inst, "SMARTTemperatureC", h.temperature_k - 273u, 32u);
        kpi_IORegistryEntry_setPropU64(g_prov_inst, "SMARTPercentUsed", h.pct_used, 32u);
        kpi_IORegistryEntry_setPropU64(g_prov_inst, "PectinCompletionInterrupts",
                                       __atomic_load_n(&d.interrupts, __ATOMIC_RELAXED), 64u);
    }
    return true;
}

bool nvme_identify_and_smart(NvmeDriver &d) noexcept {
    const auto dma = platform::phys_to_bcm2712_dma(d.scratch_dma.phys);
    const Report report{d.scratch_dma.as<const uint8_t>()};
    const auto read = [&](protocol::Identify target) noexcept {
        return admin_command(d, protocol::identify(target, dma), 2000000ULL);
    };
    if (!read(protocol::Identify::controller)) return false;
    smart::snapshot(d.controller_id, report);
    report.controller(d.info);
    if (!read(protocol::Identify::first_namespace) || !report.first_namespace(d.info)) return false;
    smart::snapshot(d.namespace_id, report);
    sample_health_locked(d, 1000000ULL);
    return true;
}

/* Kernel mapping of a block request's buffer for ARM64 cache maintenance.
 * Map the descriptor once per request, not once per controller transfer:
 * the cluster layer sends writes of up to 64 MiB, and mapping the whole
 * descriptor for each 128 KiB command dominated the write path. */
struct BufferMapping {
    IOMemoryMap *map{};
    uintptr_t va{};
    uint64_t length{};

    explicit BufferMapping(IOMemoryDescriptor *md) noexcept {
        if (!md || !(map = kpi_IOMemoryDescriptor_map(md, 0u))) return;
        va = kpi_IOMemoryMap_getVirtualAddress(map);
        length = va ? kpi_IOMemoryDescriptor_getLength(md) : 0u;
    }
    ~BufferMapping() {
        if (map) kpi_OSObject_release(reinterpret_cast<const OSObject *>(map));
    }
    BufferMapping(const BufferMapping &) = delete;
    BufferMapping &operator=(const BufferMapping &) = delete;

    /* Clean dirty lines before DMA WRITE, or evict stale lines around DMA READ. */
    void sync(uint64_t offset, uint64_t bytes) const noexcept {
        if (!va || bytes == 0u || offset >= length) return;
        const uint64_t avail = length - offset;
        cpu_cache_clean_inv(reinterpret_cast<void *>(va + static_cast<uintptr_t>(offset)),
                            static_cast<size_t>(bytes < avail ? bytes : avail));
    }
};

// Read or write command for bytes of md from md_offset, using slot's dedicated PRP list page.
bool transfer_command(NvmeDriver &d, IOMemoryDescriptor *md, uint64_t md_offset, uint64_t lba,
                      uint32_t nblocks, bool is_write, protocol::Command &io, uint32_t slot = 0u) noexcept {
    const uint64_t total_bytes = static_cast<uint64_t>(nblocks) * d.info.sector_bytes;
    const uint64_t prp_off = static_cast<uint64_t>(slot) * protocol::page_size;
    protocol::Pages pages{reinterpret_cast<volatile uint64_t *>(d.prp_list_dma.as<uint8_t>() + prp_off)};
    for (uint64_t offset = 0; offset < total_bytes;) {
        uint64_t length = 0;
        const auto physical = kpi_IOGeneralMemoryDescriptor_getPhysicalSegment(
            md, md_offset + offset, &length, 0);
        if (!physical) return false;
        const auto remaining = total_bytes - offset;
        if (length > remaining) length = remaining;
        if (!pages.append(platform::phys_to_bcm2712_dma(physical), length, length == remaining))
            return false;
        offset += length;
    }
    if (pages.uses_list()) platform::dsb_st();
    const auto list = platform::phys_to_bcm2712_dma(d.prp_list_dma.phys + prp_off);
    io = protocol::transfer(is_write, lba, nblocks, pages.first, pages.second(list));
    return true;
}

[[clang::noinline]] bool nvme_rw_chunk(NvmeDriver &d, IOMemoryDescriptor *md, const BufferMapping &mapping,
                   uint64_t md_offset, uint64_t lba, uint32_t nblocks, bool is_write) noexcept {
    if (nblocks == 0u || lba >= d.info.total_blocks || nblocks > (d.info.total_blocks - lba)) return false;
    const uint64_t total_bytes = static_cast<uint64_t>(nblocks) * d.info.sector_bytes;
    if (total_bytes > d.info.max_transfer_bytes) return false;

    bool may_repeat = !is_write;
    for (;;) {
        const int slot = acquire_io_slot(d);
        if (slot < 0) return false;

        /* Flush dirty CPU lines before DMA WRITE (or evict stale lines before DMA READ) */
        mapping.sync(md_offset, total_bytes);

        protocol::Command io;
        if (!transfer_command(d, md, md_offset, lba, nblocks, is_write, io, static_cast<uint32_t>(slot))) {
            release_io_slot(d, static_cast<uint32_t>(slot), protocol::Outcome::no_retry);
            return false;
        }

        const auto outcome = execute_io_slot(d, static_cast<uint32_t>(slot), io);
        if (!is_write) mapping.sync(md_offset, total_bytes);
        release_io_slot(d, static_cast<uint32_t>(slot), outcome);
        if (outcome == protocol::Outcome::success) {
            if (is_write) __atomic_add_fetch(&d.write_ops, 1u, __ATOMIC_RELAXED);
            else __atomic_add_fetch(&d.read_ops, 1u, __ATOMIC_RELAXED);
            return true;
        }
        if (!may_repeat || outcome == protocol::Outcome::no_retry) return false;
        may_repeat = false;
    }
}


/* =========================================================================
 * IONVMeControllerPolledAdapter: the IOPolledInterface XNU writes the kernel core file through,
 * with interrupts off at panic time. IOPolledFileWrite calls startIO, then checkForWork until
 * the completion runs, as with Apple's adapter around IONVMeController::PolledIO and PollEntry.
 * ========================================================================= */
namespace polled {
constexpr uint32_t kWrite = 1, kRead = 2, kFlush = 3;   // startIO operations
constexpr uint32_t kPostflight = 4, kPostflightCoreDump = 6;   // close states
constexpr uint32_t kInstanceBytes = 64;

struct Completion {
    void *target;
    void (*action)(void *target, void *parameter, IOReturn status, uint64_t bytes);
    void *parameter;
};

struct Request {
    IOMemoryDescriptor *buffer;   // the poller buffer open() hands over
    IOMemoryMap *map;
    uintptr_t va;
    uint64_t length;
    bool busy, locked;
    uint32_t op;
    uint64_t offset, lba, remaining, done;
    uint32_t chunk;
    uint16_t id;
    Completion completion;
};

Request g{};
CustomMetaClass meta{};

void unmap() noexcept {
    if (g.map) kpi_OSObject_release(reinterpret_cast<const OSObject *>(g.map));
    g.map = nullptr;
    g.buffer = nullptr;
    g.va = 0;
    g.length = 0;
}

bool post(NvmeDriver &d) noexcept {
    protocol::Command cmd = protocol::flush();
    if (g.op != kFlush) {
        const uint64_t most = d.info.max_transfer_bytes / d.info.sector_bytes;
        g.chunk = uint32_t(g.remaining < most ? g.remaining : most);
        // Clean before a write, evict before a read: the CPU and the drive see the same bytes.
        cpu_cache_clean_inv(reinterpret_cast<void *>(g.va + g.offset), size_t(g.chunk) * d.info.sector_bytes);
        if (!transfer_command(d, g.buffer, g.offset, g.lba, g.chunk, g.op == kWrite, cmd)) return false;
    }
    QueuePort port{d, d.io_q, 0};
    g.id = d.io_q.cursor.issue(port, d.io_q.depth, cmd);
    return true;
}

IOReturn finish(NvmeDriver &d, IOReturn status) noexcept {
    const Completion done = g.completion;
    const uint64_t bytes = g.done;
    g.busy = false;
    if (g.locked) kpi_IOLockUnlock(d.lock);
    if (done.action) done.action(done.target, done.parameter, status, bytes);
    return kIOReturnSuccess;
}

IOReturn probe(void *, IOService *) noexcept {
    return g_nvme && g_nvme->online ? kIOReturnSuccess : kIOReturnOffline;
}

IOReturn open(void *, uint32_t, IOMemoryDescriptor *buffer) noexcept {
    if (!g_nvme || !g_nvme->online) return kIOReturnOffline;
    if (!buffer || buffer == g.buffer) return kIOReturnSuccess;
    if (g.busy) return kIOReturnBusy;
    unmap();
    g.map = kpi_IOMemoryDescriptor_map(buffer, 0u);
    if (!g.map) return kIOReturnNoMemory;
    g.va = kpi_IOMemoryMap_getVirtualAddress(g.map);
    g.length = g.va ? kpi_IOMemoryDescriptor_getLength(buffer) : 0;
    g.buffer = buffer;
    return g.va ? kIOReturnSuccess : kIOReturnNoMemory;
}

IOReturn close(void *, uint32_t state) noexcept {
    if ((state == kPostflight || state == kPostflightCoreDump) && !g.busy) unmap();
    return kIOReturnSuccess;
}

IOReturn start(void *, uint32_t op, uint32_t buffer_offset, uint64_t device_offset, uint64_t length,
               Completion completion) noexcept {
    auto *d = g_nvme;
    if (!d || !d->online) return kIOReturnOffline;
    if (g.busy) return kIOReturnBusy;
    const uint64_t sector = d->info.sector_bytes;
    if (op == kWrite || op == kRead) {
        if (!g.va || !length || length % sector || device_offset % sector || buffer_offset > g.length ||
            length > g.length - buffer_offset || device_offset / sector + length / sector > d->info.total_blocks)
            return kIOReturnBadArgument;
    } else if (op != kFlush) {
        return kIOReturnUnsupported;
    }
    // A thread holds the I/O lock until the request completes. At panic interrupts are off and
    // the lock may belong to a stopped CPU, so the queue is taken as it stands.
    const bool interrupts = kpi_ml_set_interrupts_enabled(false);
    kpi_ml_set_interrupts_enabled(interrupts);
    g.locked = interrupts;
    if (g.locked) kpi_IOLockLock(d->lock);
    g.op = op;
    g.offset = buffer_offset;
    g.lba = device_offset / sector;
    g.remaining = length / sector;
    g.done = 0;
    g.completion = completion;
    g.busy = true;
    if (!post(*d)) {
        g.busy = false;
        if (g.locked) kpi_IOLockUnlock(d->lock);
        return kIOReturnIOError;
    }
    return kIOReturnSuccess;
}

IOReturn check(void *) noexcept {
    auto *d = g_nvme;
    if (!g.busy || !d) return kIOReturnSuccess;
    QueuePort port{*d, d->io_q, 0};
    uint16_t id = 0;
    protocol::Outcome result{};
    while (d->io_q.cursor.reap(port, d->io_q.depth, id, result)) {
        if (id != g.id) continue;   // a command a stopped thread had in flight
        if (result != protocol::Outcome::success) return finish(*d, kIOReturnIOError);
        if (g.op == kFlush) return finish(*d, kIOReturnSuccess);
        const uint64_t bytes = uint64_t(g.chunk) * d->info.sector_bytes;
        if (g.op == kRead) cpu_cache_clean_inv(reinterpret_cast<void *>(g.va + g.offset), size_t(bytes));
        g.offset += bytes;
        g.lba += g.chunk;
        g.remaining -= g.chunk;
        g.done += bytes;
        if (!g.remaining) return finish(*d, kIOReturnSuccess);
        if (!post(*d)) return finish(*d, kIOReturnIOError);
    }
    return kIOReturnSuccess;
}

// XNU finds pollers through this property on the media's providers.
bool publish(IOService *block) noexcept {
    auto *methods = clone_vtable(kpi_vtable_IOPolledInterface, kpi::kVtableSlotsIOPolledInterface);
    if (!methods) return false;
    auto keep = +[](void *) noexcept {};
    set_vslot(methods, kpi::kSlotDtorD0, keep);
    set_vslot(methods, kpi::kSlotDtorD1, keep);
    set_vslot(methods, kpi::kSlotGetMetaClass, +[](const void *) noexcept -> const OSMetaClass * {
        return meta.as_meta();
    });
    set_vslot(methods, kpi::kSlotPolledProbe, probe);
    set_vslot(methods, kpi::kSlotPolledOpen, open);
    set_vslot(methods, kpi::kSlotPolledClose, close);
    set_vslot(methods, kpi::kSlotPolledStartIO, start);
    set_vslot(methods, kpi::kSlotPolledCheckForWork, check);
    auto *poller = kpi_IOMallocData(kInstanceBytes);
    if (!poller) return false;
    mem_zero(poller, kInstanceBytes);
    kpi_IOPolledInterface_ctor(poller, meta.as_meta());
    install_vptr(poller, methods);
    kpi_OSMetaClass_instanceConstructed(meta.as_meta());
    if (!kpi_OSObject_init(poller)) return false;
    auto *object = reinterpret_cast<OSObject *>(poller);
    const bool ok = kpi_IORegistryEntry_setPropObj(block, "IOPolledInterface", object);
    kpi_OSObject_release(object);
    return ok;
}
} // namespace polled

/* =========================================================================
 * IOBlockStorageDevice virtual methods (`IONVMeBlockStorageDevice`)
 * ========================================================================= */
const OSMetaClass *pci_getMetaClass(const void *) noexcept {
    return g_pci_meta.as_meta();
}
/* Block stock kext matching against our IOPCIDevice nub while allowing userspace
 * IOServiceMatching("IOPCIDevice") queries (System Information -> PCI). */
bool pci_matchPropertyTableScore(void *, OSDictionary *, int32_t *) noexcept {
    return false;
}
bool pci_matchPropertyTable(void *, OSDictionary *) noexcept {
    return false;
}
const OSMetaClass *prov_getMetaClass(const void *) noexcept {
    return g_prov_meta.as_meta();
}
const OSMetaClass *blk_getMetaClass(const void *) noexcept {
    return g_blk_meta.as_meta();
}
OSObject *meta_alloc_null(const OSMetaClass *) noexcept {
    return nullptr;
}
void dtor_noop(void *) noexcept {}

// One IOUserClient per connection. Never hold the disk lock across a
// user memory fault. Identify pages are immutable for the controller lifetime.
IOReturn smart_read(void *, uint32_t selector, IOExternalMethodArguments *args,
                    IOExternalMethodDispatch *, OSObject *, void *) noexcept {
    if (!args) return kIOReturnBadArgument;
    smart::Request request;
    const auto status = smart::decode(selector, *args, request);
    if (status != kIOReturnSuccess) return status;
    auto &d = *g_nvme;
    uint8_t page[smart::health_size];
    const uint8_t *data;
    {
        platform::ScopedIoLock guard(d.lock);
        if (!d.online) return kIOReturnOffline;
        if (request.read == smart::Read::controller) data = d.controller_id;
        else if (request.read == smart::Read::first_namespace) data = d.namespace_id;
        else {
            if (!sample_health_locked(d, 500000)) return kIOReturnIOError;
            if (request.read == smart::Read::warning) {
                args->scalarOutput[0] = d.info.smart.critical_warning != 0;
                return kIOReturnSuccess;
            }
            mem_copy(page, d.health.bytes, request.size);
            data = page;
        }
    }
    return kpi_copyout(data, request.destination, request.size) ? kIOReturnBadArgument : kIOReturnSuccess;
}

const OSMetaClass *smart_meta(const void *) noexcept { return g_nvme->client_meta.as_meta(); }

void smart_destroy(void *self) noexcept {
    auto destroy = reinterpret_cast<void (*)(void *)>(kpi_vtable_IOUserClient[2 + kpi::kSlotDtorD1]);
    destroy(self);
    kpi_IOFreeData(self, g_nvme->client_size);
}

IOReturn smart_close(void *self) noexcept {
    kpi_IOService_terminate(static_cast<IOService *>(self), 0);
    return kIOReturnSuccess;
}

IOReturn smart_open(void *self, task_t task, void *security, uint32_t type, OSDictionary *properties,
                    IOUserClient **handler) noexcept {
    if (!handler) return kIOReturnBadArgument;
    *handler = nullptr;
    if (type != smart::client_type || self != g_blk_inst) return kIOReturnUnsupported;
    auto &d = *g_nvme;
    auto *client = static_cast<IOService *>(kpi_IOMallocData(d.client_size));
    if (!client) return kIOReturnNoMemory;
    mem_zero(client, d.client_size);
    kpi_IOUserClient_ctor(client, d.client_meta.as_meta());
    install_vptr(client, d.client_methods);
    kpi_OSMetaClass_instanceConstructed(d.client_meta.as_meta());
    auto *block = static_cast<IOService *>(self);
    if (kpi_IOUserClient_initWithTask4(client, task, security, type, properties) &&
        kpi_IOService_attach(client, block)) {
        if (kpi_IOService_start(client, block)) {
            *handler = reinterpret_cast<IOUserClient *>(client);
            return kIOReturnSuccess;
        }
        kpi_IOService_detach(client, block);
    }
    kpi_OSObject_release(reinterpret_cast<OSObject *>(client));
    return kIOReturnError;
}

IOReturn smart_open_basic(void *self, task_t task, void *security, uint32_t type,
                          IOUserClient **handler) noexcept {
    return smart_open(self, task, security, type, nullptr, handler);
}

bool publish_smart(NvmeDriver &d, IOService *block) noexcept {
    if (!d.client_meta.vptr) return false;
    auto *methods = clone_vtable(kpi_vtable_IOUserClient, kpi::kVtableSlotsIOUserClient);
    if (!methods) return false;
    set_vslot(methods, kpi::kSlotDtorD0, smart_destroy);
    set_vslot(methods, kpi::kSlotGetMetaClass, smart_meta);
    set_vslot(methods, kpi::kSlotUCClientClose, smart_close);
    set_vslot(methods, kpi::kSlotUCExternalMethod, smart_read);
    d.client_methods = methods;
    auto *plugins = kpi_OSDictionary_withCapacity(1);
    if (!plugins) return false;
    auto *name = kpi_OSString_withCString("NVMeSMARTLib.plugin");
    const bool ok = name &&
        kpi_OSDictionary_setObject(plugins, "AA0FA6F9-C2D6-457F-B10B-59A13253292F", name) &&
        kpi_IORegistryEntry_setPropObj(block, "IOCFPlugInTypes", reinterpret_cast<OSObject *>(plugins));
    if (name) kpi_OSObject_release(name);
    kpi_OSObject_release(reinterpret_cast<OSObject *>(plugins));
    if (!ok) return false;
    set_vslot(g_blk_vptr, kpi::kSlotNewUserClient5, smart_open);
    set_vslot(g_blk_vptr, kpi::kSlotNewUserClient4, smart_open_basic);
    return true;
}

// IONVMeController::systemWillShutdown: a normal shutdown notification before
// power-off or restart, so the drive saves its state and counts no unsafe shutdown.
void prov_systemWillShutdown(void *self, uint32_t specifier) noexcept {
    if (power::stopping(specifier) && g_nvme) {
        auto &d = *g_nvme;
        platform::ScopedIoLock guard(d.lock);
        if (d.online) {
            d.online = false;
            drain_io_locked(d);
            set_io_online(d, false);
            d.bar0.wr32(protocol::config, protocol::shutdown(d.bar0.rd32(protocol::config)));
            const bool done = platform::wait_us_until(uint64_t(protocol::shutdown_ms(d.info.rtd3e_us)) * 1000, 1000,
                                                      [&] { return protocol::shut_down(d.bar0.rd32(protocol::status)); });
            klog("[pectin:nvme] shutdown notification %s\n", done ? "complete" : "timed out");
        }
    }
    kpi_IOService_systemWillShutdown(static_cast<IOService *>(self), specifier);
}

storage::Media describe_nvme(void *) noexcept {
    const auto *disk = g_nvme;
    return {
        "NVMe", disk && disk->info.model[0] ? disk->info.model : "BCM2712 NVMe",
        disk && disk->info.firmware[0] ? disk->info.firmware : "1.4", "BCM2712 PCIe1 NVMe",
        disk ? disk->info.total_blocks : 0, disk ? disk->info.sector_bytes : 0,
        disk != nullptr, disk && disk->online, disk && disk->info.supports_vwc
    };
}

IOReturn blk_doSynchronizeCache(void *) noexcept {
    if (!g_nvme || !g_nvme->online) return kIOReturnNotReady;
    const auto fl = protocol::flush();
    return submit_io_cmd(*g_nvme, fl) ? kIOReturnSuccess : kIOReturnIOError;
}

// IONVMeBlockStorageDevice: the volatile write cache, switched with Set Features.
IOReturn blk_getWriteCacheState(void *, bool *enabled) noexcept {
    if (!g_nvme) return kIOReturnNotReady;
    if (!g_nvme->info.supports_vwc) return kIOReturnUnsupported;
    if (enabled) *enabled = g_nvme->write_cache;
    return kIOReturnSuccess;
}

IOReturn blk_setWriteCacheState(void *, bool enable) noexcept {
    if (!g_nvme || !g_nvme->online) return kIOReturnNotReady;
    if (!g_nvme->info.supports_vwc) return kIOReturnUnsupported;
    platform::ScopedIoLock guard(g_nvme->lock);
    if (!admin_command(*g_nvme, protocol::write_cache(enable), 1000000ULL)) return kIOReturnIOError;
    g_nvme->write_cache = enable;
    return kIOReturnSuccess;
}

IOReturn blk_doDiscard(void *, uint64_t block, uint64_t nblks) noexcept {
    if (!g_nvme || !g_nvme->online) return kIOReturnNotReady;
    if (!g_nvme->info.supports_trim) return kIOReturnUnsupported;
    if (nblks == 0ULL) return kIOReturnSuccess;
    uint64_t cur = block;
    uint64_t rem = nblks;
    while (rem > 0ULL) {
        const uint32_t chunk = (rem > 0xFFFFFFFFULL) ? 0xFFFFFFFFu : static_cast<uint32_t>(rem);
        if (!trim_range(cur, chunk)) return kIOReturnIOError;
        cur += chunk;
        rem -= chunk;
    }
    return kIOReturnSuccess;
}

bool trim_batch(NvmeDriver &d, const protocol::Range *ranges, uint32_t count) noexcept {
    if (!count || count > 256u) return false;
    {
        platform::ScopedIoLock guard(d.lock);
        while (d.trim_busy && d.online) (void)kpi_IOLockSleep(d.lock, &d.trim_busy, kThreadUnint);
        if (!d.online) return false;
        d.trim_busy = true;
    }
    const uint64_t trim_off = static_cast<uint64_t>(NvmeDriver::kMaxIoSlots) * protocol::page_size;
    mem_copy(d.prp_list_dma.as<uint8_t>() + trim_off, ranges, count * sizeof(protocol::Range));
    platform::dsb_st();
    const auto dsm = protocol::deallocate(platform::phys_to_bcm2712_dma(d.prp_list_dma.phys + trim_off), count);
    const bool ok = submit_io_cmd(d, dsm);
    if (ok) __atomic_add_fetch(&d.trim_ops, 1u, __ATOMIC_RELAXED);
    {
        platform::ScopedIoLock guard(d.lock);
        d.trim_busy = false;
        kpi_IOLockWakeup(d.lock, &d.trim_busy, true);
    }
    return ok;
}

IOReturn blk_doUnmap(void *, IOBlockStorageDeviceExtent *extents, uint32_t extentsCount,
                     uint32_t) noexcept {
    if (!g_nvme || !g_nvme->online) return kIOReturnNotReady;
    if (!g_nvme->info.supports_trim) return kIOReturnUnsupported;
    if (!extents || extentsCount == 0u) return kIOReturnSuccess;
    protocol::Range batch[64];
    uint32_t n = 0u;
    auto flush_batch = [&]() noexcept -> bool {
        if (n == 0u) return true;
        const bool ok = trim_batch(*g_nvme, batch, n);
        n = 0u;
        return ok;
    };
    for (uint32_t i = 0u; i < extentsCount; ++i) {
        uint64_t cur = extents[i].blockStart;
        uint64_t rem = extents[i].blockCount;
        if (rem == 0ULL) continue;
        if (cur >= g_nvme->info.total_blocks || rem > (g_nvme->info.total_blocks - cur)) return kIOReturnIOError;
        while (rem > 0ULL) {
            const uint32_t chunk = (rem > 0xFFFFFFFFULL) ? 0xFFFFFFFFu : static_cast<uint32_t>(rem);
            batch[n++] = {0u, chunk, cur};
            cur += chunk;
            rem -= chunk;
            if (n == 64u && !flush_batch()) return kIOReturnIOError;
        }
    }
    return flush_batch() ? kIOReturnSuccess : kIOReturnIOError;
}

IOReturn blk_doAsyncReadWrite(void *, IOMemoryDescriptor *buffer, uint64_t block, uint64_t nblks,
                              IOStorageAttributes *, IOStorageCompletion *completion) noexcept {
    if (!g_nvme || !g_nvme->online || !buffer) return kIOReturnBadArgument;
    auto &d = *g_nvme;
    const IODirection dir = kpi_IOMemoryDescriptor_getDirection(buffer);
    const bool is_write = (dir == kIODirectionOut);
    const uint32_t sector_bytes = d.info.sector_bytes;
    const uint32_t max_blks_per_cmd = d.info.max_transfer_bytes / sector_bytes;
    if (max_blks_per_cmd == 0u) return kIOReturnIOError;
    if (nblks == 0ULL) {
        complete_storage(completion, kIOReturnSuccess, 0ULL);
        return kIOReturnSuccess;
    }
    if (block >= d.info.total_blocks || nblks > (d.info.total_blocks - block)) {
        complete_storage(completion, kIOReturnBadArgument, 0ULL);
        return kIOReturnSuccess;
    }

    uint64_t done_blks = 0ULL;
    bool all_ok = true;
    {
        const BufferMapping mapping(buffer);
        if (nblks <= max_blks_per_cmd) {
            all_ok = nvme_rw_chunk(d, buffer, mapping, 0ULL, block, static_cast<uint32_t>(nblks), is_write);
            done_blks = all_ok ? nblks : 0ULL;
        } else {
            /* Pipeline up to 8 chunks in flight at once with a single SQ doorbell ring. */
            constexpr uint32_t kBatchMax = 8u;
            while (done_blks < nblks && all_ok) {
                uint32_t slots[kBatchMax];
                protocol::Command cmds[kBatchMax];
                uint64_t chunk_lba[kBatchMax];
                uint64_t chunk_off[kBatchMax];
                uint32_t chunk_blks[kBatchMax];
                uint32_t n = 0u;

                const int s0 = acquire_io_slot(d);
                if (s0 < 0) { all_ok = false; break; }
                slots[n++] = static_cast<uint32_t>(s0);

                uint64_t rem = nblks - done_blks;
                uint64_t cur_lba = block + done_blks;
                uint64_t cur_off = done_blks * sector_bytes;
                uint64_t batch_bytes = 0ULL;

                for (uint32_t i = 0u; i < kBatchMax && rem > 0ULL; ++i) {
                    if (i > 0u) {
                        const int si = try_claim_slot(d);
                        if (si < 0) break;
                        slots[n++] = static_cast<uint32_t>(si);
                    }
                    const uint32_t blks = (rem > max_blks_per_cmd) ? max_blks_per_cmd : static_cast<uint32_t>(rem);
                    chunk_lba[i] = cur_lba;
                    chunk_off[i] = cur_off;
                    chunk_blks[i] = blks;
                    const uint64_t bytes = static_cast<uint64_t>(blks) * sector_bytes;
                    cur_lba += blks;
                    cur_off += bytes;
                    batch_bytes += bytes;
                    rem -= blks;
                }

                mapping.sync(chunk_off[0], batch_bytes);
                uint32_t built = 0u;
                for (; built < n; ++built) {
                    if (!transfer_command(d, buffer, chunk_off[built], chunk_lba[built], chunk_blks[built],
                                          is_write, cmds[built], slots[built])) break;
                }
                if (built < n) {
                    for (uint32_t i = 0u; i < n; ++i) release_io_slot(d, slots[i], protocol::Outcome::no_retry);
                    all_ok = false;
                    break;
                }

                if (!submit_io_slots(d, slots, cmds, n)) {
                    for (uint32_t i = 0u; i < n; ++i) release_io_slot(d, slots[i], protocol::Outcome::out_of_sync);
                    all_ok = false;
                    break;
                }

                uint64_t now = 0, span = 0;
                kpi_clock_get_uptime(&now);
                kpi_nanoseconds_to_absolutetime(5000000ULL * 1000ULL, &span);
                const uint64_t deadline = now + span;
                protocol::Outcome outcomes[kBatchMax];
                for (uint32_t i = 0u; i < n; ++i) outcomes[i] = wait_io_slot(d, slots[i], deadline);
                if (!is_write) mapping.sync(chunk_off[0], batch_bytes);
                for (uint32_t i = 0u; i < n; ++i) release_io_slot(d, slots[i], outcomes[i]);

                for (uint32_t i = 0u; i < n; ++i) {
                    if (outcomes[i] == protocol::Outcome::success) {
                        if (is_write) __atomic_add_fetch(&d.write_ops, 1u, __ATOMIC_RELAXED);
                        else __atomic_add_fetch(&d.read_ops, 1u, __ATOMIC_RELAXED);
                        done_blks += chunk_blks[i];
                    } else if (!is_write && outcomes[i] != protocol::Outcome::no_retry &&
                               nvme_rw_chunk(d, buffer, mapping, chunk_off[i], chunk_lba[i], chunk_blks[i], false)) {
                        done_blks += chunk_blks[i];
                    } else {
                        all_ok = false;
                        break;
                    }
                }
            }
        }
    }
    complete_storage(completion, all_ok ? kIOReturnSuccess : kIOReturnIOError, done_blks * sector_bytes);
    return kIOReturnSuccess;
}

} // namespace

bool is_online() noexcept {
    return g_nvme != nullptr && g_nvme->online;
}

void query_info(ControllerInfo &out) noexcept {
    if (!g_nvme) {
        mem_zero(&out, sizeof(out));
        return;
    }
    platform::ScopedIoLock guard(g_nvme->lock);
    mem_copy(&out, &g_nvme->info, sizeof(out));
}

bool read_temperature_millic(uint32_t *out_millic) noexcept {
    if (!g_nvme) return false;
    platform::ScopedIoLock guard(g_nvme->lock);
    if (!g_nvme->online || !g_nvme->info.smart.valid || !sample_health_locked(*g_nvme, 500000))
        return false;
    const uint16_t tk = g_nvme->info.smart.temperature_k;
    if (tk <= 273u || tk >= 400u) return false;
    if (out_millic) *out_millic = static_cast<uint32_t>(tk - 273u) * 1000u;
    return true;
}

bool trim_range(uint64_t start_lba, uint32_t block_count) noexcept {
    if (!g_nvme || !g_nvme->online || !g_nvme->info.supports_trim || block_count == 0u) return false;
    if (start_lba >= g_nvme->info.total_blocks || block_count > (g_nvme->info.total_blocks - start_lba)) {
        return false;
    }
    const protocol::Range r{0u, block_count, start_lba};
    return trim_batch(*g_nvme, &r, 1u);
}

bool raw_disk_for_provider(const IORegistryEntry *provider, storage::RawDiskRef &ref) noexcept {
    if (!provider || !g_nvme || !g_nvme->online || !g_blk_inst) return false;
    if (provider != reinterpret_cast<const IORegistryEntry *>(g_blk_inst)) return false;
    ref.index = kNvmeRawDiskMagic;
    ref.attach_gen = kNvmeRawAttachGen;
    ref.block_size = g_nvme->info.sector_bytes;
    ref.total_blocks = g_nvme->info.total_blocks;
    ref.vid = g_nvme->info.vendor_id;
    ref.pid = g_nvme->info.device_id;
    return true;
}

static bool raw_io_nvme(const storage::RawDiskRef &ref, bool is_write, uint64_t lba, uint32_t nblks,
                        uint8_t *buf) noexcept {
    if (!buf || nblks == 0u || !g_nvme || !g_nvme->online) return false;
    if (ref.index != kNvmeRawDiskMagic || ref.attach_gen != kNvmeRawAttachGen) return false;
    if (lba >= g_nvme->info.total_blocks || nblks > (g_nvme->info.total_blocks - lba)) return false;
    const uint32_t bs = g_nvme->info.sector_bytes;
    if (bs == 0u || bs > protocol::page_size || (protocol::page_size % bs) != 0u) return false;
    const uint32_t max_chunk_blks = protocol::page_size / bs;

    {
        platform::ScopedIoLock guard(g_nvme->lock);
        while (g_nvme->trim_busy && g_nvme->online)
            (void)kpi_IOLockSleep(g_nvme->lock, &g_nvme->trim_busy, kThreadUnint);
        if (!g_nvme->online || !g_nvme->prp_list_dma.valid()) return false;
        g_nvme->trim_busy = true;
    }
    const uint64_t aux_off = static_cast<uint64_t>(NvmeDriver::kMaxIoSlots) * protocol::page_size;
    const uint64_t scratch_dma_pa = platform::phys_to_bcm2712_dma(g_nvme->prp_list_dma.phys + aux_off);
    auto *scratch_va = g_nvme->prp_list_dma.as<uint8_t>() + aux_off;

    bool ok = true;
    uint32_t done = 0u;
    while (done < nblks) {
        const uint32_t chunk = ((nblks - done) > max_chunk_blks) ? max_chunk_blks : (nblks - done);
        const uint32_t chunk_bytes = chunk * bs;
        if (is_write) {
            mem_copy(scratch_va, buf + static_cast<size_t>(done) * bs, chunk_bytes);
            platform::dsb_st();
        }
        const auto io = protocol::transfer(is_write, lba + done, chunk, scratch_dma_pa, 0);

        if (!submit_io_cmd(*g_nvme, io)) { ok = false; break; }
        if (!is_write) {
            platform::dsb_ld();
            mem_copy(buf + static_cast<size_t>(done) * bs, scratch_va, chunk_bytes);
            __atomic_add_fetch(&g_nvme->read_ops, 1u, __ATOMIC_RELAXED);
        } else {
            __atomic_add_fetch(&g_nvme->write_ops, 1u, __ATOMIC_RELAXED);
        }
        done += chunk;
    }
    {
        platform::ScopedIoLock guard(g_nvme->lock);
        g_nvme->trim_busy = false;
        kpi_IOLockWakeup(g_nvme->lock, &g_nvme->trim_busy, true);
    }
    return ok;
}

bool raw_read(const storage::RawDiskRef &ref, uint64_t lba, uint32_t nblks, void *buf) noexcept {
    return raw_io_nvme(ref, false, lba, nblks, static_cast<uint8_t *>(buf));
}

bool raw_write(const storage::RawDiskRef &ref, uint64_t lba, uint32_t nblks, const void *buf) noexcept {
    return raw_io_nvme(ref, true, lba, nblks, const_cast<uint8_t *>(static_cast<const uint8_t *>(buf)));
}

bool raw_sync_cache(const storage::RawDiskRef &ref) noexcept {
    if (ref.index != kNvmeRawDiskMagic || ref.attach_gen != kNvmeRawAttachGen) return false;
    return blk_doSynchronizeCache(nullptr) == kIOReturnSuccess;
}

bool pcie1_mdio_write(MmioRegion &rc, uint8_t regad, uint16_t wrdata) noexcept {
    rc.wr32(kPcieMdioAddr, static_cast<uint32_t>(regad) & 0xFFFFu);
    (void)rc.rd32(kPcieMdioAddr);
    rc.wr32(kPcieMdioWrData, 0x80000000u | static_cast<uint32_t>(wrdata));
    return platform::wait_us_until(1000u, 10u, [&] { return (rc.rd32(kPcieMdioWrData) & 0x80000000u) == 0u; });
}

void pcie1_set_outbound_win(MmioRegion &rc, uint32_t win, uint64_t cpu_addr, uint64_t pcie_addr,
                            uint64_t size) noexcept {
    rc.wr32(kPcieMiscMemWin0Lo + win * 8u, static_cast<uint32_t>(pcie_addr));
    rc.wr32(kPcieMiscMemWin0Hi + win * 8u, static_cast<uint32_t>(pcie_addr >> 32));
    const uint64_t cpu_mb = cpu_addr >> 20;
    const uint64_t lim_mb = (cpu_addr + size - 1ULL) >> 20;
    const uint32_t base_lim =
        (static_cast<uint32_t>(cpu_mb & 0xFFFu) << 4) | (static_cast<uint32_t>(lim_mb & 0xFFFu) << 20);
    rc.wr32(kPcieMiscWin0BaseLim + win * 4u, base_lim);
    rc.wr32(kPcieMiscWin0BaseHi + win * 8u, static_cast<uint32_t>((cpu_mb >> 12) & 0xFFu));
    rc.wr32(kPcieMiscWin0LimHi + win * 8u, static_cast<uint32_t>((lim_mb >> 12) & 0xFFu));
}

/* Bring up BCM2712 PCIe1 (0x1000110000) after firmware "NVME off" / cold handoff.
 * Follows Linux drivers/pci/controller/pcie-brcmstb.c (bcm2712_cfg). */
bool pcie1_bringup_link(MmioRegion &rc) noexcept {
    /* 1. Pulse BCM2712 PCIe1 bridge reset (reset-controller@1504318, id=0x2b -> bank 1, bit 11). */
    MmioRegion rst{};
    if (rst.map(kBrcmSwInitPagePhys, 0x1000u)) {
        const uint32_t bank_off = kBrcmSwInitBaseOff + (kPcie1BridgeResetId >> 5) * 0x18u;
        const uint32_t bit = 1u << (kPcie1BridgeResetId & 0x1Fu);
        rst.wr32(bank_off + 0x00u, bit); /* SW_INIT_SET (assert) */
        platform::dsb_sy();
        kpi_IODelay(200u);
        rst.wr32(bank_off + 0x04u, bit); /* SW_INIT_CLEAR (deassert) */
        platform::dsb_sy();
        kpi_IODelay(200u);
    }

    /* 2. Power up SerDes (clear SERDES_IDDQ bit 27) and wait for stability. */
    rc.wr32(kPcieHardDebug, rc.rd32(kPcieHardDebug) & ~(1u << 27));
    platform::dsb_sy();
    kpi_IODelay(200u);

    /* 3. Core MISC_CTRL: SCB_ACCESS_EN | CFG_READ_UR_MODE | 512B burst | RCB_MPS | RCB_64B. */
    uint32_t mc = rc.rd32(platform::kPcieMiscCtrl);
    mc = (mc & ~(0x3u << 20)) | (0x2u << 20) | (1u << 12) | (1u << 13) | (1u << 10) | (1u << 7);
    rc.wr32(platform::kPcieMiscCtrl, mc);

    /* 4. Hole-free 64 GiB inbound DMA (RC_BAR4 @ 0x10_0000_0000 -> Host 0x0). */
    platform::configure_bcm2712_inbound_dma(rc);

    if ((rc.rd32(platform::kPcieMiscPcieStatus) & kPcieStatusPortMode) == 0u) {
        klog("[pectin:nvme] PCIe1 controller is not in RC mode\n");
        return false;
    }

    /* 5. Advertise L0s/L1, limit the link speed to DT max-link-speed (config.txt
     *    dtparam=pciex1_gen, Gen 2 by default) as Linux brcm_pcie_set_gen() does, RC bridge class. */
    const uint32_t speed = bootdev::pcie1_link_speed();
    klog("[pectin:nvme] PCIe1 link speed limit Gen%u\n", speed);
    uint32_t lcap = rc.rd32(kPciePriv1LinkCap);
    lcap = (lcap & ~(0xC00u | 0xFu)) | (0x3u << 10) | speed;
    rc.wr32(kPciePriv1LinkCap, lcap);
    uint32_t lctl2 = rc.rd32(kPcieCapLnkCtl2Off);
    rc.wr32(kPcieCapLnkCtl2Off, (lctl2 & ~0xFu) | speed);
    rc.wr32(kPciePriv1IdVal3, (rc.rd32(kPciePriv1IdVal3) & ~0xFFFFFFu) | 0x060400u);

    /* 6. Outbound memory windows matching bcm2712 DTB ranges. */
    pcie1_set_outbound_win(rc, 0u, kPcie1Win0CpuBase, kPcie1Win0PciBase, kPcie1Win0Size);
    pcie1_set_outbound_win(rc, 1u, kPcie1Win1CpuBase, kPcie1Win1PciBase, kPcie1Win1Size);
    rc.wr32(kPcieVendorSpec1, rc.rd32(kPcieVendorSpec1) & ~0xCu); /* Little-endian inbound */

    /* 7. BCM2712 post-setup: 54 MHz xosc refclk MDIO init, L1SS PM clock, UBUS/AXI quirks. */
    static constexpr uint8_t kMdioRegs[] = {0x16u, 0x17u, 0x18u, 0x19u, 0x1Bu, 0x1Cu, 0x1Eu};
    static constexpr uint16_t kMdioVals[] = {0x50B9u, 0xBDA1u, 0x0094u, 0x97B4u, 0x5030u, 0x5030u, 0x0007u};
    if (pcie1_mdio_write(rc, 0x1Fu, 0x1600u)) {
        for (size_t i = 0; i < sizeof(kMdioRegs); ++i) (void)pcie1_mdio_write(rc, kMdioRegs[i], kMdioVals[i]);
    }
    kpi_IODelay(200u);

    rc.wr32(kPciePhyCtl15, (rc.rd32(kPciePhyCtl15) & ~0xFFu) | 0x12u);
    rc.wr32(kPcieMiscUbusCtrl, rc.rd32(kPcieMiscUbusCtrl) | (1u << 13) | (1u << 19));
    rc.wr32(kPcieMiscAxiRdErr, 0xFFFFFFFFu);
    rc.wr32(kPcieMiscUbusTo, 0x0B2D0000u);
    rc.wr32(kPcieMiscRcRetryTo, 0x0ABA0000u);

    uint32_t axi = rc.rd32(kPcieMiscAxiIntfCtrl);
    axi = (axi & ~(1u << 7)) | (1u << 13) | (1u << 12) | (1u << 11);
    rc.wr32(kPcieMiscAxiIntfCtrl, axi);
    if ((rc.rd32(kPcieMiscAxiIntfCtrl) & (1u << 12)) == 0u) {
        rc.wr32(kPcieMiscAxiIntfCtrl, (rc.rd32(kPcieMiscAxiIntfCtrl) & ~0x3Fu) | 15u);
    }
    rc.wr32(kPcieMiscCtrl1, rc.rd32(kPcieMiscCtrl1) & ~(1u << 5));

    /* 8. Clear CLKREQ# debug/override bits before link-up, then deassert PERST# (PERSTB=1). */
    rc.wr32(kPcieHardDebug, rc.rd32(kPcieHardDebug) & ~0x00310002u);
    uint32_t ctrl = rc.rd32(kPcieMiscPcieCtrl);
    ctrl = (ctrl & ~0x1u) | 0x4u; /* clear L23_REQUEST, set PERSTB (deassert PERST#) */
    rc.wr32(kPcieMiscPcieCtrl, ctrl);
    platform::dsb_sy();

    /* 9. Wait 100 ms per PCIe CEM spec, then poll up to 250 ms for PHYLINKUP | DL_ACTIVE. */
    kpi_IOSleep(100u);
    bool up = false;
    for (uint32_t ms = 0u; ms < 250u; ms += 5u) {
        const uint32_t st = rc.rd32(platform::kPcieMiscPcieStatus);
        if ((st & (kPcieStatusPhylinkup | kPcieStatusDlActive)) == (kPcieStatusPhylinkup | kPcieStatusDlActive)) {
            up = true;
            break;
        }
        kpi_IOSleep(5u);
    }
    if (!up) return false;

    /* 10. Configure RC Type-1 bridge bus numbers (0 -> 1..1) and outbound MMIO window (0x8000_0000). */
    rc.wr32(0x0018u, 0x00010100u); /* Primary=0, Secondary=1, Subordinate=1 */
    rc.wr32(0x0020u, 0x80F08000u); /* Memory Base 0x8000_0000 .. Limit 0x80FF_FFFF */
    rc.wr32(0x0024u, 0x0001FFF1u); /* Prefetchable Mem disabled */
    rc.wr32(0x0004u, (rc.rd32(0x0004u) & 0xFFFFu) | 0x0006u); /* RC Mem + Bus Master */
    const uint32_t rt_word = rc.rd32(kPcieCapRtCtlOff);
    if ((rt_word & (1u << 16)) != 0u) rc.wr32(kPcieCapRtCtlOff, rt_word | (1u << 4)); /* CRSSVE */
    platform::dsb_sy();
    return true;
}

bool register_nvme() noexcept {
    if (g_nvme && g_nvme->online) return true;

    MmioRegion rc{};
    if (!rc.map(platform::kPcie1RcBase, 0x10000u)) return false;

    uint32_t pcie_st = rc.rd32(platform::kPcieMiscPcieStatus);
    bool brought_up = false;
    if ((pcie_st & (kPcieStatusPhylinkup | kPcieStatusDlActive)) !=
        (kPcieStatusPhylinkup | kPcieStatusDlActive)) {
        klog("[pectin:nvme] PCIe1 link down at handoff (status=0x%08x); attempting BCM2712 link bring-up...\n", pcie_st);
        brought_up = pcie1_bringup_link(rc);
        pcie_st = rc.rd32(platform::kPcieMiscPcieStatus);
        if (!brought_up || (pcie_st & (kPcieStatusPhylinkup | kPcieStatusDlActive)) !=
                               (kPcieStatusPhylinkup | kPcieStatusDlActive)) {
            klog("[pectin:nvme] PCIe1 link down (status=0x%08x; no NVMe SSD attached)\n", pcie_st);
            return false;
        }
    }

    const uint32_t lnksta = rc.rd32(kPcieCapLinkStatusOff) >> 16;
    const uint8_t link_gen = static_cast<uint8_t>(lnksta & 0xFu);
    const uint8_t link_width = static_cast<uint8_t>((lnksta >> 4) & 0x3Fu);

    /* Program proven BCM2712 64 GiB hole-free inbound DMA (RC_BAR4=0x15 + UBUS_BAR4_REMAP) */
    platform::configure_bcm2712_inbound_dma(rc);

    uint32_t id = 0xFFFFFFFFu;
    for (uint32_t ms = 0u; ms < 100u; ms += 5u) {
        id = pcie1_cfg_rd32(rc, 1u, 0u, 0u, 0x00u);
        if (id != 0xFFFFFFFFu && id != 0u && (id & 0xFFFFu) != 0xFFFFu) break;
        kpi_IOSleep(5u);
    }
    const uint32_t cls = pcie1_cfg_rd32(rc, 1u, 0u, 0u, 0x08u);
    if (id == 0xFFFFFFFFu || id == 0u || ((cls >> 8) & 0xFFFFFFu) != 0x010802u) {
        klog("[pectin:nvme] PCIe1 Gen%u x%u endpoint id=0x%08x class=0x%06x is not NVMe\n", link_gen, link_width,
             id, (cls >> 8) & 0xFFFFFFu);
        if (id != 0xFFFFFFFFu && id != 0u) {
            /* Firmware may have trained the link without programming window 0. */
            pcie1_set_outbound_win(rc, 0u, kPcie1Win0CpuBase, kPcie1Win0PciBase, kPcie1Win0Size);
            pci::publish_pcie1(rc, link_gen, link_width);
        }
        return false;
    }
    const uint8_t rev_id = static_cast<uint8_t>(cls & 0xFFu);
    const uint32_t subsys = pcie1_cfg_rd32(rc, 1u, 0u, 0u, 0x2Cu);
    const uint16_t subsys_vid = (subsys != 0xFFFFFFFFu) ? static_cast<uint16_t>(subsys & 0xFFFFu) : 0u;
    const uint16_t subsys_did = (subsys != 0xFFFFFFFFu) ? static_cast<uint16_t>(subsys >> 16) : 0u;

    uint32_t bar0_lo = pcie1_cfg_rd32(rc, 1u, 0u, 0u, 0x10u) & ~0xFu;
    uint32_t bar0_hi = pcie1_cfg_rd32(rc, 1u, 0u, 0u, 0x14u);
    if (brought_up || (bar0_lo == 0u && bar0_hi == 0u)) {
        /* Freshly trained link: assign BAR0 at PCIe 0x8000_0000 (Outbound Window 0 -> CPU 0x1B_8000_0000). */
        pcie1_cfg_wr32(rc, 1u, 0u, 0u, 0x10u, static_cast<uint32_t>(kPcie1Win0PciBase));
        pcie1_cfg_wr32(rc, 1u, 0u, 0u, 0x14u, 0u);
        bar0_lo = pcie1_cfg_rd32(rc, 1u, 0u, 0u, 0x10u) & ~0xFu;
        bar0_hi = pcie1_cfg_rd32(rc, 1u, 0u, 0u, 0x14u);
    }

    const uint32_t cmd_reg = pcie1_cfg_rd32(rc, 1u, 0u, 0u, 0x04u);
    pcie1_cfg_wr32(rc, 1u, 0u, 0u, 0x04u, (cmd_reg & 0xFFFFu) | 0x0006u);

    uint64_t bar0_pa = (static_cast<uint64_t>(bar0_hi) << 32) | bar0_lo;
    if (bar0_pa >= kPcie1Win0PciBase && bar0_pa < (kPcie1Win0PciBase + kPcie1Win0Size)) {
        bar0_pa = kPcie1Win0CpuBase + (bar0_pa - kPcie1Win0PciBase);
    } else if (bar0_pa >= kPcie1Win1PciBase && bar0_pa < (kPcie1Win1PciBase + kPcie1Win1Size)) {
        bar0_pa = kPcie1Win1CpuBase + (bar0_pa - kPcie1Win1PciBase);
    } else if (bar0_pa < platform::kPcie1MemBase) {
        bar0_pa = platform::kPcie1MemBase | (bar0_pa & 0xFFFFFFFFULL);
    }
    klog("[pectin:nvme] PCIe1 Gen%u x%u NVMe %04x:%04x BAR0 pci=0x%llx -> cpu=0x%llx\n", link_gen, link_width,
         id & 0xFFFFu, id >> 16, (static_cast<uint64_t>(bar0_hi) << 32) | bar0_lo, bar0_pa);

    auto *drv = static_cast<NvmeDriver *>(kpi_IOMallocData(sizeof(NvmeDriver)));
    if (!drv) return false;
    mem_zero(drv, sizeof(NvmeDriver));
    drv->lock = kpi_IOLockAlloc();
    drv->rc = rc;
    drv->info.pcie_gen = link_gen;
    drv->info.pcie_width = link_width;
    drv->info.revision_id = rev_id;
    drv->info.vendor_id = static_cast<uint16_t>(id & 0xFFFFu);
    drv->info.device_id = static_cast<uint16_t>(id >> 16);
    drv->info.subsys_vendor_id = subsys_vid;
    drv->info.subsys_id = subsys_did;
    drv->info.link_status = static_cast<uint16_t>(lnksta & 0xFFFFu);

    if (!drv->lock || !drv->bar0.map(bar0_pa, 0x10000u) || !drv->scratch_dma.alloc(4096u, 4096u) ||
        !drv->prp_list_dma.alloc((NvmeDriver::kMaxIoSlots + 1u) * protocol::page_size, 4096u) ||
        !drv->admin_q.allocate(0) || !drv->io_q.allocate(1)) {
        klog("[pectin:nvme] Failed to map BAR0 @ 0x%llx or allocate DMA rings\n", bar0_pa);
        cleanup_driver(drv);
        return false;
    }

    const auto low = drv->bar0.rd32(protocol::cap_low);
    const auto high = drv->bar0.rd32(protocol::cap_high);
    if (!protocol::supports_pages(high)) {
        klog("[pectin:nvme] Controller requires pages larger than 4 KiB\n");
        cleanup_driver(drv);
        return false;
    }
    const auto timing = protocol::Timing::decode(low, high);
    drv->info.nvme_version = drv->bar0.rd32(protocol::version);
    drv->db_stride_bytes = timing.stride;
    drv->timeout_ms = timing.timeout_ms;

    // Every Pi 5 family tree routes PCIe1's MSIs to MIP1; without them NVMe stays off.
    if (!setup_msix(*drv)) {
        klog("[pectin:nvme] MSI-X could not be set up, NVMe stays off\n");
        cleanup_driver(drv);
        return false;
    }
    if (!enable_controller_and_create_ioq(*drv) || !nvme_identify_and_smart(*drv)) {
        klog("[pectin:nvme] NVMe controller init/Identify failed\n");
        cleanup_driver(drv);
        return false;
    }
    setup_host_memory(*drv);
    uint32_t cache = 0;
    if (drv->info.supports_vwc && admin_command(*drv, protocol::write_cache_state(), 1000000ULL, &cache))
        drv->write_cache = cache & 1;

    drv->online = true;
    drv->info.online = true;
    g_nvme = drv;

    klog("[pectin:nvme] Online! PCIe1 Gen%u x%u %04x:%04x '%s' fw=%s %llu blks x %uB (%llu MiB) TRIM=%u HMB=%u/%u "
         "SMART=%u temp=%uC MSI-X\n",
         drv->info.pcie_gen, drv->info.pcie_width, drv->info.vendor_id, drv->info.device_id, drv->info.model,
         drv->info.firmware, drv->info.total_blocks, drv->info.sector_bytes,
         (drv->info.total_blocks * drv->info.sector_bytes) >> 20, drv->info.supports_trim ? 1u : 0u,
         static_cast<uint32_t>(drv->info.hmb_bytes / protocol::page_size), drv->info.hmpre_pages,
         drv->info.smart.valid ? 1u : 0u,
         drv->info.smart.temperature_k > 273u ? (drv->info.smart.temperature_k - 273u) : 0u);

    const int pci_krc = kpi_OSKextLoadKextWithIdentifier("com.apple.iokit.IOPCIFamily");
    const bool has_pci = (pci_krc == 0) &&
                         (*reinterpret_cast<const volatile uint64_t *>(&kpi_gMetaClass_IOPCIDevice) != 0ULL);

    void *mod = kpi_OSMetaClass_preModLoad("com.apple.driver.FairPlayIOKit");
    const bool pci_meta_ok = !has_pci || g_pci_meta.init("PectinPi5NVMePCIDevice", &kpi_gMetaClass_IOPCIDevice,
                                                         kProvInstanceSize, meta_alloc_null);
    /* Register native IONVMeController -> IONVMeBlockStorageDevice hierarchy so macOS
     * System Information (SPNVMeDataType) and PCI (SPPCIDataType) discover the drive natively. */
    const bool meta_ok = pci_meta_ok &&
                         g_prov_meta.init("IONVMeController", &kpi_gMetaClass_IOService, kProvInstanceSize,
                                          meta_alloc_null) &&
                         g_blk_meta.init("IONVMeBlockStorageDevice", &kpi_gMetaClass_IOBlockStorageDevice,
                                         kBlkInstanceSize, meta_alloc_null);
    const bool polled_meta = meta_ok && polled::meta.init("IONVMeControllerPolledAdapter",
                                                          &kpi_gMetaClass_IOPolledInterface,
                                                          polled::kInstanceBytes, meta_alloc_null);
    if (meta_ok && drv->info.smart.valid) {
        drv->client_size = kpi_OSMetaClass_getClassSize(&kpi_gMetaClass_IOUserClient);
        if (drv->client_size)
            drv->client_meta.init("PectinNVMeSMARTClient", &kpi_gMetaClass_IOUserClient,
                                  drv->client_size, meta_alloc_null);
    }
    if (mod) kpi_OSMetaClass_postModLoad(mod);
    if (!meta_ok) return false;

    if (has_pci) {
        g_pci_vptr = clone_vtable(kpi_vtable_IOService, kpi::kVtableSlotsIOService);
        g_pci_inst = kpi_IOMallocData(kProvInstanceSize);
    }
    g_prov_vptr = clone_vtable(kpi_vtable_IOService, kpi::kVtableSlotsIOService);
    g_blk_vptr = clone_vtable(kpi_vtable_IOBlockStorageDevice, kpi::kVtableSlotsIOBlockStorageDevice);
    g_prov_inst = kpi_IOMallocData(kProvInstanceSize);
    g_blk_inst = kpi_IOMallocData(kBlkInstanceSize);
    if (!g_prov_vptr || !g_blk_vptr || !g_prov_inst || !g_blk_inst) return false;

    IOService *resources = kpi_IOService_getResourceService();
    if (!resources) return false;

    IOService *ctrl_parent = resources;
    IOService *pci_dev = nullptr;
    if (has_pci && g_pci_vptr && g_pci_inst) {
        mem_zero(g_pci_inst, kProvInstanceSize);
        set_vslot(g_pci_vptr, kpi::kSlotDtorD1, dtor_noop);
        set_vslot(g_pci_vptr, kpi::kSlotDtorD0, dtor_noop);
        set_vslot(g_pci_vptr, kpi::kSlotGetMetaClass, pci_getMetaClass);
        set_vslot(g_pci_vptr, kpi::kSlotMatchPropertyTableScore, pci_matchPropertyTableScore);
        set_vslot(g_pci_vptr, kpi::kSlotMatchPropertyTable, pci_matchPropertyTable);
        auto *dev = static_cast<IOService *>(g_pci_inst);
        kpi_IOService_ctor(dev, g_pci_meta.as_meta());
        install_vptr(dev, g_pci_vptr);
        kpi_OSMetaClass_instanceConstructed(g_pci_meta.as_meta());
        if (kpi_IOService_init(dev, nullptr)) {
            kpi_IORegistryEntry_setName(dev, "NVMe@0", nullptr);
            kpi_IORegistryEntry_setPropStr(dev, "IOClass", "PectinPi5NVMePCIDevice");
            kpi_IORegistryEntry_setPropStr(dev, "name", "nvme");
            kpi_IORegistryEntry_setPropStr(dev, "model", drv->info.model[0] ? drv->info.model : "BCM2712 NVMe");
            const uint32_t class_code = 0x00010802u; /* Mass Storage / NVM / NVMe */
            set_prop_data(dev, "class-code", &class_code, static_cast<uint32_t>(sizeof(class_code)));
            set_prop_u64_data(dev, "vendor-id", drv->info.vendor_id);
            set_prop_u64_data(dev, "device-id", drv->info.device_id);
            set_prop_u64_data(dev, "revision-id", drv->info.revision_id);
            if (drv->info.subsys_vendor_id != 0u || drv->info.subsys_id != 0u) {
                set_prop_u64_data(dev, "subsystem-vendor-id", drv->info.subsys_vendor_id);
                set_prop_u64_data(dev, "subsystem-id", drv->info.subsys_id);
            }
            kpi_IORegistryEntry_setPropU64(dev, "IOPCIExpressLinkStatus", drv->info.link_status, 32u);
            static constexpr char kSlotName[] = "Built In";
            set_prop_data(dev, "AAPL,slot-name", kSlotName, static_cast<uint32_t>(sizeof(kSlotName)));
            const uint8_t built_in = 1u;
            set_prop_data(dev, "built-in", &built_in, static_cast<uint32_t>(sizeof(built_in)));
            kpi_IORegistryEntry_setPropBool(dev, "IOBuiltin", true);
            if (kpi_IOService_attach(dev, resources)) {
                kpi_IOService_start(dev, resources);
                pci_dev = dev;
                ctrl_parent = dev;
            }
        }
    }

    mem_zero(g_prov_inst, kProvInstanceSize);
    set_vslot(g_prov_vptr, kpi::kSlotDtorD1, dtor_noop);
    set_vslot(g_prov_vptr, kpi::kSlotDtorD0, dtor_noop);
    set_vslot(g_prov_vptr, kpi::kSlotGetMetaClass, prov_getMetaClass);
    set_vslot(g_prov_vptr, kpi::kSlotSystemWillShutdown, prov_systemWillShutdown);
    auto *prov = static_cast<IOService *>(g_prov_inst);
    kpi_IOService_ctor(prov, g_prov_meta.as_meta());
    install_vptr(prov, g_prov_vptr);
    kpi_OSMetaClass_instanceConstructed(g_prov_meta.as_meta());
    if (!kpi_IOService_init(prov, nullptr)) return false;
    kpi_IORegistryEntry_setName(prov, "IONVMeController", nullptr);
    kpi_IORegistryEntry_setPropStr(prov, "IOClass", "IONVMeController");
    kpi_IORegistryEntry_setPropStr(prov, "Vendor Name", "Broadcom");
    kpi_IORegistryEntry_setPropStr(prov, "Chipset Name", "BCM2712 PCIe1 NVMe");
    kpi_IORegistryEntry_setPropStr(prov, "Physical Interconnect", "PCI-Express");
    kpi_IORegistryEntry_setPropStr(prov, "Physical Interconnect Location", "Internal");
    // Completion interrupts so far, refreshed with the SMART values.
    kpi_IORegistryEntry_setPropU64(prov, "PectinCompletionInterrupts",
                                   __atomic_load_n(&drv->interrupts, __ATOMIC_RELAXED), 64u);
    kpi_IORegistryEntry_setPropStr(prov, "Model", drv->info.model);
    kpi_IORegistryEntry_setPropStr(prov, "Model Number", drv->info.model);
    kpi_IORegistryEntry_setPropStr(prov, "Serial Number", drv->info.serial);
    kpi_IORegistryEntry_setPropStr(prov, "Firmware Revision", drv->info.firmware);
    char nvme_rev[16]{};
    format_nvme_rev(drv->info.nvme_version, nvme_rev);
    kpi_IORegistryEntry_setPropStr(prov, "NVMe Revision Supported", nvme_rev);
    /* SPNVMeController reads vendor-id/device-id/revision-id as 64-bit LE from NSData (`ldr x9, [x0]`). */
    set_prop_u64_data(prov, "vendor-id", drv->info.vendor_id);
    set_prop_u64_data(prov, "device-id", drv->info.device_id);
    set_prop_u64_data(prov, "revision-id", drv->info.revision_id);
    kpi_IORegistryEntry_setPropU64(prov, "IOPCIExpressLinkStatus", drv->info.link_status, 32u);
    kpi_IORegistryEntry_setPropU64(prov, "PCIeLinkGen", drv->info.pcie_gen, 32u);
    kpi_IORegistryEntry_setPropU64(prov, "HMBPreferredPages", drv->info.hmpre_pages, 32u);
    kpi_IORegistryEntry_setPropU64(prov, "HMBAllocatedPages", drv->info.hmb_bytes / protocol::page_size, 32u);
    kpi_IORegistryEntry_setPropU64(
        prov, "SMARTTemperatureC",
        drv->info.smart.temperature_k > 273u ? (drv->info.smart.temperature_k - 273u) : 0u, 32u);
    kpi_IORegistryEntry_setPropU64(prov, "SMARTPercentUsed", drv->info.smart.pct_used, 32u);

    mem_zero(g_blk_inst, kBlkInstanceSize);
    set_vslot(g_blk_vptr, kpi::kSlotDtorD1, dtor_noop);
    set_vslot(g_blk_vptr, kpi::kSlotDtorD0, dtor_noop);
    set_vslot(g_blk_vptr, kpi::kSlotGetMetaClass, blk_getMetaClass);
    storage::BlockService<describe_nvme, blk_doSynchronizeCache>::install(g_blk_vptr);
    set_vslot(g_blk_vptr, kpi::kSlotBlkDoAsyncReadWrite, blk_doAsyncReadWrite);
    set_vslot(g_blk_vptr, kpi::kSlotBlkDoDiscard, blk_doDiscard);
    set_vslot(g_blk_vptr, kpi::kSlotBlkGetWriteCacheState, blk_getWriteCacheState);
    set_vslot(g_blk_vptr, kpi::kSlotBlkSetWriteCacheState, blk_setWriteCacheState);
    set_vslot(g_blk_vptr, kpi::kSlotBlkDoUnmap, blk_doUnmap);

    auto *blk = static_cast<IOService *>(g_blk_inst);
    kpi_IOBlockStorageDevice_ctor(blk, g_blk_meta.as_meta());
    install_vptr(blk, g_blk_vptr);
    kpi_OSMetaClass_instanceConstructed(g_blk_meta.as_meta());
    if (!kpi_IOBlockStorageDevice_init(blk, nullptr)) return false;
    kpi_IORegistryEntry_setName(blk, "NS_01@1", nullptr);
    kpi_IORegistryEntry_setPropStr(blk, "IOClass", "IONVMeBlockStorageDevice");
    kpi_IORegistryEntry_setPropU64(blk, "NamespaceID", 1ULL, 32u);
    kpi_IORegistryEntry_setPropU64(blk, "IOUnit", 1ULL, 32u);
    kpi_IORegistryEntry_setPropU64(blk, "Logical Block Size", drv->info.sector_bytes, 32u);
    kpi_IORegistryEntry_setPropU64(blk, "Physical Block Size", drv->info.sector_bytes, 32u);
    if (publish_smart(*drv, blk))
        kpi_IORegistryEntry_setPropBool(blk, "NVMe SMART Capable", true);
    if (OSDictionary *feat = kpi_OSDictionary_withCapacity(2u)) {
        dict_set_bool(feat, "Unmap", drv->info.supports_trim);
        dict_set_bool(feat, "Barrier", true);
        kpi_IORegistryEntry_setPropObj(blk, "IOStorageFeatures", reinterpret_cast<OSObject *>(feat));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(feat));
    }
    /* Omit IOMediaIcon for internal NVMe (IOKit expects an OSDictionary, not an OSString;
     * CarbonCore FSNode_FillIOKitProperties calls objectForKey: on IOMediaIcon). */
    /* NVMe Identify Controller MN/SN/FR; NVMe is flash, behind BCM2712's internal PCIe1. */
    storage_props::publish(blk, {nullptr, drv->info.model, drv->info.firmware, drv->info.serial,
                                 "Solid State", "PCI-Express", "Internal"});
    if (!polled_meta || !polled::publish(blk))
        klog("[pectin:nvme] no polled interface: the kernel core file stays off\n");

    if (!kpi_IOService_attach(prov, ctrl_parent)) return false;
    kpi_IOService_start(prov, ctrl_parent);
    if (!power::join(prov)) klog("[pectin:nvme] not in the power plane: no shutdown notification\n");
    if (!kpi_IOService_attach(blk, prov)) return false;
    kpi_IOService_start(blk, prov);
    kpi_IOService_registerService(blk, 0u);
    kpi_IOService_registerService(prov, 0u);
    if (pci_dev) kpi_IOService_registerService(pci_dev, 0u);
    nvstore::on_startup_disk_attached();
    return true;
}

} // namespace pectin::nvme
