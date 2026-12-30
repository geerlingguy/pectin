/* Raspberry Pi 5 side power button -> native macOS power key.
 *
 * Publishes `PectinPi5PowerButton`, an IOHIDEventService subclass built the same way as the stock
 * AppleVirtualPlatformButtons in the 26B131 kernel collection (same overridden slots, same
 * primary usage, same IOHIDEvent). Its own IOWorkLoop samples PWR_GPIO (gio line 20, active low)
 * with an IOTimerEventSource, debounces it (pwrbtn_bcm2712.hpp) and dispatches one Consumer/Power
 * keyboard event per real edge: down when the button goes down, up when it comes back up.
 * macOS (loginwindow) decides what a press means, exactly as for a Mac's power button.
 *
 * The line is only read. Nothing is written to the GPIO or pinctrl blocks; if the firmware left
 * PWR_GPIO configured as an output the driver refuses to start.
 */

#include "pwrbtn_bcm2712.hpp"

#include "platform.hpp"
#include "pwrbtn_kpi_slots.hpp"
#include "vc_mailbox.hpp"
#include "vma2_kpi.hpp"

namespace pectin::pwrbtn {
namespace {

struct IOWorkLoop;
struct IOEventSource;
struct IOTimerEventSource;
struct IOHIDEvent;
using TimerAction = void (*)(OSObject *, IOTimerEventSource *);

extern "C" {
/* bindings.py (shared KPI table) */
uint32_t kpi_OSMetaClass_getClassSize(const OSMetaClass *);
IOTimerEventSource *kpi_IOTimerEventSource_create(uint32_t, OSObject *, TimerAction);
IOReturn kpi_IOTimerEventSource_setTimeoutMS(IOTimerEventSource *, uint32_t);
IOReturn kpi_IOWorkLoop_addEventSource(IOWorkLoop *, IOEventSource *);
/* gen_pwrbtn_kpi.py (pwrbtn_kpi_addrs.ld) */
extern const uint64_t kpi_pwrbtn_vtable_IOHIDEventService[];
extern const OSMetaClass kpi_pwrbtn_gMetaClass_IOHIDEventService;
void kpi_pwrbtn_IOHIDEventService_ctor(void *self, const OSMetaClass *meta);
bool kpi_pwrbtn_IOHIDEventService_init(void *self, OSDictionary *props);
bool kpi_pwrbtn_IOHIDEventService_start(void *self, IOService *provider);
bool kpi_pwrbtn_IOHIDEventService_handleStart(void *self, IOService *provider);
void kpi_pwrbtn_IOHIDEventService_dispatchEvent(void *self, IOHIDEvent *event, uint32_t options);
IOHIDEvent *kpi_pwrbtn_IOHIDEvent_keyboardEvent(uint64_t timestamp, uint32_t usage_page, uint32_t usage,
                                                bool value, uint32_t options);
int64_t kpi_pwrbtn_IOHIDEvent_getIntegerValue(IOHIDEvent *event, uint32_t field, uint32_t options);
IOWorkLoop *kpi_pwrbtn_IOWorkLoop_workLoop();
uint64_t kpi_mach_absolute_time();
}

constexpr const char *kFamily = "com.apple.iokit.IOHIDFamily";
constexpr const char *kClassName = "PectinPi5PowerButton";
constexpr uint32_t kTimerOnWorkLoop = 0xffu; /* kIOTimerEventSourceOptionsPriorityWorkLoop */
constexpr uint32_t kMaxBaseClassSize = 0x400u;
constexpr uint32_t kExtraInstanceBytes = 0x10u;

struct State {
    Mode mode;
    uint32_t poll_ms;
    uint32_t debounce_ms;
    MmioRegion gio;
    MmioRegion l2;
    IOService *irq_nub;
    Debouncer deb;
    WakePress wake;
    PressStats stats;
    CustomMetaClass meta;
    uint64_t *vptr;
    void *svc;
    IOWorkLoop *wl;
    IOTimerEventSource *timer;
    bool started;
    bool irq_enabled;
    bool woken; /* set by the interrupt handler, taken by the timer */
};
State g;

/* ---- PectinPi5PowerButton vtable overrides (same slots AppleVirtualPlatformButtons overrides) ---- */
OSObject *no_factory(const OSMetaClass *) noexcept { return nullptr; }
void dtor_noop(void *) noexcept {}
const OSMetaClass *svc_getMetaClass(const void *) noexcept { return g.meta.as_meta(); }
IOWorkLoop *svc_getWorkLoop(const void *) noexcept { return g.wl; }
uint32_t svc_getPrimaryUsagePage(void *) noexcept { return kHidPageConsumer; }
uint32_t svc_getPrimaryUsage(void *) noexcept { return kHidUsageConsumerControl; }
/* Current debounced state on request (AppleVirtualPlatformButtons::copyEvent does the same with its
 * latched state). The returned event is owned by the caller. */
IOHIDEvent *svc_copyEvent(void *, uint32_t type, IOHIDEvent *matching, uint32_t) noexcept {
    const bool has = matching != nullptr;
    const uint32_t page = has ? static_cast<uint32_t>(
        kpi_pwrbtn_IOHIDEvent_getIntegerValue(matching, kHidFieldKeyboardUsagePage, 0u)) : 0u;
    const uint32_t usage = has ? static_cast<uint32_t>(
        kpi_pwrbtn_IOHIDEvent_getIntegerValue(matching, kHidFieldKeyboardUsage, 0u)) : 0u;
    if (!copy_event_matches(type, has, page, usage)) return nullptr;
    const HidKeyEvent k = power_key_event(__atomic_load_n(&g.deb.reported_pressed, __ATOMIC_RELAXED));
    return kpi_pwrbtn_IOHIDEvent_keyboardEvent(kpi_mach_absolute_time(), k.page, k.usage, k.down, 0u);
}
bool svc_handleStart(void *self, IOService *provider) noexcept {
    return g.wl != nullptr && kpi_pwrbtn_IOHIDEventService_handleStart(self, provider);
}

uint64_t us_to_abs(uint64_t us) noexcept {
    uint64_t abs = 0ULL;
    kpi_nanoseconds_to_absolutetime(us * 1000ULL, &abs);
    return abs;
}

void report(Edge e, uint64_t edge_us) noexcept {
    g.stats.on_edge(e, edge_us);
    const bool down = (e == Edge::Press);
    kpi_IORegistryEntry_setPropBool(g.svc, "ButtonDown", down);
    kpi_IORegistryEntry_setPropU64(g.svc, "PressCount", g.stats.presses, 32u);
    if (!down) kpi_IORegistryEntry_setPropU64(g.svc, "LastHoldMs", g.stats.last_hold_ms, 64u);

    if (g.mode == Mode::On) {
        const HidKeyEvent k = power_key_event(down);
        IOHIDEvent *ev = kpi_pwrbtn_IOHIDEvent_keyboardEvent(us_to_abs(edge_us), k.page, k.usage, k.down, 0u);
        if (ev) {
            kpi_pwrbtn_IOHIDEventService_dispatchEvent(g.svc, ev, 0u);
            kpi_OSObject_release(reinterpret_cast<const OSObject *>(ev));
        } else {
            klog("[pectin:power] IOHIDEvent::keyboardEvent returned NULL (%s not reported)\n",
                 down ? "press" : "release");
        }
    }
    if (down) {
        klog("[pectin:power] power button DOWN (#%u)%s\n", g.stats.presses,
             g.mode == Mode::On ? " -> HID Consumer/Power down" : " (observe only)");
    } else {
        klog("[pectin:power] power button UP after %llu ms%s\n", g.stats.last_hold_ms,
             g.mode == Mode::On ? " -> HID Consumer/Power up" : " (observe only)");
    }
}

constexpr uint64_t kGioL2Base = 0x107d508400ULL;
constexpr uint32_t kGioL2MaskClear = 0x0cu;
constexpr unsigned kGioIntId = 276u; /* BCM2712 gio L2 intc GIC SPI 244 */

/* Calls of kernel/shim/el2.c about this interrupt */
constexpr uint64_t kRouteToAllCpus = 0x77770008ULL;
constexpr uint64_t kEndsSleep = 0x77770009ULL;
constexpr uint64_t kTakeWake = 0x7777000aULL; /* 1 if it ended the last sleep, once */

int64_t el2_call(uint64_t id) noexcept {
    register uint64_t x0 __asm__("x0") = id;
    register uint64_t x1 __asm__("x1") = kGioIntId;
    register uint64_t x2 __asm__("x2") = 1u;
    __asm__ volatile("hvc #0" : "+r"(x0) : "r"(x1), "r"(x2) : "memory");
    return static_cast<int64_t>(x0);
}

void pwr_irq_handler(OSObject *, void *, IOService *, int) noexcept {
    const uint32_t st = g.gio.rd32(gio_reg(kPwrGpioBank, kGioRegStat));
    if (st & kPwrGpioBit) {
        g.gio.wr32(gio_reg(kPwrGpioBank, kGioRegStat), kPwrGpioBit);
        if (el2_call(kTakeWake) == 1) __atomic_store_n(&g.woken, true, __ATOMIC_RELEASE);
        if (g.timer) (void)kpi_IOTimerEventSource_setTimeoutMS(g.timer, 1u);
    }
}

void setup_pwr_irq() noexcept {
    if (!g.l2.map(kGioL2Base, 0x10u)) return;
    IORegistryEntry *entry = kpi_IOBSDRegistryEntryForDeviceTree("/arm-io/gio-intc");
    if (!entry) return;
    g.irq_nub = static_cast<IOService *>(kpi_OSMetaClassBase_metaCast(entry, "IOService"));
    if (!g.irq_nub) {
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(entry));
        return;
    }
    auto *owner = reinterpret_cast<OSObject *>(g.irq_nub);
    if (kpi_IOService_registerInterrupt(g.irq_nub, 0, owner, pwr_irq_handler, nullptr) != kIOReturnSuccess) return;
    if (kpi_IOService_enableInterrupt(g.irq_nub, 0) != kIOReturnSuccess || el2_call(kRouteToAllCpus) != 0) {
        (void)kpi_IOService_unregisterInterrupt(g.irq_nub, 0);
        return;
    }
    const EdgeSelect sel = both_edges({g.gio.rd32(gio_reg(kPwrGpioBank, kGioRegEi)),
                                       g.gio.rd32(gio_reg(kPwrGpioBank, kGioRegEc))});
    const uint32_t mk = g.gio.rd32(gio_reg(kPwrGpioBank, kGioRegMask)) | kPwrGpioBit;
    g.gio.wr32(gio_reg(kPwrGpioBank, kGioRegStat), kPwrGpioBit);
    g.gio.wr32(gio_reg(kPwrGpioBank, kGioRegEi), sel.ei);
    g.gio.wr32(gio_reg(kPwrGpioBank, kGioRegEc), sel.ec);
    g.gio.wr32(gio_reg(kPwrGpioBank, kGioRegMask), mk);
    g.l2.wr32(kGioL2MaskClear, 1u);
    g.irq_enabled = true;
    const bool wakes = el2_call(kEndsSleep) == 0;
    klog("[pectin:power] PWR_GPIO edge interrupt enabled (GIC INTID=%u)%s\n", kGioIntId,
         wakes ? ", ends sleep" : "");
}

/* Runs on the service's own work loop, like AppleVirtualPlatformButtons' event sources. */
void poll_tick(OSObject *, IOTimerEventSource *timer) noexcept {
    const uint32_t data = g.gio.rd32(gio_reg(kPwrGpioBank, kGioRegData));
    const bool was_armed = g.deb.armed;
    uint64_t edge_us = 0ULL;
    const bool pressed = level_is_pressed(data);
    const Edge e = g.deb.step(pressed, now_usec(), &edge_us);
    const bool woken = __atomic_exchange_n(&g.woken, false, __ATOMIC_ACQ_REL);
    if (!was_armed && g.deb.armed) {
        kpi_IORegistryEntry_setPropBool(g.svc, "Armed", true);
        klog("[pectin:power] PWR_GPIO idle high: armed\n");
    }
    if (e != Edge::None) report(e, edge_us);
    if (g.wake.missed(woken, pressed, e)) {
        klog("[pectin:power] a short press ended the sleep\n");
        const uint64_t now = now_usec();
        report(Edge::Press, now);
        report(Edge::Release, now);
    }
    if (!g.irq_enabled || !g.deb.settled()) {
        (void)kpi_IOTimerEventSource_setTimeoutMS(timer, g.poll_ms);
    }
}

void log_pinctrl() noexcept {
    mbox::Telemetry tel{};
    mbox::query_telemetry(tel);
    const bool is_d0 = platform::is_bcm2712_d0(tel.board_rev);
    MmioRegion pc;
    if (!pc.map(kPinctrlBase, is_d0 ? 0x20u : kPinctrlSize)) return;
    /* D0 pinctrl@7d504100 is only 0x20 bytes (reading C0 pull_off=0x20 on D0 causes an AXI SError). */
    const PinFields &f = is_d0 ? kPin20D0 : kPin20C0;
    const uint32_t mux = pc.rd32(f.mux_off), pull = pc.rd32(f.pull_off);
    klog("[pectin:power] pinctrl gpio20 (read only, %s): fsel=%u pull=%u (fsel 0 = GPIO, pull 2 = up)\n",
         is_d0 ? "D0" : "C0", pin_fsel(f, mux), pin_pull(f, pull));
}

bool make_class() noexcept {
    const int krc = kpi_OSKextLoadKextWithIdentifier(kFamily);
    const uint32_t base = kpi_OSMetaClass_getClassSize(&kpi_pwrbtn_gMetaClass_IOHIDEventService);
    if (krc != 0 || base == 0u || base > kMaxBaseClassSize) {
        klog("[pectin:power] IOHIDFamily load rc=0x%x, IOHIDEventService size 0x%x: not starting\n", krc, base);
        return false;
    }
    const uint32_t size = ((base + 15u) & ~15u) + kExtraInstanceBytes;
    void *mod = kpi_OSMetaClass_preModLoad(kFamily);
    if (!mod) {
        klog("[pectin:power] IOHIDFamily preModLoad failed\n");
        return false;
    }
    const bool meta_ok = g.meta.init(kClassName, &kpi_pwrbtn_gMetaClass_IOHIDEventService, size, no_factory);
    const int post_rc = kpi_OSMetaClass_postModLoad(mod);
    if (!meta_ok || post_rc != 0) {
        klog("[pectin:power] metaclass init=%u postModLoad rc=0x%x\n", meta_ok ? 1u : 0u, post_rc);
        return false;
    }
    g.vptr = clone_vtable(kpi_pwrbtn_vtable_IOHIDEventService, kpi::kVtableSlotsIOHIDEventService);
    if (!g.vptr) return false;
    set_vslot(g.vptr, kpi::kSlotDtorD1, dtor_noop);
    set_vslot(g.vptr, kpi::kSlotDtorD0, dtor_noop);
    set_vslot(g.vptr, kpi::kSlotGetMetaClass, svc_getMetaClass);
    set_vslot(g.vptr, kpi::kSlotPwrGetWorkLoop, svc_getWorkLoop);
    set_vslot(g.vptr, kpi::kSlotPwrHandleStart, svc_handleStart);
    set_vslot(g.vptr, kpi::kSlotPwrGetPrimaryUsagePage, svc_getPrimaryUsagePage);
    set_vslot(g.vptr, kpi::kSlotPwrGetPrimaryUsage, svc_getPrimaryUsage);
    set_vslot(g.vptr, kpi::kSlotPwrCopyEvent, svc_copyEvent);

    void *obj = kpi_IOMallocData(size);
    if (!obj) return false;
    mem_zero(obj, size);
    kpi_pwrbtn_IOHIDEventService_ctor(obj, g.meta.as_meta());
    install_vptr(obj, g.vptr);
    kpi_OSMetaClass_instanceConstructed(g.meta.as_meta());
    if (!kpi_pwrbtn_IOHIDEventService_init(obj, nullptr)) {
        klog("[pectin:power] IOHIDEventService::init failed\n");
        return false;
    }
    g.svc = obj;
    return true;
}

}  // namespace

bool start() noexcept {
    if (g.started) return true;
    int arg = 1;
    g.mode = parse_mode(kpi_PE_parse_boot_argn("pi5_pwrbtn", &arg, sizeof(arg)), arg);
    if (g.mode == Mode::Off) {
        klog("[pectin:power] disabled (pi5_pwrbtn=0): PWR_GPIO not touched\n");
        return false;
    }
    int deb = 0, poll = 0;
    g.debounce_ms = clamp_u32(kpi_PE_parse_boot_argn("pi5_pwrbtn_debounce_ms", &deb, sizeof(deb)), deb,
                              kDefaultDebounceMs, kMinDebounceMs, kMaxDebounceMs);
    g.poll_ms = clamp_u32(kpi_PE_parse_boot_argn("pi5_pwrbtn_poll_ms", &poll, sizeof(poll)), poll,
                          kDefaultPollMs, kMinPollMs, kMaxPollMs);
    g.deb.reset(static_cast<uint64_t>(g.debounce_ms) * 1000ULL);

    if (!g.gio.map(kGioBase, kGioSize)) {
        klog("[pectin:power] cannot map gio @0x%llx\n", kGioBase);
        return false;
    }
    const uint32_t data = g.gio.rd32(gio_reg(kPwrGpioBank, kGioRegData));
    const uint32_t iodir = g.gio.rd32(gio_reg(kPwrGpioBank, kGioRegIodir));
    log_pinctrl();
    if (!bus_reads_valid(data, iodir)) {
        klog("[pectin:power] gio reads all-ones (block not reachable): not starting\n");
        return false;
    }
    if (!line_is_input(iodir)) {
        klog("[pectin:power] PWR_GPIO (gio 20) is an output (IODIR=0x%08x): not starting, line left as is\n", iodir);
        return false;
    }
    klog("[pectin:power] PWR_GPIO gio 20 input, level %s (DATA=0x%08x IODIR=0x%08x), debounce %u ms, poll %u ms, %s\n",
         level_is_pressed(data) ? "LOW (pressed)" : "high (released)", data, iodir, g.debounce_ms, g.poll_ms,
         g.mode == Mode::On ? "HID power key" : "observe only (pi5_pwrbtn=2)");

    if (!make_class()) return false;
    IOService *resources = kpi_IOService_getResourceService();
    g.wl = kpi_pwrbtn_IOWorkLoop_workLoop();
    g.timer = g.wl ? kpi_IOTimerEventSource_create(kTimerOnWorkLoop, reinterpret_cast<OSObject *>(g.svc), poll_tick)
                   : nullptr;
    if (!resources || !g.timer ||
        kpi_IOWorkLoop_addEventSource(g.wl, reinterpret_cast<IOEventSource *>(g.timer)) != kIOReturnSuccess) {
        klog("[pectin:power] work loop / timer setup failed\n");
        return false;
    }

    auto *svc = static_cast<IOService *>(g.svc);
    kpi_IORegistryEntry_setName(svc, kClassName, nullptr);
    kpi_IORegistryEntry_setPropStr(svc, "IOClass", kClassName);
    kpi_IORegistryEntry_setPropStr(svc, "Product", "Raspberry Pi Power Button");
    kpi_IORegistryEntry_setPropStr(svc, "Manufacturer", "Raspberry Pi");
    kpi_IORegistryEntry_setPropBool(svc, "Built-In", true);
    kpi_IORegistryEntry_setPropStr(svc, "GPIO", "gio 20 PWR_GPIO (active low, PMIC)");
    kpi_IORegistryEntry_setPropU64(svc, "DebounceMs", g.debounce_ms, 32u);
    kpi_IORegistryEntry_setPropU64(svc, "PollMs", g.poll_ms, 32u);
    kpi_IORegistryEntry_setPropStr(svc, "Mode", g.mode == Mode::On ? "hid" : "observe");
    kpi_IORegistryEntry_setPropBool(svc, "Armed", false);
    kpi_IORegistryEntry_setPropBool(svc, "ButtonDown", false);
    kpi_IORegistryEntry_setPropU64(svc, "PressCount", 0u, 32u);

    /* IOHIDEventService::start runs handleStart, takes getWorkLoop(), publishes the HID properties
     * and registers the service (kIOServiceAsynchronous) itself. */
    if (!kpi_IOService_attach(svc, resources) || !kpi_pwrbtn_IOHIDEventService_start(svc, resources)) {
        klog("[pectin:power] IOHIDEventService::start failed\n");
        return false;
    }
    g.started = true;
    setup_pwr_irq();
    (void)kpi_IOTimerEventSource_setTimeoutMS(g.timer, g.poll_ms);
    klog("[pectin:power] %s published (IOHIDEventService, usage page 0x%x/0x%x, key 0x%x/0x%x)\n", kClassName,
         kHidPageConsumer, kHidUsageConsumerControl, kHidPageConsumer, kHidUsagePower);
    return true;
}

}  // namespace pectin::pwrbtn
