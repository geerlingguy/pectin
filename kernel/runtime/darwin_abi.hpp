#pragma once
// 26B131 declarations adapted from the driver foundation credited in ACKNOWLEDGMENTS.md.
/* freestanding C++20 Darwin/IOKit KPI layer for macOS 27.2.1 (vma2).
 *
 * bindings.py checks the translated kernel against the 26B131 interface profile
 * before generating the linker symbols and virtual method indices.
 */

#include <stddef.h>
#include <stdint.h>

#include "vma2_kpi_slots.hpp"

namespace pectin {

using IOReturn = int32_t;
using IOOptionBits = uint32_t;
using IODirection = uint32_t;
using IOByteCount = uint64_t;
using addr64_t = uint64_t;
using task_t = void *;

/* Standard Darwin IOKit return codes */
inline constexpr IOReturn kIOReturnSuccess     = 0;
inline constexpr IOReturn kIOReturnError       = static_cast<IOReturn>(0xe00002bcU);
inline constexpr IOReturn kIOReturnNoMemory        = static_cast<IOReturn>(0xe00002bdU);
inline constexpr IOReturn kIOReturnNoResources     = static_cast<IOReturn>(0xe00002beU);
inline constexpr IOReturn kIOReturnNoDevice        = static_cast<IOReturn>(0xe00002c0U);
inline constexpr IOReturn kIOReturnNotPrivileged   = static_cast<IOReturn>(0xe00002c1U);
inline constexpr IOReturn kIOReturnBadArgument     = static_cast<IOReturn>(0xe00002c2U);
inline constexpr IOReturn kIOReturnExclusiveAccess = static_cast<IOReturn>(0xe00002c5U);
inline constexpr IOReturn kIOReturnUnsupported     = static_cast<IOReturn>(0xe00002c7U);
inline constexpr IOReturn kIOReturnIOError         = static_cast<IOReturn>(0xe00002caU);
inline constexpr IOReturn kIOReturnLockedWrite     = static_cast<IOReturn>(0xe00002d3U);
inline constexpr IOReturn kIOReturnNotReady        = static_cast<IOReturn>(0xe00002d8U);
inline constexpr IOReturn kIOReturnOffline         = static_cast<IOReturn>(0xe00002d9U);
inline constexpr IOReturn kIOReturnNotOpen         = static_cast<IOReturn>(0xe00002cdU);
inline constexpr IOReturn kIOReturnBusy            = static_cast<IOReturn>(0xe00002d5U);
inline constexpr IOReturn kIOReturnAborted         = static_cast<IOReturn>(0xe00002ebU);
inline constexpr IOReturn kIOReturnNotFound        = static_cast<IOReturn>(0xe00002f0U);

/* IOMemoryDescriptor / IOBufferMemoryDescriptor flags (Darwin IOMemoryDescriptor.h):
 *   kIODirectionIn  = 0x1 (device -> host RAM, i.e. READ)
 *   kIODirectionOut = 0x2 (host RAM -> device, i.e. WRITE) */
inline constexpr IODirection  kIODirectionIn            = 0x1u;
inline constexpr IODirection  kIODirectionOut           = 0x2u;
inline constexpr IODirection  kIODirectionInOut         = 0x3u;
inline constexpr IOOptionBits kIOMemoryKernelUserShared = 0x00000100u;

inline constexpr size_t kHostPageSize = 16384u;  /* Apple ARM64 16 KiB pages */

/* XNU thread wait interruptibility & return codes (kern/kern_types.h) */
inline constexpr uint32_t kThreadUnint    = 0u;
inline constexpr int      kThreadWaiting  = -1;
inline constexpr int      kThreadAwakened = 0;
inline constexpr int      kThreadTimedOut = 1;

/* Opaque Darwin / IOKit / BSD Networking types */
struct IOLock;
struct IOSimpleLock;
struct IORecursiveLock;
struct ifnet;
struct mbuf;
using ifnet_t = ifnet *;
using mbuf_t = mbuf *;
using errno_t = int;
using protocol_family_t = uint32_t;
using ifnet_family_t = uint32_t;
using ifnet_offload_t = uint32_t;
using mbuf_how_t = uint32_t;
using mbuf_csum_performed_flags_t = uint32_t;

struct sockaddr;
struct sockaddr_dl {
    uint8_t sdl_len;
    uint8_t sdl_family;
    uint16_t sdl_index;
    uint8_t sdl_type;
    uint8_t sdl_nlen;
    uint8_t sdl_alen;
    uint8_t sdl_slen;
    char sdl_data[12];
};

struct ifnet_stat_increment_param {
    uint32_t packets_in;
    uint32_t bytes_in;
    uint32_t errors_in;
    uint32_t packets_out;
    uint32_t bytes_out;
    uint32_t errors_out;
    uint32_t collisions;
    uint32_t dropped;
};

struct ifnet_init_params {
    const void *uniqueid;
    uint32_t uniqueid_len;
    const char *name;
    uint32_t unit;
    ifnet_family_t family;
    uint32_t type;
    errno_t (*output)(ifnet_t, mbuf_t);
    errno_t (*demux)(ifnet_t, mbuf_t, char *, protocol_family_t *);
    errno_t (*add_proto)(ifnet_t, protocol_family_t, const void *, uint32_t);
    errno_t (*del_proto)(ifnet_t, protocol_family_t);
    errno_t (*check_multi)(ifnet_t, const sockaddr *);
    errno_t (*framer)(ifnet_t, mbuf_t *, const sockaddr *, const char *, const char *, uint32_t *, uint32_t *);
    void *softc;
    errno_t (*ioctl)(ifnet_t, unsigned long, void *);
    errno_t (*set_bpf_tap)(ifnet_t, uint32_t, void *);
    void (*detach)(ifnet_t);
    void (*event)(ifnet_t, const void *);
    const void *broadcast_addr;
    uint32_t broadcast_len;
};
// XNU's version 2 ifnet_init_eparams (bsd/net/kpi_interface.h). The offsets
// are the ones ifnet_allocate_extended reads in the 26B131 kernel.
struct ifnet_init_eparams {
    uint32_t ver, len, flags;
    const void *uniqueid;
    uint32_t uniqueid_len;
    const char *name;
    uint32_t unit;
    ifnet_family_t family;
    uint32_t type;
    uint32_t sndq_maxlen;
    errno_t (*output)(ifnet_t, mbuf_t);
    errno_t (*pre_enqueue)(ifnet_t, mbuf_t);
    void (*start)(ifnet_t);
    void *output_ctl;
    uint32_t output_sched_model, output_target_qdelay;
    uint64_t output_bw, output_bw_max, output_lt, output_lt_max;
    uint16_t start_delay_qlen, start_delay_timeout;
    uint32_t reserved_output[3];
    void (*input_poll)(ifnet_t, uint32_t flags, uint32_t max_count, mbuf_t *first, mbuf_t *last,
                       uint32_t *count, uint32_t *bytes);
    errno_t (*input_ctl)(ifnet_t, uint32_t command, uint32_t length, void *argument);
    uint32_t rcvq_maxlen, reserved_input;
    uint64_t input_bw, input_bw_max, input_lt, input_lt_max;
    uint64_t reserved_rates[2];
    errno_t (*demux)(ifnet_t, mbuf_t, char *, protocol_family_t *);
    errno_t (*add_proto)(ifnet_t, protocol_family_t, const void *, uint32_t);
    errno_t (*del_proto)(ifnet_t, protocol_family_t);
    errno_t (*check_multi)(ifnet_t, const sockaddr *);
    errno_t (*framer)(ifnet_t, mbuf_t *, const sockaddr *, const char *, const char *, uint32_t *, uint32_t *);
    void *softc;
    errno_t (*ioctl)(ifnet_t, unsigned long, void *);
    errno_t (*set_bpf_tap)(ifnet_t, uint32_t, void *);
    void (*detach)(ifnet_t);
    void (*event)(ifnet_t, const void *);
    const void *broadcast_addr;
    uint32_t broadcast_len;
    void *framer_extended;
    uint32_t subfamily;
    uint16_t tx_headroom, tx_trailer;
    uint32_t rx_mit_ival;
    uint64_t reserved_tail;
};
static_assert(sizeof(ifnet_init_eparams) == 344);
static_assert(__builtin_offsetof(ifnet_init_eparams, sndq_maxlen) == 52);
static_assert(__builtin_offsetof(ifnet_init_eparams, start) == 72);
static_assert(__builtin_offsetof(ifnet_init_eparams, output_sched_model) == 88);
static_assert(__builtin_offsetof(ifnet_init_eparams, input_poll) == 144);
static_assert(__builtin_offsetof(ifnet_init_eparams, demux) == 216);
static_assert(__builtin_offsetof(ifnet_init_eparams, softc) == 256);
static_assert(__builtin_offsetof(ifnet_init_eparams, broadcast_len) == 304);
static_assert(__builtin_offsetof(ifnet_init_eparams, framer_extended) == 312);
static_assert(__builtin_offsetof(ifnet_init_eparams, rx_mit_ival) == 328);
inline constexpr uint32_t kIfnetInitVersion2 = 2;
inline constexpr uint32_t kIfnetInitInputPoll = 0x2;
// input_ctl commands and models, as IONetworkInterface::actionInputCtl handles them.
inline constexpr uint32_t kIfnetCtlSetInputModel = 1, kIfnetCtlGetInputModel = 2;
inline constexpr uint32_t kIfnetModelInputPollOff = 0, kIfnetModelInputPollOn = 1;
struct ifnet_model_params {
    uint32_t model, reserved[3];
};
static_assert(sizeof(ifnet_model_params) == 16);
struct OSObject;
struct OSMetaClass;
struct OSDictionary;
struct OSArray;
struct OSSet;
struct IORegistryEntry;
struct IORegistryPlane;
struct IOService;
struct IOUserClient;
struct IOMemoryDescriptor;
struct IOMemoryMap;
struct IOBufferMemoryDescriptor;
struct OSData;
struct IOSurface;
struct IOSurfaceRoot;
struct IOAVVideoTimingElement;
struct IOAVVideoColorElement;

/* Verified macOS 27.2.1 IOAVVideoTimingData (80 bytes, from AppleParavirtDisplay) */
struct IOAVVideoTimingData {
    uint32_t h_total;
    uint32_t h_reserved0;
    uint32_t h_active;        /* +0x08 */
    uint32_t h_front_porch;
    uint32_t h_sync_width;
    uint32_t h_back_porch;
    uint32_t h_sync_rate;     /* +0x18: height * refresh_16_16 */
    uint32_t h_sync_polarity;
    uint32_t v_total;         /* +0x20 */
    uint32_t v_reserved0;
    uint32_t v_active;        /* +0x28 */
    uint32_t v_front_porch;
    uint32_t v_sync_width;
    uint32_t v_back_porch;
    uint32_t v_sync_rate;     /* +0x38: refresh_16_16 (e.g. 60 << 16) */
    uint32_t v_sync_polarity;
    uint32_t flags[4];        /* +0x40..+0x4f */
};
static_assert(sizeof(IOAVVideoTimingData) == 0x50u);

struct IOStorageAttributes {
    uint32_t options;
    uint32_t reserved0;
    uint64_t reserved[4];
};

using IOStorageCompletionAction = void (*)(void *target, void *parameter,
                                           IOReturn status, uint64_t actualByteCount);

struct IOStorageCompletion {
    void *target;
    IOStorageCompletionAction action;
    void *parameter;
};

/* Verified macOS 27 ARM64 IOExternalMethodArguments layout */
struct IOExternalMethodArguments {
    uint32_t version;
    uint32_t selector;
    uint32_t asyncWakePort;
    uint32_t _pad0;
    uint64_t *asyncReference;
    uint32_t asyncReferenceCount;
    uint32_t _pad1;
    const uint64_t *scalarInput;
    uint32_t scalarInputCount;
    uint32_t _pad2;
    const void *structureInput;
    uint32_t structureInputSize;
    uint32_t _pad3;
    IOMemoryDescriptor *structureInputDescriptor;
    uint64_t *scalarOutput;
    uint32_t scalarOutputCount;
    uint32_t _pad4;
    void *structureOutput;
    uint32_t structureOutputSize;
    uint32_t _pad5;
    IOMemoryDescriptor *structureOutputDescriptor;
    uint32_t structureOutputMaximumSize;
    uint32_t _pad6;
};

struct IOExternalMethodDispatch;

using IOThreadFunc = void (*)(void *arg);

/* XNU <sys/sysctl.h>. */
struct SysctlReq {
    void *proc;
    int lock;
    uint64_t oldptr;
    size_t oldlen;
    size_t oldidx;
    void *oldfunc;
    uint64_t newptr;
    size_t newlen;
    size_t newidx;
    void *newfunc;
};

struct SysctlOid;
using SysctlHandler = int (*)(SysctlOid *oid, void *arg1, int arg2, SysctlReq *req);

struct SysctlOid {
    void *parent;
    void *link;
    int number;
    int kind;
    void *arg1;
    int arg2;
    const char *name;
    SysctlHandler handler;
    const char *format;
    const char *description;
    int version;
    int refcount;
};

static_assert(sizeof(SysctlOid) == 80 && offsetof(SysctlReq, newptr) == 0x30);

inline constexpr int kSysctlAutoNumber = -1;
inline constexpr int kSysctlTypeInt    = 2;
inline constexpr int kSysctlTypeQuad   = 4;
inline constexpr int kSysctlRead       = static_cast<int>(0x80000000u);
inline constexpr int kSysctlWrite      = 0x40000000;
inline constexpr int kSysctlAnybody    = 0x10000000;
inline constexpr int kSysctlKernel     = 0x01000000;
inline constexpr int kSysctlVersion2   = 0x00400000;
inline constexpr int kSysctlOidVersion = 1;

}  // namespace pectin

/* Kernel KPI symbols provided by vma2_kpi_addrs.ld */
extern "C" {

void kpi_IOLog(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void kpi_IODelay(unsigned int microseconds);
void kpi_IOSleep(unsigned int milliseconds);
int kpi_kernel_sysctlbyname(const char *name, void *old, size_t *oldlen, void *newp, size_t newlen);
void kpi_sysctl_register_oid(pectin::SysctlOid *oid);
void kpi_sysctl_unregister_oid(pectin::SysctlOid *oid);
int kpi_sysctl_handle_quad(pectin::SysctlOid *oid, void *arg1, int arg2, pectin::SysctlReq *req);
int kpi_sysctl_handle_opaque(pectin::SysctlOid *oid, void *arg1, int arg2, pectin::SysctlReq *req);
extern char kpi_sysctl__kern_children[];
/* Apple's PL031 clock driver: kern.monotonicclock and kern.monotonicclock_usecs. */
extern pectin::SysctlOid kpi_pl031_sysctl_monotonicclock;
extern pectin::SysctlOid kpi_pl031_sysctl_monotonicclock_usecs;
uint64_t kpi_mach_absolute_time(void);
uintptr_t kpi_ml_io_map(uint64_t phys_addr, uint64_t size);
void *kpi_IOMallocData(size_t size);
void kpi_IOFreeData(void *address, size_t size);
pectin::IOLock *kpi_IOLockAlloc(void);
void kpi_IOLockLock(pectin::IOLock *lock);
void kpi_IOLockUnlock(pectin::IOLock *lock);
void kpi_IOLockFree(pectin::IOLock *lock);
int kpi_IOLockSleep(pectin::IOLock *lock, void *event, uint32_t interType);
int kpi_IOLockSleepDeadline(pectin::IOLock *lock, void *event, uint64_t deadline, uint32_t interType);
void kpi_IOLockWakeup(pectin::IOLock *lock, void *event, bool oneThread);
pectin::IOSimpleLock *kpi_IOSimpleLockAlloc(void);
void kpi_IOSimpleLockFree(pectin::IOSimpleLock *lock);
void kpi_IOSimpleLockLock(pectin::IOSimpleLock *lock);
void kpi_IOSimpleLockUnlock(pectin::IOSimpleLock *lock);
void kpi_IORecursiveLockLock(pectin::IORecursiveLock *lock);
void kpi_IORecursiveLockUnlock(pectin::IORecursiveLock *lock);
extern pectin::IORecursiveLock *kpi_OSKext_sKextLock;
bool kpi_ml_set_interrupts_enabled(bool enable);
int kpi_assert_wait_deadline(void *event, uint32_t interType, uint64_t deadline);
int kpi_thread_block(void (*continuation)(void *, int));
int kpi_thread_wakeup_prim(void *event, bool oneThread, int result);
using IOInterruptHandlerFn = void (*)(pectin::OSObject *target, void *refCon,
                                      pectin::IOService *nub, int source);
pectin::IOReturn kpi_IOService_registerInterrupt(pectin::IOService *self, int source,
                                                pectin::OSObject *target,
                                                IOInterruptHandlerFn handler, void *refCon);
pectin::IOReturn kpi_IOService_enableInterrupt(pectin::IOService *self, int source);
pectin::IOReturn kpi_IOService_disableInterrupt(pectin::IOService *self, int source);
pectin::IOReturn kpi_IOService_unregisterInterrupt(pectin::IOService *self, int source);
int kpi_PE_parse_boot_argn(const char *arg_string, void *arg_ptr, int max_len);
void kpi_clock_get_uptime(uint64_t *result);
void kpi_absolutetime_to_nanoseconds(uint64_t abstime, uint64_t *result);
void kpi_nanoseconds_to_absolutetime(uint64_t nanoseconds, uint64_t *result);
void *kpi_IOCreateThread(pectin::IOThreadFunc fn, void *arg);
void kpi_IOExitThread(void);
/* XNU processor_info(processor_t, PROCESSOR_CPU_LOAD_INFO = 2, host_t *,
 * processor_info_t, mach_msg_type_number_t *) fills cpu_ticks[user, system, idle, nice] in
 * units of 1/hz s (26B131: idle includes the current idle period up to now). */
void *kpi_cpu_to_processor(int cpu);
int kpi_processor_info(void *processor, int flavor, void **host, uint32_t *info, uint32_t *count);
unsigned int kpi_ml_get_cpu_count(void);
extern const int kpi_hz;
/* What XNU calls to turn the machine off (0) or to restart it (1, after a panic 4). */
using PlatformHaltFn = int (*)(unsigned int type);
extern PlatformHaltFn kpi_PE_halt_restart;
bool kpi_IOPMRootDomainGetWillShutdown(void);
bool kpi_vfs_shutdown_in_progress(void);
bool kpi_vfs_shutdown_finished(void);
uint64_t kpi_vfs_last_completion_time(void);    /* mach_absolute_time of the last disk operation */
int kpi_IOFindBSDRoot(char *rootName, unsigned int rootNameSize, uint32_t *rootDev, uint32_t *flags);
int kpi_OSKextLoadKextWithIdentifier(const char *kext_id);

/* OSMetaClass / OSObject
 * kpi_OSMetaClass_preModLoad / postModLoad are wrapped in iokit.cpp to take
 * OSKext::sKextLock around OSMetaClass::sStalledClassesLock (matching XNU's lock order). */
void *kpi_OSMetaClass_preModLoad_raw(const char *kmodName);
int kpi_OSMetaClass_postModLoad_raw(void *loadHandle);
void *kpi_OSMetaClass_preModLoad(const char *kmodName);
int kpi_OSMetaClass_postModLoad(void *loadHandle);
void kpi_OSMetaClass_ctor(pectin::OSMetaClass *self, const char *className,
                          const pectin::OSMetaClass *superClass, unsigned int classSize);
void kpi_OSMetaClass_instanceConstructed(const pectin::OSMetaClass *self);
void kpi_OSObject_retain(const pectin::OSObject *self);
void kpi_OSObject_release(const pectin::OSObject *self);
pectin::OSData *kpi_OSData_withBytes(const void *bytes, unsigned int numBytes);
const void *kpi_OSData_getBytesNoCopy(const pectin::OSData *self);
unsigned int kpi_OSData_getLength(const pectin::OSData *self);

/* IORegistryEntry / IOService / Display */
struct PE_Video {
    unsigned long v_baseAddr;
    unsigned long v_rowBytes;
    unsigned long v_width;
    unsigned long v_height;
    unsigned long v_depth;
    unsigned long v_display;
    char v_pixelFormat[64];
    unsigned long v_offset;
    unsigned long v_length;
    unsigned char v_rotate;
    unsigned char v_scale;
    char reserved1[2];
    long reserved2;
};

pectin::IOService *kpi_IOService_getResourceService(void);
pectin::IOService *kpi_IOService_getPlatform(void);
pectin::OSDictionary *kpi_IOService_serviceMatching(const char *name, pectin::OSDictionary *table);
pectin::IOService *kpi_IOService_copyMatchingService(pectin::OSDictionary *matching);
pectin::IOReturn kpi_IOPlatformExpert_getConsoleInfo(pectin::IOService *platform, PE_Video *displayInfo);
pectin::IOReturn kpi_IOPlatformExpert_setConsoleInfo(pectin::IOService *platform, PE_Video *displayInfo,
                                                    unsigned int op);
pectin::IOService *kpi_IOBootFramebuffer_alloc(const pectin::OSMetaClass *mc);
pectin::IOService *kpi_IOBootFramebuffer_probe(pectin::IOService *self, pectin::IOService *provider, int32_t *score);
void kpi_IOService_ctor(pectin::IOService *self, const pectin::OSMetaClass *mc);
bool kpi_IOService_init(pectin::IOService *self, pectin::OSDictionary *props);
bool kpi_IOService_attach(pectin::IOService *self, pectin::IOService *provider);
bool kpi_IOService_start(pectin::IOService *self, pectin::IOService *provider);
void kpi_IOService_registerService(pectin::IOService *self, pectin::IOOptionBits options);
void kpi_IOService_publishResource(const char *key, pectin::OSObject *value);
void kpi_IORTC_ctor(pectin::IOService *self, const pectin::OSMetaClass *mc);
void kpi_IONVRAMController_ctor(pectin::IOService *self, const pectin::OSMetaClass *mc);
void kpi_IONVRAMController_registerService(pectin::IOService *self, pectin::IOOptionBits options);
void kpi_IOPolledInterface_ctor(void *self, const pectin::OSMetaClass *mc);
bool kpi_OSObject_init(void *self);
bool kpi_IOService_terminate(pectin::IOService *self, pectin::IOOptionBits options);
void kpi_clock_initialize_calendar(void);
bool kpi_IOService_terminate(pectin::IOService *self, pectin::IOOptionBits options);
void kpi_IORegistryEntry_setName(void *self, const char *name, const pectin::IORegistryPlane *plane);
pectin::IORegistryEntry *kpi_IORegistryEntry_alloc(const pectin::OSMetaClass *meta);
bool kpi_IORegistryEntry_init(pectin::IORegistryEntry *self, pectin::OSDictionary *dict);
extern const pectin::OSMetaClass kpi_gMetaClass_IORegistryEntry;
extern const pectin::IORegistryPlane *kpi_gIODTPlane;
bool kpi_IORegistryEntry_setPropStr(void *self, const char *key, const char *val);
void kpi_IORegistryEntry_removeProperty(void *self, const char *key);
bool kpi_IORegistryEntry_setPropU64(void *self, const char *key, uint64_t val, unsigned int bits);
bool kpi_IORegistryEntry_setPropBool(void *self, const char *key, bool val);
bool kpi_IORegistryEntry_setPropObj(void *self, const char *key, pectin::OSObject *val);
uint64_t kpi_IORegistryEntry_getRegistryEntryID(void *self);
pectin::OSDictionary *kpi_IOBSDNameMatching(const char *name);
pectin::IORegistryEntry *kpi_IOBSDRegistryEntryForDeviceTree(const char *path);
pectin::OSObject *kpi_IOService_getMatchingServices(pectin::OSDictionary *matching);
pectin::OSObject *kpi_OSCollectionIterator_getNextObject(void *self);
void *kpi_OSMetaClassBase_metaCast(const void *self, const char *name);
pectin::IORegistryEntry *kpi_IORegistryEntry_copyParentEntry(const pectin::IORegistryEntry *self,
                                                            const pectin::IORegistryPlane *plane);
bool kpi_IORegistryEntry_isParent(const pectin::IORegistryEntry *self, pectin::IORegistryEntry *parent,
                                   const pectin::IORegistryPlane *plane, bool only_parent);
pectin::OSObject *kpi_IORegistryEntry_copyProperty(const pectin::IORegistryEntry *self, const char *name);
const char *kpi_OSString_getCStringNoCopy(const void *self);
extern const pectin::IORegistryPlane *kpi_gIOServicePlane;
int kpi_uuid_parse(const char *input, uint8_t out[16]);

/* IOBlockStorageDevice */
void kpi_IOBlockStorageDevice_ctor(void *self, const pectin::OSMetaClass *mc);
bool kpi_IOBlockStorageDevice_init(void *self, pectin::OSDictionary *props);
pectin::IOReturn kpi_IOStorage_read(void *self, void *client, uint64_t byteStart, pectin::IOMemoryDescriptor *buffer,
                                    pectin::IOStorageAttributes *attributes, uint64_t *actualByteCount);
pectin::IOReturn kpi_IOStorage_write(void *self, void *client, uint64_t byteStart, pectin::IOMemoryDescriptor *buffer,
                                     pectin::IOStorageAttributes *attributes, uint64_t *actualByteCount);
pectin::IOReturn kpi_IOBlockStorageDriver_synchronize(void *self, void *client, uint64_t byteStart,
                                                      uint64_t byteCount, uint32_t options);
bool kpi_IOService_isInactive(const void *self);
uint64_t kpi_OSNumber_unsigned64BitValue(const void *self);

/* IOUserClient, IOAccelerator, IOGPU, IOMobileFramebuffer, IOEthernetInterface */
void kpi_IOUserClient_ctor(void *self, const pectin::OSMetaClass *mc);
bool kpi_IOUserClient_initWithTask4(void *self, pectin::task_t task, void *securityID,
                                    uint32_t type, pectin::OSDictionary *properties);
pectin::IOReturn kpi_IOUserClient_clientHasPrivilege(void *securityToken, const char *privilege);
/* IOUserClient async notifications (IOMobileFramebuffer hot-plug callouts). `port` is the kernel
 * send right (ipc_port *) handed to IOUserClient::registerNotificationPort. */
void kpi_IOUserClient_setAsyncReference64(uint64_t *asyncRef, void *port, uint64_t callback,
                                          uint64_t refcon, pectin::task_t task);
pectin::IOReturn kpi_IOUserClient_sendAsyncResult64WithOptions(uint64_t *asyncRef, pectin::IOReturn result,
                                                              uint64_t *args, uint32_t numArgs,
                                                              uint32_t options);
void kpi_ipc_port_release_send(void *port);
void kpi_IOAccelerator_ctor(void *self, const pectin::OSMetaClass *mc);
void kpi_IOGPU_ctor(void *self, const pectin::OSMetaClass *mc);
void kpi_IOMobileFramebuffer_ctor(void *self, const pectin::OSMetaClass *mc);
void kpi_IOMobileFramebufferLegacy_ctor(void *self, const pectin::OSMetaClass *mc);
void kpi_IOEthernetInterface_ctor(void *self, const pectin::OSMetaClass *mc);

/* IOSurface */
pectin::IOSurface *kpi_IOSurfaceRoot_lookupSurface(pectin::IOSurfaceRoot *root, uint32_t surfaceID, pectin::task_t task);
pectin::IOMemoryDescriptor *kpi_IOSurface_getMemoryDescriptor(const pectin::IOSurface *surf);
uint32_t kpi_IOSurface_getWidth(const pectin::IOSurface *surf);
uint32_t kpi_IOSurface_getHeight(const pectin::IOSurface *surf);
uint32_t kpi_IOSurface_getBytesPerRow(const pectin::IOSurface *surf);
uint32_t kpi_IOSurface_getBytesPerElement(const pectin::IOSurface *surf);
uint32_t kpi_IOSurface_getPixelFormat(const pectin::IOSurface *surf);
uint32_t kpi_IOSurface_getPlaneCount(const pectin::IOSurface *surf);
uint64_t kpi_IOSurface_getPlaneOffset(const pectin::IOSurface *surf, uint32_t plane);
uint32_t kpi_IOSurface_getPlaneBytesPerRow(const pectin::IOSurface *surf, uint32_t plane);
void kpi_IOSurface_increment_use_count(pectin::IOSurface *surf);
void kpi_IOSurface_decrement_use_count(pectin::IOSurface *surf);
void kpi_IOSurface_getBulkAttachments(const pectin::IOSurface *surf, void *block, uint64_t *size);

// RP1 USB adapter, adapted from Cam396/ProjectMalum (MIT), copyright (c) 2026 cam396.
// See docs/apple-usb.md and third_party/licenses/cam396.txt.
bool kpi_IODMACommand_OutputHost64(void *target, uint64_t address, uint64_t length, void *segments,
                                   uint32_t index);
uint64_t kpi_IOMemoryDescriptor_getPhysicalAddress(void *md);
void *kpi_AppleUSBHostDMABufferMemoryDescriptor_inTaskWithOptions(void *task, uint32_t options,
                                                                  size_t capacity, size_t alignment,
                                                                  uint32_t address_bits, void *mapper);
pectin::IOReturn kpi_IOSetProcessorCacheMode(pectin::task_t task, uintptr_t address, uint64_t length,
                                            uint32_t cache_mode);
extern pectin::task_t kpi_kernel_task;
uintptr_t kpi_ml_static_ptovirt(uint64_t paddr);
pectin::IOReturn kpi_AppleVirtualPlatformPCIEInterruptResolver_setDeviceInterrupts(void *resolver, void *nub,
                                                                                  uint32_t *vectors,
                                                                                  uint32_t count);

/* IOMemoryDescriptor / IOBufferMemoryDescriptor / IOMemoryMap */
pectin::IOMemoryDescriptor *kpi_IOMemoryDescriptor_withPhysicalAddress(
    pectin::addr64_t address, pectin::IOByteCount withLength, pectin::IODirection withDirection);
pectin::IOMemoryMap *kpi_IOMemoryDescriptor_map(pectin::IOMemoryDescriptor *self, pectin::IOOptionBits options);
uintptr_t kpi_IOMemoryMap_getVirtualAddress(pectin::IOMemoryMap *self);
pectin::OSObject *kpi_IOUserClient_copyClientEntitlement(pectin::task_t task, const char *name);
pectin::IOBufferMemoryDescriptor *kpi_IOBufferMemoryDescriptor_withOptions(
    pectin::IOOptionBits options, size_t capacity, size_t alignment);
pectin::IOBufferMemoryDescriptor *kpi_IOBufferMemoryDescriptor_inTaskWithPhysicalMask(
    pectin::task_t task, pectin::IOOptionBits options, uint64_t capacity, uint64_t mask);
void *kpi_IOBufferMemoryDescriptor_getBytesNoCopy(pectin::IOBufferMemoryDescriptor *self);
pectin::IODirection kpi_IOMemoryDescriptor_getDirection(const pectin::IOMemoryDescriptor *self);
pectin::IOByteCount kpi_IOMemoryDescriptor_getLength(const pectin::IOMemoryDescriptor *self);
pectin::IOByteCount kpi_IOMemoryDescriptor_readBytes(pectin::IOMemoryDescriptor *self,
                                                    pectin::IOByteCount offset, void *bytes,
                                                    pectin::IOByteCount withLength);
pectin::IOByteCount kpi_IOMemoryDescriptor_writeBytes(pectin::IOMemoryDescriptor *self,
                                                     pectin::IOByteCount offset, const void *bytes,
                                                     pectin::IOByteCount withLength);
pectin::IOReturn kpi_IOGeneralMemoryDescriptor_prepare(pectin::IOMemoryDescriptor *self,
                                                      pectin::IODirection forDirection);
pectin::IOReturn kpi_IOGeneralMemoryDescriptor_complete(pectin::IOMemoryDescriptor *self,
                                                       pectin::IODirection forDirection);
pectin::addr64_t kpi_IOGeneralMemoryDescriptor_getPhysicalSegment(pectin::IOMemoryDescriptor *self,
                                                                 pectin::IOByteCount offset,
                                                                 pectin::IOByteCount *length,
                                                                 pectin::IOOptionBits options);

/* BSD Networking KPI (ifnet, ether, mbuf, bpf) */
uint32_t kpi_kauth_getuid(void);
pectin::errno_t kpi_ifnet_release(pectin::ifnet_t interface);
pectin::errno_t kpi_ifnet_allocate(const pectin::ifnet_init_params *init, pectin::ifnet_t *interface);
pectin::errno_t kpi_ifnet_allocate_extended(const pectin::ifnet_init_eparams *init, pectin::ifnet_t *interface);
void kpi_ifnet_start(pectin::ifnet_t interface);
pectin::errno_t kpi_ifnet_dequeue(pectin::ifnet_t interface, pectin::mbuf_t *packet);
pectin::errno_t kpi_ifnet_attach(pectin::ifnet_t interface, const pectin::sockaddr_dl *ll_addr);
pectin::errno_t kpi_ifnet_input_extended(pectin::ifnet_t interface, pectin::mbuf_t first_packet,
                                        pectin::mbuf_t last_packet,
                                        const pectin::ifnet_stat_increment_param *stats);
void *kpi_ifnet_softc(pectin::ifnet_t interface);
uint16_t kpi_ifnet_flags(pectin::ifnet_t interface);
pectin::errno_t kpi_ifnet_set_flags(pectin::ifnet_t interface, uint16_t new_flags, uint16_t mask);
pectin::errno_t kpi_ifnet_set_eflags(pectin::ifnet_t interface, uint32_t new_flags, uint32_t mask);
pectin::errno_t kpi_ifnet_set_wake_flags(pectin::ifnet_t interface, uint32_t properties, uint32_t mask);
pectin::errno_t kpi_ifnet_set_offload(pectin::ifnet_t interface, pectin::ifnet_offload_t offload);
pectin::errno_t kpi_ifnet_set_mtu(pectin::ifnet_t interface, uint32_t mtu);
pectin::errno_t kpi_ifnet_set_addrlen(pectin::ifnet_t interface, uint8_t addrlen);
pectin::errno_t kpi_ifnet_set_hdrlen(pectin::ifnet_t interface, uint8_t hdrlen);
pectin::errno_t kpi_ifnet_set_baudrate(pectin::ifnet_t interface, uint64_t baudrate);
pectin::errno_t kpi_ifnet_set_lladdr(pectin::ifnet_t interface, const void *lladdr, size_t lladdr_len);
pectin::errno_t kpi_ifnet_stat_increment_out(pectin::ifnet_t interface, uint64_t packets_out,
                                            uint64_t bytes_out, uint64_t errors_out);
pectin::errno_t kpi_ifnet_link_status_report(pectin::ifnet_t interface, const void *buffer, size_t buffer_len);
pectin::errno_t kpi_ifnet_event(pectin::ifnet_t interface, void *kern_event_msg);
int kpi_copyout(const void *kaddr, uint64_t udaddr, size_t len);
pectin::errno_t kpi_ether_demux(pectin::ifnet_t interface, pectin::mbuf_t packet, char *header,
                               pectin::protocol_family_t *protocol_family);
pectin::errno_t kpi_ether_frameout(pectin::ifnet_t interface, pectin::mbuf_t *packet,
                                  const pectin::sockaddr *dest, const char *dest_lladdr,
                                  const char *frame_type, uint32_t *prepend_len, uint32_t *postpend_len);
pectin::errno_t kpi_ether_add_proto(pectin::ifnet_t interface, pectin::protocol_family_t protocol_family,
                                   const void *demux_list, uint32_t demux_count);
pectin::errno_t kpi_ether_del_proto(pectin::ifnet_t interface, pectin::protocol_family_t protocol_family);
pectin::errno_t kpi_ether_check_multi(pectin::ifnet_t interface, const pectin::sockaddr *multicast);
pectin::errno_t kpi_ether_ioctl(pectin::ifnet_t interface, uint32_t command, void *data);
pectin::errno_t kpi_mbuf_allocpacket(pectin::mbuf_how_t how, size_t packetlen,
                                    unsigned int *maxchunks, pectin::mbuf_t *mbuf);
void kpi_mbuf_freem(pectin::mbuf_t mbuf);
void *kpi_mbuf_data(pectin::mbuf_t mbuf);
size_t kpi_mbuf_len(const pectin::mbuf_t mbuf);
void kpi_mbuf_setlen(pectin::mbuf_t mbuf, size_t len);
pectin::errno_t kpi_mbuf_setdata(pectin::mbuf_t mbuf, void *data, size_t len);
pectin::addr64_t kpi_mbuf_data_to_physical(void *ptr);
pectin::mbuf_t kpi_mbuf_next(const pectin::mbuf_t mbuf);
pectin::errno_t kpi_mbuf_setnext(pectin::mbuf_t mbuf, pectin::mbuf_t next);
pectin::errno_t kpi_mbuf_setflags_mask(pectin::mbuf_t mbuf, uint32_t flags, uint32_t mask);
pectin::errno_t kpi_mbuf_setnextpkt(pectin::mbuf_t mbuf, pectin::mbuf_t next);
size_t kpi_mbuf_pkthdr_len(const pectin::mbuf_t mbuf);
void kpi_mbuf_pkthdr_setlen(pectin::mbuf_t mbuf, size_t len);
pectin::errno_t kpi_mbuf_pkthdr_setrcvif(pectin::mbuf_t mbuf, pectin::ifnet_t ifp);
void kpi_mbuf_pkthdr_setheader(pectin::mbuf_t mbuf, void *header);
pectin::errno_t kpi_mbuf_set_csum_performed(pectin::mbuf_t mbuf,
                                           pectin::mbuf_csum_performed_flags_t flags, uint32_t value);
pectin::errno_t kpi_mbuf_copydata(const pectin::mbuf_t mbuf, size_t offset, size_t length, void *out_data);
void kpi_bpfattach(pectin::ifnet_t ifp, uint32_t dlt, uint32_t hdrlen);
void kpi_bpf_tap_in(pectin::ifnet_t ifp, uint32_t dlt, pectin::mbuf_t packet, void *header, size_t header_len);
void kpi_bpf_tap_out(pectin::ifnet_t ifp, uint32_t dlt, pectin::mbuf_t packet, void *header, size_t header_len);

/* OSString and OSNumber */
pectin::OSObject *kpi_OSString_withCString(const char *cstr);
pectin::OSObject *kpi_OSNumber_withNumber(uint64_t value, uint32_t num_bits);

/* Base vtable symbols & gMetaClass singletons */
extern const uint64_t kpi_vtable_OSMetaClass[];
extern const uint64_t kpi_vtable_IOService[];
extern const uint64_t kpi_vtable_IOBlockStorageDevice[];
extern const uint64_t kpi_vtable_IOUserClient[];
extern const uint64_t kpi_vtable_IOAccelerator[];
extern const uint64_t kpi_vtable_IOGPU[];
extern const uint64_t kpi_vtable_IOMobileFramebuffer[];
extern const uint64_t kpi_vtable_IOMobileFramebufferLegacy[];
extern const uint64_t kpi_vtable_IOEthernetInterface[];
extern const uint64_t kpi_vtable_IORTC[];
extern const uint64_t kpi_vtable_IONVRAMController[];
extern const uint64_t kpi_vtable_IOPolledInterface[];
extern const pectin::OSMetaClass kpi_gMetaClass_IOService;
extern const pectin::OSMetaClass kpi_gMetaClass_IOBlockStorageDevice;
extern const pectin::OSMetaClass kpi_gMetaClass_IOUserClient;
extern const pectin::OSMetaClass kpi_gMetaClass_IOAccelerator;
extern const pectin::OSMetaClass kpi_gMetaClass_IOGPU;
extern const pectin::OSMetaClass kpi_gMetaClass_IOBootFramebuffer;
extern const pectin::OSMetaClass kpi_gMetaClass_IOMobileFramebuffer;
extern const pectin::OSMetaClass kpi_gMetaClass_IOMobileFramebufferLegacy;
extern const pectin::OSMetaClass kpi_gMetaClass_IOEthernetInterface;
extern const pectin::OSMetaClass kpi_gMetaClass_IORTC;
extern const pectin::OSMetaClass kpi_gMetaClass_IONVRAMController;
extern const pectin::OSMetaClass kpi_gMetaClass_IOPolledInterface;

/* Registry planes and USB camera interfaces */
const pectin::IORegistryPlane *kpi_IORegistryEntry_getPlane(const char *name);
bool kpi_IORegistryEntry_attachToParent(void *self, void *parent, const pectin::IORegistryPlane *plane);
extern const pectin::OSMetaClass kpi_gMetaClass_AppleUSBHostController;
extern const pectin::OSMetaClass kpi_gMetaClass_IOUSBHostDevice;
extern const pectin::OSMetaClass kpi_gMetaClass_AppleSDXC;
extern const pectin::OSMetaClass kpi_gMetaClass_AppleSDXCSlot;
extern const pectin::OSMetaClass kpi_gMetaClass_IOPCIDevice;
extern const pectin::OSMetaClass kpi_gMetaClass_AppleSMC;

/* IORegistryEntry::fromPath (System Information: IODeviceTree:/chosen DRAM/firmware facts).
 * Returns a retained entry or nullptr. */
pectin::IOService *kpi_IORegistryEntry_fromPath(const char *path, const pectin::IORegistryPlane *plane,
                                               char *residual_path, int *residual_length, void *from_entry);

/* Per-process kern.hv_vmm_present and the Bluetooth CYW43455 UART (IORS232SerialStreamSync) */
int kpi_sysctl_handle_int(void *oidp, void *arg1, int arg2, void *req);
void kpi_proc_selfname(char *buf, int size);
const void *kpi_kauth_cred_get();
uint32_t kpi_kauth_cred_getuid(const void *cred);
bool kpi_PE_get_default(const char *property_name, void *property_ptr, unsigned int max_property);
void kpi_IORS232SerialStreamSync_ctor(void *self, const pectin::OSMetaClass *mc);
extern const uint64_t kpi_vtable_IORS232SerialStreamSync[];
extern const pectin::OSMetaClass kpi_gMetaClass_IORS232SerialStreamSync;

/* OSCollection & IOAVFamily KPIs (DisplayAttributes / TimingElements / ColorElements) */
pectin::OSDictionary *kpi_OSDictionary_withCapacity(uint32_t capacity);
bool kpi_OSDictionary_setObject(pectin::OSDictionary *self, const char *key, const pectin::OSObject *obj);
pectin::OSObject *kpi_OSDictionary_getObject(const pectin::OSDictionary *self, const char *key);
pectin::OSArray *kpi_OSArray_withCapacity(uint32_t capacity);
bool kpi_OSArray_setObject(pectin::OSArray *self, const pectin::OSObject *obj);
pectin::OSObject *kpi_OSBoolean_withBoolean(bool value);
pectin::IOAVVideoTimingElement *kpi_IOAVVideoTimingElement_withData(
    const pectin::IOAVVideoTimingData *data, uint32_t standard_type, uint32_t timing_standard);
void kpi_IOAVVideoTimingElement_setIsPreferred(pectin::IOAVVideoTimingElement *self, bool preferred);
void kpi_IOAVVideoTimingElement_setColorElements(pectin::IOAVVideoTimingElement *self, pectin::OSArray *elements);
pectin::IOAVVideoColorElement *kpi_IOAVVideoColorElement_withCapabilities(
    uint32_t standard_type, uint32_t depth, uint32_t pixel_encoding, uint32_t dynamic_range,
    uint32_t eotf, uint32_t colorimetry, bool supports_dsc, const pectin::OSDictionary *chromaticity,
    const pectin::OSDictionary *white_point, const pectin::OSDictionary *display_luminance,
    const pectin::OSSet *hdr_static_metadata);
extern const pectin::OSMetaClass kpi_gMetaClass_IOAVVideoTimingElement;
extern const pectin::OSMetaClass kpi_gMetaClass_IOAVVideoColorElement;

}  // extern "C"
