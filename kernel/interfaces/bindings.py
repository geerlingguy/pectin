"""Validate the 26B131 driver ABI and emit linker and C++ declarations."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import struct
import subprocess

PROFILE = json.loads(Path(__file__).with_name("26B131.json").read_text())
VIRT_BASE = 0xfffffe0007004000

# Required kernel KPI symbols exported to C++20 pi5_kext via linker PROVIDE().
# Tuple: (linker_symbol_name, mach_o_symbol_name)
REQUIRED_KPIS: list[tuple[str, str]] = [
    ("kpi_IOLog", "_IOLog"),
    ("kpi_IODelay", "_IODelay"),
    ("kpi_IOSleep", "_IOSleep"),
    ("kpi_kernel_sysctlbyname", "_kernel_sysctlbyname"),
    ("kpi_sysctl_register_oid", "_sysctl_register_oid"),
    ("kpi_sysctl_handle_quad", "_sysctl_handle_quad"),
    ("kpi_sysctl_handle_opaque", "_sysctl_handle_opaque"),
    ("kpi_sysctl_unregister_oid", "_sysctl_unregister_oid"),
    ("kpi_mach_absolute_time", "_mach_absolute_time"),
    ("kpi_sysctl__kern_children", "_sysctl__kern_children"),
    ("kpi_ml_io_map", "_ml_io_map"),
    ("kpi_IOMallocData", "_IOMallocData"),
    ("kpi_IOFreeData", "_IOFreeData"),
    ("kpi_IOLockAlloc", "_IOLockAlloc"),
    ("kpi_IOLockLock", "_IOLockLock"),
    ("kpi_IOLockUnlock", "_IOLockUnlock"),
    ("kpi_IOLockFree", "_IOLockFree"),
    ("kpi_IOLockSleep", "_IOLockSleep"),
    ("kpi_IOLockSleepDeadline", "_IOLockSleepDeadline"),
    ("kpi_IOLockWakeup", "_IOLockWakeup"),
    ("kpi_IOSimpleLockAlloc", "_IOSimpleLockAlloc"),
    ("kpi_IOSimpleLockFree", "_IOSimpleLockFree"),
    ("kpi_IOSimpleLockLock", "_IOSimpleLockLock"),
    ("kpi_IOSimpleLockUnlock", "_IOSimpleLockUnlock"),
    ("kpi_IORecursiveLockLock", "_IORecursiveLockLock"),
    ("kpi_IORecursiveLockUnlock", "_IORecursiveLockUnlock"),
    ("kpi_ml_set_interrupts_enabled", "_ml_set_interrupts_enabled"),
    ("kpi_assert_wait_deadline", "_assert_wait_deadline"),
    ("kpi_thread_block", "_thread_block"),
    ("kpi_thread_wakeup_prim", "_thread_wakeup_prim"),
    ("kpi_IOService_registerInterrupt", "__ZN9IOService17registerInterruptEiP8OSObjectPFvS1_PvPS_iES2_"),
    ("kpi_IOService_enableInterrupt", "__ZN9IOService15enableInterruptEi"),
    ("kpi_IOService_disableInterrupt", "__ZN9IOService16disableInterruptEi"),
    ("kpi_IOService_unregisterInterrupt", "__ZN9IOService19unregisterInterruptEi"),
    ("kpi_PE_parse_boot_argn", "_PE_parse_boot_argn"),
    ("kpi_clock_get_uptime", "_clock_get_uptime"),
    ("kpi_absolutetime_to_nanoseconds", "_absolutetime_to_nanoseconds"),
    ("kpi_nanoseconds_to_absolutetime", "_nanoseconds_to_absolutetime"),
    ("kpi_IOCreateThread", "_IOCreateThread"),
    # per-CPU idle accounting (PROCESSOR_CPU_LOAD_INFO) for the ARM governor
    ("kpi_processor_info", "_processor_info"),
    ("kpi_cpu_to_processor", "_cpu_to_processor"),
    ("kpi_ml_get_cpu_count", "_ml_get_cpu_count"),
    ("kpi_hz", "_hz"),
    ("kpi_IOFindBSDRoot", "_IOFindBSDRoot"),
    ("kpi_PE_halt_restart", "_PE_halt_restart"),
    ("kpi_panic", "_panic"),
    ("kpi_IOPMRootDomainGetWillShutdown", "_IOPMRootDomainGetWillShutdown"),
    ("kpi_vfs_shutdown_in_progress", "_vfs_shutdown_in_progress"),
    ("kpi_vfs_shutdown_finished", "_vfs_shutdown_finished"),
    ("kpi_vfs_last_completion_time", "_vfs_last_completion_time"),
    ("kpi_OSKextLoadKextWithIdentifier", "_OSKextLoadKextWithIdentifier"),
    # OSMetaClass & OSObject (raw preModLoad/postModLoad wrapped in iokit.cpp with sKextLock)
    ("kpi_OSMetaClass_preModLoad_raw", "__ZN11OSMetaClass10preModLoadEPKc"),
    ("kpi_OSMetaClass_postModLoad_raw", "__ZN11OSMetaClass11postModLoadEPv"),
    ("kpi_OSMetaClass_ctor", "__ZN11OSMetaClassC2EPKcPKS_j"),
    ("kpi_OSMetaClass_instanceConstructed", "__ZNK11OSMetaClass19instanceConstructedEv"),
    ("kpi_OSObject_retain", "__ZNK8OSObject6retainEv"),
    ("kpi_OSObject_release", "__ZNK8OSObject7releaseEv"),
    ("kpi_OSData_withBytes", "__ZN6OSData9withBytesEPKvj"),
    ("kpi_OSData_getBytesNoCopy", "__ZNK6OSData14getBytesNoCopyEv"),
    ("kpi_OSData_getLength", "__ZNK6OSData9getLengthEv"),
    # IORegistryEntry & IOService
    ("kpi_IOService_getResourceService", "__ZN9IOService18getResourceServiceEv"),
    ("kpi_IOService_getPlatform", "__ZN9IOService11getPlatformEv"),
    ("kpi_IOService_serviceMatching", "__ZN9IOService15serviceMatchingEPKcP12OSDictionary"),
    ("kpi_IOService_copyMatchingService", "__ZN9IOService19copyMatchingServiceEP12OSDictionary"),
    ("kpi_IOPlatformExpert_getConsoleInfo", "__ZN16IOPlatformExpert14getConsoleInfoEP8PE_Video"),
    ("kpi_IOPlatformExpert_setConsoleInfo", "__ZN16IOPlatformExpert14setConsoleInfoEP8PE_Videoj"),
    ("kpi_IOBootFramebuffer_alloc", "__ZNK17IOBootFramebuffer9MetaClass5allocEv"),
    ("kpi_IOBootFramebuffer_probe", "__ZN17IOBootFramebuffer5probeEP9IOServicePi"),
    ("kpi_IOService_ctor", "__ZN9IOServiceC2EPK11OSMetaClass"),
    ("kpi_IOService_alloc", "__ZNK9IOService9MetaClass5allocEv"),
    ("kpi_IOStateReporter_with", "__ZN15IOStateReporter4withEP9IOServicetiy"),
    ("kpi_IOStateReporter_setChannelState", "__ZN15IOStateReporter15setChannelStateEyy"),
    ("kpi_IOSimpleReporter_with", "__ZN16IOSimpleReporter4withEP9IOServicety"),
    ("kpi_IOSimpleReporter_setValue", "__ZN16IOSimpleReporter8setValueEyx"),
    ("kpi_IOReporter_addChannel", "__ZN10IOReporter10addChannelEyPKc"),
    ("kpi_IOReporter_configureReport", "__ZN10IOReporter15configureReportEP19IOReportChannelListjPvS2_"),
    ("kpi_IOReporter_updateReport", "__ZN10IOReporter12updateReportEP19IOReportChannelListjPvS2_"),
    ("kpi_IOReportLegend_addReporterLegend", "__ZN14IOReportLegend17addReporterLegendEP9IOServiceP10IOReporterPKcS5_"),
    ("kpi_IOService_init", "__ZN9IOService4initEP12OSDictionary"),
    ("kpi_IOService_attach", "__ZN9IOService6attachEPS_"),
    ("kpi_IOService_start", "__ZN9IOService5startEPS_"),
    ("kpi_IOService_registerService", "__ZN9IOService15registerServiceEj"),
    ("kpi_IOService_publishResource", "__ZN9IOService15publishResourceEPKcP8OSObject"),
    ("kpi_IORTC_ctor", "__ZN5IORTCC2EPK11OSMetaClass"),
    ("kpi_IONVRAMController_ctor", "__ZN17IONVRAMControllerC2EPK11OSMetaClass"),
    ("kpi_IONVRAMController_registerService", "__ZN17IONVRAMController15registerServiceEj"),
    ("kpi_IOPolledInterface_ctor", "__ZN17IOPolledInterfaceC2EPK11OSMetaClass"),
    ("kpi_gMetaClass_IOPolledInterface", "__ZN17IOPolledInterface10gMetaClassE"),
    ("kpi_vtable_IOPolledInterface", "__ZTV17IOPolledInterface"),
    ("kpi_OSObject_init", "__ZN8OSObject4initEv"),
    ("kpi_gMetaClass_IORTC", "__ZN5IORTC10gMetaClassE"),
    ("kpi_vtable_IORTC", "__ZTV5IORTC"),
    ("kpi_gMetaClass_IONVRAMController", "__ZN17IONVRAMController10gMetaClassE"),
    ("kpi_vtable_IONVRAMController", "__ZTV17IONVRAMController"),
    ("kpi_IOService_terminate", "__ZN9IOService9terminateEj"),
    ("kpi_IORegistryEntry_setName", "__ZN15IORegistryEntry7setNameEPKcPK15IORegistryPlane"),
    ("kpi_IORegistryEntry_alloc", "__ZNK15IORegistryEntry9MetaClass5allocEv"),
    ("kpi_IORegistryEntry_init", "__ZN15IORegistryEntry4initEP12OSDictionary"),
    ("kpi_gMetaClass_IORegistryEntry", "__ZN15IORegistryEntry10gMetaClassE"),
    ("kpi_gIODTPlane", "_gIODTPlane"),
    ("kpi_IORegistryEntry_setPropStr", "__ZN15IORegistryEntry11setPropertyEPKcS1_"),
    ("kpi_IORegistryEntry_setPropU64", "__ZN15IORegistryEntry11setPropertyEPKcyj"),
    ("kpi_IORegistryEntry_setPropBool", "__ZN15IORegistryEntry11setPropertyEPKcb"),
    ("kpi_IORegistryEntry_setPropObj", "__ZN15IORegistryEntry11setPropertyEPKcP8OSObject"),
    ("kpi_IORegistryEntry_removeProperty", "__ZN15IORegistryEntry14removePropertyEPKc"),
    ("kpi_IORegistryEntry_getRegistryEntryID", "__ZN15IORegistryEntry18getRegistryEntryIDEv"),
    ("kpi_IOBSDNameMatching", "_IOBSDNameMatching"),
    ("kpi_IOBSDRegistryEntryForDeviceTree", "_IOBSDRegistryEntryForDeviceTree"),
    ("kpi_IOService_getMatchingServices", "__ZN9IOService19getMatchingServicesEP12OSDictionary"),
    ("kpi_OSCollectionIterator_getNextObject", "__ZN20OSCollectionIterator13getNextObjectEv"),
    ("kpi_OSMetaClassBase_metaCast", "__ZNK15OSMetaClassBase8metaCastEPKc"),
    ("kpi_IORegistryEntry_copyParentEntry", "__ZNK15IORegistryEntry15copyParentEntryEPK15IORegistryPlane"),
    ("kpi_IORegistryEntry_isParent", "__ZNK15IORegistryEntry8isParentEPS_PK15IORegistryPlaneb"),
    ("kpi_IORegistryEntry_copyProperty", "__ZNK15IORegistryEntry12copyPropertyEPKc"),
    ("kpi_OSString_getCStringNoCopy", "__ZNK8OSString16getCStringNoCopyEv"),
    ("kpi_gIOServicePlane", "_gIOServicePlane"),
    ("kpi_uuid_parse", "_uuid_parse"),
    # IOBlockStorageDevice
    ("kpi_IOBlockStorageDevice_ctor", "__ZN20IOBlockStorageDeviceC2EPK11OSMetaClass"),
    ("kpi_IOBlockStorageDevice_init", "__ZN20IOBlockStorageDevice4initEP12OSDictionary"),
    # IOBlockStorageDriver below a USB startup disk (startup keystore)
    ("kpi_IOStorage_read", "__ZN9IOStorage4readEP9IOServiceyP18IOMemoryDescriptorP19IOStorageAttributesPy"),
    ("kpi_IOStorage_write", "__ZN9IOStorage5writeEP9IOServiceyP18IOMemoryDescriptorP19IOStorageAttributesPy"),
    ("kpi_IOBlockStorageDriver_synchronize", "__ZN20IOBlockStorageDriver11synchronizeEP9IOServiceyyj"),
    ("kpi_IOService_isInactive", "__ZNK9IOService10isInactiveEv"),
    ("kpi_OSNumber_unsigned64BitValue", "__ZNK8OSNumber18unsigned64BitValueEv"),
    # IOUserClient, IOAccelerator, IOGPU, IOMobileFramebuffer, IOEthernetInterface
    ("kpi_IOUserClient_ctor", "__ZN12IOUserClientC2EPK11OSMetaClass"),
    ("kpi_IOUserClient_initWithTask4", "__ZN12IOUserClient12initWithTaskEP4taskPvjP12OSDictionary"),
    ("kpi_IOUserClient_clientHasPrivilege", "__ZN12IOUserClient18clientHasPrivilegeEPvPKc"),
    ("kpi_IOUserClient_setAsyncReference64", "__ZN12IOUserClient19setAsyncReference64EPyP8ipc_portyyP4task"),
    ("kpi_IOUserClient_sendAsyncResult64WithOptions", "__ZN12IOUserClient28sendAsyncResult64WithOptionsEPyiS0_jj"),
    ("kpi_ipc_port_release_send", "_ipc_port_release_send"),
    ("kpi_IOAccelerator_ctor", "__ZN13IOAcceleratorC2EPK11OSMetaClass"),
    ("kpi_IOGPU_ctor", "__ZN5IOGPUC2EPK11OSMetaClass"),
    ("kpi_IOMobileFramebuffer_ctor", "__ZN19IOMobileFramebufferC2EPK11OSMetaClass"),
    ("kpi_IOMobileFramebufferLegacy_ctor", "__ZN25IOMobileFramebufferLegacyC2EPK11OSMetaClass"),
    ("kpi_IOEthernetInterface_ctor", "__ZN19IOEthernetInterfaceC2EPK11OSMetaClass"),
    # IOSurface
    ("kpi_IOSurfaceRoot_lookupSurface", "__ZN13IOSurfaceRoot13lookupSurfaceEjP4task"),
    ("kpi_IOSurface_getMemoryDescriptor", "__ZNK9IOSurface19getMemoryDescriptorEv"),
    ("kpi_IOSurface_getWidth", "__ZNK9IOSurface8getWidthEv"),
    ("kpi_IOSurface_getHeight", "__ZNK9IOSurface9getHeightEv"),
    ("kpi_IOSurface_getBytesPerRow", "__ZNK9IOSurface14getBytesPerRowEv"),
    ("kpi_IOSurface_getBytesPerElement", "__ZNK9IOSurface18getBytesPerElementEv"),
    ("kpi_IOSurface_getPixelFormat", "__ZNK9IOSurface14getPixelFormatEv"),
    ("kpi_IOSurface_getPlaneCount", "__ZNK9IOSurface13getPlaneCountEv"),
    ("kpi_IOSurface_getPlaneOffset", "__ZNK9IOSurface14getPlaneOffsetEj"),
    ("kpi_IOSurface_getPlaneBytesPerRow", "__ZNK9IOSurface19getPlaneBytesPerRowEj"),
    ("kpi_IOSurface_increment_use_count", "__ZN9IOSurface19increment_use_countEv"),
    ("kpi_IOSurface_decrement_use_count", "__ZN9IOSurface19decrement_use_countEv"),
    ("kpi_IOSurface_getBulkAttachments", "__ZNK9IOSurface18getBulkAttachmentsEP34IOSurfaceColorAndSpatialKeysStructPm"),
    # IOMemoryDescriptor / IOBufferMemoryDescriptor / IOMemoryMap
    ("kpi_IOMemoryDescriptor_withPhysicalAddress", "__ZN18IOMemoryDescriptor19withPhysicalAddressEyyj"),
    ("kpi_IOMemoryDescriptor_map", "__ZN18IOMemoryDescriptor3mapEj"),
    ("kpi_IOUserClient_copyClientEntitlement", "__ZN12IOUserClient21copyClientEntitlementEP4taskPKc"),
    ("kpi_IOMemoryMap_getVirtualAddress", "__ZN11IOMemoryMap17getVirtualAddressEv"),
    ("kpi_IOBufferMemoryDescriptor_withOptions", "__ZN24IOBufferMemoryDescriptor11withOptionsEjmm"),
    ("kpi_IOBufferMemoryDescriptor_getBytesNoCopy", "__ZN24IOBufferMemoryDescriptor14getBytesNoCopyEv"),
    ("kpi_IOMemoryDescriptor_getDirection", "__ZNK18IOMemoryDescriptor12getDirectionEv"),
    ("kpi_IOMemoryDescriptor_getLength", "__ZNK18IOMemoryDescriptor9getLengthEv"),
    ("kpi_IOMemoryDescriptor_readBytes", "__ZN18IOMemoryDescriptor9readBytesEyPvy"),
    ("kpi_IOMemoryDescriptor_writeBytes", "__ZN18IOMemoryDescriptor10writeBytesEyPKvy"),
    ("kpi_IOGeneralMemoryDescriptor_prepare", "__ZN25IOGeneralMemoryDescriptor7prepareEj"),
    ("kpi_IOGeneralMemoryDescriptor_complete", "__ZN25IOGeneralMemoryDescriptor8completeEj"),
    ("kpi_IOGeneralMemoryDescriptor_getPhysicalSegment", "__ZN25IOGeneralMemoryDescriptor18getPhysicalSegmentEyPyj"),
    # BSD Networking KPI (ifnet, ether, mbuf, bpf) for native Gigabit en0
    ("kpi_kauth_getuid", "_kauth_getuid"),
    ("kpi_ifnet_release", "_ifnet_release"),
    ("kpi_IOExitThread", "_IOExitThread"),
    ("kpi_ifnet_allocate", "_ifnet_allocate"),
    ("kpi_ifnet_allocate_extended", "_ifnet_allocate_extended"),
    ("kpi_ifnet_start", "_ifnet_start"),
    ("kpi_ifnet_dequeue", "_ifnet_dequeue"),
    ("kpi_ifnet_attach", "_ifnet_attach"),
    ("kpi_ifnet_input_extended", "_ifnet_input_extended"),
    ("kpi_ifnet_softc", "_ifnet_softc"),
    ("kpi_ifnet_flags", "_ifnet_flags"),
    ("kpi_ifnet_set_flags", "_ifnet_set_flags"),
    ("kpi_ifnet_set_eflags", "_ifnet_set_eflags"),
    ("kpi_ifnet_set_offload", "_ifnet_set_offload"),
    ("kpi_ifnet_set_wake_flags", "_ifnet_set_wake_flags"),
    ("kpi_ifnet_set_mtu", "_ifnet_set_mtu"),
    ("kpi_ifnet_set_addrlen", "_ifnet_set_addrlen"),
    ("kpi_ifnet_set_hdrlen", "_ifnet_set_hdrlen"),
    ("kpi_ifnet_set_baudrate", "_ifnet_set_baudrate"),
    ("kpi_ifnet_set_lladdr", "_ifnet_set_lladdr"),
    ("kpi_ifnet_stat_increment_out", "_ifnet_stat_increment_out"),
    ("kpi_ifnet_link_status_report", "_ifnet_link_status_report"),
    ("kpi_ifnet_event", "_ifnet_event"),
    ("kpi_copyout", "_copyout"),
    ("kpi_ether_demux", "_ether_demux"),
    ("kpi_ether_frameout", "_ether_frameout"),
    ("kpi_ether_add_proto", "_ether_add_proto"),
    ("kpi_ether_del_proto", "_ether_del_proto"),
    ("kpi_ether_check_multi", "_ether_check_multi"),
    ("kpi_ether_ioctl", "_ether_ioctl"),
    ("kpi_mbuf_allocpacket", "_mbuf_allocpacket"),
    ("kpi_mbuf_freem", "_mbuf_freem"),
    ("kpi_mbuf_data", "_mbuf_data"),
    ("kpi_mbuf_len", "_mbuf_len"),
    ("kpi_mbuf_setlen", "_mbuf_setlen"),
    ("kpi_mbuf_setdata", "_mbuf_setdata"),
    ("kpi_mbuf_data_to_physical", "_mbuf_data_to_physical"),
    ("kpi_mbuf_next", "_mbuf_next"),
    ("kpi_mbuf_setnext", "_mbuf_setnext"),
    ("kpi_mbuf_setflags_mask", "_mbuf_setflags_mask"),
    ("kpi_mbuf_setnextpkt", "_mbuf_setnextpkt"),
    ("kpi_mbuf_pkthdr_len", "_mbuf_pkthdr_len"),
    ("kpi_mbuf_pkthdr_setlen", "_mbuf_pkthdr_setlen"),
    ("kpi_mbuf_pkthdr_setrcvif", "_mbuf_pkthdr_setrcvif"),
    ("kpi_mbuf_pkthdr_setheader", "_mbuf_pkthdr_setheader"),
    ("kpi_mbuf_set_csum_performed", "_mbuf_set_csum_performed"),
    ("kpi_mbuf_copydata", "_mbuf_copydata"),
    ("kpi_bpfattach", "_bpfattach"),
    ("kpi_bpf_tap_in", "_bpf_tap_in"),
    ("kpi_bpf_tap_out", "_bpf_tap_out"),
    # Adapted from Cam396's gen_vma2_kpi.py (MIT). See docs/apple-usb.md.
    ("kpi_IODMACommand_OutputHost64", "__ZN12IODMACommand12OutputHost64EPS_NS_9Segment64EPvj"),
    ("kpi_IODMACommand_prepare", "__ZN12IODMACommand7prepareEyybb"),
    ("kpi_IODMACommand_complete", "__ZN12IODMACommand8completeEbb"),
    ("kpi_IOMemoryDescriptor_getPhysicalAddress", "__ZN18IOMemoryDescriptor18getPhysicalAddressEv"),
    ("kpi_AppleUSBHostDMABufferMemoryDescriptor_inTaskWithOptions",
     "__ZN37AppleUSBHostDMABufferMemoryDescriptor17inTaskWithOptionsEP4taskjmmjP8IOMapper"),
    ("kpi_AppleUSBXHCIEndpoint_transferEvent",
     "__ZN20AppleUSBXHCIEndpoint13transferEventEPN15StandardUSBXHCI18StandardUSBXHCITRBEy"),
    ("kpi_IOUSBHostDevice_internalDeviceRequest",
     "__ZN15IOUSBHostDevice21internalDeviceRequestEP9IOServiceRN11StandardUSB13DeviceRequestEPvP18IOMemoryDescriptorRjP19IOUSBHostCompletionj"),
    ("kpi_AppleUSBXHCIPCI_start", "__ZN15AppleUSBXHCIPCI5startEP9IOService"),
    ("kpi_AppleUSBXHCI_interruptOccurred",
     "__ZN12AppleUSBXHCI17interruptOccurredEP22IOInterruptEventSourcei"),
    ("kpi_AppleUSBHostDMABufferMemoryDescriptor_getPhysicalSegment",
     "__ZN37AppleUSBHostDMABufferMemoryDescriptor18getPhysicalSegmentEyPyj"),
    ("kpi_AppleVirtualPlatformPCIEInterruptResolver_setDeviceInterrupts",
     "__ZN41AppleVirtualPlatformPCIEInterruptResolver19setDeviceInterruptsEP9IOServicePjj"),
    ("kpi_IOSetProcessorCacheMode", "_IOSetProcessorCacheMode"),
    ("kpi_ml_static_ptovirt", "_ml_static_ptovirt"),
    ("kpi_IOMemoryDescriptor_performOperation", "__ZN18IOMemoryDescriptor16performOperationEjyy"),
    ("kpi_kernel_task", "_kernel_task"),

    # OSString and OSNumber
    ("kpi_OSString_withCString", "__ZN8OSString11withCStringEPKc"),
    ("kpi_OSNumber_withNumber", "__ZN8OSNumber10withNumberEyj"),
    # Kernel base vtables & gMetaClass singletons
    ("kpi_vtable_OSMetaClass", "__ZTV11OSMetaClass"),
    ("kpi_vtable_IOService", "__ZTV9IOService"),
    ("kpi_vtable_IOBlockStorageDevice", "__ZTV20IOBlockStorageDevice"),
    ("kpi_vtable_IOUserClient", "__ZTV12IOUserClient"),
    ("kpi_vtable_IOAccelerator", "__ZTV13IOAccelerator"),
    ("kpi_vtable_IOGPU", "__ZTV5IOGPU"),
    ("kpi_vtable_IOMobileFramebuffer", "__ZTV19IOMobileFramebuffer"),
    ("kpi_vtable_IOMobileFramebufferLegacy", "__ZTV25IOMobileFramebufferLegacy"),
    ("kpi_vtable_IOEthernetInterface", "__ZTV19IOEthernetInterface"),
    ("kpi_gMetaClass_IOService", "__ZN9IOService10gMetaClassE"),
    ("kpi_gMetaClass_IOBlockStorageDevice", "__ZN20IOBlockStorageDevice10gMetaClassE"),
    ("kpi_gMetaClass_IOUserClient", "__ZN12IOUserClient10gMetaClassE"),
    ("kpi_gMetaClass_IOAccelerator", "__ZN13IOAccelerator10gMetaClassE"),
    ("kpi_gMetaClass_IOGPU", "__ZN5IOGPU10gMetaClassE"),
    ("kpi_gMetaClass_IOBootFramebuffer", "__ZN17IOBootFramebuffer10gMetaClassE"),
    ("kpi_gMetaClass_IOMobileFramebuffer", "__ZN19IOMobileFramebuffer10gMetaClassE"),
    ("kpi_gMetaClass_IOMobileFramebufferLegacy", "__ZN25IOMobileFramebufferLegacy10gMetaClassE"),
    ("kpi_gMetaClass_IOEthernetInterface", "__ZN19IOEthernetInterface10gMetaClassE"),
    # Registry planes and USB camera interfaces
    ("kpi_IORegistryEntry_getPlane", "__ZN15IORegistryEntry8getPlaneEPKc"),
    ("kpi_IORegistryEntry_attachToParent", "__ZN15IORegistryEntry14attachToParentEPS_PK15IORegistryPlane"),
    ("kpi_gMetaClass_AppleUSBHostController", "__ZN22AppleUSBHostController10gMetaClassE"),
    ("kpi_gMetaClass_IOUSBHostDevice", "__ZN15IOUSBHostDevice10gMetaClassE"),
    # AppleSDXC / AppleSDXCSlot metaClasses (System Information -> Hardware -> Card Reader)
    ("kpi_gMetaClass_AppleSDXC", "__ZN9AppleSDXC10gMetaClassE"),
    ("kpi_gMetaClass_AppleSDXCSlot", "__ZN13AppleSDXCSlot10gMetaClassE"),
    # IOPCIDevice metaClass (System Information -> Ethernet & PCI for RP1 PCIe2)
    ("kpi_gMetaClass_IOPCIDevice", "__ZN11IOPCIDevice10gMetaClassE"),
    # AppleSMC metaClass (native hardware telemetry for iStat Menus, Stats, TG Pro, Macs Fan Control)
    ("kpi_gMetaClass_AppleSMC", "__ZN8AppleSMC10gMetaClassE"),
    # IORegistryEntry::fromPath (System Information: IODeviceTree:/chosen DRAM/firmware facts)
    ("kpi_IORegistryEntry_fromPath", "__ZN15IORegistryEntry8fromPathEPKcPK15IORegistryPlanePcPiPS_"),
    # OSCollection & IOAVFamily KPIs (DisplayAttributes / TimingElements / ColorElements)
    ("kpi_OSDictionary_withCapacity", "__ZN12OSDictionary12withCapacityEj"),
    ("kpi_OSDictionary_setObject", "__ZN12OSDictionary9setObjectEPKcPK15OSMetaClassBase"),
    ("kpi_OSDictionary_getObject", "__ZNK12OSDictionary9getObjectEPKc"),
    ("kpi_OSArray_withCapacity", "__ZN7OSArray12withCapacityEj"),
    ("kpi_OSArray_setObject", "__ZN7OSArray9setObjectEPK15OSMetaClassBase"),
    ("kpi_OSBoolean_withBoolean", "__ZN9OSBoolean11withBooleanEb"),
    ("kpi_IOAVVideoTimingElement_withData",
     "__ZN22IOAVVideoTimingElement8withDataEPK19IOAVVideoTimingData16IOAVStandardType23IOAVVideoTimingStandard"),
    ("kpi_IOAVVideoTimingElement_setIsPreferred", "__ZN22IOAVVideoTimingElement14setIsPreferredEb"),
    ("kpi_IOAVVideoTimingElement_setColorElements", "__ZN22IOAVVideoTimingElement16setColorElementsEP7OSArray"),
    ("kpi_IOAVVideoColorElement_withCapabilities",
     "__ZN21IOAVVideoColorElement16withCapabilitiesE16IOAVStandardTypej22IOAVVideoPixelEncoding26IOAVVideoColorDynamicRange18IOAVVideoColorEOTF20IOAVVideoColorimetrybPK12OSDictionaryS7_S7_PK5OSSet"),
    ("kpi_gMetaClass_IOAVVideoTimingElement", "__ZN22IOAVVideoTimingElement10gMetaClassE"),
    ("kpi_gMetaClass_IOAVVideoColorElement", "__ZN21IOAVVideoColorElement10gMetaClassE"),
    # Per-process kern.hv_vmm_present and the Bluetooth CYW43455 UART (IORS232SerialStreamSync)
    ("kpi_sysctl_handle_int", "_sysctl_handle_int"),
    ("kpi_proc_selfname", "_proc_selfname"),
    ("kpi_kauth_cred_get", "_kauth_cred_get"),
    ("kpi_kauth_cred_getuid", "_kauth_cred_getuid"),
    ("kpi_PE_get_default", "_PE_get_default"),
    ("kpi_IORS232SerialStreamSync_ctor", "__ZN23IORS232SerialStreamSyncC2EPK11OSMetaClass"),
    ("kpi_vtable_IORS232SerialStreamSync", "__ZTV23IORS232SerialStreamSync"),
    ("kpi_gMetaClass_IORS232SerialStreamSync", "__ZN23IORS232SerialStreamSync10gMetaClassE"),
    # Native HDMI output through IOAudioFamily.
    ("kpi_OSMetaClass_getClassSize", "__ZNK11OSMetaClass12getClassSizeEv"),
    ("kpi_IOService_detach", "__ZN9IOService6detachEPS_"),
    ("kpi_mach_absolute_time", "_mach_absolute_time"),
    ("kpi_vtable_IOAudioDevice", "__ZTV13IOAudioDevice"),
    ("kpi_vtable_IOAudioEngine", "__ZTV13IOAudioEngine"),
    ("kpi_gMetaClass_IOAudioDevice", "__ZN13IOAudioDevice10gMetaClassE"),
    ("kpi_gMetaClass_IOAudioEngine", "__ZN13IOAudioEngine10gMetaClassE"),
    ("kpi_gMetaClass_IOAudioStream", "__ZN13IOAudioStream10gMetaClassE"),
    ("kpi_IOAudioDevice_ctor", "__ZN13IOAudioDeviceC2EPK11OSMetaClass"),
    ("kpi_IOAudioDevice_dtor", "__ZN13IOAudioDeviceD1Ev"),
    ("kpi_IOAudioDevice_start", "__ZN13IOAudioDevice5startEP9IOService"),
    ("kpi_IOAudioDevice_init", "__ZN13IOAudioDevice4initEP12OSDictionary"),
    ("kpi_IOAudioDevice_initHardware", "__ZN13IOAudioDevice12initHardwareEP9IOService"),
    ("kpi_IOAudioDevice_setDeviceName", "__ZN13IOAudioDevice13setDeviceNameEPKc"),
    ("kpi_IOAudioDevice_setManufacturerName", "__ZN13IOAudioDevice19setManufacturerNameEPKc"),
    ("kpi_IOAudioDevice_setDeviceModelName", "__ZN13IOAudioDevice18setDeviceModelNameEPKc"),
    ("kpi_IOAudioDevice_setDeviceTransportType", "__ZN13IOAudioDevice22setDeviceTransportTypeEj"),
    ("kpi_IOAudioDevice_activateAudioEngine", "__ZN13IOAudioDevice19activateAudioEngineEP13IOAudioEngine"),
    ("kpi_IOTimerEventSource_create", "__ZN18IOTimerEventSource16timerEventSourceEjP8OSObjectPFvS1_PS_E"),
    ("kpi_IOTimerEventSource_setTimeoutMS", "__ZN18IOTimerEventSource12setTimeoutMSEj"),
    ("kpi_IOTimerEventSource_cancelTimeout", "__ZN18IOTimerEventSource13cancelTimeoutEv"),
    ("kpi_IOWorkLoop_addEventSource", "__ZN10IOWorkLoop14addEventSourceEP13IOEventSource"),
    ("kpi_IOWorkLoop_removeEventSource", "__ZN10IOWorkLoop17removeEventSourceEP13IOEventSource"),
    ("kpi_IOAudioEngine_ctor", "__ZN13IOAudioEngineC2EPK11OSMetaClass"),
    ("kpi_IOAudioEngine_dtor", "__ZN13IOAudioEngineD2Ev"),
    ("kpi_IOAudioEngine_free", "__ZN13IOAudioEngine4freeEv"),
    ("kpi_IOAudioEngine_init", "__ZN13IOAudioEngine4initEP12OSDictionary"),
    ("kpi_IOAudioEngine_initHardware", "__ZN13IOAudioEngine12initHardwareEP9IOService"),
    ("kpi_IOAudioEngine_getState", "__ZN13IOAudioEngine8getStateEv"),
    ("kpi_IOAudioEngine_getWorkLoop", "__ZNK13IOAudioEngine11getWorkLoopEv"),
    ("kpi_IOAudioEngine_stop", "__ZN13IOAudioEngine4stopEP9IOService"),
    ("kpi_IOAudioEngine_startAudioEngine", "__ZN13IOAudioEngine16startAudioEngineEv"),
    ("kpi_IOAudioEngine_stopAudioEngine", "__ZN13IOAudioEngine15stopAudioEngineEv"),
    ("kpi_IOAudioEngine_incrementActiveUserClients", "__ZN13IOAudioEngine26incrementActiveUserClientsEv"),
    ("kpi_IOAudioEngine_decrementActiveUserClients", "__ZN13IOAudioEngine26decrementActiveUserClientsEv"),
    ("kpi_IOAudioEngine_startClient", "__ZN13IOAudioEngine11startClientEP23IOAudioEngineUserClient"),
    ("kpi_IOAudioEngine_setSampleRate", "__ZN13IOAudioEngine13setSampleRateEPK18_IOAudioSampleRate"),
    ("kpi_IOAudioEngine_pauseAudioEngine", "__ZN13IOAudioEngine16pauseAudioEngineEv"),
    ("kpi_IOAudioEngine_resumeAudioEngine", "__ZN13IOAudioEngine17resumeAudioEngineEv"),
    ("kpi_IOAudioEngine_beginConfigurationChange", "__ZN13IOAudioEngine24beginConfigurationChangeEv"),
    ("kpi_IOAudioEngine_completeConfigurationChange", "__ZN13IOAudioEngine27completeConfigurationChangeEv"),
    ("kpi_IOAudioEngine_addAudioStream", "__ZN13IOAudioEngine14addAudioStreamEP13IOAudioStream"),
    ("kpi_IOAudioEngine_setDescription", "__ZN13IOAudioEngine14setDescriptionEPKc"),
    ("kpi_IOAudioEngine_setSampleOffset", "__ZN13IOAudioEngine15setSampleOffsetEj"),
    ("kpi_IOAudioEngine_setNumSampleFramesPerBuffer", "__ZN13IOAudioEngine27setNumSampleFramesPerBufferEj"),
    ("kpi_IOAudioEngine_takeTimeStamp", "__ZN13IOAudioEngine13takeTimeStampEbPy"),
    ("kpi_IOAudioEngine_eraseOutputSamples", "__ZN13IOAudioEngine18eraseOutputSamplesEPKvPvjjPK20_IOAudioStreamFormatP13IOAudioStream"),
    ("kpi_IOAudioStream_alloc", "__ZNK13IOAudioStream9MetaClass5allocEv"),
    ("kpi_IOAudioStream_initWithAudioEngine", "__ZN13IOAudioStream19initWithAudioEngineEP13IOAudioEngine23_IOAudioStreamDirectionjPKcP12OSDictionary"),
    ("kpi_IOAudioStream_setSampleBuffer", "__ZN13IOAudioStream15setSampleBufferEPvj"),
    ("kpi_IOAudioStream_clearAvailableFormats", "__ZN13IOAudioStream21clearAvailableFormatsEv"),
    ("kpi_IOAudioStream_addAvailableFormat", "__ZN13IOAudioStream18addAvailableFormatEPK20_IOAudioStreamFormatPK18_IOAudioSampleRateS5_PKPFiPKvPvjjS2_PS_Ej"),
    ("kpi_IOAudioStream_setFormat", "__ZN13IOAudioStream9setFormatEPK20_IOAudioStreamFormatb"),
    ("kpi_IOAudioLevelControl_createVolumeControl", "__ZN19IOAudioLevelControl19createVolumeControlEiiiiijPKcjj"),
    ("kpi_IOAudioToggleControl_createMuteControl", "__ZN20IOAudioToggleControl17createMuteControlEbjPKcjj"),
    ("kpi_IOAudioControl_setValueChangeHandler", "__ZN14IOAudioControl21setValueChangeHandlerEPFiP8OSObjectPS_iiES1_"),
    ("kpi_IOAudioEngine_addDefaultAudioControl", "__ZN13IOAudioEngine22addDefaultAudioControlEP14IOAudioControl"),
    # Virtual USB 2.0 HS UVC 1.1 Webcam (IOUSBHostFamily dynamic bindings)
    ("kpi_IOService_PMinit", "__ZN9IOService6PMinitEv"),
    ("kpi_IOService_joinPMtree", "__ZN9IOService10joinPMtreeEPS_"),
    ("kpi_IOService_getPMRootDomain", "__ZN9IOService15getPMRootDomainEv"),
    ("kpi_IOPMrootDomain_registerPMSettingController", "__ZN14IOPMrootDomain27registerPMSettingControllerEPPK8OSSymbolPFiP8OSObjectS2_S5_mES5_mPS5_"),
    ("kpi_registerPrioritySleepWakeInterest", "_registerPrioritySleepWakeInterest"),
    ("kpi_OSSymbol_withCString", "__ZN8OSSymbol11withCStringEPKc"),
    ("kpi_IOService_registerPowerDriver", "__ZN9IOService19registerPowerDriverEPS_P14IOPMPowerStatem"),
    ("kpi_IOService_makeUsable", "__ZN9IOService10makeUsableEv"),
    ("kpi_IOService_addPowerChild", "__ZN9IOService13addPowerChildEPS_"),
    ("kpi_IOService_getProvider", "__ZNK9IOService11getProviderEv"),
    ("kpi_IOService_changePowerStateTo", "__ZN9IOService18changePowerStateToEm"),
    ("kpi_IOService_systemWillShutdown", "__ZN9IOService18systemWillShutdownEj"),
    ("kpi_vtable_AppleUSBHostController", "__ZTV22AppleUSBHostController"),
    ("kpi_vtable_AppleUSBHostPort", "__ZTV16AppleUSBHostPort"),
    ("kpi_gMetaClass_AppleUSBHostPort", "__ZN16AppleUSBHostPort10gMetaClassE"),
    ("kpi_gMetaClass_IOUSBHostPipe", "__ZN13IOUSBHostPipe10gMetaClassE"),
    ("kpi_AppleUSBHostController_ctor", "__ZN22AppleUSBHostControllerC2EPK11OSMetaClass"),
    ("kpi_AppleUSBHostController_dtor", "__ZN22AppleUSBHostControllerD2Ev"),
    ("kpi_AppleUSBHostController_init", "__ZN22AppleUSBHostController4initEP12OSDictionary"),
    ("kpi_AppleUSBHostController_attach", "__ZN22AppleUSBHostController6attachEP9IOService"),
    ("kpi_AppleUSBHostController_start", "__ZN22AppleUSBHostController5startEP9IOService"),
    ("kpi_AppleUSBHostController_registerService", "__ZN22AppleUSBHostController15registerServiceEj"),
    ("kpi_AppleUSBHostController_free", "__ZN22AppleUSBHostController4freeEv"),
    ("kpi_AppleUSBHostPort_ctor", "__ZN16AppleUSBHostPortC2EPK11OSMetaClass"),
    ("kpi_AppleUSBHostPort_dtor", "__ZN16AppleUSBHostPortD2Ev"),
    ("kpi_AppleUSBHostPort_init", "__ZN16AppleUSBHostPort4initEP12OSDictionary"),
    ("kpi_AppleUSBHostPort_start", "__ZN16AppleUSBHostPort5startEP9IOService"),
    ("kpi_AppleUSBHostPort_registerService", "__ZN16AppleUSBHostPort15registerServiceEj"),
    ("kpi_AppleUSBHostPort_free", "__ZN16AppleUSBHostPort4freeEv"),
    ("kpi_AppleUSBHostPort_signalInterrupt", "__ZN16AppleUSBHostPort15signalInterruptEj"),
    ("kpi_AppleUSBHostPort_setDeferredInterrupt", "__ZN16AppleUSBHostPort20setDeferredInterruptEb"),
    ("kpi_AppleUSBHostPort_setPowerFloor", "__ZN16AppleUSBHostPort13setPowerFloorEm"),
    ("kpi_AppleUSBHostPort_remoteWake", "__ZN16AppleUSBHostPort10remoteWakeEv"),
    ("kpi_AppleUSBHostPort_reset", "__ZN16AppleUSBHostPort5resetENS_37AppleUSBHostPortTerminateDeviceReasonE"),
    ("kpi_AppleUSBHostPort_interruptOccurred", "__ZN16AppleUSBHostPort17interruptOccurredEP22IOInterruptEventSourcei"),
    ("kpi_AppleUSBHostPort_acquireAddressLock", "__ZN16AppleUSBHostPort18acquireAddressLockEv"),
    ("kpi_AppleUSBHostPort_releaseAddressLock", "__ZN16AppleUSBHostPort18releaseAddressLockEv"),
    ("kpi_AppleUSBHostPort_createDevice", "__ZN16AppleUSBHostPort12createDeviceEj"),
    ("kpi_AppleUSBHostPort_getPortType", "__ZN16AppleUSBHostPort11getPortTypeEv"),
    ("kpi_AppleUSBRequestCompleter_completeRequestChain", "__ZN24AppleUSBRequestCompleter20completeRequestChainEP15AppleUSBRequest"),
    ("kpi_IOUSBHostDevice_withController", "__ZN15IOUSBHostDevice14withControllerEP22AppleUSBHostControllerht"),
    ("kpi_IOUSBHostDevice_getAddress", "__ZNK15IOUSBHostDevice10getAddressEv"),
    ("kpi_IOUSBHostDevice_getSpeed", "__ZNK15IOUSBHostDevice8getSpeedEv"),
    ("kpi_IOUSBHostPipe_withDescriptorsAndOwners",
     "__ZN13IOUSBHostPipe24withDescriptorsAndOwnersEPKN11StandardUSB18EndpointDescriptorEPKNS0_23ConfigurationDescriptorEP22AppleUSBHostControllerP15IOUSBHostDeviceP18IOUSBHostInterfaceht"),
    ("kpi_IOUSBHostPipe_getEndpointDescriptor",
     "__ZN13IOUSBHostPipe21getEndpointDescriptorENS_29tGetEndpointDescriptorOptionsE"),
    # USB-C host mode (drivers/usb/host)
    ("kpi_vtable_AppleUSB20HostController", "__ZTV24AppleUSB20HostController"),
    ("kpi_gMetaClass_AppleUSB20HostController", "__ZN24AppleUSB20HostController10gMetaClassE"),
    ("kpi_AppleUSB20HostController_ctor", "__ZN24AppleUSB20HostControllerC2EPK11OSMetaClass"),
    ("kpi_AppleUSB20HostController_start", "__ZN24AppleUSB20HostController5startEP9IOService"),
    ("kpi_AppleUSB20HostController_closePipeGated",
     "__ZN24AppleUSB20HostController14closePipeGatedEP13IOUSBHostPipe"),
    ("kpi_AppleUSB20HostController_lowerOnePowerStateTo", "__ZN24AppleUSB20HostController20lowerOnePowerStateToEm"),
    ("kpi_AppleUSBHostController_raiseOnePowerStateTo", "__ZN22AppleUSBHostController20raiseOnePowerStateToEm"),
    ("kpi_AppleUSBHostPort_disconnect",
     "__ZN16AppleUSBHostPort10disconnectENS_37AppleUSBHostPortTerminateDeviceReasonE"),
    ("kpi_IOFilterInterruptEventSource_signalInterrupt", "__ZN28IOFilterInterruptEventSource15signalInterruptEv"),
    ("kpi_IOWorkLoop_closeGate", "__ZN10IOWorkLoop9closeGateEv"),
    ("kpi_IOWorkLoop_openGate", "__ZN10IOWorkLoop8openGateEv"),
    ("kpi_OSBitAndAtomic", "_OSBitAndAtomic"),
    ("kpi_memcpy", "_memcpy"),
    ("kpi_IOPMPowerSource_powerSource", "__ZN15IOPMPowerSource11powerSourceEv"),
    # USB device mode (drivers/usb/device)
    ("kpi_vtable_IOUSBDeviceController", "__ZTV21IOUSBDeviceController"),
    ("kpi_gMetaClass_IOUSBDeviceController", "__ZN21IOUSBDeviceController10gMetaClassE"),
    ("kpi_IOUSBDeviceController_ctor", "__ZN21IOUSBDeviceControllerC2EPK11OSMetaClass"),
    ("kpi_IOUSBDeviceController_start", "__ZN21IOUSBDeviceController5startEP9IOService"),
    ("kpi_IOUSBDeviceController_readyForHost", "__ZN21IOUSBDeviceController12readyForHostEv"),
    ("kpi_IOUSBDeviceController_completeEndpointIO", "__ZN21IOUSBDeviceController18completeEndpointIOEP24_IOUSBDeviceIORequestTag"),
    ("kpi_IOUSBDeviceController_handleUSBReset", "__ZN21IOUSBDeviceController14handleUSBResetEv"),
    ("kpi_IOUSBDeviceController_handleUSBConnectionDone", "__ZN21IOUSBDeviceController23handleUSBConnectionDoneEv"),
    ("kpi_IOUSBDeviceController_handleUSBSoftDisconnect", "__ZN21IOUSBDeviceController23handleUSBSoftDisconnectEv"),
    ("kpi_IOUSBDeviceController_defaultPowerState", "__ZN21IOUSBDeviceController17defaultPowerStateEv"),
    ("kpi_IOUSBDeviceControlRequest_inputSetupPacket", "__ZN25IOUSBDeviceControlRequest16inputSetupPacketEPh"),
    ("kpi_IOUSBDeviceControlRequest_processSetupPacket", "__ZN25IOUSBDeviceControlRequest18processSetupPacketEv"),
    ("kpi_IOUSBDeviceControlRequest_inputDataPacket", "__ZN25IOUSBDeviceControlRequest15inputDataPacketEPhy"),
    ("kpi_IOUSBDeviceControlRequest_reset", "__ZN25IOUSBDeviceControlRequest5resetEv"),
    ("kpi_IOUSBDeviceInterface_getAlternateSettingCount", "__ZNK20IOUSBDeviceInterface24getAlternateSettingCountEv"),
    ("kpi_IOUSBDeviceInterface_getPipeCountForAlternateSetting", "__ZN20IOUSBDeviceInterface31getPipeCountForAlternateSettingEh"),
    ("kpi_IOUSBDeviceInterface_getPipeForAlternateSetting", "__ZN20IOUSBDeviceInterface26getPipeForAlternateSettingEih"),
    ("kpi_IOUSBDevicePipe_getDirection", "__ZN15IOUSBDevicePipe12getDirectionEv"),
    ("kpi_IOWorkLoop_workLoop", "__ZN10IOWorkLoop8workLoopEv"),
    ("kpi_IOFilterInterruptEventSource_create",
     "__ZN28IOFilterInterruptEventSource26filterInterruptEventSourceEP8OSObjectPFvS1_P22IOInterruptEventSourceiEPFbS1_PS_EP9IOServicei"),
    ("kpi_IOInterruptEventSource_enable", "__ZN22IOInterruptEventSource6enableEv"),
    ("kpi_IOInterruptEventSource_disable", "__ZN22IOInterruptEventSource7disableEv"),
    ("kpi_IOBufferMemoryDescriptor_inTaskWithPhysicalMask",
     "__ZN24IOBufferMemoryDescriptor22inTaskWithPhysicalMaskEP4taskjyy"),
    ("kpi_OSArray_getObject", "__ZNK7OSArray9getObjectEj"),
]


def load_symbols(kc_path: Path) -> tuple[dict[str, int], dict[int, list[str]]]:
    out = subprocess.check_output(["llvm-nm", "-n", str(kc_path)], text=True)
    syms: dict[str, int] = {}
    addr2sym: dict[int, list[str]] = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 3 and parts[0] != "U":
            try:
                addr = int(parts[0], 16)
            except ValueError:
                continue
            syms[parts[2]] = addr
            addr2sym.setdefault(addr, []).append(parts[2])
    return syms, addr2sym


def verified_image(path: Path) -> bytes:
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != PROFILE["translated_sha256"]:
        raise ValueError(f"{path}: expected the translated 26B131 image")
    return raw


def segments_of(raw):
    """Map only file-backed virtual addresses. Segment file offsets need not be linear."""
    if len(raw) < 32 or raw[:4] != b"\xcf\xfa\xed\xfe":
        raise ValueError("Expected a 64-bit Mach-O")
    count, size = struct.unpack_from("<II", raw, 16)
    cursor, end = 32, 32 + size
    if end > len(raw):
        raise ValueError("Truncated load commands")
    spans = []
    for _ in range(count):
        if cursor + 8 > end:
            raise ValueError("Missing load command")
        kind, length = struct.unpack_from("<II", raw, cursor)
        if length % 8 or length < 8 or cursor + length > end:
            raise ValueError("Invalid load command extent")
        if kind == 0x19:  # LC_SEGMENT_64
            if length < 72:
                raise ValueError("Truncated segment")
            label, va, memory, offset, stored = struct.unpack_from("<16s4Q", raw, cursor + 8)
            if offset + stored > len(raw):
                raise ValueError("Truncated segment data")
            spans.append((label.rstrip(b"\0").decode("ascii"), va, va + min(stored, memory), offset))
        cursor += length
    if cursor != end:
        raise ValueError("Unaccounted load command bytes")
    return spans


def file_offset_for(spans, address):
    return next((offset + address - start for _, start, end, offset in spans
                 if start <= address < end), None)


def vtable_slots(raw: bytes, base_addr: int, max_slots: int | None = None) -> list[int]:
    """Read the primary table after offset-to-top and RTTI, bounded by its segment.

    Each primary table used on 26B131 ends at a zero word. Callers requesting
    a prefix can stop before that word. Never cross into the next segment.
    """
    for _, start, end, offset in segments_of(raw):
        if start <= base_addr < end:
            break
    else:
        raise ValueError(f"Unmapped vtable {base_addr:#x}")
    if base_addr % 8 or base_addr + 16 > end:
        raise ValueError(f"Invalid vtable header at {base_addr:#x}")
    entries = []
    for va in range(base_addr + 16, end - 7, 8):
        if len(entries) == max_slots:
            return entries
        word, = struct.unpack_from("<Q", raw, offset + va - start)
        if not word:
            return entries
        entries.append(chained_target(word))
    if len(entries) != max_slots:
        raise ValueError(f"No terminator in segment for vtable {base_addr:#x}")
    return entries


def constants(tables):
    # The complete and deleting destructors occupy the first two ABI slots.
    values = {"kSlotDtorD1": 0, "kSlotDtorD0": 1}
    for owner, spec in tables.items():
        count = spec["count"]
        fields = [(name, index) for name, (index, _) in spec.get("methods", {}).items()]
        if any(not 0 <= index < count for _, index in fields):
            raise ValueError(f"{owner}: method outside table")
        if "constant" in spec:
            fields.append((spec["constant"], count))
        for name, value in fields:
            if name in values:
                raise ValueError(f"Duplicate constant {name}")
            values[name] = value
    return values


def check_tables(raw, symbols, tables):
    for owner, spec in tables.items():
        pointers = vtable_slots(raw, symbols[owner])
        if len(pointers) != spec["count"]:
            raise ValueError(f"{owner}: expected {spec['count']} slots, found {len(pointers)}")
        for name, (index, method) in spec.get("methods", {}).items():
            if pointers[index] != symbols[method]:
                raise ValueError(f"{owner}[{index}] ({name}) does not resolve to {method}")


def chained_target(word: int) -> int:
    # Kernel-cache chained pointers store a 30-bit image-relative target.
    return word if word >= 0xfffffe0000000000 else VIRT_BASE + (word & 0x3fffffff)


def c_string(raw, spans, address):
    offset = file_offset_for(spans, address)
    if offset is None:
        raise ValueError(f"Unmapped string {address:#x}")
    return raw[offset:raw.index(b"\0", offset)].decode("ascii")


def check_sysctls(raw, symbols, spans, sysctls):
    """Each entry is a static sysctl_oid in a kext: its name and handler must match."""
    addresses = {}
    for name, (value, oid_name, handler) in sysctls.items():
        address = int(value, 16)
        offset = file_offset_for(spans, address)
        if offset is None or offset + 80 > len(raw):
            raise ValueError(f"{name}: unmapped sysctl at {address:#x}")
        name_ptr, handler_ptr = struct.unpack_from("<QQ", raw, offset + 0x28)
        if c_string(raw, spans, chained_target(name_ptr)) != oid_name:
            raise ValueError(f"{name}: sysctl at {address:#x} is not {oid_name}")
        if chained_target(handler_ptr) != symbols[handler]:
            raise ValueError(f"{name}: sysctl at {address:#x} is not handled by {handler}")
        addresses[name] = address
    return addresses


def check_code(raw, spans, name, address):
    """Clang fills functions that must not run, such as the D1 destructor of an abstract class, with a trap."""
    offset = file_offset_for(spans, address)
    if offset is None:
        return
    first, second = struct.unpack_from("<2I", raw, offset)
    if (second if first == 0xd503245f else first) == 0xd4200020:  # bti c, brk #1
        raise ValueError(f"{name}: {address:#x} is a trap")


def link_addresses(path):
    if path is None:
        # Distinct dummy addresses keep the compile-only link useful.
        keys = [name for name, _ in REQUIRED_KPIS] + list(PROFILE["private"]) + list(PROFILE["sysctls"])
        return {key: 0xfffffe0007100000 + n * 256 for n, key in enumerate(keys)}

    raw = verified_image(path)
    symbols, _ = load_symbols(path)
    addresses = {name: symbols[export] for name, export in REQUIRED_KPIS}
    check_tables(raw, symbols, PROFILE["tables"])
    spans = segments_of(raw)
    for name, export in REQUIRED_KPIS:
        check_code(raw, spans, export, addresses[name])
    for name, (segment, value) in PROFILE["private"].items():
        address = int(value, 16)
        if not any(label == segment and begin <= address < end for label, begin, end, _ in spans):
            raise ValueError(f"{name} outside {segment}")
        addresses[name] = address
    addresses.update(check_sysctls(raw, symbols, spans, PROFILE["sysctls"]))
    return addresses


def emit(directory, image):
    slots = constants(PROFILE["tables"])
    links = link_addresses(image)
    synthetic = image is None
    mark = "PECTIN_SYNTHETIC_KPI_DO_NOT_DEPLOY" if synthetic else "Verified 26B131 driver interfaces"
    banner = f"/* {mark} */"
    script = [banner, *(f"PROVIDE({name} = {address:#018x});" for name, address in links.items())]
    header = ["#pragma once", banner, "#include <stdint.h>", "namespace pectin::kpi {",
              f"inline constexpr bool kPectinSyntheticKpiBuild = {str(synthetic).lower()};"]
    header.extend(f"inline constexpr uint32_t {key} = {val}u;" for key, val in sorted(slots.items()))
    header.append("}")
    directory.mkdir(parents=True, exist_ok=True)
    (directory / "vma2_kpi_addrs.ld").write_text("\n".join(script) + "\n")
    (directory / "vma2_kpi_slots.hpp").write_text("\n".join(header) + "\n")
    print(f"{mark}: {len(links)} bindings, {len(slots)} constants")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    source = cli.add_mutually_exclusive_group(required=True)
    source.add_argument("--kc", type=Path)
    source.add_argument("--synthetic", action="store_true", help="Compile-only stub linkage")
    cli.add_argument("--out-dir", type=Path, required=True)
    options = cli.parse_args()
    emit(options.out_dir, options.kc)
