#!/usr/bin/env python3
"""Resolve the native Wi-Fi lifecycle and packet factories on 26B131."""

import argparse
import sys
from pathlib import Path

from bindings import load_symbols, verified_image, vtable_slots

BINDINGS = {
    "Controller_ctor": "__ZN17IO80211ControllerC2EPK11OSMetaClass",
    "Controller_alloc": "__ZN17IO80211ControllernwEm",
    "Controller_init": "__ZN17IO80211Controller4initEP12OSDictionary",
    "Controller_start": "__ZN17IO80211Controller5startEP9IOService",
    "Controller_stop": "__ZN17IO80211Controller4stopEP9IOService",
    "Controller_publishMedium": "__ZN19IONetworkController23publishMediumDictionaryEPK12OSDictionary",
    "Controller_setSelectedMedium": "__ZN19IONetworkController17setSelectedMediumEPK15IONetworkMedium",
    "NetworkMedium_create": "__ZN15IONetworkMedium6mediumEjyjjPKc",
    "NetworkMedium_add": "__ZN15IONetworkMedium9addMediumEP12OSDictionaryPKS_",
    "Controller_postMessageSync": "__ZN17IO80211Controller15postMessageSyncEP23IO80211SkywalkInterfacejPvmb",
    "Controller_getMonitor": "__ZN17IO80211Controller20getControllerMonitorEv",
    "Monitor_getDriverAvailable": "__ZN24IO80211ControllerMonitor18getDriverAvailableEv",
    "Controller_getCommandGate": "__ZNK17IO80211Controller21getIO80211CommandGateEv",
    "CommandGate_runAction": "__ZN18IO80211CommandGate9runActionEPFiP8OSObjectPvS2_S2_S2_ES2_S2_S2_S2_",
    "Controller_attachStation": "__ZN17IO80211Controller15attachInterfaceEP8OSObjectP9IOService",
    "Controller_detachStation": "__ZN17IO80211Controller15detachInterfaceEP8OSObjectb",
    "Controller_meta": "__ZN17IO80211Controller10gMetaClassE",
    "Controller_vtable": "__ZTV17IO80211Controller",
    "Station_ctor": "__ZN20IO80211InfraProtocolC2EPK11OSMetaClass",
    "Station_alloc": "__ZN20IO80211InfraProtocolnwEm",
    "Station_init": "__ZN21IO80211InfraInterface4initEv",
    "Station_initWithAddress": "__ZN23IO80211SkywalkInterface4initEP9IOServiceP10ether_addr",
    "Station_start": "__ZN21IO80211InfraInterface5startEP9IOService",
    "Station_stop": "__ZN21IO80211InfraInterface4stopEP9IOService",
    "Station_setRole": "__ZN23IO80211SkywalkInterface16setInterfaceRoleEj",
    "Station_register": "__ZN21IO80211InfraInterface30registerInfraEthernetInterface"
                        "EPN26IOSkywalkEthernetInterface16RegistrationInfoEPP20IOSkywalkPacketQueuej"
                        "P25IOSkywalkPacketBufferPoolS7_",
    "Station_meta": "__ZN20IO80211InfraProtocol10gMetaClassE",
    "Station_vtable": "__ZTV20IO80211InfraProtocol",
    "IOWorkLoop_workLoop": "__ZN10IOWorkLoop8workLoopEv",
    "IOWorkQueue_workQueue": "__ZN16IO80211WorkQueue9workQueueEv",
    "IOService_detach": "__ZN9IOService6detachEPS_",
    "CCPipe_withOwner": "__ZN6CCPipe21withOwnerNameCapacityEP9IOServicePKcS3_PK13CCPipeOptions",
    "CCLogPipe_start": "__ZN9CCLogPipe5startEP9IOService",
    "CCDataPipe_start": "__ZN10CCDataPipe5startEP9IOService",
    "CCLogStream_create": "__ZN11CCLogStream15withPipeAndNameEP6CCPipePKcPK15CCStreamOptions",
    "CCDataStream_create": "__ZN12CCDataStream15withPipeAndNameEP6CCPipePKcPK15CCStreamOptions",
    "CCFaultReporter_create": "__ZN15CCFaultReporter18withStreamWorkloopEP12CCDataStreamP10IOWorkLoop",
    "IO80211FaultReporter_create": "__ZN20IO80211FaultReporter15allocWithParamsEP15CCFaultReporter",
    "Ethernet_initRegistration": "__ZN26IOSkywalkEthernetInterface20initRegistrationInfoEPNS_16RegistrationInfoEjm",
    "Network_deferBSDAttach": "__ZN25IOSkywalkNetworkInterface14deferBSDAttachEb",
    "NetworkPool_create": "__ZN25IOSkywalkPacketBufferPool8withNameEPKcP8OSObjectjPKNS_11PoolOptionsE",
    "RxCompletion_create": "__ZN26IOSkywalkRxCompletionQueue8withPoolEP25IOSkywalkPacketBufferPooljjP8OSObject"
                           "PFjS3_PS_PP15IOSkywalkPacketjPvES8_j",
    "TxCompletion_create": "__ZN26IOSkywalkTxCompletionQueue8withPoolEP25IOSkywalkPacketBufferPooljjP8OSObject"
                           "PFjS3_PS_PP15IOSkywalkPacketjPvES8_j",
    "TxSubmission_create": "__ZN26IOSkywalkTxSubmissionQueue8withPoolEP25IOSkywalkPacketBufferPooljjP8OSObject"
                           "PFjS3_PS_PKP15IOSkywalkPacketjPvES9_j",
}

SLOTS = {
    "Controller": {
        "GetMeta": (7, "getMetaClass"),
        "WorkLoop": (215, "getWorkLoop"),
        "CreateWorkLoop": (312, "createWorkLoop"),
        "Mac": (362, "getHardwareAddress"),
        "Prohibit": (400, "isCommandProhibited"),
        "CreateWorkQueue": (401, "createWorkQueue"),
        "WorkQueue": (403, "getWorkQueue"),
        "CardSpecific": (409, "handleCardSpecific"),
        "DriverVersion": (414, "getDRIVER_VERSION"),
        "HardwareVersion": (415, "getHARDWARE_VERSION"),
        "Capabilities": (416, "getCARD_CAPABILITIES"),
        "GetPower": (417, "getPOWER"),
        "SetPower": (418, "setPOWER"),
        "GetCountry": (419, "getCOUNTRY_CODE"),
        "SetCountry": (420, "setCOUNTRY_CODE"),
        "DebugInfo": (421, "setGET_DEBUG_INFO"),
        "Logger": (430, "getLogger"),
        "FaultReporter": (438, "getFaultReporterFromDriver"),
    },
    "Station": {
        "GetMeta": (7, "getMetaClass"),
        "WorkLoop": (215, "getWorkLoop"),
        "Prohibit": (421, "isCommandProhibited"),
        "Logger": (429, "getLogger"),
        "RxCompletion": (442, "getRxCompQueue"),
        "TxCompletion": (443, "getTxCompQueue"),
        "TxSubmission": (444, "getTxSubQueue"),
        "TxPool": (445, "getTxPacketPool"),
        "RxPool": (446, "getRxPacketPool"),
        "TxQueueCount": (449, "getNumTxQueues"),
        "SetMacAddress": (483, "setMacAddress"),
        "Channel": (484, "getCHANNEL"),
        "Rate": (487, "getRATE"),
        "GuardInterval": (491, "getGUARD_INTERVAL"),
        "Mcs": (492, "getMCS"),
        "VhtMcs": (495, "getMCS_VHT"),
        "Streams": (523, "getNSS"),
        "OpMode": (488, "getOP_MODE"),
        "RSSI": (489, "getRSSI"),
        "SupportedChannels": (490, "getSUPPORTED_CHANNELS"),
        "HwAddr": (524, "getHW_ADDR"),
        "BssInfo": (537, "getWCL_BSS_INFO"),
        "TrafficCounters": (538, "getWCL_TRAFFIC_COUNTERS"),
        "SetKey": (562, "setCIPHER_KEY"),
        "BssBlacklist": (598, "setBSS_BLACKLIST"),
        "LeaveNetwork": (603, "setWCL_LEAVE_NETWORK"),
        "ScanAbort": (609, "setWCL_SCAN_ABORT"),
        "JoinAbort": (612, "setWCL_JOIN_ABORT"),
        "Scan": (614, "setWCL_SCAN_REQ"),
        "Associate": (615, "setWCL_ASSOCIATE"),
        "LinkUpDone": (617, "setWCL_LINK_UP_DONE"),
    },
}


def generate(kernelcache: Path, output: Path, wcl_verifier: Path) -> None:
    raw = verified_image(kernelcache)
    sys.path.insert(0, str(wcl_verifier.parent))
    from verify_wifi_native_wcl import verify

    verify(kernelcache, output / "wifi_native_wcl_addrs.ld")
    addresses, names = load_symbols(kernelcache)
    reporter = vtable_slots(raw, addresses["__ZTV20IO80211FaultReporter"], max_slots=42)
    for index, method in (
        (40, "__ZN20IO80211FaultReporter17registerCallbacksEPN15CCFaultReporter19register_callback_tEjP8OSObjectPKc"),
        (41, "__ZN20IO80211FaultReporter19unregisterCallbacksEP8OSObject"),
    ):
        if reporter[index] != addresses[method]:
            raise ValueError(f"IO80211FaultReporter slot {index}: {method} changed")
    pure = addresses["___cxa_pure_virtual"]
    header = ["#pragma once", "namespace pectin::wifi::native::abi {"]
    for kind, count, reference in (
        ("Controller", 471, "__ZTV16AppleBCMWLANCore"),
        ("Station", 684, "__ZTV28AppleBCMWLANSkywalkInterface"),
    ):
        base = vtable_slots(raw, addresses[BINDINGS[f"{kind}_vtable"]], max_slots=800)
        stock = vtable_slots(raw, addresses[reference], max_slots=800)
        if len(base) != count:
            raise ValueError(f"{kind}: vtable length changed")
        for label, (index, method) in SLOTS[kind].items():
            implementation = stock[index] if base[index] == pure else base[index]
            if not any(method in name for name in names.get(implementation, [])):
                raise ValueError(f"{kind} slot {index}: {method} changed")
            header.append(f"inline constexpr unsigned k{kind}{label} = {index};")
        header.append(f"inline constexpr unsigned k{kind}Slots = {count};")
        pure_slots = [index for index, value in enumerate(base) if value == pure]
        if kind == "Station" and pure_slots != list(range(483, 684)):
            raise ValueError("the infrastructure request-only slot range changed")
    header.append("}")
    output.joinpath("wifi_native_boot_slots.hpp").write_text("\n".join(header) + "\n")
    output.joinpath("wifi_native_boot_addrs.ld").write_text("".join(
        f"native_{name} = {addresses[symbol]:#x};\n" for name, symbol in BINDINGS.items()
    ))
    print("Native Wi-Fi controller, infrastructure station and Skywalk checked against 26B131")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kc", type=Path, required=True)
    parser.add_argument("--out-dir", type=Path, required=True)
    parser.add_argument("--wcl-verifier", type=Path, required=True)
    args = parser.parse_args()
    generate(args.kc, args.out_dir, args.wcl_verifier)
