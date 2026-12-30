"""26B131 Apple USB bindings and image checks.

Adapted from Cam396/ProjectMalum (MIT), copyright (c) 2026 cam396.
See docs/apple-usb.md and third_party/licenses/cam396.txt.
"""

import hashlib
import struct
from typing import NamedTuple

from ..fileset import import_slots
from ..translation.el1 import VIRT_BASE, branch
from .bindings import PROFILE

BTI_C = 0xD503245F
PACIBSP = 0xD503237F
LDR_W8_X0_104 = 0xB9406808  # first instruction of IODMACommand::complete (fActive)
STR_X1_X19_80 = 0xF9002A61  # setSpecification: fOutSeg = outSegFunc
LDR_X9_X0_80 = 0xF9402809  # prepare: reads fOutSeg
LDR_W8_X19_168 = 0xB940AA68  # resolveLegacyInterrupts: reads IOPCIDevice::space
STR_X1_X0_24 = 0xF9000C01  # AppleUSBXHCIEndpoint::initWithParameters: the controller
STR_X0_X19_56 = 0xF9001E60  # and the endpoint context
PERFORM_OPERATION = "__ZN18IOMemoryDescriptor16performOperationEjyy"
# performOperation's kIOMemoryIncoherentIOFlush/Store path: `cmp w1, #2; b.ne; dsb sy; mov w0, #0`.
PERFOP_NOOP = [0x7100083F, 0x540000A1, 0xD5033F9F, 0x52800000]
RESOLVE_LEGACY = "__ZN11IOPCIBridge23resolveLegacyInterruptsEP9IOServiceP11IOPCIDevice"
SET_DEVICE_INTERRUPTS = "__ZN41AppleVirtualPlatformPCIEInterruptResolver19setDeviceInterruptsEP9IOServicePjj"
# The resolver overwrites x0 before reading it, allowing a null receiver.
SET_DEVICE_INTERRUPTS_DIGEST = "06d921b2862162ce787c7604284e079d592397ef0e49ba72548a3b70bb714c0b"

SET_SPECIFICATION = "IODMACommand::setSpecification"  # unnamed; resolved by two callers

OUTPUT_HOST64 = "__ZN12IODMACommand12OutputHost64EPS_NS_9Segment64EPvj"
GET_PHYSICAL_ADDRESS = "__ZN18IOMemoryDescriptor18getPhysicalAddressEv"
DMA_BUFFER_IN_TASK = "__ZN37AppleUSBHostDMABufferMemoryDescriptor17inTaskWithOptionsEP4taskjmmjP8IOMapper"

XHCI = "com.apple.driver.usb.AppleUSBXHCI"
XHCI_PCI = "com.apple.driver.usb.AppleUSBXHCIPCI"
HOST_FAMILY = "com.apple.iokit.IOUSBHostFamily"


TRANSFER_EVENT = "__ZN20AppleUSBXHCIEndpoint13transferEventEPN15StandardUSBXHCI18StandardUSBXHCITRBEy"
ENDPOINT_INIT = ("__ZN20AppleUSBXHCIEndpoint18initWithParametersEP12AppleUSBXHCIP18AppleUSBXHCIDeviceP23AppleUSBXHCICommandRing"
                 "PKN11StandardUSB18EndpointDescriptorEPKNS6_23ConfigurationDescriptorE")


class BranchPatch(NamedTuple):
    target: str  # kernel symbol, or SET_SPECIFICATION
    expected: tuple[int, ...]  # accepted first instruction words
    hook: str  # kext symbol


class GotPatch(NamedTuple):
    bundle: str
    imported: str
    wrapper: str


BRANCH_PATCHES = (
    BranchPatch("__ZN24AppleVirtualPlatformPCIE12configRead32E17IOPCIAddressSpaceh", (BTI_C,),
                "pectin_apple_usb_cfg_read32"),
    BranchPatch("__ZN24AppleVirtualPlatformPCIE13configWrite32E17IOPCIAddressSpacehj", (BTI_C,),
                "pectin_apple_usb_cfg_write32"),
    BranchPatch("__ZN24AppleVirtualPlatformPCIE12configRead16E17IOPCIAddressSpaceh", (BTI_C,),
                "pectin_apple_usb_cfg_read16"),
    BranchPatch("__ZN24AppleVirtualPlatformPCIE13configWrite16E17IOPCIAddressSpaceht", (BTI_C,),
                "pectin_apple_usb_cfg_write16"),
    BranchPatch("__ZN24AppleVirtualPlatformPCIE11configRead8E17IOPCIAddressSpaceh", (BTI_C,),
                "pectin_apple_usb_cfg_read8"),
    BranchPatch("__ZN24AppleVirtualPlatformPCIE12configWrite8E17IOPCIAddressSpacehh", (BTI_C,),
                "pectin_apple_usb_cfg_write8"),
    BranchPatch("__ZN41AppleVirtualPlatformPCIEInterruptResolver19resolvePCIInterruptEP9IOServicejjPj", (BTI_C,),
                "pectin_apple_usb_resolve_irq"),
    BranchPatch(SET_SPECIFICATION, (PACIBSP,), "pectin_apple_usb_setspec_hook"),
    BranchPatch("__ZN12IODMACommand7prepareEyybb", (PACIBSP,), "pectin_apple_usb_prepare_hook"),
    BranchPatch("__ZN12IODMACommand8completeEbb", (LDR_W8_X0_104,), "pectin_apple_usb_complete_hook"),
    BranchPatch("__ZN15AppleUSBXHCIPCI5startEP9IOService", (BTI_C, PACIBSP), "pectin_apple_usb_xhcipci_start_hook"),
    BranchPatch("__ZN12AppleUSBXHCI17interruptOccurredEP22IOInterruptEventSourcei", (BTI_C, PACIBSP),
                "pectin_apple_usb_interrupt_hook"),
    BranchPatch(TRANSFER_EVENT, (BTI_C,), "pectin_apple_usb_transfer_hook"),
    # Every control request of a kernel or DriverKit driver passes through here.
    BranchPatch("__ZN15IOUSBHostDevice21internalDeviceRequestEP9IOServiceRN11StandardUSB13DeviceRequestEPv"
                "P18IOMemoryDescriptorRjP19IOUSBHostCompletionj", (BTI_C,), "pectin_apple_usb_request_hook"),
    BranchPatch(PERFORM_OPERATION, (PACIBSP,), "pectin_apple_usb_perfop_hook"),
    # AppleUSBXHCITDPool::getTD obtains TRB addresses through this virtual method.
    BranchPatch("__ZN37AppleUSBHostDMABufferMemoryDescriptor18getPhysicalSegmentEyPyj", (BTI_C,),
                "pectin_apple_usb_dmabuf_segment_hook"),
)

GOT_PATCHES = (
    GotPatch(XHCI, OUTPUT_HOST64, "pectin_apple_usb_output_host64"),
    GotPatch(XHCI, GET_PHYSICAL_ADDRESS, "pectin_apple_usb_get_physical_address"),
    GotPatch(XHCI, DMA_BUFFER_IN_TASK, "pectin_apple_usb_dma_buffer"),
    GotPatch(XHCI_PCI, GET_PHYSICAL_ADDRESS, "pectin_apple_usb_get_physical_address"),
    GotPatch(XHCI_PCI, DMA_BUFFER_IN_TASK, "pectin_apple_usb_dma_buffer"),
    GotPatch(HOST_FAMILY, OUTPUT_HOST64, "pectin_apple_usb_output_host64"),
)


DMB_ISH = 0xD5033BBF
DMB_SY = 0xD5033FBF

# RP1 is outside the inner-shareable domain. Order ring writes before
# doorbells and event reads across PCIe. Each count is specific to 26B131.
BARRIER_PATCHES = (
    ("__ZN12AppleUSBXHCI12ringDoorbellEjj", 1),
    ("__ZN12AppleUSBXHCI16primaryInterruptEP22IOInterruptEventSourcei", 1),
    ("__ZN19AppleUSBXHCIRequest4linkEP14AppleUSBXHCITD", 1),
    ("__ZN19AppleUSBXHCIRequest6unlinkEv", 1),
    ("__ZN23AppleUSBXHCIInterrupter6enableEv", 1),
    ("__ZN23AppleUSBXHCICommandRing14executeCommandERKN15StandardUSBXHCI18StandardUSBXHCITRBEjj", 2),
)


def widen_barriers(kc: bytearray, syms: dict[str, int]) -> int:
    starts = sorted(set(syms.values()))
    changed = 0
    for name, count in BARRIER_PATCHES:
        start = syms[name]
        nxt = next((a for a in starts if a > start), start + 0x1000)
        end = min(nxt, start + 0x4000)
        sites = [va for va in range(start, end, 4) if u32(kc, va) == DMB_ISH]
        if len(sites) != count:
            raise RuntimeError(f"{name}: expected {count} dmb ish, found {len(sites)}")
        for va in sites:
            struct.pack_into("<I", kc, va - VIRT_BASE, DMB_SY)
        changed += len(sites)
    return changed


def u32(kc: bytes | bytearray, va: int) -> int:
    if va & 3 or not 0 <= va - VIRT_BASE <= len(kc) - 4:
        raise ValueError(f"Unmapped instruction at {va:#x}")
    return struct.unpack_from("<I", kc, va - VIRT_BASE)[0]


def check_iodmacommand_layout(kc: bytes, set_spec: int, prepare: int) -> None:
    """Verify the fOutSeg offset used by the prepare and complete hooks."""
    spec_words = {u32(kc, set_spec + i) for i in range(0, 0x400, 4)}
    prep_words = {u32(kc, prepare + i) for i in range(0, 0x80, 4)}
    if STR_X1_X19_80 not in spec_words or LDR_X9_X0_80 not in prep_words:
        raise RuntimeError("IODMACommand::fOutSeg is not at +80 in this kernelcache")


def check_pcidevice_layout(kc: bytes, resolve_legacy: int, set_device_interrupts: int) -> None:
    """Validate IOPCIDevice::space and the interrupt resolver prologue."""
    if LDR_W8_X19_168 not in {u32(kc, resolve_legacy + i) for i in range(0, 0x80, 4)}:
        raise RuntimeError("IOPCIDevice::space is not at +168 in this kernelcache")
    start = set_device_interrupts - VIRT_BASE
    if hashlib.sha256(kc[start:start + 80]).hexdigest() != SET_DEVICE_INTERRUPTS_DIGEST:
        raise RuntimeError("Unexpected setDeviceInterrupts prologue")


def check_endpoint_layout(kc: bytes, init: int) -> None:
    """Verify the two fields of an endpoint that pectin_apple_usb_transfer reads."""
    words = {u32(kc, init + i) for i in range(0, 0x200, 4)}
    if not {STR_X1_X0_24, STR_X0_X19_56} <= words:
        raise RuntimeError("AppleUSBXHCIEndpoint has another layout in this kernelcache")


def check_perfop_noop(kc: bytes, perform_operation: int) -> None:
    """Only replace barrier-only incoherent I/O operations."""
    words = [u32(kc, perform_operation + i) for i in range(0, 0x100, 4)]
    if not any(words[i:i + len(PERFOP_NOOP)] == PERFOP_NOOP for i in range(len(words))):
        raise RuntimeError("IOMemoryDescriptor::performOperation incoherent-IO ops are no longer a bare dsb")


SET_SPEC_CALLERS = (
    "__ZN12IODMACommand21initWithSpecificationEPFbPS_NS_9Segment64EPvjEPKNS_14SegmentOptionsEjP8IOMapperS2_",
    "__ZN12IODMACommand24prepareWithSpecificationEPFbPS_NS_9Segment64EPvjEPKNS_14SegmentOptionsEjP8IOMapperyybb",
)


def first_bl_target(raw: bytes, func_va: int, max_bytes: int = 0x100) -> int | None:
    for off in range(0, max_bytes, 4):
        w = u32(raw, func_va + off)
        if (w & 0xFC000000) == 0x94000000:
            imm = w & 0x3FFFFFF
            if imm & (1 << 25):
                imm -= 1 << 26
            return func_va + off + (imm << 2)
    return None


def find_iodmacommand_set_specification(raw: bytes, syms: dict[str, int]) -> int:
    """IODMACommand::setSpecification has no symbol. Both exported SegmentOptions entry points call it
    first; require that they agree."""
    targets = {first_bl_target(raw, syms[name]) for name in SET_SPEC_CALLERS}
    if len(targets) != 1 or None in targets:
        raise RuntimeError(f"IODMACommand::setSpecification not resolved: {targets}")
    target = targets.pop()
    assert target is not None
    return target


def redirect_import(kc, slots, original, wrapper):
    """26B131 uses DYLD_CHAINED_PTR_64_KERNEL_CACHE, rebased at boot.

    The low 30 bits are relative to the selected cache. Only match the
    primary cache and leave next, authentication and diversity untouched.
    """
    target = wrapper - VIRT_BASE
    if not 0 <= target < 1 << 30 or target & 3:
        raise ValueError("Invalid USB import target")
    matches = []
    for va in slots:
        off = va - VIRT_BASE
        if off < 0 or off + 8 > len(kc) or off % 8:
            raise ValueError("Invalid USB import location")
        word, = struct.unpack_from("<Q", kc, off)
        if VIRT_BASE + (word & 0xffffffff) == original:
            matches.append(off)
    if len(matches) != 1:
        raise ValueError(f"Expected one USB import for {original:#x}, found {len(matches)}")
    struct.pack_into("<I", kc, matches[0], target)


def apply(kc: bytearray, syms: dict[str, int], kext_syms: dict[str, int]) -> None:
    """Only accept the unmodified sites in the freshly translated image."""
    spec = find_iodmacommand_set_specification(kc, syms)
    if spec != int(PROFILE["private"]["kpi_IODMACommand_setSpecification"][1], 16):
        raise ValueError("IODMACommand::setSpecification does not match the ABI profile")
    check_iodmacommand_layout(kc, spec, syms["__ZN12IODMACommand7prepareEyybb"])
    check_pcidevice_layout(kc, syms[RESOLVE_LEGACY], syms[SET_DEVICE_INTERRUPTS])
    check_endpoint_layout(kc, syms[ENDPOINT_INIT])
    check_perfop_noop(kc, syms[PERFORM_OPERATION])
    for p in BRANCH_PATCHES:
        site = spec if p.target == SET_SPECIFICATION else syms[p.target]
        hook = kext_syms[p.hook]
        cur = u32(kc, site)
        if cur not in p.expected:
            raise RuntimeError(f"unexpected instruction {cur:#010x} at {p.target} ({site:#x})")
        struct.pack_into("<I", kc, site - VIRT_BASE, branch(site, hook))

    slots = {name: import_slots(kc, name, VIRT_BASE) for name in {p.bundle for p in GOT_PATCHES}}
    for p in GOT_PATCHES:
        redirect_import(kc, slots[p.bundle], syms[p.imported], kext_syms[p.wrapper])
    barriers = widen_barriers(kc, syms)
    print(f"[pectin:apple-usb] {len(BRANCH_PATCHES)} entries, {len(GOT_PATCHES)} imports, "
          f"{barriers} barriers")
