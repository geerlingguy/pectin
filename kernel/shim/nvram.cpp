// Runs before the MMU. Hands macOS the NVRAM that the firmware loaded from BOOT (initramfs in config.txt),
// as iBoot does on a Mac. XNU reads its variables only from there, before any driver runs.
#include "firmware_tree.hpp"
#include "nvram_bank.hpp"

namespace {
uint64_t address(pectin::wifi::FdtValue v) {
    using pectin::wifi::load_be32;
    if (v.size==4) return load_be32(v.bytes);
    return v.size==8 ? static_cast<uint64_t>(load_be32(v.bytes))<<32 | load_be32(v.bytes+4) : 0;
}

void copy(uint8_t *to, const uint8_t *from) {
    for (uint32_t i=0; i<pectin::nvram::kBankBytes; ++i) to[i]=from ? from[i] : 0;
}
}

// proxy, banks and current are the packed properties in /chosen. They keep the empty bank without a usable file.
extern "C" bool boot_nvram(const uint8_t *tree, uintptr_t limit, uint8_t *proxy, uint8_t *banks, uint32_t *current) {
    using namespace pectin;
    const uintptr_t start=reinterpret_cast<uintptr_t>(tree);
    if (!start || (start&7) || start>=limit || limit-start<40) return false;
    const auto size=firmware::load_be32(tree+4);
    if (size>limit-start) return false;
    const firmware::Tree t(tree,size);
    const uint64_t from=address(t.get("/chosen","linux,initrd-start"));
    const uint64_t end=address(t.get("/chosen","linux,initrd-end"));
    if (!from || end>limit || end<from || end-from!=nvram::kFileBytes) return false;

    const auto *file=reinterpret_cast<const uint8_t *>(from);
    const int best=nvram::newest(file);
    if (best<0) return false;
    // XNU picks the bank to overwrite next by its header alone. Blank a torn one, or it would overwrite the good one.
    for (uint32_t i=0; i<nvram::kBanks; ++i) {
        const auto *bank=file+i*nvram::kBankBytes;
        copy(banks+i*nvram::kBankBytes, nvram::valid(bank) ? bank : nullptr);
    }
    copy(proxy,file+static_cast<uint32_t>(best)*nvram::kBankBytes);
    *current=static_cast<uint32_t>(best);
    return true;
}
