#pragma once
#include "firmware_tree.hpp"

// Diagnostic evidence only. A matching firmware tree never authorizes MMIO or DMA.
// Reuse the bounded reader on bootdev's already copied and walked FDT. No pointer
// into the copy escapes. Root is the empty path in find_fdt_property.
namespace pectin::hevc {
using firmware::load_be32;
using firmware::cells;
using firmware::text;

struct Tree : firmware::Tree {
    using firmware::Tree::Tree;
    bool mmu(const char *node, uint32_t offset, uint32_t cache) const noexcept {
        return cache && ph(node) && enabled(node) && text(get(node,"compatible"), "brcm,bcm2712-iommu")
            && cells(get(node,"reg"), {16u,offset,0u,128u}) && cells(get(node,"#iommu-cells"), {0u})
            && cells(get(node,"cache"), {cache});
    }

    [[clang::minsize]] uint32_t observe() const noexcept {
        constexpr auto axi = "/axi", h = "/axi/codec@800000", isp = "/axi/pisp_be@880000";
        constexpr auto clk = "/soc@107c000000/firmware/clocks", gic = "/soc@107c000000/interrupt-controller@7fff9000";
        constexpr auto m = "/axi/iommu@5100", c = "/axi/iommuc@5b00";
        constexpr auto m4 = "/axi/iommu@5200", m5 = "/axi/iommu@5280";
        static constexpr uint32_t windows[] = {0,0,0,0,16,0,16,0,16,0,1,0,20,0,20,0,4,0,24,0,24,0,4,0,28,0,28,0,4,0};
        // The chip decides, not the board: its name ends the list on every model.
        static constexpr char chip[] = "\0brcm,bcm2712";
        auto model = get("", "compatible");
        if (model.size < sizeof(chip)) return 0u;
        model.bytes += model.size - sizeof(chip);
        model.size = sizeof(chip);
        if (!text(model, chip)) return 0u;
        uint32_t r = 1u;
        if (enabled("") && enabled(axi) && text(get(axi,"compatible"), "simple-bus") &&
            cells(get("","#address-cells"), {2u}) && cells(get("","#size-cells"), {2u}) &&
            cells(get(axi,"#address-cells"), {2u}) && cells(get(axi,"#size-cells"), {2u}) &&
            cells(get(axi,"ranges"), windows) && cells(get(axi,"dma-ranges"), windows)) r |= 2u;
        if (text(get(h,"compatible"), "brcm,bcm2712-hevc-dec\0raspberrypi,hevc-dec")) {
            r |= 4u;
            if (enabled(h)) r |= 8u;
        }
        if (text(get(h,"reg-names"), "hevc\0intc") &&
            cells(get(h,"reg"), {16u,0x800000u,0u,65536u,16u,0x840000u,0u,4096u})) r |= 16u;
        const auto irq = get(gic,"interrupt-controller");
        if (ph(gic) && enabled(gic) && text(get(gic,"compatible"), "arm,gic-400") && irq.bytes && !irq.size &&
            cells(get(gic,"#interrupt-cells"), {3u}) && cells(get("","interrupt-parent"), {ph(gic)}) &&
            !get(axi,"interrupt-parent").bytes && !get(axi,"interrupts-extended").bytes &&
            !get(h,"interrupt-parent").bytes && !get(h,"interrupts-extended").bytes &&
            cells(get(h,"interrupts"), {0u,98u,4u})) r |= 32u;
        if (ph(clk) && enabled(clk) && text(get(clk,"compatible"), "raspberrypi,firmware-clocks") &&
            cells(get(clk,"#clock-cells"), {1u}) && text(get(h,"clock-names"), "hevc") &&
            cells(get(h,"clocks"), {ph(clk),11u})) r |= 64u;
        const uint32_t cache = ph(c), mmu2 = ph(m);
        if (mmu(m,0x5100u,cache) && cells(get(h,"iommus"), {mmu2}) &&
            cells(get(m,"aperture-size"), {1u,0u}) && !get(m,"dma-iova-offset").bytes &&
            !get(m,"aperture-base").bytes) r |= 128u;
        if (cache && enabled(c) && text(get(c,"compatible"), "brcm,bcm2712-iommuc") &&
            cells(get(c,"reg"), {16u,0x5b00u,0u,128u}) && mmu(m4,0x5200u,cache) && mmu(m5,0x5280u,cache)) r |= 256u;
        if (mmu2 && text(get(isp,"compatible"), "raspberrypi,pispbe") && cells(get(isp,"iommus"), {mmu2})) {
            r |= 512u;
            if (enabled(isp)) r |= 1024u;
        }
        const uint32_t handles[] = {mmu2, ph(m4), ph(m5), cache, ph(clk), ph(gic)};
        bool unique = true;
        for (unsigned i = 0; i < 6; ++i) {
            if (!handles[i]) unique = false;
            for (unsigned j = 0; j < i; ++j) if (handles[i] == handles[j]) unique = false;
        }
        if (unique) r |= 2048u;
        if (get(h,"power-domains").bytes || get(axi,"power-domains").bytes) r |= 4096u;
        if (get(h,"resets").bytes || get(axi,"resets").bytes) r |= 8192u;
        if (get(h,"dma-coherent").bytes || get(axi,"dma-coherent").bytes) r |= 16384u;
        return r;
    }
};
} // namespace pectin::hevc
