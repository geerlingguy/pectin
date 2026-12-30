#pragma once
extern "C" {
#include "hevcfe.h"
}
#include "isp.hpp"
// The one owner of the HEVC decoder, its interrupt and IOMMU2, which the camera
// processor shares. Nothing here is reachable from a client. The service calls
// everything except usable() on threads that may sleep: one run() and one
// convert() at a time, together only for the same space, and isolate() alone.
namespace pectin::hevc {
inline constexpr uint32_t host_page=16384, leaf=4096, guard=65536;
inline constexpr uint32_t table_count=256;      // second level tables, 4 MiB each
inline constexpr uint64_t space_limit=uint64_t(table_count)<<22;
inline constexpr uint32_t pte_valid=1u<<28, pte_write=1u<<29;

// Address space of one session. Tables and everything they name belong to it.
struct Space {
    uint32_t count;             // first level entries in use
    uint32_t l1[table_count];
    // True from just before the decoder can see the tables until a checked
    // flush has removed them. Memory of a reachable space is never freed.
    bool reachable;
};
enum class Ran : uint32_t {
    done,       // reconstruction interrupt seen, all state as expected
    refused,    // nothing new was started, the decoder is idle and fine
    stream,     // entropy stage stopped early with its normal interrupt
    dead        // anything else. Permanent until reboot
};
struct Took { uint32_t entropy,rebuild,total,status; };  // microseconds
namespace engine {
[[nodiscard]] bool usable() noexcept;       // not dead, board and boot arguments fit
[[nodiscard]] bool suitable() noexcept;     // the board this was proven on
[[nodiscard]] bool healthy() noexcept;      // cool enough
[[nodiscard]] bool start() noexcept;        // once per boot, then just usable()
[[nodiscard]] bool isolate(Space &) noexcept;
// Converts one picture. The caller has just mapped the output and unmaps it with
// forget(), after which the camera processor can no longer reach it.
[[nodiscard]] Ran convert(Space &,const isp::Job &,uint32_t &us) noexcept;
[[nodiscard]] bool forget(Space &) noexcept;
[[nodiscard]] Ran run(Space &,const hfe_write (&one)[HFE_PHASE1_WRITES],
                      const hfe_write (&two)[HFE_PHASE2_WRITES],uint32_t commands,Took &) noexcept;
uint32_t reason() noexcept;                 // line number of the first failure
}
}
