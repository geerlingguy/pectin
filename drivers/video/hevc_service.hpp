#pragma once
#include <stdint.h>
#include "vma2_kpi.hpp"
// Selectors 32 to 36 and 38 of IOAccelV3DUserClient. The contract is hevc_uapi.h.
namespace pectin::hevc::service {
bool init() noexcept;       // once, before any client exists. Touches no hardware
pectin::IOReturn call(uintptr_t owner,pectin::task_t task,uint32_t selector,pectin::IOExternalMethodArguments &) noexcept;
// Client closed, crashed or destroyed. Returns when the hardware can no longer
// reach any of its buffers, or has given those buffers up until reboot.
// Must run before the client's buffer objects are released.
void close_owner(uintptr_t owner) noexcept;
}
