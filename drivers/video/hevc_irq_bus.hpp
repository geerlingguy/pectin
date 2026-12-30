#pragma once
#include <stdint.h>
namespace pectin::hevc::hw::irqbus {
bool map_once() noexcept;
bool relay(uint32_t intid,bool) noexcept;
uint32_t read() noexcept;
void write(uint32_t) noexcept;
void issue(volatile uint32_t *,unsigned,uint32_t) noexcept;
uint32_t apb(volatile uint32_t *,unsigned) noexcept;
}
