#pragma once
#include "RP1IO.h"
#include "pins.hpp"
#include "pwm.hpp"
#include "clock.hpp"
#include "wires.hpp"
#include "spi_pins.hpp"

// Strictly check the fixed, inline ABI before any register access.
namespace pectin::header {
enum class Interface : uint8_t { gpio, i2c, spi };
constexpr bool accepts(Interface port, unsigned op) {
    if (op==RP1Inventory) return true;
    if (port==Interface::i2c) return op==RP1I2CTransfer;
    if (port==Interface::spi) return op==RP1SPITransfer;
    return op==RP1Watch || op==RP1Pulse || op==RP1Clock || op==RP1I2CPins || op==RP1SPIPins || (op>=RP1Claim && op<=RP1Edges);
}
// Anyone can look. Using the pins takes a user who is logged in on this Mac, or root.
constexpr bool permits(unsigned op, bool localUser, uint32_t uid) {
    return op==RP1Inventory || localUser || !uid;
}

constexpr bool valid(unsigned op, const RP1Request &r) {
    if (r.timeoutMs && (op!=RP1Edges || r.timeoutMs>1000)) return false;
    if (r.version != RP1Version || r.writeCount > RP1MaxBytes || r.readCount > RP1MaxBytes)
        return false;
    if (op == RP1I2CTransfer)
        return r.target >= 8 && r.target < 0x78 && (r.writeCount || r.readCount) &&
               !(r.mode | r.hz | r.direction | r.bias | r.level);
    if (op == RP1I2CPins)
        return r.target >= 8 && r.target < 0x78 && (r.writeCount || r.readCount) && wires::pair(r.sda).valid &&
               (r.hz == 100000 || r.hz == 400000) && !(r.mode | r.direction | r.bias);
    if (op == RP1SPITransfer)
        return r.target <= 1 && r.mode < 4 && r.hz && r.readCount == r.writeCount &&
               r.writeCount && !(r.direction | r.bias | r.level);
    if (op == RP1SPIPins)
        return spipins::select(r.target) && r.mode < 4 && r.hz >= spipins::minimumHz && r.hz <= spipins::maximumHz &&
               r.writeCount && r.readCount == r.writeCount && !(r.direction | r.bias | r.level);
    if (op == RP1Pulse)
        return pwm::output(r.target).valid && r.periodNs >= pwm::minimumPeriodNs && r.highNs <= r.periodNs &&
               !(r.writeCount | r.readCount | r.mode | r.direction | r.bias);
    if (op == RP1Clock)
        return clockout::output(r.target).valid && r.hz >= clockout::minimumHz && r.hz <= clockout::maximumHz &&
               !(r.writeCount | r.readCount | r.mode | r.direction | r.bias | r.level);
    if (r.writeCount || r.readCount || r.hz || r.mode || r.target>=pinCount ||
        r.direction > RP1Output || r.bias > RP1PullDown || r.level > 1) return false;
    if (op == RP1Watch) return !(r.direction | r.bias);
    if (op == RP1Claim) return r.direction == RP1Output ? !r.bias : !r.level;
    return op <= RP1Edges && !(r.direction | r.bias) && (op == RP1Write || !r.level) &&
           (op != RP1Inventory || !r.target);
}
} // namespace pectin::header
