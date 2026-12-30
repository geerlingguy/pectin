// SPDX-License-Identifier: MIT
// The scrambling offer to a monitor that is silent at first, as after standby. Run via run_hdmi_kms_notify.sh.
#undef NDEBUG
#include <cassert>
#include "sink_handshake.hpp"

using namespace pectin;

int main() {
    bool answers = false;
    unsigned writes = 0, pauses = 0;
    const auto write = [&](uint32_t, uint8_t, uint8_t value) { ++writes; assert(value == tmds_link::high_config); return answers; };
    const auto pause = [&](uint32_t) { ++pauses; };

    SinkHandshake sink(0);
    assert(!sink.again(write, pause).success && writes == 0); // nothing was offered yet

    assert(!sink.prepare(594'000'000, true, write, pause).success);
    assert(!sink.live(write, pause).success && !sink.completed());
    writes = pauses = 0;
    assert(!sink.again(write, pause).success && writes == 1 && pauses == 0); // one try each time
    answers = true;
    assert(sink.again(write, pause).success && sink.completed() && writes == 2);
    assert(sink.again(write, pause).success && writes == 2); // answered, so no more writes

    sink.detach();
    assert(!sink.again(write, pause).success && writes == 2); // never to another monitor
}
