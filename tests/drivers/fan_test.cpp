#include "fan_control.hpp"
#include "smc_keys.hpp"
#include <cassert>
#include <cstring>
#include <fstream>
#include <vector>

using namespace pectin::fan;
using namespace pectin::smc;

static void directory() {
    Telemetry ft{};
    const auto count = active_key_count(false,ft);
    assert(find_key_by_code(fourcc('F','N','u','m'),false,ft)->data_size == 1);
    assert(!find_key_by_code(fourcc('F','0','A','c'),false,ft));
    assert(!find_key_by_code(fourcc('F','0','m','d'),false,ft));
    assert(!find_key_by_index(count,false,ft));
    ft.active = ft.automatic = true;
    assert(active_key_count(false,ft) == count+1);
    assert(attributes(KeyKind::FanMode,ft) == 0x80);
    ft.measured = true;
    assert(active_key_count(false,ft) == count+2);
    const auto *ac = find_key_by_code(fourcc('F','0','A','c'),false,ft);
    assert(ac && ac->data_type == kTypeFlt && attributes(ac->kind,ft) == 0x84);
    ft.controllable = true;
    assert(active_key_count(false,ft) == count+3);
    const auto *mode = find_key_by_code(fourcc('F','0','m','d'),false,ft);
    assert(mode && mode->data_size == 1 && attributes(mode->kind,ft) == 0xd0);
    const auto *target = find_key_by_code(fourcc('F','0','T','g'),false,ft);
    assert(target && target->data_size == 4 && attributes(target->kind,ft) == 0xd4);
    for (auto k : {fourcc('F','0','M','n'),fourcc('F','0','M','x'),fourcc('F','0','M','d'),
                   fourcc('F','0','I','D')}) assert(!find_key_by_code(k,false,ft));
    for (unsigned i=0; i<count+3; ++i) {
        const auto *key = find_key_by_index(i,false,ft);
        assert(key && find_key_by_code(key->key,false,ft) == key);
    }
    const auto *heat = find_key_by_code(fourcc('m','T','P','L'),false,ft);
    assert(heat && heat->data_type == 0x73693332 /* si32, as on a Mac */ && heat->data_size == 4 && attributes(heat->kind,ft) == 0x85);
    const uint8_t rpm[] = {0,0xd0,0x10,0x45}, nan[] = {0,0,0xc0,0x7f}, neg[] = {0,0,0x80,0xbf};
    assert(target_rpm(rpm) == 2317 && !target_rpm(nan) && !target_rpm(neg));
}

static void controller(const Config &c) {
    Trips t{};
    unsigned previous = 0;
    for (auto step : c.steps) {
        assert(t.update(c,step.enter-1) == previous);
        assert(t.update(c,step.enter) == step.level);
        assert(t.update(c,step.enter-step.hysteresis) == step.level);
        assert(t.update(c,step.enter-step.hysteresis-1) == previous);
        previous = step.level;
    }
    assert(t.update(c,80000) == 250 && t.update(c,40000) == 0);
    assert(pwm_ticks(c.period_ns,0) == 0 && pwm_ticks(c.period_ns,255) == 2078);
    assert(pwm_ticks(c.period_ns,75) == 611 && pwm_ticks(c.period_ns,125) == 1019);
    Controller ctrl{};
    int a, b;
    auto mode = [&](void *client, unsigned m){ return ctrl.request(client,true,m,true); };
    auto target = [&](unsigned rpm){ return ctrl.request(&a,false,rpm,true); };
    assert(mode(&a,1) == Result::Unavailable);
    for (unsigned i=0; i<5; ++i) ctrl.sample(c,51000,3100);
    assert(!ctrl.state.controllable);
    for (unsigned i=0; i<5; ++i) ctrl.sample(c,62000,5400);
    assert(ctrl.state.controllable);
    ctrl.sample(c,52000,5400);
    assert(ctrl.request(&a,true,1,false) == Result::Denied);
    assert(mode(&a,2) == Result::Invalid && target(4300) == Result::Denied);
    assert(mode(&a,1) == Result::Success && mode(&b,1) == Result::Busy);
    assert(mode(&b,0) == Result::Busy && target(0) == Result::Invalid);
    assert(target(3099) == Result::Invalid && target(5401) == Result::Invalid);
    assert(target(5400) == Result::Success);
    ctrl.sample(c,51000,3100);
    assert(ctrl.state.manual && ctrl.state.duty == 125 && ctrl.state.requested_rpm == 5400);
    assert(target(5000) == Result::Success);
    ctrl.sample(c,51000,5400);
    assert(ctrl.state.duty == 100);
    for (unsigned i=0; i<3; ++i) ctrl.sample(c,51000,5400);
    assert(ctrl.state.duty == 87);
    for (unsigned i=0; i<3; ++i) ctrl.sample(c,51000,4300);
    assert(ctrl.state.duty == 94);
    for (unsigned i=0; i<4; ++i) ctrl.sample(c,51000,4950);
    assert(ctrl.state.duty == 94);
    ctrl.sample(c,70000,4800);
    assert(ctrl.state.duty == 175);
    ctrl.release(&b);
    assert(ctrl.state.manual);
    ctrl.release(&a);
    ctrl.sample(c,51000,4700);
    assert(!ctrl.state.manual && ctrl.state.duty == 75 && !ctrl.state.requested_rpm);
    assert(mode(&a,1) == Result::Success && mode(&a,0) == Result::Success);
    ctrl.sample(c,40000,0);
    for (unsigned i=0; i<6; ++i) ctrl.sample(c,40000,0);
    assert(ctrl.condition == Condition::Stopped && !ctrl.state.duty);
    ctrl.sample(c,60000,0);
    for (unsigned i=0; i<3; ++i) ctrl.sample(c,60000,0);
    assert(ctrl.condition == Condition::MissingFeedback && ctrl.state.duty == 255);
    ctrl.sample(c,62000,5000);
    assert(ctrl.state.duty == 125 && mode(&a,1) == Result::Success);
    ctrl.sample(c,0,5000);
    assert(ctrl.state.duty == 125);
    ctrl.sample(c,UINT32_MAX,5000);
    assert(ctrl.state.duty == 255 && !ctrl.state.manual && !ctrl.state.controllable);
    ctrl.sample(c,82000,UINT32_MAX);
    assert(ctrl.state.duty == 255 && !ctrl.state.measured);
    ctrl.sample(c,73000,6000);
    assert(ctrl.state.duty == 255);
    ctrl.sample(c,50000,5000);
    assert(ctrl.state.duty == 75);

    Controller cold{};
    cold.sample(c,0,UINT32_MAX);
    assert(cold.state.duty == 255 && !cold.state.controllable);
    cold.sample(c,40000,0);
    assert(!cold.state.duty);
    for (unsigned i=0; i<10; ++i) cold.sample(c,52000,0);
    assert(!cold.state.controllable && cold.condition == Condition::Unobserved);
    for (unsigned i=0; i<10; ++i) cold.sample(c,52000,i%2 ? 3000 : 3900);
    assert(!cold.range.low.duty);
    cold.sample(c,c.critical,3500);
    assert(cold.state.duty == 255 && cold.condition == Condition::Emergency);

    Controller thermal{};
    for (unsigned i=0; i<5; ++i) thermal.sample(c,50000,3000);
    for (unsigned i=0; i<5; ++i) thermal.sample(c,68000,7500);
    assert(thermal.request(&a,true,1,true) == Result::Success);
    assert(thermal.request(&a,false,3000,true) == Result::Success);
    thermal.sample(c,76000,7500);
    assert(thermal.state.duty == 250 && thermal.state.requested_rpm == 3000);
    thermal.sample(c,83000,9000);
    assert(thermal.state.duty == 255 && !thermal.state.manual && !thermal.owner);
    assert(thermal.request(&b,true,1,true) == Result::Unavailable);

    // EMA temperature smoothing: single 1-tick spike doesn't trip 60 C immediately,
    // sustained heat does, and critical/vhot bypasses smoothing immediately.
    TempFilter tf{};
    assert(tf.update(58000, c.critical) == 58000);
    assert(tf.update(61000, c.critical) < 60000);
    for (unsigned i = 0; i < 10; ++i) (void)tf.update(61000, c.critical);
    assert(tf.filtered >= 60500);
    assert(tf.update(76000, c.critical) == 76000);
    assert(tf.update(0, c.critical) == 0);

    // PWM slew-rate limiting: smooth glide between steps, instant spin-up from 0,
    // clean cutoff to 0 on spindown, and instant snap on emergency.
    SlewLimiter sl{};
    assert(sl.step(125) == 75);
    assert(sl.step(125) == 85);
    for (unsigned i = 0; i < 4; ++i) (void)sl.step(125);
    assert(sl.current == 125);
    assert(sl.step(75) == 117);
    for (unsigned i = 0; i < 8; ++i) (void)sl.step(75);
    assert(sl.current == 75);
    for (unsigned i = 0; i < 6; ++i) (void)sl.step(0);
    assert(sl.current == 0);
    assert(sl.step(255) == 255);
    assert(sl.step(75, true) == 75);
}

int main(int argc, char **argv) {
    assert(argc == 3);
    std::ifstream input(argv[1],std::ios::binary);
    std::vector<uint8_t> data(std::istreambuf_iterator<char>(input),{});
    assert(!data.empty());
    const Config c = discover({data.data(),static_cast<uint32_t>(data.size())});
    auto test = [&](const char *name){return strcmp(argv[2],name)==0;};
    if (test("unknown")) assert(c.route == Route::Unknown);
    else if (test("disabled")) assert(c.route == Route::Disabled);
    else if (test("external")) assert(c.route == Route::Other);
    else {
        assert(c.route == Route::Connector);
        if (test("invalid")) {
            assert(!c.valid);
            Controller control{};
            control.sample(c,45000,0);
            assert(control.state.duty == 255 && !control.state.controllable);
            return 0;
        }
        assert(c.valid && c.poll_ms == 1000 && c.period_ns == 41566);
        if (test("stock")) {
            assert(c.tach);
            constexpr unsigned temps[] = {50000,60000,67500,75000}, levels[] = {75,125,175,250};
            for (unsigned i=0; i<4; ++i)
                assert(c.steps[i].enter == temps[i] && c.steps[i].level == levels[i] && c.steps[i].hysteresis == 5000);
            controller(c);
            directory();
        } else if (test("custom")) {
            Trips t{};
            assert(t.update(c,53000)==0 && t.update(c,54000)==90);
            assert(t.update(c,51000)==90 && t.update(c,50999)==0 && t.update(c,75000)==255);
        } else {
            assert(test("no-tach") && !c.tach);
            Controller control{};
            for (unsigned i=0; i<10; ++i) control.sample(c,62000,6000);
            assert(!control.state.measured && !control.state.controllable && control.state.duty==125);
        }
    }
}
