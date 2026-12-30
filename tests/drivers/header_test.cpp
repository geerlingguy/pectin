#include "requests.hpp"
#include "edge_log.hpp"
#include "line.hpp"
#include "transaction.hpp"
#include "ssi.hpp"
#include <cassert>
#include <vector>
#include <cstdio>
using namespace pectin;

struct Registers {
    uint32_t data[128]{};
    unsigned rd32(unsigned r) const { return data[r/4]; }
    void wr32(unsigned r,unsigned v) {
        if (r >= 0x3000) data[(r-0x3000)/4] &= ~v;
        else if (r >= 0x2000) data[(r-0x2000)/4] |= v;
        else data[r/4]=v & ~(1u<<28);
    }
};
struct Wire {
    bool abort=false, stuck=false;
    unsigned active=0, pending=0;
    std::vector<unsigned> commands;
    unsigned rd32(unsigned r) {
        using namespace i2c;
        switch(r) {
        case kDwIcEnable: case kDwIcEnableStatus: return active;
        case kDwIcStatus: return (stuck ? 0u : kDwStatusTfnf) | (pending ? kDwStatusRfne : 0u);
        case kDwIcTxAbrtSource: return abort ? 1u : 0u;
        case kDwIcRawIntrStat: return abort ? kDwIntrTxAbrt :
            commands.size() && (commands.back()&kDwCmdStop) ? kDwIntrStopDet : 0;
        case kDwIcDataCmd: assert(pending==1); pending--; return 44;
        default: return 0;
        }
    }
    void wr32(unsigned r, unsigned v) {
        if (r==i2c::kDwIcEnable) active=v&1;
        if (r==i2c::kDwIcDataCmd) {
            commands.push_back(v);
            if (v&i2c::kDwCmdRead) pending++;
        }
    }
};
struct Ssi {
    unsigned config=0, active=0, selected=0, width=7, frequency=0, depth=64, threshold=0, deepest=0;
    bool stuck=false, overflow=false;
    std::vector<unsigned> fifo;
    unsigned rd32(unsigned off) {
        switch(off) {
        case 0: return config;
        case 0x1c: return threshold;
        case 0x24: return stuck ? 0 : fifo.size();
        case 0x28: return 0;
        case 0x34: return overflow ? 8 : 0;
        case 0x60: { auto v=fifo.front(); fifo.erase(fifo.begin()); return v; }
        default: return 0;
        }
    }
    void wr32(unsigned off,unsigned val) {
        if (off==0) config=val&(width|0xc0);
        if (off==8) active=val;
        if (off==0x10) selected=val;
        if (off==0x14) frequency=val;
        if (off==0x1c && val<depth) threshold=val;
        if (off==0x60) {
            assert(active && selected && fifo.size()<depth);
            fifo.push_back(val);
            deepest=std::max(deepest,unsigned(fifo.size()));
        }
    }
};
int main(){
    using namespace header;
    constexpr serial::Line wire{230400,16,1,2,false};
    static_assert(wire.valid() && wire.format()==0x70 && wire.divisor()==1736);
    static_assert(serial::Line{19200,14,3,4,false}.format()==0x5e);
    static_assert(!serial::Line{0,16,1,2,false}.valid());
    static_assert(!serial::Line{94,16,1,2,false}.valid());
    static_assert(!serial::Line{230400,15,1,2,false}.valid());
    static_assert(serial::receiveEvent(0x872)==serial::pd_op(26));
    static_assert(serial::receiveEvent(0x221)==serial::pd_op(24));
    static_assert(serial::receiveEvent(0x1ff)==serial::pd_op(23));
    serial::Queue q{};
    for (unsigned i=0;i<q.capacity;++i) q.push(uint8_t(i));
    assert(q.flags()&serial::kPdSTxqFull);
    for (unsigned i=0;i<150;++i) { assert(q.pop()==i); q.push(i); }
    for (unsigned i=0;i<q.capacity;++i) assert(q.pop()==uint8_t(i+150));
    assert(q.flags()&serial::kPdSTxqEmpty);
    Bank<Registers> pins{};
    Claims claims{};
    int owner=0, other=0;
    pins.control.wr32(17*8+4,31);
    pins.pads.wr32(72,0x56);
    pins.rio.wr32(0,1<<10);
    claims.reserved=bit(14);
    assert(!claims.claim(pins,14,&owner,0,true,true));
    assert(!claims.claim(pins,28,&owner,0,true,true));
    assert(!claims.claim(pins,4,&owner,0,true,true)); // alternate function
    assert(claims.claim(pins,17,&owner,0,true,true));
    assert(claims.of(&owner)==bit(17) && !claims.of(&other) && !claims.of(nullptr));
    assert(pins.rio.rd32(0)==(bit(17)|bit(10)) && pins.rio.rd32(4)==bit(17));
    assert(!claims.claim(pins,17,&other,0,false,false));
    claims.release(pins,17,&other);
    assert(claims.used==bit(17));
    claims.release(pins,17,&owner);
    assert(pins.readable(17));
    pins.pads.wr32(72,0x16);
    assert(!pins.readable(17));
    pins.pads.wr32(72,0x56);
    assert(!claims.used && pins.rio.rd32(0)==bit(10) && !pins.rio.rd32(4));
    assert(pins.pads.rd32(72)==0x56 && pins.control.rd32(17*8+4)==31);
    assert(claims.claim(pins,17,&owner,1,false,false));
    pins.control.wr32(17*8,3u<<20);
    assert(pins.edges(17).kinds==3 && !pins.edges(17).high && (pins.pads.rd32(72)&12)==8 && claims.bias[17]==1);
    pins.control.wr32(17*8,(1u<<20)|(1u<<17));
    assert(pins.edges(17).kinds==1 && pins.edges(17).high);
    {
        static EdgeLog log{};
        assert(log.empty());
        log.add(RP1Rising,true,100);
        log.add(RP1Rising|RP1Falling,true,200); // fell and rose again
        RP1Reply out{};
        log.take(out);
        assert(out.rising==2 && out.falling==1 && out.edges==3 && out.count==3 && log.empty());
        assert(out.times[0]==(100|RP1TimeRising) && out.times[1]==200 && out.times[2]==(200|RP1TimeRising));
        for (unsigned i=0;i<300;++i) log.add(i&1 ? RP1Falling : RP1Rising,!(i&1),1000+i);
        unsigned next=1000;
        for (unsigned reply=0;!log.empty();++reply) {
            out={};
            log.take(out);
            assert(out.rising==(reply ? 0 : 150) && out.count==RP1MaxTimes);
            for (unsigned i=0;i<out.count;++i,++next) assert((out.times[i]&~RP1TimeRising)==next);
        }
        assert(next==1000+EdgeLog::size);
        // Once a time is lost, no new one may follow the old ones.
        for (unsigned i=0;i<130;++i) log.add(RP1Rising,true,2000+i);
        out={};
        log.take(out);
        log.add(RP1Rising,true,3000);
        for (next=2000+RP1MaxTimes;log.count;) {
            out={};
            log.take(out);
            for (unsigned i=0;i<out.count;++i,++next) assert((out.times[i]&~RP1TimeRising)==next);
        }
        assert(next==2000+EdgeLog::size);
        log.add(RP1Rising,true,4000);
        assert(log.count==1);
        log.clear();
        log.add(RP1Falling,false,5);
        log.clear();
        assert(log.empty());
    }
    RP1Request r{};
    assert(!valid(0,r)); r.version=1;
    assert(valid(0,r) && !valid(99,r));
    r.timeoutMs=1;
    assert(valid(RP1Edges,r) && !valid(RP1Read,r));
    r.timeoutMs=1001;
    assert(!valid(RP1Edges,r));
    r.timeoutMs=0;
    r.target=0x44; r.writeCount=1; r.readCount=4;
    assert(valid(RP1I2CTransfer,r)); r.readCount=257;
    assert(!valid(RP1I2CTransfer,r));
    r.target=0x78; r.readCount=1;
    assert(!valid(RP1I2CTransfer,r)); r.target=1; r.hz=1000000;
    assert(valid(RP1SPITransfer,r)); r.mode=4; assert(!valid(RP1SPITransfer,r));
    r={}; r.version=1; r.target=18; r.periodNs=20000000; r.highNs=1500000;
    assert(valid(RP1Pulse,r) && !valid(RP1Write,r)); r.highNs=r.periodNs+1;
    assert(!valid(RP1Pulse,r)); r.highNs=0; r.periodNs=999;
    assert(!valid(RP1Pulse,r)); r.periodNs=1000; r.target=17;
    assert(!valid(RP1Pulse,r));
    {
        pwm::Generator<Registers> pulses{};
        Registers clock{};
        unsigned waited=0;
        auto wait=[&](unsigned us){ waited+=us; };
        clock.data[0x74/4]=1u<<5;
        assert(!pulses.prepare(clock,wait)); // not mapped
        pulses.mapped=true;
        pulses.control.data[0]=4;
        assert(!pulses.prepare(clock,wait)); // already in use
        pulses.control.data[0]=0;
        assert(!pulses.run(18,20000000,1500000));
        assert(pulses.prepare(clock,wait) && waited && clock.data[0x74/4]==(0x800u|(2u<<5)) && clock.data[0x78/4]==1);
        assert(pulses.run(18,20000000,1500000) && pulses.running()==bit(18));
        assert(pulses.control.data[0x34/4]==0x101 && pulses.control.data[0x38/4]==999999 && pulses.control.data[0x40/4]==75000);
        assert((pulses.control.data[0]&15)==4);
        assert(!pulses.available(14) && pulses.available(18) && pulses.available(12) && !pulses.available(17));
        assert(!pulses.run(14,1000,0) && pulses.run(12,1000,1000));
        pulses.stop(14);
        assert(pulses.running()==(bit(18)|bit(12)));
        pulses.stop(18);
        assert(pulses.running()==bit(12) && (pulses.control.data[0]&15)==1 && pulses.run(14,1000,0));
        static_assert(pwm::output(19).channel==3 && pwm::output(19).function==3 && !pwm::output(16).valid);
    }
    r={}; r.version=1; r.target=4; r.hz=1000000;
    assert(valid(RP1Clock,r) && accepts(Interface::gpio,RP1Clock) && !accepts(Interface::spi,RP1Clock)); r.hz=999;
    assert(!valid(RP1Clock,r)); r.hz=25000001;
    assert(!valid(RP1Clock,r)); r.hz=25000000; r.target=17;
    assert(!valid(RP1Clock,r));
    {
        clockout::Generator outputs{};
        Registers clock{};
        clock.data[0x184/4]=0x800;
        assert(!outputs.run(clock,5,1000000)); // already in use
        clock.data[0x184/4]=1u<<5;
        assert(outputs.run(clock,4,1000000) && outputs.run(clock,18,12288000) && outputs.running()==(bit(4)|bit(18)));
        assert(clock.data[0x174/4]==0x800 && clock.data[0x178/4]==50 && !clock.data[0x17c/4]);
        assert(clock.data[0x184/4]==(0x800u|(12u<<5)) && clock.data[0x188/4]==4 && clock.data[0]==3);
        assert(!outputs.available(clock,20) && outputs.available(clock,4) && !outputs.available(clock,17));
        assert(!outputs.run(clock,20,1000) && !outputs.run(clock,21,1000) && outputs.run(clock,6,1000) && clock.data[0x198/4]==50000);
        outputs.stop(clock,20);
        outputs.stop(clock,4);
        assert(outputs.running()==(bit(18)|bit(6)) && clock.data[0]==6 && !(clock.data[0x174/4]&0x800) && outputs.run(clock,20,25000000));
        static_assert(clockout::rate(clockout::divider(12288000))==12287985 && clockout::rate(clockout::divider(1000))==1000);
        static_assert(clockout::output(18).function==8 && clockout::output(21).channel==1 && !clockout::output(7).valid);
    }
    {
        wires::Buses<Registers> buses{};
        assert(buses.join(4) && buses.join(4) && buses.join(22) && buses.running()==(wires::mask(4)|wires::mask(22)));
        assert(!buses.join(12) && !buses.join(6) && !buses.join(5) && !buses.leave(12));
        assert(buses.leave(5)==wires::mask(4) && buses.join(12) && buses.running()==(wires::mask(12)|wires::mask(22)));
        static_assert(wires::pair(8).bus==0 && wires::pair(10).bus==1 && !wires::pair(2).valid && wires::offset(3)==0x7c000);
        RP1Request r{};
        r.version=RP1Version; r.target=0x27; r.sda=4; r.hz=100000; r.writeCount=1;
        assert(valid(RP1I2CPins,r) && accepts(Interface::gpio,RP1I2CPins) && !accepts(Interface::i2c,RP1I2CPins));
        r.sda=5; assert(!valid(RP1I2CPins,r)); r.sda=4;
        r.hz=50000; assert(!valid(RP1I2CPins,r)); r.hz=400000;
        r.target=0x78; assert(!valid(RP1I2CPins,r)); r.target=0x27;
        r.writeCount=0; assert(!valid(RP1I2CPins,r)); r.readCount=1; assert(valid(RP1I2CPins,r));
    }
    {
        spipins::Bus<Registers> bus{};
        bus.pins=spipins::shared|bit(18)|bit(5);
        assert(!bus.leave(4) && bus.leave(18)==bit(18) && bus.pins==(spipins::shared|bit(5)));
        assert(bus.leave(21)==(spipins::shared|bit(5)) && !bus.pins && !bus.leave(19));
        RP1Request r{};
        r.version=RP1Version; r.target=18; r.hz=1000000; r.writeCount=r.readCount=3;
        assert(valid(RP1SPIPins,r) && accepts(Interface::gpio,RP1SPIPins) && !accepts(Interface::spi,RP1SPIPins));
        for (unsigned pin : {19u,20u,21u,28u,40u}) { r.target=pin; assert(!valid(RP1SPIPins,r)); }
        r.target=5; r.mode=4; assert(!valid(RP1SPIPins,r)); r.mode=3; assert(valid(RP1SPIPins,r));
        r.hz=99999; assert(!valid(RP1SPIPins,r)); r.hz=50000001; assert(!valid(RP1SPIPins,r)); r.hz=50000000; assert(valid(RP1SPIPins,r));
        r.readCount=2; assert(!valid(RP1SPIPins,r)); r.writeCount=r.readCount=0; assert(!valid(RP1SPIPins,r));
    }
    unsigned ticks=0;
    auto now=[&](){ return ++ticks; };
    uint8_t input[256]{1,2,3,4}, output[256]{};
    for (unsigned kind=0;kind<5;kind++) {
        Wire bus;
        bus.abort=kind==3; bus.stuck=kind==4;
        auto status=i2c::transfer(bus,now,200000000,100000,0x44,input,kind==1?0:2,output,kind==2?0:2);
        assert(status==(kind<3 ? i2c::Result::success : kind==3 ? i2c::Result::noDevice : i2c::Result::failed) && !bus.active);
        if (!kind) assert((bus.commands==std::vector<unsigned>{1,2,0x500,0x300}) && output[1]==44);
        if (kind==1) assert((bus.commands==std::vector<unsigned>{0x100,0x300}));
        if (kind==2) assert((bus.commands==std::vector<unsigned>{1,0x202}));
    }
    assert(spi::divisor(200000000,3000000)==68);
    assert(!spi::divisor(200000000,1));
    for(unsigned mode=0;mode<4;mode++) for(unsigned kind=0;kind<4;kind++) {
        Ssi bus;
        if (kind==1) { bus.width=7<<16; bus.depth=16; }
        bus.stuck=kind==2;bus.overflow=kind==3;
        std::vector<bool> cs;
        auto select=[&](bool on){cs.push_back(on);};
        auto ok=spi::exchange(bus,now,select,200000000,1000000,mode,1,input,output,256);
        assert(ok==(kind<2) && !bus.active && !bus.selected && bus.frequency==200);
        assert((cs==std::vector<bool>{true,false}));
        assert(bus.deepest==(kind==1 ? 4 : kind==3 ? 0 : 32));
        if (ok) for (unsigned i=0;i<256;i++) assert(input[i]==output[i]);
    }
    // Verify IRQ wait callbacks fire with the expected masks and wake transfers.
    {
        Wire bus;
        bus.stuck = true;
        unsigned waits = 0;
        uint32_t lastMask = 0;
        auto status = i2c::transfer(bus, now, 200000000, 100000, 0x44, input, 1, output, 1,
            [&](uint32_t mask, uint64_t) {
                ++waits;
                lastMask = mask;
                bus.stuck = false;
            });
        assert(status == i2c::Result::success && waits == 1 &&
               (lastMask & (i2c::kDwIntrTxEmpty | i2c::kDwIntrStopDet | i2c::kDwIntrTxAbrt)) ==
                   (i2c::kDwIntrTxEmpty | i2c::kDwIntrStopDet | i2c::kDwIntrTxAbrt));
    }
    {
        Ssi bus;
        unsigned waits = 0;
        uint32_t lastMask = 0;
        // A slow transfer sleeps until half of what is under way has arrived.
        bus.stuck = true;
        auto ok = spi::exchange(bus, now, [&](bool){}, 200000000, 1000000, 0, 0, input, output, 100,
            [&](uint32_t mask, uint64_t) {
                ++waits;
                lastMask = mask;
                assert(bus.threshold == 15 && bus.fifo.size() == 32);
                bus.stuck = false;
            });
        assert(ok && waits == 1 && lastMask == 0x1e);
        // A fast one does not sleep.
        assert(spi::exchange(bus, now, [&](bool){}, 200000000, 50000000, 0, 0, input, output, 100,
            [&](uint32_t, uint64_t) { ++waits; }) && waits == 1);
    }
    puts("RP1 pin ownership, requests, repeated starts, SPI modes and aborts passed");
}
