#pragma once
#include "dwc2.hpp"

// The Synopsys DWC2 behind the USB-C port, working as a USB host. It knows nothing about IOKit.
//
// RM0090 is ST's manual for the same controller (chapter 35). This one has 8 channels, one port and no descriptor lists.
//
// A pipe is one endpoint of a device. The thread cuts requests into slots, each with its data in memory that the
// controller reaches. The interrupt runs the slots of all pipes on the 8 channels, so a busy thread doesn't delay
// the bus. The thread then copies the results and ends the requests.
//
// A low or full speed device behind a high speed hub is reached with split transactions (USB 2.0, 11.14 to 11.21):
// the hub takes a transaction with a start-split, runs it on its slower side, and hands out the result with a
// complete-split. For control and bulk endpoints the hub keeps the result until it's asked. For the periodic ones it
// has a pipeline that moves on with every microframe, so all their splits follow a plan.
//
// Isochronous endpoints have a time for every transaction instead of answers and repeats. Their data for the device is
// read just before it's sent, since sound programs write it at the last moment.
//
// Io:      rd32, wr32, barrier, delay (microseconds), sleep (milliseconds), now (microseconds), stamp (any clock, for
//          the client), copy, lock, unlock. The lock keeps the interrupt out.
// Request: next, length, actual, timeout (milliseconds, 0 for none), in (control only), setup[8] (control only).
//          For isochronous endpoints length and actual count transactions, and start is a microframe.
// Client:  load and store copy a request's data, finish ends it. For isochronous endpoints, transaction says where the
//          data of one is, transacted takes its result, and load is called with interrupts off.
namespace pectin::usb::host {

using dwc2::Memory;
using dwc2::Type;

enum class Speed : uint8_t { high, full, low }; // as in the port register

enum class Result : uint8_t { done, stalled, no_response, overrun, bus_error, aborted, timeout, late };

namespace reg {
using namespace dwc2::reg;
constexpr uint32_t periodic_fifo = 0x100, frame_interval = 0x404, frame = 0x408, channels = 0x414,
                   channel_mask = 0x418, port = 0x440;
constexpr uint32_t channel(unsigned n) noexcept { return 0x500 + 0x20 * n; }
// Within a channel
constexpr uint32_t ch_control = 0, ch_split = 4, ch_events = 8, ch_mask = 0xc, ch_size = 0x10, ch_dma = 0x14;
} // namespace reg

namespace bit {
using namespace dwc2::bit;
constexpr uint32_t otg_protocols = 3u << 8;                                                 // usb: SRP and HNP
constexpr uint32_t start_of_frame = 1u << 3, port_event = 1u << 24, channel_event = 1u << 25,
                   disconnected = 1u << 29,
                   woken = 1u << 31;                                                  // events
constexpr uint32_t connected = 1u << 0, connect_change = 1u << 1, enabled = 1u << 2, enable_change = 1u << 3,
                   overcurrent_change = 1u << 5, resume = 1u << 6, suspended = 1u << 7, port_reset = 1u << 8,
                   power = 1u << 12;                                                        // port
constexpr uint32_t ch_in = 1u << 15, ch_low_speed = 1u << 17, ch_odd = 1u << 29, ch_disable = 1u << 30,
                   ch_enable = 1u << 31;                                                    // ch_control
constexpr uint32_t ch_done = 1u << 0, ch_halted = 1u << 1, ch_bus_error = 1u << 2, ch_stall = 1u << 3,
                   ch_nak = 1u << 4, ch_ack = 1u << 5, ch_nyet = 1u << 6, ch_error = 1u << 7, ch_babble = 1u << 8,
                   ch_overrun = 1u << 9, ch_toggle = 1u << 10;                              // ch_events
constexpr uint32_t split = 1u << 31, split_complete = 1u << 16, split_begin = 2u << 14, split_middle = 0,
                   split_end = 1u << 14, split_all = split_begin | split_end;               // ch_split
} // namespace bit

// How the controller was built.
struct Hardware {
    uint32_t id;
    uint32_t channels;
    uint32_t fifo_words;
    bool usable;

    // Receive: four packets of 1024 bytes, each with a status word, and the ends of all channels' transfers.
    // Transmit: four bulk packets of 512 bytes, and the three packets of 1024 that a microframe can take.
    static constexpr uint32_t receive_words = 4 * (1024 / 4 + 1) + 16, transmit_words = 4 * 512 / 4,
                              periodic_words = 3 * 1024 / 4;
    // The controller keeps a DMA address for each endpoint or channel in the last words.
    constexpr uint32_t dma_words() const noexcept { return fifo_words - 16; }
};

template<class Io>
Hardware probe(Io &io) noexcept {
    Hardware h{};
    h.id = io.rd32(reg::id);
    if (h.id >> 16 != 0x4f54) return h;
    const uint32_t two = io.rd32(reg::hardware2), three = io.rd32(reg::hardware3), four = io.rd32(reg::hardware4);
    h.channels = ((two >> 14) & 15) + 1;
    h.fifo_words = three >> 16;
    const bool host = (two & 7) < 3 || (two & 7) > 4, dma = ((two >> 3) & 3) == 2, hubs = !(two & 1u << 5);
    const bool utmi = (two >> 6) & 1, wide = (four >> 14) & 3, periodic = two & 1u << 18, movable = two & 1u << 19;
    const bool counters = (three & 15) + 11 >= 16 && ((three >> 4) & 7) + 4 >= 10;
    h.usable = host && dma && hubs && utmi && !wide && periodic && movable && counters && h.channels >= 4 &&
               h.fifo_words >= h.receive_words + h.transmit_words + h.periodic_words + 16;
    return h;
}

// Where an endpoint is and how it wants to be served.
struct Target {
    uint8_t address, number;
    bool in; // control endpoints go both ways
    Type type;
    Speed speed;
    uint16_t packet;
    uint8_t burst;     // packets in a microframe, 1 to 3
    uint32_t interval; // microframes, periodic endpoints only
    // For a low or full speed device: the high speed hub that translates for it, and the port there. 0 without one.
    uint8_t hub, hub_port;

    constexpr bool periodic() const noexcept { return type == Type::interrupt || type == Type::isochronous; }
    // Isochronous endpoints get enough for 6 ms, in case the thread is late.
    constexpr uint32_t slots() const noexcept {
        if (type == Type::isochronous) return interval < 8 ? 48 / interval : 8;
        return type == Type::control ? 4 : 2;
    }
    // How much one slot holds, always whole packets.
    constexpr uint32_t capacity() const noexcept {
        if (periodic()) return uint32_t(packet) * burst;
        const uint32_t most = type == Type::control ? 1024 : speed == Speed::high ? 32768 : 4096;
        return most / packet * packet;
    }
    constexpr uint32_t stride() const noexcept { return (capacity() + 63) & ~63u; }
    // A periodic packet can arrive in pieces, and the controller writes to multiples of 4 only.
    constexpr uint32_t memory_bytes() const noexcept {
        return (slots() + (hub && periodic() && in ? 2 : 0)) * stride();
    }
    constexpr bool valid() const noexcept {
        return packet && packet <= 1024 && number < 16 && address < 128 && burst >= 1 && burst <= 3 &&
               (!periodic() || interval) && !(hub && speed == Speed::high) && hub < 128 && hub_port < 128;
    }
};

template<class Io, class Client, class Request>
class Host {
    enum class Stage : uint8_t { setup, data, status };
    struct Slot {
        Request *request; // null once the request ended without it
        Memory memory;
        uint32_t offset, length, actual;
        Stage stage;
        bool in, last, skipped;
        Result result;
        // Isochronous only
        uint32_t index;       // of the transaction
        uint64_t when, stamp; // its microframe, and when it ended
        bool complete;
    };
    // An isochronous transaction on its way. The next one can start before the hub has handed out all of this one.
    struct Flight {
        uint32_t slot, bytes; // so far
        uint64_t due, begun;
        bool active, busy;    // on a channel
        bool started, some;   // the hub has the transaction, and gave a part of it
    };
    static constexpr unsigned most_slots = 48, most_channels = 16, flights = 2;
    static constexpr int8_t none = -1;

public:
    class Pipe {
        friend class Host;
        Pipe *next;
        Target target;
        Memory memory;
        Slot slot[most_slots];

        // Shared with the interrupt. The slots from drained to run hold results, those from run to filled wait.
        uint32_t filled, run, drained;
        uint64_t due; // earliest frame for the next try
        Request *ended; // its remaining slots are skipped
        int8_t channel;
        uint8_t errors, naks;
        bool ended_data; // only those with data
        bool toggle, halted, stopped, paused;
        bool started;    // the hub has the transaction and owes its result
        bool rest;       // or maybe only the rest of it
        uint32_t pieces; // bytes of its data so far
        uint64_t begun;  // microframe of its start-split

        // Its place in the frames on the hub's slower side: every `period` frames from `offset` on, `start` bytes
        // into the frame.
        uint32_t period, offset, start, cost;

        // Isochronous only. The slots from run to taken are on their way.
        uint32_t taken;
        Flight flight[flights];
        uint64_t next_frame; // after the last request

        // The thread's
        Request *first, *last;
        Request *loading; // next request to cut into slots, and how far that got
        uint32_t loaded;
        Stage stage;
        uint64_t deadline;

    public:
        const Target &where() const noexcept { return target; }
        bool idle() const noexcept { return !first; }
    };

    Host(Io &registers, Client &owner, Hardware hardware) noexcept : io(registers), client(owner), hw(hardware) {}

    // Resets the controller and turns the port on.
    bool start() noexcept {
        Guard guard(io);
        return bring_up();
    }
    void stop() noexcept {
        Guard guard(io);
        io.wr32(reg::ahb, bit::dma | bit::finish_writes);
        io.wr32(reg::mask, 0);
        change_port(bit::power, 0);
        running = up = frames_run = false;
        mask = 0;
    }

    // In the interrupt. True if the thread has something to do.
    bool interrupt() noexcept {
        Guard guard(io);
        if (!running) return false;
        const uint32_t events = io.rd32(reg::events) & io.rd32(reg::mask);
        if (!events) return false;
        const uint32_t cleared = events & (bit::start_of_frame | bit::disconnected | bit::woken);
        if (cleared) io.wr32(reg::events, cleared);
        // A suspended device wants to go on. The controller answers it at once, until resume() ends that.
        if (events & bit::woken) wake_up = attention = true;
        if (events & bit::port_event) port_event();
        if (events & bit::disconnected) lost_device();
        if (events & bit::channel_event) {
            const uint32_t waiting = io.rd32(reg::channels);
            for (unsigned n = 0; n < hw.channels; ++n)
                if (waiting & 1u << n) channel_event(n);
        }
        schedule();
        const bool wake = attention;
        attention = false;
        return wake;
    }

    // On the thread: ends what is finished and prepares what comes next. Returns how many milliseconds it can take
    // until the next call, 0 for as long as nothing happens.
    uint32_t work() noexcept {
        uint32_t milliseconds = 1;
        // Late transactions can end while the next ones are being prepared.
        for (unsigned round = 0; round < 8; ++round)
            if (!work_once(milliseconds)) return milliseconds;
        return 1;
    }

    // Pipes, on the thread

    // False if the hub's frames are full.
    bool open(Pipe &p, const Target &target, Memory memory) noexcept {
        if (!target.valid()) return false;
        p = {};
        p.target = target;
        p.memory = memory;
        p.channel = none;
        for (unsigned i = 0; i < target.slots(); ++i) p.slot[i].memory = memory.at(i * target.stride());
        if (planned(p) && !plan(p)) return false;
        // In the order of the plan, since the complete-splits have to follow the order of the start-splits.
        Pipe **link = &pipes;
        while (planned(p) && *link && (!planned(**link) || (*link)->start < p.start)) link = &(*link)->next;
        Guard guard(io);
        p.next = *link;
        *link = &p;
        return true;
    }
    void close(Pipe &p) noexcept {
        abort(p, Result::aborted, [](const Request &) { return true; });
        Guard guard(io);
        if (turn == &p) turn = nullptr;
        for (Pipe **link = &pipes; *link; link = &(*link)->next)
            if (*link == &p) {
                *link = p.next;
                break;
            }
    }
    // Only a control endpoint learns its real packet size later, before it is used again.
    void adjust(Pipe &p, const Target &target) noexcept {
        halt(p);
        drain(p);
        p.target.packet = target.packet;
        p.target.interval = target.interval;
        rewind(p);
        release(p);
    }

    // Queues a request. False if there is no device.
    bool submit(Pipe &p, Request &request) noexcept {
        if (!up) return false;
        queue(p, request);
        return true;
    }
    // The same for an isochronous endpoint. The first transaction goes into the given frame, or for 0 into the next one
    // that is free.
    Result submit(Pipe &p, Request &request, uint64_t first) noexcept {
        if (!up) return Result::no_response;
        const uint64_t soon = microframes() / 8 + (first ? 1 : 2);
        const uint64_t earliest = p.next_frame > soon ? p.next_frame : soon;
        if (first && first < earliest) return Result::late;
        if (!first) first = earliest;
        request.start = first * 8;
        p.next_frame = first + (request.length * p.target.interval + 7) / 8;
        queue(p, request);
        return Result::done;
    }

    // Ends the requests that match, wherever they are, and goes on with the others.
    template<class Match>
    void abort(Pipe &p, Result result, Match match) noexcept {
        halt(p);
        drain(p);
        const Request *before = p.first;
        Request *ends = nullptr, **tail = &ends;
        for (Request **link = &p.first; *link;) {
            Request *request = *link;
            if (!match(*request)) {
                link = &request->next;
                continue;
            }
            *link = request->next;
            request->next = nullptr;
            *tail = request;
            tail = &request->next;
        }
        p.last = nullptr;
        for (Request *request = p.first; request; request = request->next) p.last = request;
        rewind(p);
        if (p.first != before) set_deadline(p);
        if (!p.first) p.next_frame = 0;
        fill(p);
        release(p);
        finish_all(ends, result);
    }

    // After an error the other requests wait for this. It ends them, as the Mac's own controllers do, and starts
    // again with DATA0. Control endpoints recover by themselves.
    void clear_halt(Pipe &p) noexcept {
        if (p.target.type == Type::control) return;
        abort(p, Result::aborted, [](const Request &) { return true; });
        Guard guard(io);
        p.halted = p.toggle = false;
    }
    void pause(Pipe &p, bool on) noexcept {
        if (on == p.paused) return;
        if (on) {
            p.paused = true;
            halt(p);
            return;
        }
        p.paused = false;
        set_deadline(p);
        release(p);
    }

    // The port, on the thread

    struct Port {
        bool connected, enabled, suspended;
        Speed speed;
    };
    Port port() noexcept {
        Guard guard(io);
        const uint32_t value = running ? io.rd32(reg::port) : 0;
        return {(value & bit::connected) != 0, up, (value & bit::suspended) != 0, speed};
    }
    bool changed() noexcept {
        Guard guard(io);
        return connection_change;
    }
    // True once for each time a device came or went.
    bool take_change() noexcept {
        Guard guard(io);
        const bool change = connection_change;
        connection_change = false;
        return change;
    }
    // Whether the suspended device asked to go on, and true once each time for take_wake.
    bool waking() noexcept {
        Guard guard(io);
        return wake_up;
    }
    bool take_wake() noexcept {
        Guard guard(io);
        const bool result = wake_up;
        wake_up = false;
        return result;
    }

    // Resets the device and finds its speed. The device answers at address 0 afterwards.
    bool reset(uint32_t milliseconds) noexcept {
        for (Pipe *p = pipes; p; p = p->next) halt(*p);
        {
            Guard guard(io);
            up = false;
            if (!running) return false;
            if ((stuck || babbled) && !(bring_up() && settle(reg::port, bit::connected, bit::connected))) return false;
            change_port(bit::suspended, bit::port_reset);
        }
        io.sleep(milliseconds < 50 ? 50 : milliseconds); // USB 2.0, 7.1.7.5: at least 50 ms from a root port
        {
            Guard guard(io);
            change_port(bit::port_reset, 0);
        }
        for (unsigned i = 0; i < 100; ++i) {
            if (enable()) break;
            io.sleep(1);
        }
        for (Pipe *p = pipes; p; p = p->next) release(*p);
        return up;
    }
    void disable() noexcept {
        for (Pipe *p = pipes; p; p = p->next) halt(*p);
        Guard guard(io);
        up = false;
        if (running) io.wr32(reg::port, port_value() | bit::enabled); // writing 1 turns the port off
    }
    void suspend() noexcept {
        for (Pipe *p = pipes; p; p = p->next) halt(*p);
        Guard guard(io);
        if (!up) return;
        keep_time();
        frames_run = false;
        wake_up = false;
        change_port(0, bit::suspended);
    }
    bool resume() noexcept {
        {
            Guard guard(io);
            if (!running || !up) return false;
            change_port(0, bit::resume);
        }
        io.sleep(20); // USB 2.0, 7.1.7.7
        {
            Guard guard(io);
            change_port(bit::resume | bit::suspended, 0);
        }
        io.sleep(10); // the device's time to recover
        {
            Guard guard(io);
            if (up) start_frames(speed);
        }
        for (Pipe *p = pipes; p; p = p->next) release(*p);
        return up;
    }

    // Microframes since the start. They go on without a device. `since` gets the microseconds from the beginning of
    // this one until now.
    uint64_t microframes(uint32_t *since = nullptr) noexcept {
        Guard guard(io);
        uint64_t number = frames();
        uint32_t passed = 0;
        if (frames_run) {
            // The upper half counts down to the next frame, with the PHY's 60 MHz. Both halves belong together.
            const uint32_t value = io.rd32(reg::frame), clocks = 7500 * per_frame(), left = value >> 16;
            number += (value - static_cast<uint32_t>(number)) & frame_bits;
            passed = left < clocks ? (clocks - left) / 60 : 0;
        }
        if (since) *since = passed % 125;
        return bias + number * per_frame() + passed / 125;
    }

private:
    struct Channel {
        Pipe *pipe;
        uint32_t bytes, packets; // as programmed
        uint32_t data;           // what a split moves
        uint8_t flight;          // isochronous only
        bool stopping, stuck;
        bool second;             // a complete-split
        uint64_t since;          // frame
        uint64_t due, begun;     // periodic splits only
    };
    struct Guard {
        Io &io;
        explicit Guard(Io &i) noexcept : io(i) { io.lock(); }
        ~Guard() { io.unlock(); }
        Guard(const Guard &) = delete;
        Guard &operator=(const Guard &) = delete;
    };

    static constexpr uint32_t frame_bits = 0x3fff, size_bits = 0x7ffff;
    static constexpr uint32_t data0 = 0, data2 = 1, data1 = 2, more_data = 3, setup_packet = 3; // the PID field of ch_size
    static constexpr unsigned most_errors = 3; // USB 2.0, 8.6.4 and 10.2.6
    // Control and bulk leave two channels for the endpoints that are due at a certain time.
    static constexpr unsigned kept_channels = 2;

    Io &io;
    Client &client;
    const Hardware hw;
    Pipe *pipes{};
    Pipe *turn{}; // the last control or bulk pipe that got a channel
    Channel channel[most_channels]{};
    uint32_t mask{};
    bool running{}, up{}, frames_run{}, connection_change{}, device_lost{}, babbled{}, stuck{}, attention{};
    bool wake_up{};
    Speed speed{};
    uint64_t frame{}, frame_time{}, bias{};
    uint64_t sleep_until{}, announced{}; // microseconds, for pipes that aren't due for a while

    // Registers

    void change(uint32_t offset, uint32_t clear, uint32_t set) noexcept {
        io.wr32(offset, (io.rd32(offset) & ~clear) | set);
    }
    // Writing 1 clears these four, and turns the port off with the first.
    uint32_t port_value() noexcept {
        return io.rd32(reg::port) & ~(bit::enabled | bit::connect_change | bit::enable_change | bit::overcurrent_change);
    }
    void change_port(uint32_t clear, uint32_t set) noexcept { io.wr32(reg::port, (port_value() & ~clear) | set); }

    void rest(unsigned milliseconds) noexcept {
        io.unlock();
        io.sleep(milliseconds);
        io.lock();
    }
    // Waits up to 100 ms, with the lock released.
    bool settle(uint32_t offset, uint32_t bits, uint32_t value) noexcept {
        for (unsigned i = 0; i < 100; ++i) {
            if ((io.rd32(offset) & bits) == value) return true;
            rest(1);
        }
        return false;
    }

    bool bring_up() noexcept {
        running = up = frames_run = false;
        io.wr32(reg::ahb, 0);
        change(reg::usb, bit::serial_phy | bit::ulpi | bit::wide_phy, 0);
        if (!settle(reg::reset, bit::idle, bit::idle)) return false;
        change(reg::reset, 0, bit::core_reset);
        if (!settle(reg::reset, bit::core_reset, 0) || !settle(reg::reset, bit::idle, bit::idle)) return false;
        change(reg::usb, bit::force_device | bit::otg_protocols, bit::force_host | bit::timeout);
        rest(25); // until the role has changed, RM0090, 35.12.2
        if (!settle(reg::events, bit::host_mode, bit::host_mode)) return false;
        io.wr32(reg::clocks, 0);
        io.wr32(reg::receive_fifo, hw.receive_words);
        io.wr32(reg::transmit_fifo(0), hw.transmit_words << 16 | hw.receive_words);
        io.wr32(reg::periodic_fifo, hw.periodic_words << 16 | (hw.receive_words + hw.transmit_words));
        io.wr32(reg::fifo_info, hw.dma_words() << 16 | hw.dma_words());
        if (io.rd32(reg::receive_fifo) != hw.receive_words ||
            io.rd32(reg::periodic_fifo) >> 16 != hw.periodic_words)
            return false;
        io.wr32(reg::reset, 16u << 6 | bit::flush_transmit); // all of them
        if (!settle(reg::reset, bit::flush_transmit, 0)) return false;
        io.wr32(reg::reset, bit::flush_receive);
        if (!settle(reg::reset, bit::flush_receive, 0)) return false;
        for (unsigned n = 0; n < hw.channels; ++n) {
            io.wr32(reg::channel(n) + reg::ch_mask, 0);
            io.wr32(reg::channel(n) + reg::ch_events, ~0u);
            channel[n] = {};
        }
        stuck = babbled = false;
        io.wr32(reg::channel_mask, (1u << hw.channels) - 1);
        io.wr32(reg::otg_events, ~0u);
        io.wr32(reg::events, ~0u);
        mask = bit::port_event | bit::channel_event | bit::disconnected | bit::woken;
        wake_up = false;
        io.wr32(reg::mask, mask);
        change_port(0, bit::power);
        running = true;
        io.wr32(reg::ahb, bit::dma | bit::finish_writes | bit::interrupts);
        return true;
    }

    // Time. The controller counts frames, or microframes with a high speed device, in 14 bits. The clock tells how
    // often that wrapped, so nothing has to run every frame.

    uint32_t per_frame() const noexcept { return speed == Speed::high ? 1 : 8; }
    uint32_t frame_time_us() const noexcept { return per_frame() * 125; }
    // Frames in a millisecond
    uint32_t millisecond() const noexcept { return 8 / per_frame(); }
    uint64_t frames() noexcept {
        const uint64_t now = io.now(), guess = frame + (now - frame_time) / frame_time_us();
        if (!frames_run) return guess;
        const uint32_t ahead = (io.rd32(reg::frame) - static_cast<uint32_t>(guess)) & frame_bits;
        const uint64_t exact = ahead > frame_bits / 2 && guess + ahead > frame_bits ? guess + ahead - frame_bits - 1
                                                                                  : guess + ahead;
        frame = exact;
        frame_time = now;
        return exact;
    }
    void keep_time() noexcept {
        const uint64_t now = io.now(), passed = (now - frame_time) / frame_time_us();
        frame += passed;
        frame_time += passed * frame_time_us();
    }
    // The controller's count can start anywhere. Pipes get their turn anew, and microframes() goes on where it was,
    // in whole frames, since the lowest three bits number the microframe on the bus.
    void start_frames(Speed next) noexcept {
        keep_time();
        const uint64_t before = bias + frame * per_frame();
        speed = next;
        frame = frame_bits + 1;
        frames_run = true;
        bias = (before - frames() * per_frame() + 7) & ~uint64_t{7}; // can be negative
        for (Pipe *p = pipes; p; p = p->next) {
            p->due = 0;
            p->started = p->rest = false;
        }
    }

    // Events of the port

    void port_event() noexcept {
        const uint32_t value = io.rd32(reg::port);
        const uint32_t changes = value & (bit::connect_change | bit::enable_change | bit::overcurrent_change);
        io.wr32(reg::port, port_value() | changes);
        if (changes & bit::connect_change) connection_change = attention = true;
        if (changes & bit::enable_change && up && !(value & bit::enabled)) {
            // The device sent past the end of a frame. The port needs a reset, and so does the controller.
            if (value & bit::connected) babbled = true;
            lost_device();
        }
    }
    void lost_device() noexcept {
        const bool before = up;
        if (up) keep_time();
        up = frames_run = false;
        connection_change = attention = true;
        if (before) device_lost = true;
        for (unsigned n = 0; n < hw.channels; ++n)
            if (channel[n].pipe) stop_channel(n);
    }
    bool enable() noexcept {
        Guard guard(io);
        const uint32_t value = io.rd32(reg::port);
        if (!(value & bit::enabled)) return false;
        const auto found = static_cast<Speed>((value >> 17) & 3);
        // Clocks of the PHY's 60 MHz from one frame to the next
        change(reg::frame_interval, 0xffff, found == Speed::high ? 7500 : 60000);
        up = true;
        device_lost = false;
        start_frames(found);
        return true;
    }

    // Channels

    void stop_channel(unsigned n) noexcept {
        if (channel[n].stopping) return;
        channel[n].stopping = true;
        const uint32_t offset = reg::channel(n) + reg::ch_control, value = io.rd32(offset);
        // One that just stopped by itself has its interrupt on the way.
        if (value & bit::ch_enable) io.wr32(offset, value | bit::ch_disable);
    }

    // Takes the pipe off the bus, with what it has done so far. A transaction that is under way ends first, which
    // takes a frame at most.
    void halt(Pipe &p) noexcept {
        {
            Guard guard(io);
            p.stopped = true;
            // A split ends by itself, and a hub that has a transaction still gets to hand out its result.
            for (unsigned n = 0; n < hw.channels; ++n)
                if (channel[n].pipe == &p && !split(p)) stop_channel(n);
        }
        for (unsigned waited = 0; waited < 3000; waited += 10) {
            {
                Guard guard(io);
                if (!under_way(p)) return;
            }
            io.delay(10);
        }
        // Without a device there are no frames, and the channel can stay on. The next reset takes it back.
        Guard guard(io);
        p.started = false;
        p.channel = none;
        for (auto &f : p.flight) f = {};
        for (unsigned n = 0; n < hw.channels; ++n)
            if (channel[n].pipe == &p) {
                channel[n].pipe = nullptr;
                channel[n].stuck = stuck = true;
            }
    }
    bool under_way(const Pipe &p) const noexcept {
        bool result = p.channel != none || (p.started && up);
        for (const auto &f : p.flight) result |= f.busy || (f.active && up);
        return result;
    }
    void release(Pipe &p) noexcept {
        Guard guard(io);
        if (p.paused) return;
        p.stopped = false;
        schedule();
    }

    void channel_event(unsigned n) noexcept {
        const uint32_t base = reg::channel(n), cause = io.rd32(base + reg::ch_events);
        auto &c = channel[n];
        if (!(cause & bit::ch_halted)) {
            // The controller stops by itself in all cases but this one.
            if (cause & bit::ch_bus_error && c.pipe) {
                io.wr32(base + reg::ch_mask, bit::ch_halted);
                stop_channel(n);
            }
            return;
        }
        io.wr32(base + reg::ch_mask, 0);
        io.wr32(base + reg::ch_events, cause);
        auto *p = c.pipe;
        const auto was = c;
        c = {};
        if (!p) return;
        p->channel = none;
        io.barrier();
        const uint32_t size = io.rd32(base + reg::ch_size);
        if (p->target.type == Type::isochronous) flight_progress(*p, was, cause, size);
        else if (split(*p)) split_progress(*p, was, cause, size);
        else progress(*p, was, cause, size);
    }

    // What a channel did with the pipe's current slot.
    void progress(Pipe &p, const Channel &c, uint32_t cause, uint32_t size) noexcept {
        auto &s = p.slot[p.run % p.target.slots()];
        const uint32_t packets = c.packets - ((size >> 19) & 1023);
        const bool done = cause & bit::ch_done;
        // Only whole packets count until the end. The byte count runs ahead with data for the device.
        const uint32_t moved = done ? c.bytes - (s.in ? size & size_bits : 0) : packets * p.target.packet;
        if (s.stage == Stage::data) p.toggle = ((size >> 29) & 3) == data1;
        if (done || moved || cause & (bit::ch_nak | bit::ch_ack | bit::ch_nyet)) p.errors = 0;
        if (moved) p.naks = 0;
        if (p.target.periodic()) next_turn(p);

        if (done && !(cause & bit::ch_bus_error)) return arrived(p, moved, s.in && moved < c.bytes);
        if (s.stage != Stage::setup) s.actual += moved;
        if (cause & bit::ch_bus_error) return end_slot(p, Result::bus_error);
        if (cause & bit::ch_stall) return end_slot(p, Result::stalled);
        if (cause & bit::ch_babble) return end_slot(p, Result::overrun);
        if (cause & (bit::ch_error | bit::ch_toggle)) return strike(p);
        // A device that isn't ready gets three tries in a frame. Without a pause it would cause an interrupt for
        // every packet it refuses.
        if (cause & (bit::ch_nak | bit::ch_nyet) && !p.target.periodic() && ++p.naks >= 3) {
            p.naks = 0;
            p.due = frames() + 1;
        }
        // Anything else missed its frame or was stopped on purpose, and is tried again at once.
        if (!(cause & (bit::ch_nak | bit::ch_nyet))) p.due = 0;
    }
    // The device took or sent this much of the current slot.
    void arrived(Pipe &p, uint32_t bytes, bool short_packet) noexcept {
        auto &s = p.slot[p.run % p.target.slots()];
        if (s.stage == Stage::setup) return end_slot(p, Result::done);
        s.actual += bytes;
        if (s.actual < s.length && !short_packet) return;
        const bool fits = s.actual <= s.length;
        if (!fits) s.actual = s.length;
        end_slot(p, fits ? Result::done : Result::overrun);
    }
    void strike(Pipe &p) noexcept {
        if (++p.errors >= most_errors) end_slot(p, Result::no_response);
    }

    // Split transactions

    bool split(const Pipe &p) const noexcept { return p.target.hub && speed == Speed::high; }
    static bool planned(const Pipe &p) noexcept { return p.target.hub && p.target.periodic(); }

    // Finds the pipe a place in the frames of its hub (USB 2.0, 11.18.1 and 11.18.4). A microframe is worth 188 bytes
    // there, and periodic transactions may take 1157 bytes of a frame.
    static constexpr uint32_t microframe_bytes = 188, frame_bytes = 1157;
    bool plan(Pipe &p) noexcept {
        const auto &t = p.target;
        // The overhead of USB 2.0, 5.6.3 and 5.7.3, and the hub's longest pause between transactions (11.23.2.1).
        // A byte at low speed takes as long as 8, and so does its preamble.
        const uint32_t overhead = t.type == Type::isochronous ? 9 : 13;
        p.cost = t.speed == Speed::low ? (t.packet + overhead) * 8 + 8 : t.packet + overhead;
        p.cost += 4;
        // More often than asked is fine, and powers of two keep the plan short.
        // Isochronous ones start in any frame that macOS picks, so they reserve them all.
        for (p.period = 1; t.type == Type::interrupt && p.period < 128 && p.period * 16 <= t.interval;) p.period *= 2;

        uint32_t best = ~0u;
        for (uint32_t offset = 0; offset < p.period && offset < 32; ++offset) {
            const auto shares = [&](const Pipe &q) {
                const uint32_t both = p.period < q.period ? p.period : q.period;
                return planned(q) && !((offset ^ q.offset) & (both - 1));
            };
            for (uint32_t first = 0; first < frame_bytes; first += microframe_bytes) {
                uint32_t start = first;
                for (bool moved = true; moved;) {
                    moved = false;
                    for (const Pipe *q = pipes; q; q = q->next)
                        if (shares(*q) && q->target.hub == t.hub && start < q->start + q->cost &&
                            q->start < start + p.cost) {
                            start = q->start + q->cost;
                            moved = true;
                        }
                }
                if (start + p.cost > frame_bytes) continue;
                // Each one needs a channel, so more than two in a microframe are better spread out.
                uint32_t crowd = 0;
                for (const Pipe *q = pipes; q; q = q->next)
                    crowd += shares(*q) && q->start / microframe_bytes == start / microframe_bytes;
                const uint32_t rank = (crowd < 2 ? 0 : crowd) << 16 | start;
                if (rank >= best) continue;
                best = rank;
                p.offset = offset;
                p.start = start;
            }
        }
        return best != ~0u;
    }
    // The next microframe for a start-split, which comes one before the transaction's own.
    static uint64_t next_start(const Pipe &p, uint64_t from) noexcept {
        const uint32_t cycle = p.period * 8, own = p.offset * 8 + p.start / microframe_bytes;
        return from + ((own - 1 - static_cast<uint32_t>(from)) & (cycle - 1));
    }
    // The last one for a complete-split. The hub's frame ends before a third one for the latest transactions.
    static uint64_t last_complete(const Pipe &p) noexcept { return p.begun + ((p.begun & 7) == 5 ? 3 : 4); }

    void split_progress(Pipe &p, const Channel &c, uint32_t cause, uint32_t size) noexcept {
        auto &s = p.slot[p.run % p.target.slots()];
        const bool periodic = p.target.periodic();
        const uint64_t now = frames();
        if (cause & bit::ch_bus_error) return end_slot(p, Result::bus_error);
        if (!p.started) {
            if (cause & bit::ch_error) return strike(p);
            if (periodic) {
                if (cause & bit::ch_overrun) return; // too late for its microframe, so not sent
                p.started = true;
                p.pieces = 0;
                p.begun = now - ((now - p.due) & 1); // it could only leave in every other one
                p.due = p.begun + 2;
            } else {
                p.started = cause & bit::ch_ack;
                if (cause & (bit::ch_ack | bit::ch_nak)) p.errors = 0;
                // The hub needs time for the transaction, or has no room for it yet.
                p.due = now + 1;
            }
            return;
        }

        if (periodic && s.in && cause & bit::ch_done) {
            // The controller doesn't say whether this was all. A full packet was, and after a part the hub has the
            // rest one microframe later, or nothing.
            const uint32_t bytes = c.bytes - (size & size_bits);
            if (p.pieces && bytes <= p.target.packet - p.pieces) {
                const auto piece = pieces(p);
                io.copy(s.memory.bytes + p.pieces, piece.bytes, bytes);
            }
            const bool second = p.pieces;
            p.pieces += bytes;
            if (p.pieces > p.target.packet) return end_slot(p, Result::overrun);
            if (!second && p.pieces < p.target.packet && p.due < last_complete(p)) {
                ++p.due;
                p.rest = true;
                return;
            }
            return whole_packet(p, p.pieces);
        }
        if (cause & bit::ch_nyet || (periodic && cause & bit::ch_overrun)) {
            if (p.rest) return whole_packet(p, p.pieces);
            if (!periodic) {
                p.errors = 0;
                p.due = now + 1;
                return;
            }
            if (p.due < last_complete(p)) {
                ++p.due;
                return;
            }
            p.started = false; // the hub never got to it
            return strike(p);
        }
        if (cause & bit::ch_done) return whole_packet(p, s.in ? c.bytes - (size & size_bits) : c.data);
        if (cause & bit::ch_stall) return end_slot(p, Result::stalled);
        if (cause & bit::ch_babble) return end_slot(p, Result::overrun);
        if (cause & bit::ch_nak) {
            p.started = p.rest = false;
            p.errors = 0;
            if (periodic) return;
            // Each try takes the hub's time from its other devices.
            if (p.naks < 255) ++p.naks;
            p.due = now + (p.naks < 3 ? 1 : p.naks < 50 ? 8 : 24);
            return;
        }
        if (cause & (bit::ch_error | bit::ch_toggle)) {
            // For control and bulk the hub still has the result if only the answer got lost.
            if (periodic || cause & bit::ch_toggle) p.started = p.rest = false;
            return strike(p);
        }
        // Stopped before it was sent, and tried again.
    }
    void whole_packet(Pipe &p, uint32_t bytes) noexcept {
        p.started = p.rest = false;
        p.errors = p.naks = 0;
        const auto &s = p.slot[p.run % p.target.slots()];
        if (s.stage == Stage::data) p.toggle = !p.toggle;
        arrived(p, bytes, s.in && bytes < p.target.packet);
    }
    static Memory pieces(const Pipe &p) noexcept {
        return p.memory.at(p.target.slots() * p.target.stride());
    }
    // Whether an older transaction of the same hub is still being asked for in this microframe.
    bool overtakes(const Pipe &p, uint64_t begun, uint64_t now) const noexcept {
        for (unsigned n = 0; n < hw.channels; ++n) {
            const auto &c = channel[n];
            if (c.pipe && c.pipe != &p && c.second && planned(*c.pipe) && c.pipe->target.hub == p.target.hub &&
                c.due <= now && (c.begun < begun || (c.begun == begun && c.pipe->start < p.start)))
                return true;
        }
        return false;
    }
    // Sets when a planned pipe is due next.
    void follow_plan(Pipe &p, uint64_t now) noexcept {
        if (p.started && p.due <= now) p.due = now + 1;
        if (p.started && p.due > last_complete(p)) {
            // The thread or another interrupt held this one up, so the result is lost. That's no error of the device.
            if (p.rest) whole_packet(p, p.pieces);
            p.started = false;
        }
        if (!p.started && p.due <= now) p.due = next_start(p, now + 1);
    }

    // Isochronous transactions

    uint64_t frame_of(uint64_t microframe) const noexcept { return (microframe - bias) / per_frame(); }
    // The last microframe with a complete-split (USB 2.0, 11.18.4, 3c), counted from the start-split.
    static uint32_t last_piece(const Pipe &p) noexcept {
        const uint32_t first = p.start / microframe_bytes, last = (p.start + p.cost - 1) / microframe_bytes + 1;
        const uint32_t end = last < 6 ? last + 2 : first ? 8 : 7;
        return end + 1 - first;
    }
    void land(Pipe &p, Flight &f, Result result) noexcept {
        auto &s = p.slot[f.slot % p.target.slots()];
        s.result = result;
        s.actual = f.bytes < s.length ? f.bytes : s.length;
        if (f.bytes > s.length) s.result = Result::overrun;
        if (result != Result::done && s.in) s.actual = 0;
        f = {};
        complete(p, s);
    }
    void complete(Pipe &p, Slot &s) noexcept {
        s.stamp = io.stamp();
        s.complete = true;
        while (p.run != p.taken && p.slot[p.run % p.target.slots()].complete) ++p.run;
        // The thread is quick enough for half of the slots at a time.
        if (s.last || p.run - p.drained >= p.target.slots() / 2) attention = true;
    }
    // Starts what is due in the next microframe. First the transactions that a hub has already.
    void fly(Pipe &p, uint64_t now, bool started, bool &every_frame, uint64_t &later, uint32_t soon) noexcept {
        for (auto &f : p.flight) {
            if (!f.active || f.busy || f.started != started) continue;
            every_frame = true;
            if (f.due <= now) {
                // Held up. What comes after a complete-split is still there, a piece for the device is not.
                f.due = now + 1;
                if (!f.started) {
                    land(p, f, Result::late);
                    continue;
                }
            }
            if (f.started && f.due > f.begun + last_piece(p)) {
                land(p, f, f.some ? Result::done : Result::late);
                continue;
            }
            if (f.due == now + 1 && !(f.started && overtakes(p, f.begun, now))) send_flight(p, f);
        }
        if (started) return;
        while (p.taken != p.filled && !p.stopped && !p.paused) {
            auto &s = p.slot[p.taken % p.target.slots()];
            const uint64_t due = frame_of(s.when) + (split(p) ? p.start / microframe_bytes : 0) - (split(p) ? 1 : 0);
            if (due > now + 1) {
                if (due <= now + soon) every_frame = true;
                else if (due < later) later = due;
                return;
            }
            Flight *free = nullptr;
            for (auto &f : p.flight)
                if (!f.active) free = &f;
            if (due == now + 1 && !free) {
                every_frame = true;
                return;
            }
            ++p.taken;
            if (due <= now) {
                s.result = Result::late;
                complete(p, s);
                continue;
            }
            *free = {};
            free->slot = p.taken - 1;
            free->due = free->begun = due;
            free->active = true;
            if (!s.in) client.load(*s.request, s.offset, s.memory.bytes, s.length);
            send_flight(p, *free);
            every_frame = true;
        }
    }
    void send_flight(Pipe &p, Flight &f) noexcept {
        const auto &t = p.target;
        const auto &s = p.slot[f.slot % t.slots()];
        Packet x{};
        x.in = s.in;
        x.due = f.due;
        x.begun = f.begun;
        x.second = f.started;
        x.address = s.memory.address + (s.in ? 0 : f.bytes);
        if (split(p)) {
            const uint32_t left = s.length - f.bytes;
            const bool first = !f.bytes, last = left <= microframe_bytes;
            x.data = last ? left : microframe_bytes;
            x.bytes = s.in ? t.packet : x.data;
            x.packets = 1;
            x.multi = 3;
            x.split = s.in || (first && last) ? bit::split_all
                      : first                 ? bit::split_begin
                      : last                  ? bit::split_end
                                              : bit::split_middle;
            if (s.in && f.bytes) x.address = pieces(p).at(static_cast<uint32_t>(&f - p.flight) * t.stride()).address;
        } else {
            // USB 2.0, 5.9.2: the first packet says how many there are. A device can send fewer than it may.
            x.packets = s.in ? t.burst : s.length ? (s.length + t.packet - 1) / t.packet : 1;
            x.bytes = s.in ? x.packets * t.packet : s.length;
            x.data = x.bytes;
            x.multi = x.packets;
            x.pid = x.packets == 1 ? data0 : !s.in ? more_data : x.packets == 2 ? data1 : data2;
        }
        const int n = send(p, x, 0);
        if (n == none) return; // tried again when a channel is free, or too late
        channel[n].flight = static_cast<uint8_t>(&f - p.flight);
        f.busy = true;
    }
    void flight_progress(Pipe &p, const Channel &c, uint32_t cause, uint32_t size) noexcept {
        auto &f = p.flight[c.flight];
        auto &s = p.slot[f.slot % p.target.slots()];
        f.busy = false;
        if (cause & bit::ch_bus_error) return land(p, f, Result::bus_error);
        if (cause & bit::ch_babble) return land(p, f, Result::overrun);
        if (cause & (bit::ch_error | bit::ch_stall | bit::ch_toggle)) return land(p, f, Result::no_response);
        const uint32_t arrived = c.bytes - (size & size_bits);
        if (!split(p)) {
            if (cause & bit::ch_overrun || !(cause & (bit::ch_done | bit::ch_ack))) return land(p, f, Result::late);
            f.bytes = s.in ? arrived : s.length;
            return land(p, f, Result::done);
        }
        if (!f.started) {
            if (cause & bit::ch_overrun) return land(p, f, Result::late);
            if (!s.in) {
                f.bytes += c.data;
                ++f.due;
                if (f.bytes >= s.length) land(p, f, Result::done);
                return;
            }
            const uint64_t now = frames();
            f.started = true;
            f.begun = now - ((now - f.due) & 1);
            f.due = f.begun + 2;
            return;
        }
        ++f.due;
        if (cause & bit::ch_done) {
            if (f.bytes + arrived > p.target.packet) return land(p, f, Result::overrun);
            if (f.bytes) {
                const auto piece = pieces(p).at(c.flight * p.target.stride());
                io.copy(s.memory.bytes + f.bytes, piece.bytes, arrived);
            }
            f.bytes += arrived;
            f.some = true;
            if (f.bytes == p.target.packet) land(p, f, Result::done);
        } else if (cause & bit::ch_nyet && f.some) {
            land(p, f, Result::done); // the hub has nothing more
        }
    }

    void next_turn(Pipe &p) noexcept {
        const uint32_t step = p.target.interval / per_frame();
        p.due += step ? step : 1;
    }

    void end_slot(Pipe &p, Result result) noexcept {
        auto &s = p.slot[p.run % p.target.slots()];
        s.result = result;
        ++p.run;
        p.errors = 0;
        p.started = p.rest = false;
        attention = true;
        if (result != Result::done) {
            p.ended = s.request;
            p.ended_data = false;
            if (p.target.type != Type::control) p.halted = true;
        } else if (s.stage == Stage::setup) {
            p.toggle = true; // the data after a setup packet starts with DATA1
        } else if (s.actual < s.length) {
            p.ended = s.request;
            p.ended_data = true;
        }
        skip_ended(p);
    }
    void skip_ended(Pipe &p) noexcept {
        if (p.channel != none) return;
        for (; p.run != p.filled; ++p.run) {
            auto &s = p.slot[p.run % p.target.slots()];
            if (s.request && (s.request != p.ended || (p.ended_data && s.stage != Stage::data))) return;
            s.skipped = attention = true;
        }
    }

    bool waiting(const Pipe &p) const noexcept {
        return p.run != p.filled && p.channel == none && !p.halted && (p.started || (!p.stopped && !p.paused));
    }

    // Gives the free channels to the pipes that are due, and picks the cheapest way to be back for the others: the
    // interrupt of every frame if it's soon, the thread's timer if not.
    void schedule() noexcept {
        bool every_frame = false;
        uint64_t later = ~uint64_t{0};
        const uint32_t soon = 2 * millisecond() + 1; // what the timer may be late, and one
        if (up && frames_run) {
            const uint64_t now = frames();
            const auto wait = [&](const Pipe &p) {
                if (p.due <= now + soon) every_frame = true;
                else if (p.due < later) later = p.due;
            };
            // Transactions that a hub has under way go first.
            for (unsigned pass = 0; pass < 2; ++pass)
                for (Pipe *p = pipes; p; p = p->next) {
                    const bool started = !pass;
                    if (p->target.type == Type::isochronous) {
                        fly(*p, now, started, every_frame, later, soon);
                        continue;
                    }
                    if (!p->target.periodic() || p->started != started || !waiting(*p)) continue;
                    if (split(*p)) {
                        follow_plan(*p, now);
                        if (p->started != started || !waiting(*p)) {
                            every_frame = true;
                            continue;
                        }
                        if (started && overtakes(*p, p->begun, now)) continue; // the other one's interrupt comes soon
                    }
                    if (p->due <= now + 1) {
                        p->due = now + 1;
                        if (begin_transfer(*p, 0)) continue;
                    }
                    wait(*p);
                }
            Pipe *p = turn;
            for (Pipe *q = pipes; q; q = q->next) { // as many steps as there are pipes, starting after turn
                p = p && p->next ? p->next : pipes;
                if (p->target.periodic() || !waiting(*p)) continue;
                if (p->due > now) {
                    wait(*p);
                } else if (begin_transfer(*p, kept_channels)) {
                    turn = p;
                } else {
                    // A channel that becomes free causes an interrupt.
                    const uint64_t at = make_room(now) + soon;
                    if (at < later) later = at;
                    break;
                }
            }
        }
        const uint32_t wanted = (mask & ~bit::start_of_frame) | (every_frame ? bit::start_of_frame : 0);
        if (wanted != mask) {
            if (every_frame) io.wr32(reg::events, bit::start_of_frame);
            io.wr32(reg::mask, mask = wanted);
        }
        sleep_until = later == ~uint64_t{0} ? 0 : frame_time + (later - frame - soon) * frame_time_us();
        if (sleep_until && (!announced || sleep_until + 500 < announced)) attention = true;
    }

    // An endpoint with nothing to send can keep a channel for good. If others wait, it gives way after a millisecond.
    // Returns when to look again.
    uint64_t make_room(uint64_t now) noexcept {
        uint64_t next = now + millisecond();
        for (unsigned n = 0; n < hw.channels; ++n) {
            auto &c = channel[n];
            if (!c.pipe || c.pipe->target.periodic() || c.stopping || split(*c.pipe)) continue;
            const uint64_t end = c.since + millisecond();
            if (end <= now) {
                stop_channel(n);
                break;
            }
            if (end < next) next = end;
        }
        return next;
    }

    struct Packet {
        uint32_t address, bytes, packets, pid, multi, split, data;
        uint64_t due, begun;
        bool in, second;
    };
    // Starts the pipe's current slot, or what is left of it, if more than `kept` channels are free.
    bool begin_transfer(Pipe &p, unsigned kept) noexcept {
        const auto &t = p.target;
        const auto &s = p.slot[p.run % t.slots()];
        const bool splits = split(p);
        const uint32_t all = s.length - s.actual;
        Packet x{};
        x.in = s.in;
        x.second = splits && p.started;
        x.due = p.due;
        x.begun = p.begun;
        x.data = splits && all > t.packet ? t.packet : all;
        x.packets = x.data ? (x.data + t.packet - 1) / t.packet : 1;
        // A complete-split asks for the result only, so it has no data for the device.
        x.bytes = s.in ? x.packets * t.packet : x.second ? 0 : x.data;
        x.pid = s.stage == Stage::setup ? setup_packet : s.stage == Stage::status || p.toggle ? data1 : data0;
        // With splits this is how often the controller tries again after an error (RM0090, HCCHAR).
        x.multi = !t.periodic() ? 1 : splits ? 3 : x.packets;
        x.split = bit::split_all;
        x.address = x.second && p.pieces ? pieces(p).address : s.memory.address + s.actual;
        const int n = send(p, x, kept);
        p.channel = static_cast<int8_t>(n);
        return n != none;
    }
    int send(Pipe &p, const Packet &x, unsigned kept) noexcept {
        unsigned free = 0, n = 0;
        for (unsigned i = hw.channels; i-- > 0;)
            if (!channel[i].pipe && !channel[i].stuck) {
                ++free;
                n = i;
            }
        if (free <= kept) return none;

        const auto &t = p.target;
        channel[n] = {&p, x.bytes, x.packets, x.data, 0, false, false, x.second, frames(), x.due, x.begun};
        const uint32_t base = reg::channel(n);
        io.wr32(base + reg::ch_events, ~0u);
        io.wr32(base + reg::ch_mask, bit::ch_halted | bit::ch_bus_error);
        io.wr32(base + reg::ch_split, !split(p) ? 0 : bit::split | x.split | (x.second ? bit::split_complete : 0) |
                                                          uint32_t(t.hub) << 7 | t.hub_port);
        io.wr32(base + reg::ch_size, x.pid << 29 | x.packets << 19 | x.bytes);
        io.wr32(base + reg::ch_dma, x.address);
        io.barrier();
        io.wr32(base + reg::ch_control,
                bit::ch_enable | (t.periodic() && x.due & 1 ? bit::ch_odd : 0) | uint32_t(t.address) << 22 |
                    x.multi << 20 | static_cast<uint32_t>(t.type) << 18 |
                    (t.speed == Speed::low ? bit::ch_low_speed : 0) | (x.in ? bit::ch_in : 0) |
                    uint32_t(t.number) << 11 | t.packet);
        return static_cast<int>(n);
    }

    // Requests, on the thread

    // True if there is more to do at once.
    bool work_once(uint32_t &milliseconds) noexcept {
        bool gone;
        {
            Guard guard(io);
            gone = device_lost;
            device_lost = false;
        }
        const uint64_t now = io.now();
        uint64_t wake = ~uint64_t{0};
        for (Pipe *p = pipes, *next; p; p = next) {
            next = p->next;
            drain(*p);
            if (gone) end_all(*p, Result::no_response);
            else if (p->first && p->deadline && !p->paused && now >= p->deadline) end_first(*p, Result::timeout);
            fill(*p);
            if (p->first && p->deadline && !p->paused && p->deadline < wake) wake = p->deadline;
        }
        Guard guard(io);
        attention = false;
        schedule();
        const bool more = attention;
        attention = false;
        announced = sleep_until;
        if (sleep_until && sleep_until < wake) wake = sleep_until;
        const uint64_t left = wake == ~uint64_t{0} ? 0 : wake > now ? (wake - now + 999) / 1000 : 1;
        milliseconds = left > 60000 ? 60000 : static_cast<uint32_t>(left);
        return more;
    }
    void queue(Pipe &p, Request &request) noexcept {
        request.next = nullptr;
        request.actual = 0;
        (p.first ? p.last->next : p.first) = &request;
        p.last = &request;
        if (!p.loading) begin(p, &request);
        if (p.first == &request) set_deadline(p);
        fill(p);
        Guard guard(io);
        schedule();
    }
    void begin(Pipe &p, Request *request) noexcept {
        p.loading = request;
        p.loaded = 0;
        p.stage = p.target.type == Type::control ? Stage::setup : Stage::data;
    }
    void set_deadline(Pipe &p) noexcept {
        p.deadline = p.first && p.first->timeout ? io.now() + uint64_t(p.first->timeout) * 1000 : 0;
    }

    // Cuts requests into slots as long as there are free ones. A control endpoint works on one request at a time.
    void fill(Pipe &p) noexcept {
        if (p.target.type == Type::isochronous) return fill_transactions(p);
        const bool control = p.target.type == Type::control;
        while (p.loading && p.filled - p.drained < p.target.slots() && !(control && p.loading != p.first)) {
            Request &request = *p.loading;
            auto &s = p.slot[p.filled % p.target.slots()];
            const Memory memory = s.memory;
            s = {};
            s.memory = memory;
            s.request = &request;
            s.stage = p.stage;
            const uint32_t length = static_cast<uint32_t>(request.length);
            if (p.stage == Stage::setup) {
                for (unsigned i = 0; i < 8; ++i) memory.bytes[i] = request.setup[i];
                s.length = 8;
                p.stage = length ? Stage::data : Stage::status;
            } else if (p.stage == Stage::data) {
                const uint32_t left = length - p.loaded, most = p.target.capacity();
                s.in = control ? request.in : p.target.in;
                s.offset = p.loaded;
                s.length = left < most ? left : most;
                if (!s.in) client.load(request, s.offset, memory.bytes, s.length);
                p.loaded += s.length;
                if (p.loaded == length) {
                    if (control) p.stage = Stage::status;
                    else s.last = true;
                }
            } else {
                s.in = !(length && request.in); // the other way than the data
                s.last = true;
            }
            if (s.last) begin(p, request.next);
            io.barrier();
            Guard guard(io);
            ++p.filled;
            skip_ended(p); // if the request ended meanwhile
        }
    }

    void fill_transactions(Pipe &p) noexcept {
        while (p.loading && p.filled - p.drained < p.target.slots()) {
            Request &request = *p.loading;
            auto &s = p.slot[p.filled % p.target.slots()];
            const auto data = client.transaction(request, p.loaded);
            const uint32_t most = p.target.capacity();
            s = {.request = &request, .memory = s.memory, .offset = data.offset,
                 .length = data.length < most ? data.length : most, .actual = 0, .stage = Stage::data,
                 .in = p.target.in, .last = p.loaded + 1 == request.length, .skipped = false, .result = Result::done,
                 .index = p.loaded, .when = request.start + uint64_t(p.loaded) * p.target.interval, .stamp = 0,
                 .complete = false};
            ++p.loaded;
            if (s.last) begin(p, request.next);
            Guard guard(io);
            ++p.filled;
        }
    }
    void drain_transactions(Pipe &p) noexcept {
        for (;;) {
            {
                Guard guard(io);
                if (p.drained == p.run) return;
            }
            const auto &s = p.slot[p.drained % p.target.slots()];
            Request &request = *s.request;
            if (s.in && s.actual) client.store(request, s.offset, s.memory.bytes, s.actual);
            client.transacted(request, s.index, s.result, s.actual, s.stamp);
            ++request.actual;
            const bool last = s.last;
            ++p.drained;
            if (!last) continue;
            p.first = request.next;
            if (!p.first) p.last = nullptr;
            client.finish(request, Result::done);
        }
    }

    // Copies what arrived and ends the requests that are complete.
    void drain(Pipe &p) noexcept {
        if (p.target.type == Type::isochronous) return drain_transactions(p);
        for (;;) {
            {
                Guard guard(io);
                if (p.drained == p.run) return;
            }
            auto &s = p.slot[p.drained % p.target.slots()];
            if (s.skipped || !s.request) {
                ++p.drained;
                continue;
            }
            Request &request = *s.request;
            if (s.stage == Stage::data) keep(s);
            const bool data_short = s.actual < s.length && s.stage == Stage::data;
            const bool control = p.target.type == Type::control;
            const bool ends = s.last || s.result != Result::done || (data_short && !control);
            const auto result = s.result;
            ++p.drained;
            if (!ends) {
                if (data_short && p.loading == &request && p.stage == Stage::data) p.stage = Stage::status;
                continue;
            }
            end_first(p, result);
        }
    }
    void keep(const Slot &s) noexcept {
        if (s.in && s.actual) client.store(*s.request, s.offset, s.memory.bytes, s.actual);
        s.request->actual += s.actual;
    }

    // Ends the oldest request. If it is still on the bus, it leaves that first.
    void end_first(Pipe &p, Result result) noexcept {
        Request &request = *p.first;
        const bool aborted = result == Result::timeout;
        if (aborted) {
            halt(p);
            drain(p);
            if (p.first != &request) return release(p); // it finished in the meantime
        }
        p.first = request.next;
        if (!p.first) p.last = nullptr;
        if (aborted) {
            rewind(p);
        } else {
            if (p.loading == &request) begin(p, request.next);
            Guard guard(io);
            for (uint32_t i = p.run; i != p.filled; ++i) {
                auto &s = p.slot[i % p.target.slots()];
                if (s.request == &request) s.request = nullptr;
            }
            p.ended = nullptr;
            skip_ended(p);
        }
        set_deadline(p);
        if (aborted) release(p);
        client.finish(request, result);
    }
    void end_all(Pipe &p, Result result) noexcept {
        abort(p, result, [](const Request &) { return true; });
    }
    void finish_all(Request *request, Result result) noexcept {
        while (request) {
            Request *next = request->next;
            client.finish(*request, result);
            request = next;
        }
    }

    // Empties the slots of a stopped pipe. What the current one did still counts, and the first request that stays
    // goes on from there.
    void rewind(Pipe &p) noexcept {
        const bool timed = p.target.type == Type::isochronous;
        if (p.run != p.filled && !timed) {
            auto &s = p.slot[p.run % p.target.slots()];
            if (s.request && s.stage == Stage::data && s.actual) keep(s);
        }
        {
            Guard guard(io);
            p.filled = p.run = p.drained = p.taken = 0;
            p.ended = nullptr;
            p.errors = p.naks = 0;
            p.started = p.rest = false;
        }
        begin(p, p.first);
        if (!p.first) return;
        if (p.target.type == Type::control) p.first->actual = 0;
        else p.loaded = static_cast<uint32_t>(p.first->actual);
    }
};
} // namespace pectin::usb::host
