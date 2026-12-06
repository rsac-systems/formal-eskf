// SPDX-License-Identifier: BSD-3-Clause
// Induction over finite immutable input streams. Each drain step executes the
// original guard/body at an arbitrary cursor; the tick uses their exit contracts.
#include <cstdint>
#include <cstddef>
#include "optional.hpp"

extern bool nondet_bool();
extern unsigned nondet_unsigned();
extern std::uint64_t nondet_time();
extern void __ESBMC_assume(bool);

namespace
{
struct ReplayFailure
{
};

struct Sample
{
    std::uint64_t time_us{}, identity{};

    struct Stamp
    {
        std::uint64_t time_us{};
    } stamp;
};

struct Stream
{
    Sample current{}, first{};
    std::size_t count{}, cursor{};

    std::size_t size() const { return count; }

    Sample const & operator[](std::size_t index) const
    {
        __ESBMC_assert(index == cursor && index < count, "Replay reads the current in-range immutable event");
        return current;
    }

    Sample const & front() const { return first; }
};

struct Context
{
    Sample land{};
};

struct Request
{
    bool required{};
    unsigned identity{};
};

struct Diagnostics
{
    bool fault{}, initialized{};

    struct Capabilities
    {
        bool tilt_aligned{};

        struct Available
        {
            bool available{};
        } heading, global_position;
    } capabilities;
};

struct Trace
{
    unsigned stage{}, process{}, gnss{}, magnetic{}, begin{}, provider{}, complete{}, bias{}, status{}, fusion{},
        output{}, innovations{};
    std::uint64_t now{}, context_id{}, input_id{}, received_id{}, received_time{};
    Request request{};
    bool model_available{};
    unsigned model_value{};
} trace;

struct Session
{
    bool ready{}, initial_fault{}, completion{}, completed_fault{};
    Diagnostics report{};
    Request request{};

    void process_imu(Sample const & sample, std::uint64_t now, Context const & context)
    {
        __ESBMC_assert(trace.stage == 1 && trace.process++ == 0 && now == trace.now &&
                           sample.identity == trace.input_id && context.land.identity == trace.context_id,
                       "Replay processes the real IMU and latest available land context before observations");
    }

    void receive_gnss(Sample const & sample, std::uint64_t now)
    {
        __ESBMC_assert(now == trace.now, "GNSS receipt uses the real IMU endpoint as arrival time");
        ++trace.gnss;
        trace.received_id = sample.identity;
        trace.received_time = sample.stamp.time_us;
    }

    void receive_magnetic(Sample const & sample, std::uint64_t now)
    {
        __ESBMC_assert(now == trace.now, "Magnetic receipt uses the real IMU endpoint as arrival time");
        ++trace.magnetic;
        trace.received_id = sample.identity;
        trace.received_time = sample.stamp.time_us;
    }

    bool fusion_ready() const { return ready; }

    void begin_fusion()
    {
        __ESBMC_assert(trace.stage == 3 && trace.begin++ == 0, "Replay begins delayed fusion after both drains");
        trace.stage = 4;
    }

    Request const & model_request() const { return request; }

    bool complete_fusion(std::optional<unsigned> const & model)
    {
        __ESBMC_assert(trace.stage == 4 && trace.complete++ == 0 && model.has_value() == trace.model_available,
                       "Replay completes one begun transaction with provider availability unchanged");
        if (model)
        {
            __ESBMC_assert(*model == trace.model_value, "Replay forwards the complete model identity");
        }
        trace.stage = 5;
        return completion;
    }

    bool fault() const { return completed_fault; }

    void update_bias_stability()
    {
        __ESBMC_assert((trace.stage == 3 || trace.stage == 5) && trace.bias++ == 0,
                       "Bias stability is updated after delayed work, including a faulted completion");
        trace.stage = 6;
    }

    Diagnostics diagnostics(std::uint64_t now) const
    {
        __ESBMC_assert(trace.stage == 6 && now == trace.now, "Diagnostics follow bias update at the same endpoint");
        return report;
    }

    unsigned take_innovations()
    {
        __ESBMC_assert(trace.output == 1 && trace.innovations++ == 0, "Innovations are drained after output");
        return 0;
    }
};

std::optional<unsigned> request_model(Request const & request)
{
    __ESBMC_assert(trace.stage == 4 && trace.provider++ == 0 && request.required &&
                       request.identity == trace.request.identity,
                   "Replay requests a model only for the current required request");
    trace.model_available = nondet_bool();
    trace.model_value = nondet_unsigned();
    return trace.model_available ? std::optional<unsigned>{trace.model_value} : std::nullopt;
}

void write_status(unsigned, Diagnostics const &, unsigned)
{
    __ESBMC_assert(trace.stage == 6 && trace.status++ == 0, "Replay writes status before fault handling");
}

void write_fusion(unsigned, Diagnostics const &, unsigned &)
{
    __ESBMC_assert(trace.status == 1 && trace.fusion++ == 0, "Replay writes fusion diagnostics before fault handling");
}

void write_current(unsigned, Session const &, std::uint64_t now, unsigned, unsigned)
{
    __ESBMC_assert(trace.fusion == 1 && now == trace.now && trace.output++ == 0,
                   "Current output follows diagnostics without replacing the current endpoint");
}

struct Tick
{
    Stream imu{}, land{}, gnss{}, magnetic{};
    Sample sample{};
    Session owner{};
    Session * session{&owner};
    Context context{};
    std::size_t land_index{}, gps_index{}, magnetic_index{};
    std::uint64_t seed_time{}, tilt_time{}, heading_time{}, navigation_time{}, magnetic_cutoff{};
    bool kitti_prior{}, withdraw_magnetic{};

    struct Config
    {
        bool model_provider{};
    } config;

    struct Parameters
    {
        unsigned session_id{};
    } parameters;

    unsigned states{}, status{}, fusion{}, recorded{}, plot_frame{};

    void land_step(std::uint64_t now)
    {
#include "replay_land_step.inc"
    }

    void gnss_step(std::uint64_t now)
    {
#include "replay_gnss_step.inc"
    }

    void magnetic_step(std::uint64_t now)
    {
#include "replay_magnetic_step.inc"
    }

    // Arbitrary finite repetitions of the separately checked cursor step. Only
    // its declared cursor/context/receipt effects occur; immutable streams and
    // the IMU endpoint cannot be written by a receiver.
    void drain_land()
    {
        auto const next = nondet_time();
        __ESBMC_assume(next >= land_index && next <= land.size());
        if (next != land_index)
        {
            context.land.time_us = nondet_time();
            context.land.identity = nondet_time();
            __ESBMC_assume(context.land.time_us <= sample.time_us);
        }
        land_index = next;
        trace.context_id = context.land.identity;
        trace.stage = 1;
    }

    void drain_gnss()
    {
        __ESBMC_assert(trace.stage == 1, "GNSS drain follows the current IMU step");
        auto const next = nondet_time();
        __ESBMC_assume(next >= gps_index && next <= gnss.size());
        gps_index = next;
        trace.stage = 2;
    }

    void drain_magnetic()
    {
        __ESBMC_assert(trace.stage == 2, "Magnetic drain follows GNSS and precedes delayed fusion");
        auto const next = nondet_time();
        __ESBMC_assume(next >= magnetic_index && next <= magnetic.size());
        magnetic_index = next;
        trace.stage = 3;
    }

    void tick(bool first)
    {
        // A real range-for reference aliases imu.front() only on its first item.
        auto const & sample = first ? imu.first : this->sample;
#include "replay_tick.inc"
    }
};

void cursor_domain(Tick & tick)
{
    __ESBMC_assume(tick.land_index <= tick.land.size() && tick.gps_index <= tick.gnss.size() &&
                   tick.magnetic_index <= tick.magnetic.size());
    tick.land.cursor = tick.land_index;
    tick.gnss.cursor = tick.gps_index;
    tick.magnetic.cursor = tick.magnetic_index;
    tick.session = &tick.owner;
}
} // namespace

extern "C" void verify_replay_land_step(Tick tick, std::uint64_t now)
{
    cursor_domain(tick);
    auto const before = tick.context.land;
    auto const index = tick.land_index;
    bool const consume = index < tick.land.size() && tick.land.current.time_us <= now;
    tick.land_step(now);
    __ESBMC_assert(tick.land_index == index + unsigned(consume) && tick.land_index <= tick.land.size(),
                   "Land drain advances exactly once iff available and not future, without overflow");
    __ESBMC_assert(tick.context.land.identity == (consume ? tick.land.current.identity : before.identity) &&
                       tick.context.land.time_us == (consume ? tick.land.current.time_us : before.time_us),
                   "Land context becomes the consumed record or retains the previous record on exit");
}

extern "C" void verify_replay_gnss_step(Tick tick, std::uint64_t now)
{
    cursor_domain(tick);
    trace.now = now;
    auto const index = tick.gps_index;
    bool const consume = index < tick.gnss.size() && tick.gnss.current.stamp.time_us <= now;
    tick.gnss_step(now);
    __ESBMC_assert(tick.gps_index == index + unsigned(consume) && tick.gps_index <= tick.gnss.size() &&
                       trace.gnss == unsigned(consume),
                   "GNSS drain advances and submits once iff its original timestamp is available");
    if (consume)
    {
        __ESBMC_assert(trace.received_id == tick.gnss.current.identity && trace.received_time <= now,
                       "GNSS drain submits the original immutable record");
    }
}

extern "C" void verify_replay_magnetic_step(Tick tick, std::uint64_t now)
{
    cursor_domain(tick);
    trace.now = now;
    auto const index = tick.magnetic_index;
    bool const consume = index < tick.magnetic.size() && tick.magnetic.current.stamp.time_us <= now;
    bool const submit = consume && tick.magnetic_cutoff == 0;
    tick.magnetic_step(now);
    __ESBMC_assert(tick.magnetic_index == index + unsigned(consume) && tick.magnetic_index <= tick.magnetic.size() &&
                       trace.magnetic == unsigned(submit),
                   "Magnetic drain retires each available event once even after deliberate withdrawal");
    if (submit)
    {
        __ESBMC_assert(trace.received_id == tick.magnetic.current.identity && trace.received_time <= now,
                       "Magnetic drain submits the original immutable record");
    }
}

extern "C" void verify_replay_tick(Tick tick, bool first)
{
    cursor_domain(tick);
    auto const & sample = first ? tick.imu.first : tick.sample;
    __ESBMC_assume(sample.time_us > 0);
    // Host CSV admission supplies increasing, finite nonempty streams; the
    // first KITTI endpoint has already been seeded by initialize_navigation.
    trace.now = sample.time_us;
    trace.input_id = sample.identity;
    trace.request = tick.owner.request;
    tick.sample.time_us = sample.time_us;
    auto const seed = tick.seed_time, tilt = tick.tilt_time, heading = tick.heading_time,
               navigation = tick.navigation_time, cutoff = tick.magnetic_cutoff;
    bool failed = false;
    try
    {
        tick.tick(first);
    }
    catch (...)
    {
        failed = true;
    }
    bool const incomplete = tick.owner.ready && !tick.owner.completion && !tick.owner.completed_fault;
    bool const reported_fault = !incomplete && tick.owner.report.fault;
    __ESBMC_assert(failed == (incomplete || reported_fault),
                   "Replay stops for incomplete transaction or reported fault");
    __ESBMC_assert(
        trace.process == unsigned(!tick.kitti_prior || !first) && trace.begin == unsigned(tick.owner.ready) &&
            trace.complete == trace.begin &&
            trace.provider == unsigned(tick.owner.ready && tick.config.model_provider && tick.owner.request.required),
        "One current IMU step, one optional transaction and one required provider; the KITTI seed is not duplicated");
    __ESBMC_assert(trace.bias == unsigned(!incomplete) && trace.status == unsigned(!incomplete) &&
                       trace.fusion == unsigned(!incomplete) && trace.output == unsigned(!failed) &&
                       trace.innovations == unsigned(!failed),
                   "Diagnostics precede fault exit and failed transactions never write current output");
    auto const & d = tick.owner.report;
    __ESBMC_assert(
        tick.seed_time == (!failed && d.initialized && seed == 0 ? trace.now : seed) &&
            tick.tilt_time == (!failed && d.capabilities.tilt_aligned && tilt == 0 ? trace.now : tilt) &&
            tick.heading_time == (!failed && d.capabilities.heading.available && heading == 0 ? trace.now : heading) &&
            tick.navigation_time ==
                (!failed && d.capabilities.global_position.available && navigation == 0 ? trace.now : navigation) &&
            tick.magnetic_cutoff ==
                (!failed && d.capabilities.heading.available && heading == 0 && tick.withdraw_magnetic ? trace.now
                                                                                                       : cutoff),
        "First-availability timestamps and deliberate withdrawal update only after nonfaulted diagnostics");
}
