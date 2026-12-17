// SPDX-License-Identifier: BSD-3-Clause

#include "../imu_owner_support.hpp"
#include "integrated_history.hpp"

namespace integrated_proof
{
// Isolate the history transaction from the schedule and seed producers.
// Validation is a single stable reply for the expected parameter record.
Parameters requested;
bool valid;
History * target;
Input const * first;
std::uint64_t arrival;
bool admitted, seeded;
unsigned admissions, seeds;
Owner seed_state{{}};
} // namespace integrated_proof

namespace formal_eskf::runtime
{
using namespace integrated_proof;

template <> bool Owner::valid_parameters() const
{
    __ESBMC_assert(same_parameters(m_parameters, requested), "Validate the requested accumulator");
    return valid;
}

template <> bool valid_imu_input<Linalg>(Input const & input, std::uint64_t now, ImuTiming const & timing)
{
    __ESBMC_assert(&input == first && now == arrival && &timing == &target->m_producer,
                   "Seed admission uses this input, arrival and producer timing");
    ++admissions;
    return admitted;
}

template <> Status Owner::seed(std::uint64_t time, ImuSource const & source)
{
    __ESBMC_assert(this == &target->m_accumulator && time == first->time_us && same_source(source, first->source),
                   "Seed the owned accumulator at the admitted time and source");
    ++seeds;
    if (!seeded)
    {
        return Status::domain_error;
    }
    *this = seed_state;
    return Status::success;
}
} // namespace formal_eskf::runtime

namespace integrated_proof
{
void setup(History & h, Parameters const & p, ImuTiming retention, bool accepts)
{
    requested = p;
    valid = accepts;
    auto const old = h.m_accumulator;
    auto const timing = h.m_retention;
    bool const ok = !h.m_previous.time_us && !h.m_samples.m_length && accepts && valid_imu_timing(retention) &&
                    p.maximum_duration_us <= retention.maximum_interval_us;
    bool const result = h.configure_accumulation(p, retention);
    Owner const fresh{p};
    __ESBMC_assert(result == ok && same_owner(h.m_accumulator, ok ? fresh : old) &&
                       imu_proof::same_timing(h.m_retention, ok ? retention : timing),
                   "Only an idle unallocated history can install compatible accumulation and retention");
}

void configure(History & h, TimingParameters const & p, ImuTiming producer, bool accepts)
{
    requested = h.m_accumulator.m_parameters;
    valid = accepts;
    auto const config = h.m_configuration;
    auto const old = h.m_producer;
    auto const length = h.m_samples.m_length;
    auto const count = h.m_samples.m_count;
    auto const oldest = h.m_samples.m_oldest;
    auto const write = h.m_samples.m_write;
    TimingConfiguration proposed{};
    bool const ok = h.m_previous.time_us == 0 && h.m_fault == Fault::none && accepts && valid_imu_timing(producer) &&
                    configure_timing(p, h.m_retention, capacity, proposed);
    bool const preflight = h.can_configure(p, producer);
    bool const result = h.configure(p, producer);
    bool const clear = ok && proposed.imu_length != length;
    __ESBMC_assert(preflight == ok && result == ok && imu_proof::same_timing(h.m_producer, ok ? producer : old) &&
                       imu_proof::same_configuration(h.configuration(), ok ? proposed : config),
                   "Preflight and commit agree on producer admission and retention sizing");
    __ESBMC_assert(h.m_samples.m_length == (ok ? proposed.imu_length : length) && h.entries() == (clear ? 0 : count) &&
                       h.m_samples.m_oldest == (clear ? 0 : oldest) && h.m_samples.m_write == (clear ? 0 : write),
                   "Only a changed length clears the retained cursors");
}

void seed(History & h, Input const & input, std::uint64_t now, bool accepted, bool success, Owner const & after)
{
    target = &h;
    first = &input;
    arrival = now;
    admitted = accepted;
    seeded = success;
    seed_state = after;
    admissions = seeds = 0;
    auto const old = h.m_accumulator;
    auto const previous = h.m_previous;
    auto const fusion = h.m_fusion_time_us;
    auto const latest = h.m_latest;
    auto const count = h.m_samples.m_count;
    auto const emitted = h.m_emitted;
    bool const ready = h.m_samples.m_length != 0 && !previous.time_us && h.m_fault == Fault::none;
    bool const ok = ready && accepted && success;
    bool const result = h.seed(input, now);
    __ESBMC_assert(result == ok && admissions == unsigned(ready) && seeds == unsigned(ready && accepted) &&
                       same_input(h.m_previous, ok ? input : previous) &&
                       h.fusion_time_us() == (ok ? input.time_us : fusion) &&
                       same_owner(h.m_accumulator, ok ? after : old),
                   "Commit the accepted seed and both clocks together");
    __ESBMC_assert(h.entries() == count && h.m_emitted == emitted && same_interval(h.m_latest, latest),
                   "Seeding does not publish a raw interval or an aggregate");
}

void reset(History & h)
{
    auto const config = h.m_configuration;
    auto const producer = h.m_producer;
    auto const retention = h.m_retention;
    auto const length = h.m_samples.m_length;
    Owner const fresh{h.m_accumulator.m_parameters};
    h.reset();
    __ESBMC_assert(imu_proof::same_configuration(h.configuration(), config) &&
                       imu_proof::same_timing(h.m_producer, producer) &&
                       imu_proof::same_timing(h.m_retention, retention) && h.m_samples.m_length == length &&
                       !h.entries() && !h.m_samples.m_oldest && !h.m_samples.m_write,
                   "Reset retains sizing and both timing profiles but clears cursors");
    __ESBMC_assert(same_owner(h.m_accumulator, fresh) && !h.m_emitted && !h.fusion_time_us() &&
                       h.status() == Status::success && h.fault() == Fault::none && same_input(h.m_previous, Input{}) &&
                       same_interval(h.m_latest, Interval{}),
                   "Reset clears seed, partial group, raw input and fault latches");
    for (std::size_t i = 0; i < capacity; ++i)
    {
        __ESBMC_assert(same_group(h.m_samples.m_samples[i], Group{}),
                       "Clear all aggregate slots including inactive storage");
    }
}
} // namespace integrated_proof

using namespace integrated_proof;

void verify_session_aggregate_setup(History history, Parameters p, ImuTiming retention, bool accepts)
{
    setup(history, p, retention, accepts);
}

void verify_session_aggregate_configuration(History history, TimingParameters p, ImuTiming producer, bool accepts)
{
    configure(history, p, producer, accepts);
}

void verify_session_aggregate_seed(History history, Input input, std::uint64_t now, bool accepted, bool success,
                                   Owner after)
{
    seed(history, input, now, accepted, success, after);
}

void verify_session_aggregate_reset(History history) { reset(history); }
