// SPDX-License-Identifier: BSD-3-Clause

#include "observation_block.hpp"

namespace record_proof
{
using namespace selection_proof;
using session_proof::Record;
using Ring = formal_eskf::runtime::RingBuffer<Record, Layout::context_capacity>;
Ring const * destination;
Record const * newest;
Context supplied, expected;
unsigned reads;
unsigned pushes;
} // namespace record_proof

namespace formal_eskf::runtime
{
// verify_session_context_record supplies fieldwise unpacking. Bind the
// borrowed receiver before using an arbitrary result of that operation.
template <> record_proof::Context record_proof::Record::context() const
{
    using namespace record_proof;
    __ESBMC_assert(this == newest && reads == 0, "Read only the actual newest compact context");
    ++reads;
    return supplied;
}

// verify_observation_push covers the write and every other physical slot.
// No access to the buffer follows this call in record_imu.
template <> void record_proof::Ring::push(record_proof::Record const & value)
{
    using namespace record_proof;
    __ESBMC_assert(this == destination && reads == 1 && pushes == 0, "Only enqueue one context on the selected ring");
    ++pushes;
    __ESBMC_assert(session_proof::same_record(value, Record{expected}),
                   "Append the newest eligible land and vehicle records at the actual IMU endpoint");
}
} // namespace formal_eskf::runtime

namespace record_proof
{
void check(Observations & history, Observations::interval_type const & interval, Context const & incoming)
{
    auto & ring = history.m_context;
    constexpr auto capacity = Layout::context_capacity;
    assume_ring<capacity>(ring);
    // A seed writes its context before publishing the first nonzero clock.
    __ESBMC_assume(history.m_seed_time_us == 0 || ring.m_count > 0);
    ObservationBlock block(history);
    auto & frame = block.frame;
    auto const end = interval.time_us;
    auto const & timing = frame.timing.imu;
    bool const append = frame.seed != 0 && frame.latest == interval.start_time_us && end == interval.sample.time_us &&
                        end > frame.latest && end - frame.latest >= timing.minimum_period_us &&
                        end - frame.latest <= timing.maximum_interval_us;
    newest = nullptr;
    destination = &ring;
    pushes = reads = 0;
    if (append)
    {
        auto const last = (ring.m_oldest + ring.m_count - 1) % capacity;
        newest = &ring.m_samples[last];
        expected.time_us = end;
        auto const land = incoming.land.time_us;
        auto const vehicle = incoming.vehicle.time_us;
        expected.land = supplied.land.time_us < land && land <= end ? incoming.land : supplied.land;
        expected.vehicle = supplied.vehicle.time_us < vehicle && vehicle <= end ? incoming.vehicle : supplied.vehicle;
        frame.latest = end;
    }

    bool const accepted = history.record_imu(interval, incoming.land, incoming.vehicle);

    __ESBMC_assert(accepted == append && reads == unsigned(append) && pushes == reads,
                   "Admit only consecutive real endpoints in the inclusive IMU window");
    block.check(history);
    destination = nullptr;
}
} // namespace record_proof

void verify_session_record_context(session_proof::Observations history,
                                   session_proof::Observations::interval_type interval, session_proof::Context context,
                                   session_proof::Context previous)
{
    record_proof::supplied = previous;
    record_proof::check(history, interval, context);
}
