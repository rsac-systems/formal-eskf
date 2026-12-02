// SPDX-License-Identifier: BSD-3-Clause

#include "selection_contract.hpp"

namespace selection_proof
{
using Record = Observations::ContextRecord;
using ContextRing = formal_eskf::runtime::RingBuffer<Record, Layout::context_capacity>;
Observations const * context_owner;
Record const * context_record;
std::size_t context_index;
unsigned context_reads;
} // namespace selection_proof

namespace formal_eskf::runtime
{
template <> selection_proof::Record const & selection_proof::ContextRing::operator[](std::size_t index) const
{
    using namespace selection_proof;
    __ESBMC_assert(context_owner != nullptr && this == &context_owner->m_context && index == context_index &&
                       context_reads++ == 0,
                   "Context step reads the exact physical slot from its own ring once");
    return *context_record;
}
} // namespace formal_eskf::runtime

#include <context_step.hpp>

namespace selection_proof
{
void check_context_step(Observations & owner, std::size_t cursor, std::uint64_t time, std::uint64_t maximum_age,
                        Context & output, unsigned watched, Record const & record)
{
    assume_ring<Layout::context_capacity>(owner.m_context);
    __ESBMC_assume(cursor < Layout::context_capacity && watched < Layout::context_capacity);
    auto const index = cursor == 0 ? Layout::context_capacity - 1 : cursor - 1;
    context_owner = &owner;
    context_record = &record;
    context_index = index;
    context_reads = 0;
    Context expected = output;
    ObservationFrame const before(owner, watched);
    // The first loop cursor comes from this actual source prefix. Later step
    // cursors remain arbitrary; the separate induction connects iterations.
    auto const initial = observation_steps::context_initialize(owner);
    __ESBMC_assert(initial == owner.m_context.m_write && initial < Layout::context_capacity,
                   "Context initialization uses the exact bounded write cursor");
    bool const stopped = record.time_us <= time;
    if (stopped)
    {
        expected = {};
        if (time - record.time_us < owner.m_timing.imu.maximum_interval_us)
        {
            expected.time_us = record.time_us;
            expected.land = {record.land_time_us, record.land_known && time - record.land_time_us < maximum_age,
                             record.landed, record.at_rest, record.in_ground_effect};
            expected.vehicle = {record.vehicle_time_us,
                                record.vehicle_known && time - record.vehicle_time_us < maximum_age, record.armed,
                                record.fixed_wing};
        }
    }

    bool const stop = observation_steps::context_step(owner, cursor, time, maximum_age, output);

    __ESBMC_assert(context_reads == 1 && stop == stopped && cursor == index &&
                       session_proof::same_context(output, expected),
                   "Context step retains future output or publishes exact stale/fresh fields and independent ages");
    before.check(owner);
}

void check_context_empty(Observations & owner, std::uint64_t time, std::uint64_t age, unsigned watched)
{
    assume_ring<Layout::context_capacity>(owner.m_context);
    __ESBMC_assume(owner.m_context.m_count == 0 && watched < Layout::context_capacity);
    owner.m_context.m_count = 0;
    owner.m_context.m_write = owner.m_context.m_oldest;
    ObservationFrame const before(owner, watched);
    context_owner = nullptr;
    context_reads = 0;

    auto const output = owner.lookup_context(time, age);

    __ESBMC_assert(context_reads == 0 && session_proof::same_context(output, Context{}),
                   "Actual empty context lookup is completely unknown");
    before.check(owner);
}
} // namespace selection_proof

void verify_session_context_step(session_proof::Observations owner, std::size_t cursor, std::uint64_t time,
                                 std::uint64_t age, session_proof::Context output, unsigned watched,
                                 selection_proof::Record record)
{
    selection_proof::check_context_step(owner, cursor, time, age, output, watched, record);
}

void verify_session_context_empty(session_proof::Observations owner, std::uint64_t time, std::uint64_t age,
                                  unsigned watched)
{
    selection_proof::check_context_empty(owner, time, age, watched);
}
