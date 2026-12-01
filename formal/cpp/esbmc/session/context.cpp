// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

using namespace session_proof;

using Ring = formal_eskf::runtime::RingBuffer<Record, Layout::context_capacity>;

void verify_session_context_record(Context input, Record stored)
{
    auto const saved_input = input;
    auto const saved_stored = stored;
    Record const packed{input};
    __ESBMC_assert(packed.time_us == input.time_us && packed.land_time_us == input.land.time_us &&
                       packed.vehicle_time_us == input.vehicle.time_us && packed.land_known == input.land.known &&
                       packed.landed == input.land.landed && packed.at_rest == input.land.at_rest &&
                       packed.in_ground_effect == input.land.in_ground_effect &&
                       packed.vehicle_known == input.vehicle.known && packed.armed == input.vehicle.armed &&
                       packed.fixed_wing == input.vehicle.fixed_wing,
                   "Compact context retains every epoch and boolean without interpreting unknown payloads");
    __ESBMC_assert(same_context(packed.context(), input), "Packing and unpacking preserves the complete context");
    Record const unpacked{stored.context()};
    __ESBMC_assert(same_record(unpacked, stored), "Unpacking and packing preserves every compact record field");
    __ESBMC_assert(same_context(input, saved_input) && same_record(stored, saved_stored),
                   "Context conversions preserve both input representations");
}

void verify_session_context_snapshot(Context previous, Context incoming, std::uint64_t epoch)
{
    auto const saved_previous = previous;
    auto const saved_incoming = incoming;
    Context expected = previous;
    expected.time_us = epoch;
    if (incoming.land.time_us > previous.land.time_us && incoming.land.time_us <= epoch)
    {
        expected.land = incoming.land;
    }
    if (incoming.vehicle.time_us > previous.vehicle.time_us && incoming.vehicle.time_us <= epoch)
    {
        expected.vehicle = incoming.vehicle;
    }
    auto const result = Observations::snapshot(previous, epoch, incoming.land, incoming.vehicle);
    __ESBMC_assert(same_context(result, expected),
                   "Context snapshot independently admits each strictly newer source at or before the common epoch");
    __ESBMC_assert(same_context(previous, saved_previous) && same_context(incoming, saved_incoming),
                   "Context snapshot preserves both supplied contexts");
}

void check_session_context_seed_push(Ring & ring, Record input)
{
    constexpr unsigned capacity = Layout::context_capacity;
    // First-seed metadata only; all stored payloads, including inactive slots,
    // remain arbitrary. Snapshot scalar fields instead of a symbolic aggregate.
    __ESBMC_assume(ring.m_length == capacity && ring.m_count == 0 && ring.m_oldest == 0 && ring.m_write == 0);
    ring.m_write = 0;
    std::uint64_t clocks[capacity][3];
    bool flags[capacity][7];
    for (unsigned slot = 0; slot < capacity; ++slot)
    {
        auto const & cell = ring.m_samples[slot];
        clocks[slot][0] = cell.time_us;
        clocks[slot][1] = cell.land_time_us;
        clocks[slot][2] = cell.vehicle_time_us;
        flags[slot][0] = cell.land_known;
        flags[slot][1] = cell.landed;
        flags[slot][2] = cell.at_rest;
        flags[slot][3] = cell.in_ground_effect;
        flags[slot][4] = cell.vehicle_known;
        flags[slot][5] = cell.armed;
        flags[slot][6] = cell.fixed_wing;
    }
    auto const old_input = input;
    ring.push(input);
    __ESBMC_assert(ring.m_length == capacity && ring.m_write == 1 && ring.m_oldest == 0 && ring.m_count == 1,
                   "First context push retains capacity and advances only the write index and entry count");
    __ESBMC_assert(same_record(ring.m_samples[0], old_input),
                   "Typed context storage publishes every field in the first destination");
    for (unsigned slot = 1; slot < capacity; ++slot)
    {
        auto const & cell = ring.m_samples[slot];
        __ESBMC_assert(cell.time_us == clocks[slot][0] && cell.land_time_us == clocks[slot][1] &&
                           cell.vehicle_time_us == clocks[slot][2] && cell.land_known == flags[slot][0] &&
                           cell.landed == flags[slot][1] && cell.at_rest == flags[slot][2] &&
                           cell.in_ground_effect == flags[slot][3] && cell.vehicle_known == flags[slot][4] &&
                           cell.armed == flags[slot][5] && cell.fixed_wing == flags[slot][6],
                       "First context push preserves every field of every other physical slot");
    }
    __ESBMC_assert(same_record(input, old_input), "Typed context push preserves the complete separate input");
}

void verify_session_context_seed_push(Ring ring, Record input) { check_session_context_seed_push(ring, input); }

void verify_session_startup_context(Session owner, std::uint64_t epoch, std::uint64_t maximum_age)
{
    auto const input = owner.m_context;
    auto const result = owner.startup_context(epoch, maximum_age);
    bool const land_known = input.land.known && input.land.time_us <= epoch && epoch - input.land.time_us < maximum_age;
    bool const vehicle_known =
        input.vehicle.known && input.vehicle.time_us <= epoch && epoch - input.vehicle.time_us < maximum_age;
    __ESBMC_assert(result.time_us == epoch && result.land.known == land_known && result.vehicle.known == vehicle_known,
                   "Startup context shares the seed epoch and uses strict age boundaries without underflow");
    __ESBMC_assert(result.land.time_us == input.land.time_us && result.land.at_rest == input.land.at_rest &&
                       result.land.landed == input.land.landed &&
                       result.land.in_ground_effect == input.land.in_ground_effect &&
                       result.vehicle.time_us == input.vehicle.time_us && result.vehicle.armed == input.vehicle.armed &&
                       result.vehicle.fixed_wing == input.vehicle.fixed_wing,
                   "Startup context retains complete source epochs and payloads while qualifying their known bits");
    __ESBMC_assert(
        owner.m_context.land.time_us == input.land.time_us && owner.m_context.land.known == input.land.known &&
            owner.m_context.land.landed == input.land.landed && owner.m_context.land.at_rest == input.land.at_rest &&
            owner.m_context.land.in_ground_effect == input.land.in_ground_effect &&
            owner.m_context.vehicle.time_us == input.vehicle.time_us &&
            owner.m_context.vehicle.known == input.vehicle.known &&
            owner.m_context.vehicle.armed == input.vehicle.armed &&
            owner.m_context.vehicle.fixed_wing == input.vehicle.fixed_wing,
        "Startup context qualification preserves the original received context");
}
