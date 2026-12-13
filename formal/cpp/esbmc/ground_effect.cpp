// SPDX-License-Identifier: BSD-3-Clause

#include <array>
#include <algorithm>
#include <cstdint>
#include <limits>
#define private public
#include <formal_eskf/runtime/sensors/height/ground_effect.hpp>
#undef private

extern void __ESBMC_assume(bool);
extern void __ESBMC_assert(bool, char const *);

namespace ground_effect_proof
{
using Event = formal_eskf::runtime::GroundEffectEvent;
using Owner = formal_eskf::runtime::GroundEffect<64>;
using Ring = formal_eskf::runtime::RingBuffer<Event, 64>;
constexpr unsigned capacity = 64;

bool same_event(Event const & a, Event const & b)
{
    return a.time_us == b.time_us && a.land_time_us == b.land_time_us && a.vehicle_time_us == b.vehicle_time_us &&
           a.half_period_us == b.half_period_us && a.sources == b.sources && a.in_air == b.in_air &&
           a.fixed_wing == b.fixed_wing && a.request == b.request;
}

bool same_state(Owner::State const & a, Owner::State const & b)
{
    return same_event(a.event, b.event) && a.evaluation_time_us == b.evaluation_time_us &&
           a.adoption_time_us == b.adoption_time_us && a.last_detection_us == b.last_detection_us &&
           a.active == b.active;
}

bool same_counts(Owner::Counts const & a, Owner::Counts const & b)
{
    return a.admitted == b.admitted && a.rejected == b.rejected && a.rate_rejected == b.rate_rejected &&
           a.overwritten == b.overwritten && a.expired == b.expired && a.superseded == b.superseded &&
           a.selected == b.selected;
}

std::size_t slot(std::size_t oldest, std::size_t offset, std::size_t length)
{
    auto const sum = oldest + offset;
    return sum < length ? sum : sum - length;
}

// A fieldwise ledger keeps every physical payload, including inactive slots.
// It is an oracle only; all production ring operations execute their real body.
struct Snapshot
{
    Event events[capacity];
    Owner::State state;
    Owner::Counts counts;
    std::uint64_t hold, processing, selection;
    std::size_t length, oldest, write, count;

    explicit Snapshot(Owner const & owner, bool capture_events = true)
        : state(owner.m_state), counts(owner.m_counts), hold(owner.m_hold_us), processing(owner.m_last_processing_us),
          selection(owner.m_last_selection_us), length(owner.m_history.m_length), oldest(owner.m_history.m_oldest),
          write(owner.m_history.m_write), count(owner.m_history.m_count)
    {
        if (!capture_events)
        {
            return;
        }
        for (unsigned index = 0; index < capacity; ++index)
        {
            auto const & input = owner.m_history.m_samples[index];
            auto & output = events[index];
            output.time_us = input.time_us;
            output.land_time_us = input.land_time_us;
            output.vehicle_time_us = input.vehicle_time_us;
            output.half_period_us = input.half_period_us;
            output.sources = input.sources;
            output.in_air = input.in_air;
            output.fixed_wing = input.fixed_wing;
            output.request = input.request;
        }
    }
};

void restore(Owner & owner, Snapshot const & snapshot)
{
    auto & ring = owner.m_history;
    ring.m_length = snapshot.length;
    ring.m_oldest = snapshot.oldest;
    ring.m_write = snapshot.write;
    ring.m_count = snapshot.count;
    for (unsigned index = 0; index < capacity; ++index)
    {
        ring.m_samples[index] = snapshot.events[index];
    }
    owner.m_state = snapshot.state;
    owner.m_counts = snapshot.counts;
    owner.m_hold_us = snapshot.hold;
    owner.m_last_processing_us = snapshot.processing;
    owner.m_last_selection_us = snapshot.selection;
}

void valid_metadata(Owner const & owner)
{
    auto const & ring = owner.m_history;
    __ESBMC_assume(ring.m_length >= 2 && ring.m_length <= capacity && ring.m_count <= ring.m_length &&
                   ring.m_oldest < ring.m_length && ring.m_write == slot(ring.m_oldest, ring.m_count, ring.m_length));
}

struct Metadata
{
    std::uint8_t length, oldest, count;
};

void set_metadata(Owner & owner, Metadata metadata)
{
    // Every valid size_t metadata tuple is represented: capacity is sixty-four,
    // count <= length, oldest < length, and write is uniquely determined.
    // Payloads, clocks, policy and counters remain arbitrary and unchanged.
    static_assert(capacity <= std::numeric_limits<std::uint8_t>::max());
    __ESBMC_assume(metadata.length >= 2 && metadata.length <= capacity && metadata.oldest < metadata.length &&
                   metadata.count <= metadata.length);
    auto & ring = owner.m_history;
    ring.m_length = metadata.length;
    ring.m_oldest = metadata.oldest;
    ring.m_count = metadata.count;
    ring.m_write = slot(ring.m_oldest, ring.m_count, ring.m_length);
}

std::size_t expected_length(std::uint64_t delay, std::uint32_t period)
{
    // Preserve the public arithmetic admission limit over the complete domain.
    // Below one period, round(1.5 * delay/period) cannot reach two. At or
    // above one period it is >= ceil(delay/period), so the ceiling caps it.
    // This independently simplified oracle needs no widened integer division.
    using Wide = unsigned __int128;
    bool const arithmetic = period != 0 && Wide{3} * delay + period <= std::numeric_limits<std::uint64_t>::max();
    std::uint64_t length = 0;
    if (arithmetic && delay >= period)
    {
        auto const ceiling = delay / period + (delay % period != 0);
        length = ceiling < 2 ? 2 : ceiling;
    }
    return arithmetic && length >= 2 && length <= capacity ? std::size_t(length) : 0;
}

void check_length(std::uint64_t delay, std::uint32_t period)
{
    __ESBMC_assert(Owner::required_length(delay, period) == expected_length(delay, period),
                   "Ground effect capacity uses checked rounded delay and bounded ceiling");
}

void check_configuration(Owner & owner, std::uint64_t delay, std::uint32_t period, std::uint64_t hold)
{
    // Configuration consumes no existing cursor; changed lengths reset them.
    Snapshot before(owner);
    auto const length = expected_length(delay, period);
    bool const accepted =
        length != 0 && hold != 0 && before.state.evaluation_time_us == 0 && before.counts.admitted == 0;
    bool const reset = accepted && length != before.length;
    __ESBMC_assert(owner.configure(delay, period, hold) == accepted,
                   "Ground effect configuration rejects invalid capacity, zero hold or an active session");
    __ESBMC_assert(same_state(owner.m_state, before.state) && same_counts(owner.m_counts, before.counts) &&
                       owner.m_last_processing_us == before.processing &&
                       owner.m_last_selection_us == before.selection &&
                       owner.m_hold_us == (accepted ? hold : before.hold),
                   "Ground effect configuration preserves the latch and admission bookkeeping");
    auto const & ring = owner.m_history;
    __ESBMC_assert(ring.m_length == (accepted ? length : before.length) && ring.m_count == (reset ? 0 : before.count) &&
                       ring.m_oldest == (reset ? 0 : before.oldest) && ring.m_write == (reset ? 0 : before.write),
                   "Ground effect configuration resets history only when its length changes");
    bool equal = true;
    for (unsigned index = 0; index < capacity; ++index)
    {
        equal = same_event(ring.m_samples[index], reset ? Event{} : before.events[index]) && equal;
    }
    __ESBMC_assert(equal, "Ground effect configuration preserves or resets every complete physical event");
}

void check_push(Owner & owner, Event event, std::uint32_t half_period, std::uint64_t lag, unsigned observed = capacity)
{
    valid_metadata(owner);
    Snapshot before(owner, observed >= capacity);
    Event previous;
    if (observed < capacity)
    {
        previous = owner.m_history.m_samples[observed];
    }
    auto const original = event;
    bool const source_update = (event.sources & Event::land_updated) || (event.sources & Event::vehicle_updated);
    bool const input_ok = before.hold != 0 && event.half_period_us == 0 && event.time_us > half_period &&
                          event.time_us > before.processing && source_update &&
                          (event.sources & ~Event::all_sources) == 0;
    bool const new_selection = input_ok && event.time_us - half_period > before.selection;
    bool const rate_rejected = new_selection && before.selection != 0 &&
                               event.time_us - half_period - before.selection < lag / (before.length - 1);
    bool const accepted = new_selection && !rate_rejected;
    bool const full = before.count == before.length;
    auto expected_counts = before.counts;
    expected_counts.admitted += accepted;
    expected_counts.rejected += !accepted;
    expected_counts.rate_rejected += rate_rejected;
    expected_counts.overwritten += accepted && full;

    __ESBMC_assert(owner.push(event, half_period, lag) == accepted,
                   "Ground effect admits only new source events with valid shifted time and rate");
    __ESBMC_assert(same_counts(owner.m_counts, expected_counts) && same_state(owner.m_state, before.state) &&
                       owner.m_hold_us == before.hold &&
                       owner.m_last_processing_us == (accepted ? original.time_us : before.processing) &&
                       owner.m_last_selection_us == (accepted ? original.time_us - half_period : before.selection),
                   "Ground effect admission accounts once without changing its latch or configuration");
    auto const & ring = owner.m_history;
    __ESBMC_assert(ring.m_length == before.length && ring.m_count == before.count + unsigned(accepted && !full) &&
                       ring.m_oldest == (accepted && full ? slot(before.oldest, 1, before.length) : before.oldest) &&
                       ring.m_write == (accepted ? slot(before.write, 1, before.length) : before.write),
                   "Ground effect admission changes only the selected ring cursor and occupancy");
    // The proof entry quantifies observed over every physical slot. Native
    // controls also retain the all-slot oracle and compare every projection.
    if (observed < capacity)
    {
        if (accepted && observed == before.write)
        {
            previous = original;
            previous.time_us -= half_period;
            previous.half_period_us = half_period;
        }
        __ESBMC_assert(same_event(ring.m_samples[observed], previous),
                       "Ground effect stores all event fields and changes exactly one physical slot");
    }
    else
    {
        bool equal = true;
        for (unsigned index = 0; index < capacity; ++index)
        {
            auto expected = before.events[index];
            if (accepted && index == before.write)
            {
                expected = original;
                expected.time_us -= half_period;
                expected.half_period_us = half_period;
            }
            equal = same_event(ring.m_samples[index], expected) && equal;
        }
        __ESBMC_assert(equal, "Ground effect stores all event fields and changes exactly one physical slot");
    }
}

void check_update(Owner & owner, std::uint64_t time)
{
    valid_metadata(owner);
    Snapshot before(owner);
    for (std::size_t offset = 0; offset < before.count; ++offset)
    {
        auto const current = before.events[slot(before.oldest, offset, before.length)].time_us;
        __ESBMC_assume(current != 0);
        if (offset != 0)
        {
            __ESBMC_assume(before.events[slot(before.oldest, offset - 1, before.length)].time_us < current);
        }
    }
    __ESBMC_assume(before.state.last_detection_us <= before.state.evaluation_time_us);
    bool const accepted = before.hold != 0 && time != 0 && time > before.state.evaluation_time_us;
    auto expected_state = before.state;
    auto expected_counts = before.counts;
    std::size_t retired = 0, eligible = 0;
    if (accepted)
    {
        // The ascending ledger selects the last eligible event and classifies
        // all retired entries. Production scans the ring in the reverse order.
        for (std::size_t offset = 0; offset < before.count; ++offset)
        {
            auto const & event = before.events[slot(before.oldest, offset, before.length)];
            if (event.time_us <= time)
            {
                ++retired;
                if (time - event.time_us < Ring::default_max_age_us)
                {
                    ++eligible;
                    expected_state.event = event;
                }
                else
                {
                    ++expected_counts.expired;
                }
            }
        }
        expected_state.evaluation_time_us = time;
        if (eligible != 0)
        {
            expected_state.adoption_time_us = time;
            ++expected_counts.selected;
            expected_counts.superseded += eligible - 1;
        }
        bool const permitted = expected_state.event.in_air && !expected_state.event.fixed_wing;
        bool const renew = permitted && eligible != 0 && expected_state.event.request;
        expected_state.active =
            permitted && (renew || (before.state.active && time - before.state.last_detection_us <= before.hold));
        if (renew)
        {
            expected_state.last_detection_us = time;
        }
    }
#if FORMAL_ESKF_PROOF_GROUND_STEPS
    Owner composed;
    restore(composed, before);
    std::size_t counted = 0;
    bool const admitted = composed.proof_initialize(time, counted);
    if (admitted)
    {
        std::size_t due = 0;
        for (; due < composed.m_history.entries(); ++due)
        {
            if (!composed.proof_count_step(time, due, counted))
            {
                break;
            }
        }
        __ESBMC_assert(due == retired, "Ground source prefix matches the full ledger");
        Event event;
        bool const selected = composed.proof_select(time, due, event);
        __ESBMC_assert(selected == (counted != 0), "Ground source loops agree on the eligible population");
        __ESBMC_assert(composed.proof_finish(time, event, selected, counted), "Ground source suffix completes");
    }
    __ESBMC_assert(admitted == accepted, "Ground source phases retain the original admission result");
#endif
    __ESBMC_assert(owner.update(time) == accepted, "Ground effect evaluates only increasing configured endpoints");
    __ESBMC_assert(same_state(owner.m_state, expected_state) && same_counts(owner.m_counts, expected_counts),
                   "Ground effect adopts the newest eligible event and applies hold expiry without false renewal");
    __ESBMC_assert(owner.m_hold_us == before.hold && owner.m_last_processing_us == before.processing &&
                       owner.m_last_selection_us == before.selection,
                   "Ground effect delayed evaluation preserves admission clocks and configured hold");
    auto const & ring = owner.m_history;
    __ESBMC_assert(ring.m_length == before.length && ring.m_count == before.count - retired &&
                       ring.m_oldest == slot(before.oldest, retired, before.length) && ring.m_write == before.write,
                   "Ground effect retires all and only nonfuture events");
    bool equal = true;
    for (unsigned index = 0; index < capacity; ++index)
    {
        auto expected = before.events[index];
        auto const distance = index >= before.oldest ? index - before.oldest : index + before.length - before.oldest;
        if (index < before.length && distance < retired)
        {
            expected.time_us = 0;
        }
        equal = same_event(ring.m_samples[index], expected) && equal;
    }
    __ESBMC_assert(equal, "Ground effect retirement clears only retired timestamps and retains all payloads");
#if FORMAL_ESKF_PROOF_GROUND_STEPS
    __ESBMC_assert(same_state(composed.m_state, owner.m_state) && same_counts(composed.m_counts, owner.m_counts) &&
                       composed.m_hold_us == owner.m_hold_us &&
                       composed.m_last_processing_us == owner.m_last_processing_us &&
                       composed.m_last_selection_us == owner.m_last_selection_us &&
                       composed.m_history.m_length == ring.m_length && composed.m_history.m_oldest == ring.m_oldest &&
                       composed.m_history.m_write == ring.m_write && composed.m_history.m_count == ring.m_count,
                   "Ground source phases agree with the complete original owner update");
    for (unsigned index = 0; index < capacity; ++index)
    {
        __ESBMC_assert(same_event(composed.m_history.m_samples[index], ring.m_samples[index]),
                       "Ground source phases preserve the original complete physical storage result");
    }
#endif
}

void check_reset(Owner & owner)
{
    // Reset consumes no previous index or payload; do not require valid metadata.
    auto const hold = owner.m_hold_us;
    auto const length = owner.m_history.m_length;
    owner.reset();
    __ESBMC_assert(same_state(owner.m_state, {}) && same_counts(owner.m_counts, {}) &&
                       owner.m_last_processing_us == 0 && owner.m_last_selection_us == 0 && owner.m_hold_us == hold,
                   "Ground effect reset clears its latch, provenance and counters while retaining configuration");
    __ESBMC_assert(owner.m_history.m_length == length && owner.m_history.m_count == 0 &&
                       owner.m_history.m_oldest == 0 && owner.m_history.m_write == 0,
                   "Ground effect reset clears all cursors while retaining configured length");
    bool equal = true;
    for (unsigned index = 0; index < capacity; ++index)
    {
        equal = same_event(owner.m_history.m_samples[index], {}) && equal;
    }
    __ESBMC_assert(equal, "Ground effect reset clears every physical slot including inactive storage");
}
} // namespace ground_effect_proof

void verify_ground_effect_length(std::uint64_t delay, std::uint32_t period)
{
    ground_effect_proof::check_length(delay, period);
}

void verify_ground_effect_configuration(ground_effect_proof::Owner owner, std::uint64_t delay, std::uint32_t period,
                                        std::uint64_t hold)
{
    ground_effect_proof::check_configuration(owner, delay, period, hold);
}

void verify_ground_effect_push(ground_effect_proof::Owner owner, ground_effect_proof::Event event,
                               std::uint32_t half_period, std::uint64_t lag, ground_effect_proof::Metadata metadata,
                               std::uint8_t observed)
{
    __ESBMC_assume(observed < ground_effect_proof::capacity);
    ground_effect_proof::set_metadata(owner, metadata);
    ground_effect_proof::check_push(owner, event, half_period, lag, observed);
}

void verify_ground_effect_update(ground_effect_proof::Owner owner, std::uint64_t time,
                                 ground_effect_proof::Metadata metadata)
{
    ground_effect_proof::set_metadata(owner, metadata);
    ground_effect_proof::check_update(owner, time);
}

void verify_ground_effect_reset(ground_effect_proof::Owner owner) { ground_effect_proof::check_reset(owner); }
