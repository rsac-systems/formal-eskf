// SPDX-License-Identifier: BSD-3-Clause

#include "ground_effect.cpp"

namespace ground_loop_proof
{
using namespace ground_effect_proof;

void check_count_step(Owner & owner, Metadata metadata, std::uint64_t time, std::uint8_t i, std::uint8_t watched,
                      std::uint8_t eligible)
{
    set_metadata(owner, metadata);
    __ESBMC_assume(i < metadata.count && watched < capacity && eligible <= i);
    auto const before = Snapshot(owner, false);
    auto const retained = owner.m_history.m_samples[watched];
    auto const stamp = owner.m_history.m_samples[slot(metadata.oldest, i, metadata.length)].time_us;
    std::size_t value = eligible;

    bool const advance = owner.proof_count_step(time, i, value);

    bool const past = stamp <= time;
    __ESBMC_assert(advance == past, "Ground accounting stops exactly at the first future timestamp");
    bool const fresh = past && time - stamp < Ring::default_max_age_us;
    auto expected = before.counts;
    expected.expired += past && !fresh;
    __ESBMC_assert(value == std::size_t(eligible) + unsigned(fresh),
                   "Count step increments eligible only for fresh nonfuture samples");
    __ESBMC_assert(same_counts(owner.m_counts, expected) && same_state(owner.m_state, before.state),
                   "Count step changes only expired counter");
    __ESBMC_assert(same_event(owner.m_history.m_samples[watched], retained), "Count step retains every event field");
    __ESBMC_assert(owner.m_history.m_length == before.length && owner.m_history.m_oldest == before.oldest &&
                       owner.m_history.m_write == before.write && owner.m_history.m_count == before.count &&
                       owner.m_hold_us == before.hold && owner.m_last_processing_us == before.processing &&
                       owner.m_last_selection_us == before.selection,
                   "Count step retains all owner metadata");
}

void check_policy_finish(Owner & owner, Event event, std::uint64_t time, bool selected, std::uint8_t eligible,
                         std::uint8_t watched)
{
    __ESBMC_assume(watched < capacity && eligible <= capacity && selected == (eligible != 0));
    __ESBMC_assume(owner.m_hold_us > 0 && time > owner.m_state.evaluation_time_us &&
                   owner.m_state.last_detection_us <= owner.m_state.evaluation_time_us);
    auto const before = Snapshot(owner, false);
    auto const retained = owner.m_history.m_samples[watched];
    auto expected = before.state;
    auto counts = before.counts;
    if (selected)
    {
        expected.event = event;
        expected.adoption_time_us = time;
        ++counts.selected;
        counts.superseded += eligible - 1;
    }
    expected.evaluation_time_us = time;
    bool const permitted = expected.event.in_air && !expected.event.fixed_wing;
    bool const renew = permitted && selected && event.request;
    expected.active =
        permitted && (renew || (before.state.active && time - before.state.last_detection_us <= before.hold));
    if (renew)
    {
        expected.last_detection_us = time;
    }

    __ESBMC_assert(owner.proof_finish(time, event, selected, eligible), "Ground finish succeeds");
    __ESBMC_assert(same_state(owner.m_state, expected) && same_counts(owner.m_counts, counts),
                   "Ground finish publishes selection and exact hold behavior");
    __ESBMC_assert(same_event(owner.m_history.m_samples[watched], retained), "Ground finish retains every event");
    __ESBMC_assert(owner.m_history.m_length == before.length && owner.m_history.m_oldest == before.oldest &&
                       owner.m_history.m_write == before.write && owner.m_history.m_count == before.count &&
                       owner.m_hold_us == before.hold && owner.m_last_processing_us == before.processing &&
                       owner.m_last_selection_us == before.selection,
                   "Ground finish preserves metadata");
}

void check_initialize(Owner & owner, std::uint64_t time, std::size_t initial, std::uint8_t watched)
{
    __ESBMC_assume(watched < capacity);
    auto const before = Snapshot(owner, false);
    auto const retained = owner.m_history.m_samples[watched];
    std::size_t count = initial;

    bool accepted = owner.proof_initialize(time, count);

    bool expected = before.hold != 0 && time != 0 && time > before.state.evaluation_time_us;
    __ESBMC_assert(accepted == expected && count == (expected ? 0 : initial),
                   "Ground initialization admits increasing configured horizon and starts empty count");
    __ESBMC_assert(same_state(owner.m_state, before.state) && same_counts(owner.m_counts, before.counts) &&
                       same_event(owner.m_history.m_samples[watched], retained),
                   "Ground initialization preserves complete owner and observed slot");
    __ESBMC_assert(owner.m_history.m_length == before.length && owner.m_history.m_oldest == before.oldest &&
                       owner.m_history.m_write == before.write && owner.m_history.m_count == before.count &&
                       owner.m_hold_us == before.hold && owner.m_last_processing_us == before.processing &&
                       owner.m_last_selection_us == before.selection,
                   "Ground initialization preserves metadata");
}

void check_ring_search(Owner & owner, Metadata metadata, Event output, std::uint64_t horizon, std::uint8_t cursor_value,
                       std::uint8_t inspected, std::uint8_t watched)
{
    set_metadata(owner, metadata);
    __ESBMC_assume(watched < capacity && cursor_value < metadata.length && inspected < metadata.count);
    auto & ring = owner.m_history;
    auto const before = Snapshot(owner, false);
    auto const retained = ring.m_samples[watched];
    auto const previous = output;
    std::size_t cursor = cursor_value, removed = 0;
    bool selected = false;
    unsigned index = cursor_value == 0 ? metadata.length - 1 : cursor_value - 1;
    auto const candidate = ring.m_samples[index];
    bool matched = candidate.time_us <= horizon;
    bool fresh = matched && horizon - candidate.time_us < Ring::default_max_age_us;

    bool stop =
        ring.proof_search_step(cursor, inspected, horizon, &output, Ring::default_max_age_us, selected, removed);

    __ESBMC_assert(stop == matched && selected == fresh && cursor == index &&
                       removed == (matched ? std::size_t(metadata.count) - inspected : 0U),
                   "Ground ring search binds exact selection and retirement count");
    __ESBMC_assert((fresh ? same_event(output, candidate) : same_event(output, previous)) &&
                       same_event(ring.m_samples[watched], retained),
                   "Ground ring search publishes every field and preserves all slots");
    __ESBMC_assert(same_state(owner.m_state, before.state) && same_counts(owner.m_counts, before.counts) &&
                       ring.m_length == before.length && ring.m_oldest == before.oldest &&
                       ring.m_write == before.write && ring.m_count == before.count && owner.m_hold_us == before.hold &&
                       owner.m_last_processing_us == before.processing && owner.m_last_selection_us == before.selection,
                   "Ground ring search retains policy and metadata");
}

void check_ring_retire(Owner & owner, Metadata metadata, std::uint8_t write, std::uint8_t watched)
{
    set_metadata(owner, metadata);
    __ESBMC_assume(write < metadata.length && watched < capacity);
    owner.m_history.m_write = write;
    auto & ring = owner.m_history;
    auto const before = Snapshot(owner, false);
    auto expected = ring.m_samples[watched];
    if (watched == before.oldest)
    {
        expected.time_us = 0;
    }

    ring.proof_retire_step();

    __ESBMC_assert(same_event(ring.m_samples[watched], expected),
                   "Ground retirement clears only timestamp and preserves every payload field");
    __ESBMC_assert(same_state(owner.m_state, before.state) && same_counts(owner.m_counts, before.counts) &&
                       ring.m_length == before.length && ring.m_oldest == slot(before.oldest, 1, before.length) &&
                       ring.m_write == before.write && ring.m_count == before.count && owner.m_hold_us == before.hold &&
                       owner.m_last_processing_us == before.processing && owner.m_last_selection_us == before.selection,
                   "Ground retirement advances only oldest before final count publication");
}

void check_ring_finish(Owner & owner, Metadata metadata, std::uint8_t write, std::uint8_t removed, bool selected,
                       std::uint8_t watched)
{
    set_metadata(owner, metadata);
    __ESBMC_assume(write < metadata.length && removed <= metadata.count && watched < capacity);
    owner.m_history.m_write = write;
    auto & ring = owner.m_history;
    auto const before = Snapshot(owner, false);
    auto const retained = ring.m_samples[watched];

    bool result = ring.proof_finish(removed, selected);

    __ESBMC_assert(result == selected && ring.m_count == before.count - removed,
                   "Ground ring finish publishes selected and exact remaining count");
    __ESBMC_assert(same_event(ring.m_samples[watched], retained) && same_state(owner.m_state, before.state) &&
                       same_counts(owner.m_counts, before.counts) && ring.m_length == before.length &&
                       ring.m_oldest == before.oldest && ring.m_write == before.write &&
                       owner.m_hold_us == before.hold && owner.m_last_processing_us == before.processing &&
                       owner.m_last_selection_us == before.selection,
                   "Ground ring finish retains slots and other owner fields");
}

void check_ring_initialize(Owner & owner, Metadata metadata, std::uint8_t watched)
{
    set_metadata(owner, metadata);
    __ESBMC_assume(watched < capacity);
    auto const before = Snapshot(owner, false);
    auto const retained = owner.m_history.m_samples[watched];

    auto const result = owner.m_history.proof_initialize();

    __ESBMC_assert(!result.selected && result.removed == 0 && result.index == before.write,
                   "Ground ring initialization starts before the newest entry without a selected value");
    __ESBMC_assert(same_event(owner.m_history.m_samples[watched], retained) &&
                       same_state(owner.m_state, before.state) && same_counts(owner.m_counts, before.counts) &&
                       owner.m_history.m_length == before.length && owner.m_history.m_oldest == before.oldest &&
                       owner.m_history.m_write == before.write && owner.m_history.m_count == before.count &&
                       owner.m_hold_us == before.hold && owner.m_last_processing_us == before.processing &&
                       owner.m_last_selection_us == before.selection,
                   "Ground ring initialization preserves all owner fields and physical slots");
}

void check_ring_empty(Owner & owner, Event event, std::uint64_t time, std::uint8_t watched)
{
    // An empty due prefix bypasses ring selection even with queued future events.
    __ESBMC_assume(watched < capacity);
    auto const before = Snapshot(owner, false);
    auto const retained = owner.m_history.m_samples[watched];
    auto const output = event;

    bool const selected = owner.proof_select(time, 0, event);

    __ESBMC_assert(!selected && same_event(event, output),
                   "Ground selection returns no event and preserves its output for an empty due prefix");
    __ESBMC_assert(same_event(owner.m_history.m_samples[watched], retained) &&
                       same_state(owner.m_state, before.state) && same_counts(owner.m_counts, before.counts) &&
                       owner.m_history.m_length == before.length && owner.m_history.m_oldest == before.oldest &&
                       owner.m_history.m_write == before.write && owner.m_history.m_count == before.count &&
                       owner.m_hold_us == before.hold && owner.m_last_processing_us == before.processing &&
                       owner.m_last_selection_us == before.selection,
                   "Ground empty selection preserves every owner field and physical slot");
}

} // namespace ground_loop_proof

using namespace ground_effect_proof;

void verify_ground_count_step(Owner owner, Metadata metadata, std::uint64_t time, std::uint8_t i, std::uint8_t watched,
                              std::uint8_t eligible)
{
    ground_loop_proof::check_count_step(owner, metadata, time, i, watched, eligible);
}

void verify_ground_policy_finish(Owner owner, Event event, std::uint64_t time, bool selected, std::uint8_t eligible,
                                 std::uint8_t watched)
{
    ground_loop_proof::check_policy_finish(owner, event, time, selected, eligible, watched);
}

void verify_ground_initialize(Owner owner, std::uint64_t time, std::size_t initial, std::uint8_t watched)
{
    ground_loop_proof::check_initialize(owner, time, initial, watched);
}

void verify_ground_ring_search(Owner owner, Metadata metadata, Event output, std::uint64_t horizon,
                               std::uint8_t cursor_value, std::uint8_t inspected, std::uint8_t watched)
{
    ground_loop_proof::check_ring_search(owner, metadata, output, horizon, cursor_value, inspected, watched);
}

void verify_ground_ring_retire(Owner owner, Metadata metadata, std::uint8_t write, std::uint8_t watched)
{
    ground_loop_proof::check_ring_retire(owner, metadata, write, watched);
}

void verify_ground_ring_finish(Owner owner, Metadata metadata, std::uint8_t write, std::uint8_t removed, bool selected,
                               std::uint8_t watched)
{
    ground_loop_proof::check_ring_finish(owner, metadata, write, removed, selected, watched);
}

void verify_ground_ring_initialize(Owner owner, Metadata metadata, std::uint8_t watched)
{
    ground_loop_proof::check_ring_initialize(owner, metadata, watched);
}

void verify_ground_ring_empty(Owner owner, Event event, std::uint64_t time, std::uint8_t watched)
{
    ground_loop_proof::check_ring_empty(owner, event, time, watched);
}
