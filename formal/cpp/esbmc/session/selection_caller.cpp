// SPDX-License-Identifier: BSD-3-Clause

#include "selection_contract.hpp"

namespace selection_proof
{
Observations * owner;
Selected * destination;
Selected supplied_output;
using Storage = std::array<Selected, capacity>;
Storage const * supplied_storage;
ObservationFrame * expected_frame;
std::size_t supplied_removed;
bool supplied_selected;
unsigned calls, watched_slot;
std::uint64_t epoch;
std::uint32_t age;
} // namespace selection_proof

namespace formal_eskf::runtime
{
template <>
bool selection_proof::Ring::pop_first_older_than(std::uint64_t const & time, selection_proof::Selected * output,
                                                 std::uint64_t maximum_age)
{
    using namespace selection_proof;
    __ESBMC_assert(this == &owner->SELECTED_RING && output == destination && &time == &owner->m_fusion_time_us &&
                       time == epoch && maximum_age == age && calls++ == 0 &&
                       owner->SELECTED_TIME.selection_time_us == epoch,
                   "Selection caller forwards its actual ring, output, epoch and age after marking the epoch");
    __ESBMC_assert(supplied_removed <= m_count && (!supplied_selected || supplied_removed != 0),
                   "Ring summary admits every legal removal and success combination");
    // Check the caller prefix before the producer. Then admit arbitrary complete
    // post-storage and observe it afresh for the caller suffix. This avoids
    // assuming that the producer preserved payload or retired no timestamps.
    expected_frame->check(*owner);
    m_samples = *supplied_storage;
    m_count -= supplied_removed;
    m_oldest = (m_oldest + supplied_removed) % capacity;
    if (supplied_selected)
    {
        *output = supplied_output;
    }
    expected_frame->EXPECTED_SLOT = (*supplied_storage)[watched_slot % capacity];
    expected_frame->EXPECTED_RING.count = m_count;
    expected_frame->EXPECTED_RING.oldest = m_oldest;
    // Typed producer steps and induction supply the stronger retirement/payload
    // relation; this caller proves its prefix and suffix add no storage writes.
    return supplied_selected;
}
} // namespace formal_eskf::runtime

namespace selection_proof
{
void check_pop_caller(Observations & history, Selected & output, Selected const & candidate, std::size_t removed,
                      bool selected, unsigned watched, Storage const & post_storage)
{
    __ESBMC_assume(watched < 128);
    watched = frame_slot(watched);
    watched_slot = watched;
    assume_ring<capacity>(history.SELECTED_RING);
    __ESBMC_assume(removed <= history.SELECTED_RING.m_count && (!selected || removed != 0));
    owner = &history;
    destination = &output;
    supplied_output = candidate;
    supplied_removed = removed;
    supplied_selected = selected;
    supplied_storage = &post_storage;
    calls = 0;
    epoch = history.m_fusion_time_us;
    age = history.m_timing.maximum_age_us;
    ObservationFrame expected(history, watched);
    expected_frame = &expected;
    auto const old_output = output;
    auto const old_timeline = history.SELECTED_TIME;
    bool const ready = history.m_advanced_at_us != 0;
    bool const repeated = old_timeline.selection_time_us == epoch;
    bool const queried = ready && !repeated;
    using Selection = Observations::Selection;
    auto const decision = !ready     ? Selection::not_ready
                          : repeated ? Selection::repeated
                          : selected ? Selection::selected
                                     : Selection::empty;
    auto timeline = old_timeline;
    if (queried)
    {
        timeline.selection_time_us = epoch;
        expected.EXPECTED_TIME.selection_time_us = epoch;
    }

    auto const result = history.POP_SOURCE(output);

    __ESBMC_assert(calls == unsigned(queried) && result.decision == decision &&
                       result.retired == (queried ? removed - std::size_t(selected) : 0),
                   "Selection caller enforces readiness, duplicate refusal and exact unselected retirement count");
    __ESBMC_assert(
        same(output, queried && selected ? candidate : old_output) && same_timeline(history.SELECTED_TIME, timeline),
        "Selection caller retains missed output and modifies only the selection epoch in its source timeline");
    expected.check(history);
}
} // namespace selection_proof

void verify_session_selection_caller(session_proof::Observations owner, selection_proof::Selected output,
                                     selection_proof::Selected candidate, std::size_t removed, bool selected,
                                     unsigned watched, selection_proof::Storage post_storage)
{
    selection_proof::check_pop_caller(owner, output, candidate, removed, selected, watched, post_storage);
}
