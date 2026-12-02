// SPDX-License-Identifier: BSD-3-Clause

#include "selection_contract.hpp"

namespace selection_proof
{
// The overlay adds data-free member methods containing verbatim loop bodies.
// Native full-loop controls and Lean induction are separate obligations.
void check_initialize(Ring & ring, unsigned watched)
{
    assume_ring<capacity>(ring);
    __ESBMC_assume(watched < capacity);
    auto const retained = read_fields(ring.m_samples[watched]);
    RingMetadata const metadata(ring);

    auto const initial = ring.proof_initialize();

    __ESBMC_assert(!initial.selected && initial.removed == 0 && initial.index == metadata.write &&
                       metadata.unchanged(ring),
                   "Search initialization binds false selection, no retirement and the exact write cursor");
    check_fields(ring.m_samples[watched], retained, "Search initialization preserves every physical slot");
}

void check_search(Ring & ring, Selected & output, std::uint64_t horizon, std::uint64_t age, std::size_t inspected,
                  std::size_t cursor, unsigned watched)
{
    assume_ring<capacity>(ring);
    __ESBMC_assume(inspected < ring.m_count && cursor < capacity && watched < capacity);
#ifdef FORMAL_ESKF_PROOF_SELECTION_CURSOR
    static_assert(FORMAL_ESKF_PROOF_SELECTION_CURSOR < capacity);
    // The runner enumerates every cursor. Materialize its equality premise so
    // nested aggregate copying has a constant source offset in each partition.
    __ESBMC_assume(cursor == FORMAL_ESKF_PROOF_SELECTION_CURSOR);
    cursor = FORMAL_ESKF_PROOF_SELECTION_CURSOR;
#endif
    auto const index = cursor == 0 ? capacity - 1 : cursor - 1;
    auto const candidate = read_fields(ring.m_samples[index]);
    auto const retained = read_fields(ring.m_samples[watched]);
    auto const before = output;
    RingMetadata const metadata(ring);
    bool selected = false;
    std::size_t removed = 0;
    bool const eligible = candidate.time_us <= horizon;
    bool const fresh = eligible && horizon - candidate.time_us < age;

    bool const stop = ring.proof_search_step(cursor, inspected, horizon, &output, age, selected, removed);

    __ESBMC_assert(stop == eligible && selected == fresh && cursor == index &&
                       removed == (eligible ? metadata.count - inspected : 0),
                   "Search step preserves exact stop, age, cursor and retirement semantics");
    check_fields(output, fresh ? candidate : before,
                 "Search step copies every selected field and retains output on a miss");
    __ESBMC_assert(metadata.unchanged(ring), "Search step preserves every physical ring slot and metadata");
    check_fields(ring.m_samples[watched], retained, "Search step preserves every physical ring slot and metadata");
}

void check_retirement(Ring & ring, unsigned watched)
{
    // During retirement oldest has advanced while count is not decremented yet.
    // Do not assume the quiescent write/oldest/count equality for an intermediate step.
    __ESBMC_assume(ring.m_length == capacity && ring.m_count <= capacity && ring.m_oldest < capacity &&
                   ring.m_write < capacity && watched < capacity);
#ifdef FORMAL_ESKF_PROOF_SELECTION_SLOT
    static_assert(FORMAL_ESKF_PROOF_SELECTION_SLOT < capacity);
    __ESBMC_assume(watched == FORMAL_ESKF_PROOF_SELECTION_SLOT);
    watched = FORMAL_ESKF_PROOF_SELECTION_SLOT;
#endif
    ring.m_length = capacity;
    auto expected = read_fields(ring.m_samples[watched]);
    RingMetadata const metadata(ring);
    if (watched == metadata.oldest)
    {
        expected.time_us = 0;
    }

    ring.proof_retire_step();

    check_fields(ring.m_samples[watched], expected,
                 "Retirement step clears only the current oldest timestamp and retains every payload");
    __ESBMC_assert(ring.m_oldest == (metadata.oldest + 1) % capacity && ring.m_write == metadata.write &&
                       ring.m_count == metadata.count && ring.m_length == metadata.length,
                   "Retirement step advances only the oldest cursor");
}

void check_finish(Ring & ring, std::size_t removed, bool selected, unsigned watched)
{
    // The retirement loop has already advanced oldest; coherent write equality
    // is restored by this suffix, not assumed before it.
    __ESBMC_assume(ring.m_length == capacity && ring.m_count <= capacity && removed <= ring.m_count &&
                   ring.m_oldest < capacity && ring.m_write < capacity && watched < capacity);
    auto const retained = read_fields(ring.m_samples[watched]);
    RingMetadata const metadata(ring);

    bool const result = ring.proof_finish(removed, selected);

    __ESBMC_assert(result == selected && ring.m_count == metadata.count - removed && ring.m_length == metadata.length &&
                       ring.m_oldest == metadata.oldest && ring.m_write == metadata.write,
                   "Selection suffix publishes the exact remaining count and preserves every slot");
    check_fields(ring.m_samples[watched], retained, "Selection suffix retains every physical slot");
}

void check_boundaries(Ring & ring, Selected & output, std::uint64_t time, std::uint64_t age, bool null_output,
                      unsigned watched)
{
    assume_ring<capacity>(ring);
    __ESBMC_assume(watched < capacity && (null_output || ring.m_count == 0));
    if (!null_output)
    {
        // Materialize the empty premise before capturing the unchanged owner.
        ring.m_count = 0;
        ring.m_write = ring.m_oldest;
    }
    auto const retained = read_fields(ring.m_samples[watched]);
    auto const before = output;
    RingMetadata const metadata(ring);

    bool selected = false;
    if (null_output)
    {
        selected = ring.pop_first_older_than(time, nullptr, age);
    }
    else
    {
        selected = ring.pop_first_older_than(time, &output, age);
    }

    __ESBMC_assert(!selected && metadata.unchanged(ring),
                   "Actual empty and null-output selection preserve output and complete ring storage");
    check_fields(output, before, "Actual empty and null-output selection preserve output");
    check_fields(ring.m_samples[watched], retained, "Actual empty and null-output selection preserve ring storage");
}
} // namespace selection_proof

void verify_session_ring_initialize(selection_proof::Ring ring, std::uint8_t watched)
{
    selection_proof::check_initialize(ring, watched);
}

void verify_session_ring_search(selection_proof::Ring ring, selection_proof::Selected output, std::uint64_t horizon,
                                std::uint64_t age, std::size_t inspected, std::uint8_t cursor, std::uint8_t watched)
{
    selection_proof::check_search(ring, output, horizon, age, inspected, cursor, watched);
}

void verify_session_ring_retirement(selection_proof::Ring ring, std::uint8_t watched)
{
    selection_proof::check_retirement(ring, watched);
}

void verify_session_ring_finish(selection_proof::Ring ring, std::size_t removed, bool selected, std::uint8_t watched)
{
    selection_proof::check_finish(ring, removed, selected, watched);
}

void verify_session_ring_null(selection_proof::Ring ring, selection_proof::Selected output, std::uint64_t time,
                              std::uint64_t age, std::uint8_t watched)
{
    selection_proof::check_boundaries(ring, output, time, age, true, watched);
}
