// SPDX-License-Identifier: BSD-3-Clause
#if FORMAL_ESKF_PROOF_SLOT_PROJECTION
#include "../observed_slots.hpp"
#endif
#include "integrated_history.hpp"

namespace integrated_proof
{
#if !FORMAL_ESKF_PROOF_SLOT_PROJECTION
void views(History & history, Cursors bounds)
{
    auto & ring = history.m_samples;
    populate(ring, bounds);
    __ESBMC_assume(!history.m_emitted || bounds.count > 0);
    auto const newest = ring.m_write ? ring.m_write - 1 : ring.m_length - 1;
    bool const ok = history.m_fault == Fault::none;
    __ESBMC_assert(history.latest() == (ok && history.m_latest.time_us ? &history.m_latest : nullptr) &&
                       history.emitted() == (ok && history.m_emitted ? &ring.m_samples[newest] : nullptr),
                   "Expose only an accepted current raw input or the most recently emitted aggregate");
    __ESBMC_assert(history.entries() == bounds.count && history.latest_time_us() == history.m_previous.time_us &&
                       history.fusion_time_us() == history.m_fusion_time_us &&
                       &history.source() == &history.m_previous.source && history.status() == history.m_status &&
                       history.fault() == history.m_fault && &history.configuration() == &history.m_configuration,
                   "Expose the retained timing, source and owner state");
}

template <typename T> void address(RingBuffer<T, capacity> & ring, Cursors c, std::uint8_t index, std::uint8_t other)
{
    populate(ring, c);
    __ESBMC_assume(index < c.length && other < capacity);
    auto const & read = ring;
    __ESBMC_assert(&read[index] == &ring.m_samples[index] && &ring[index] == &ring.m_samples[index] &&
                       ((&read[index] == &ring.m_samples[other]) == (index == other)),
                   "Only the same physical index aliases the accessed element");
    if (c.count)
    {
        auto const newest = ring.m_write ? ring.m_write - 1 : c.length - 1;
        __ESBMC_assert(&ring.get_oldest() == &ring.m_samples[c.oldest] && &ring.get_newest() == &ring.m_samples[newest],
                       "Bind oldest and newest to the retained records across wrap");
    }
}
#else
bool equal(Group const & a, Group const & b) { return same_group(a, b); }

bool equal(Sample const & a, Sample const & b) { return same_sample(a, b); }

template <typename T> void store(RingBuffer<T, capacity> & ring, Cursors c, T const & input)
{
    populate(ring, c);
    using Slots = decltype(ring.m_samples);
    Slots::calls = 0;
    auto const other = ring.m_samples.untouched;
    auto const saved = input;
    auto const slot = ring.m_write;
    ring.push(input);
    auto const next = slot + 1 < c.length ? slot + 1 : 0;
    bool const full = c.count == c.length;
    __ESBMC_assert(ring.m_length == c.length && ring.m_write == next && ring.m_oldest == (full ? next : c.oldest) &&
                       ring.m_count == c.count + std::size_t(!full),
                   "Advance the writer and retire only the oldest when full");
    __ESBMC_assert(Slots::calls == 1 && Slots::index == slot && equal(saved, input) &&
                       equal(ring.m_samples.destination, saved) && equal(ring.m_samples.untouched, other),
                   "Publish exactly one complete record at the write cursor and preserve the other slots");
}
#endif
} // namespace integrated_proof

using namespace integrated_proof;
#if FORMAL_ESKF_PROOF_SLOT_PROJECTION
void verify_session_aggregate_storage(Ring ring, Cursors c, Group input) { store(ring, c, input); }

void verify_session_integrated_storage(Snapshots ring, Cursors c, Sample input) { store(ring, c, input); }
#else
void verify_session_aggregate_views(History history, Cursors bounds) { views(history, bounds); }

void verify_session_aggregate_alias(Ring ring, Cursors c, std::uint8_t index, std::uint8_t other)
{
    address(ring, c, index, other);
}

void verify_session_integrated_alias(Snapshots ring, Cursors c, std::uint8_t index, std::uint8_t other)
{
    address(ring, c, index, other);
}
#endif
