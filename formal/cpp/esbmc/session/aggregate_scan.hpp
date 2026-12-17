// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "integrated_history.hpp"

namespace integrated_proof
{
// Only timestamps are consumed on skipped records. The returned endpoint
// remains a separate stable object. read() checks the physical cursor. next() supplies the same ordered values to the
// publication proof.
struct Search
{
    std::uint8_t skip;
    std::uint64_t old_time;
};

template <typename Element> struct Scan
{
    RingBuffer<Element, capacity> const * ring;
    Element before, selected;
    unsigned skip, visits;

    void start(RingBuffer<Element, capacity> const & source, Search request, std::uint64_t fusion, std::uint64_t latest,
               Element const & pending)
    {
        __ESBMC_assume(request.skip <= source.m_count);
        __ESBMC_assume(request.old_time <= fusion);
        if (request.skip < source.m_count)
        {
            __ESBMC_assume(pending.time_us > fusion && pending.time_us <= latest);
        }
        ring = &source;
        skip = request.skip;
        before.time_us = request.old_time;
        selected = pending;
        visits = 0;
    }

    Element & read(RingBuffer<Element, capacity> const * owner, std::size_t index)
    {
        auto const offset = ring->m_oldest + visits;
        auto const physical = offset < ring->m_length ? offset : offset - ring->m_length;
        __ESBMC_assert(index == physical && index < ring->m_length,
                       "Search walks each retained physical slot in chronological order");
        return next(owner);
    }

    Element & next(RingBuffer<Element, capacity> const * owner)
    {
        __ESBMC_assert(owner == ring && visits < ring->m_count, "Read only retained records from the expected ring");
        ++visits;
        if (visits <= skip)
        {
            return before;
        }
        return selected;
    }

    bool found() const { return skip < ring->m_count; }

    void finish() const
    {
        __ESBMC_assert(visits == skip + unsigned(found()),
                       "Stop at the first unacknowledged endpoint or exhaust the history");
    }
};
} // namespace integrated_proof
