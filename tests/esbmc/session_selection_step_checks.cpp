// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_SELECTION_CALLER
#include "../../formal/cpp/esbmc/session/selection_caller.cpp"
#else
#include "../../formal/cpp/esbmc/session/selection_steps.cpp"
#endif
#include <cstdio>
#include <cstdlib>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible ring-step witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace selection_proof;
#if !FORMAL_ESKF_PROOF_SELECTION_CALLER
    for (unsigned watched = 0; watched < capacity; ++watched)
    {
        for (unsigned cursor = 0; cursor < capacity; ++cursor)
        {
            Ring ring(capacity);
            ring.m_count = capacity;
            ring.m_oldest = cursor;
            ring.m_write = cursor;
            for (unsigned i = 0; i < capacity; ++i)
            {
                ring.m_samples[i].time_us = 100 + i;
                ring.m_samples[i].sample.stamp.source = {i + 11, std::uint8_t(i + 13), std::uint8_t(i + 17)};
            }
            Selected output;
            output.time_us = 3;
            check_initialize(ring, watched);
            auto const candidate_time = ring.m_samples[cursor == 0 ? capacity - 1 : cursor - 1].time_us;
            for (auto time : {candidate_time - 1, candidate_time, candidate_time + 10, UINT64_MAX})
            {
                for (auto age : {std::uint64_t{0}, std::uint64_t{10}, UINT64_MAX})
                {
                    check_search(ring, output, time, age, 0, cursor, watched);
                    check_search(ring, output, time, age, capacity - 1, cursor, watched);
                }
            }
            check_boundaries(ring, output, 100, 10, true, watched);
            check_retirement(ring, watched);
            check_finish(ring, capacity, true, watched);
            ring.m_write = ring.m_oldest;
            check_boundaries(ring, output, 100, 10, false, watched);
        }
    }

#else
    for (unsigned mode = 0; mode < 3; ++mode)
    {
        for (std::size_t removed = 0; removed <= capacity; ++removed)
        {
            for (bool selected : {false, true})
            {
                if (selected && removed == 0)
                {
                    continue;
                }
                Observations history{formal_eskf::runtime::ObservationTiming{}};
                history.SELECTED_RING.m_count = capacity;
                history.m_advanced_at_us = mode == 0 ? 0 : 20;
                history.m_fusion_time_us = 10;
                history.SELECTED_TIME.selection_time_us = mode == 1 ? 10 : 0;
                Selected output, candidate;
                output.time_us = 1;
                candidate.time_us = 9;
                candidate.sample.stamp.source = {11, 13, 17};
                Storage post_storage;
                for (unsigned slot = 0; slot < capacity; ++slot)
                {
                    post_storage[slot].time_us = 1000 + slot;
                    post_storage[slot].sample.stamp.source = {slot + 7, std::uint8_t(slot), std::uint8_t(slot + 3)};
                }
                for (unsigned watched = 0; watched < 128; ++watched)
                {
                    check_pop_caller(history, output, candidate, removed, selected, watched, post_storage);
                    history.SELECTED_RING.m_count = capacity;
                    history.SELECTED_RING.m_oldest = history.SELECTED_RING.m_write = 0;
                    history.SELECTED_TIME.selection_time_us = mode == 1 ? 10 : 0;
                }
            }
        }
    }
#endif
}
