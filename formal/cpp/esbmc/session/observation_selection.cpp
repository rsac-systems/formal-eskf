// SPDX-License-Identifier: BSD-3-Clause

#include "selection_contract.hpp"

namespace selection_proof
{
void check_selection(Observations & owner, Selected & output, unsigned slot)
{
    __ESBMC_assume(slot < 128);
    auto & ring = owner.SELECTED_RING;
    assume_ring<capacity>(ring);

    ObservationFrame expected(owner, slot);
    Selected expected_output = output;
    using Selection = Observations::Selection;
    auto decision = Selection::not_ready;
    std::size_t removed = 0;
    bool selected = false;

    if (owner.m_advanced_at_us != 0)
    {
        decision = Selection::repeated;
        if (owner.SELECTED_TIME.selection_time_us != owner.m_fusion_time_us)
        {
            expected.EXPECTED_TIME.selection_time_us = owner.m_fusion_time_us;
            // Independent ordinal oracle: retain the greatest eligible ordinal
            // in a forward scan, rather than repeating the reverse ring search.
            for (std::size_t ordinal = 0; ordinal < ring.m_count; ++ordinal)
            {
                auto const index = (ring.m_oldest + ordinal) % ring.m_length;
                if (ring.m_samples[index].time_us <= owner.m_fusion_time_us)
                {
                    removed = ordinal + 1;
                }
            }
            if (removed != 0)
            {
                auto const index = (ring.m_oldest + removed - 1) % ring.m_length;
                selected = owner.m_fusion_time_us - ring.m_samples[index].time_us < owner.m_timing.maximum_age_us;
                if (selected)
                {
                    expected_output = ring.m_samples[index];
                }
            }
            decision = selected ? Selection::selected : Selection::empty;
            auto & metadata = expected.EXPECTED_RING;
            auto const watched = slot % capacity;
            // Only timestamps in the retired logical prefix may change; all
            // other payload fields and physical slots must remain intact.
            if (watched < ring.m_length && (watched + ring.m_length - ring.m_oldest) % ring.m_length < removed)
            {
                expected.EXPECTED_SLOT.time_us = 0;
            }
            metadata.count -= removed;
            metadata.oldest = (metadata.oldest + removed) % metadata.length;
        }
    }

    auto const result = owner.POP_SOURCE(output);
    __ESBMC_assert(result.decision == decision && result.retired == removed - std::size_t(selected),
                   "Observation selection has exact readiness, duplicate, age and prefix retirement decisions");
    __ESBMC_assert(same(output, expected_output),
                   "Selection copies the complete newest eligible record or preserves output on a miss");
    expected.check(owner);
}
} // namespace selection_proof
