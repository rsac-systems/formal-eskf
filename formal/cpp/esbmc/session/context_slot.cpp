// SPDX-License-Identifier: BSD-3-Clause

#include "selection_contract.hpp"

namespace selection_proof
{
using Record = Observations::ContextRecord;
using ContextRing = formal_eskf::runtime::RingBuffer<Record, Layout::context_capacity>;

void check_context_slot(ContextRing & ring, std::size_t index, unsigned watched)
{
    assume_ring<Layout::context_capacity>(ring);
    __ESBMC_assume(index < Layout::context_capacity && watched < Layout::context_capacity);
    Record const before = ring.m_samples[watched];
    RingMetadata const metadata(ring);

    Record const & actual = static_cast<ContextRing const &>(ring)[index];

    __ESBMC_assert(&actual == &ring.m_samples[index], "Context getter returns the exact physical record by reference");
    __ESBMC_assert(metadata.unchanged(ring) &&
                       observation_configuration_proof::same_context(ring.m_samples[watched], before),
                   "Context getter preserves every physical record and ring metadata");
}
} // namespace selection_proof

void verify_session_context_slot(selection_proof::ContextRing ring, std::size_t index, unsigned watched)
{
    selection_proof::check_context_slot(ring, index, watched);
}
