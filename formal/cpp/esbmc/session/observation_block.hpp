// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "selection_contract.hpp"

namespace selection_proof
{
// Compare a fixed block without a symbolic pointer into a nested array.
// ObservationFrame already observes its first cell and all owner metadata.
// The union of all blocks includes every inactive cell of the shorter rings.
struct ObservationBlock
{
    static constexpr unsigned width = 16;
    static constexpr unsigned first = FORMAL_ESKF_PROOF_OBSERVATION_BLOCK * width;
    static_assert(first < 128 && Layout::gnss_capacity == 16 && Layout::magnetic_capacity == 64 &&
                  Layout::barometer_capacity == 128 && Layout::context_capacity == 128);

    ObservationFrame frame;
    Observations::GnssObservation gnss[width - 1];
    Observations::MagneticObservation magnetic[width - 1];
    Observations::BarometerObservation barometer[width - 1];
    Observations::ContextRecord context[width - 1];

    explicit ObservationBlock(Observations const & owner) : frame(owner, first)
    {
        for (unsigned k = 0; k < width - 1; ++k)
        {
            auto const i = first + k + 1;
            if (i < Layout::gnss_capacity)
            {
                gnss[k] = owner.m_gnss.m_samples[i];
            }
            if (i < Layout::magnetic_capacity)
            {
                magnetic[k] = owner.m_magnetic.m_samples[i];
            }
            barometer[k] = owner.m_barometer.m_samples[i];
            context[k] = owner.m_context.m_samples[i];
        }
    }

    void check(Observations const & owner) const
    {
        frame.check(owner);
        for (unsigned k = 0; k < width - 1; ++k)
        {
            auto const i = first + k + 1;
            if (i < Layout::gnss_capacity)
            {
                __ESBMC_assert(same(gnss[k], owner.m_gnss.m_samples[i]), "Retain GNSS history");
            }
            if (i < Layout::magnetic_capacity)
            {
                __ESBMC_assert(same(magnetic[k], owner.m_magnetic.m_samples[i]), "Retain magnetic history");
            }
            __ESBMC_assert(same(barometer[k], owner.m_barometer.m_samples[i]), "Retain pressure altitude history");
            __ESBMC_assert(observation_configuration_proof::same_context(context[k], owner.m_context.m_samples[i]),
                           "Retain context outside the delegated append");
        }
    }
};
} // namespace selection_proof
