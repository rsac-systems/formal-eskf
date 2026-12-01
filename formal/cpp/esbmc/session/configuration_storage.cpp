// SPDX-License-Identifier: BSD-3-Clause

#include "configuration_samples.hpp"

namespace configuration_storage_proof
{
template <typename Ring> void check_reset(Ring & ring)
{
    auto const length = ring.m_length;
    ring.reset();

    unsigned defaults = 1;
    // Include inactive backing slots. No valid-metadata or finite-data premise.
    for (unsigned slot = 0; slot < session_proof::Layout::imu_capacity; ++slot)
    {
        defaults &= default_sample(ring.m_samples[slot]);
    }
    __ESBMC_assert(defaults, "Typed reset initializes every field of all physical history samples");
    __ESBMC_assert(ring.m_length == length && ring.m_count == 0 && ring.m_oldest == 0 && ring.m_write == 0,
                   "Typed reset retains length and clears every cursor");
}
} // namespace configuration_storage_proof

void verify_session_imu_history_reset(configuration_storage_proof::ImuRing ring)
{
    configuration_storage_proof::check_reset(ring);
}

void verify_session_output_history_reset(configuration_storage_proof::OutputRing ring)
{
    configuration_storage_proof::check_reset(ring);
}
