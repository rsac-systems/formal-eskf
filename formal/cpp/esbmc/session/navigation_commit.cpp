// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "geographic_frame.hpp"
#include "frame_relation.hpp"

void verify_navigation_commit(geographic_frame_proof::Frame object, session_proof::State state,
                              session_proof::Covariance covariance)
{
    using namespace geographic_frame_proof;
    auto expected = object;
    auto const old_state = state;
    auto const old_covariance = covariance;
    bool const prepared = object.m_prepared;
    if (prepared)
    {
        // This is the assignment-only commit contract, not an assumption that
        // arbitrary scratch represents a valid geographic transform. Prepare
        // separately rules out generation exhaustion for a live working frame.
        if (object.m_working.m_initialized)
        {
            ++expected.m_generation;
        }
        else if (!object.m_reference.m_initialized)
        {
            expected.m_reference = object.m_candidate.frame;
        }
        expected.m_working = object.m_candidate.frame;
        expected.m_to_reference = object.m_next_reference;
        expected.m_prepared = false;
    }
    object.commit(state, covariance);
    __ESBMC_assert(frame_relation::same_state(state, prepared ? expected.m_candidate.state : old_state) &&
                       same_matrix(covariance, prepared ? expected.m_candidate.covariance : old_covariance),
                   "Navigation commit publishes both prepared numerical owners or preserves both without preparation");
    __ESBMC_assert(same_frame(object, expected),
                   "Navigation commit preserves fixed reference after attachment and publishes only prepared fields");
}

#if !FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
