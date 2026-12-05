// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/gnss_availability.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible GNSS availability witness"); }

float nondet_float() { std::abort(); }

void witness(session_proof::Session & owner, std::uint64_t age)
{
#if defined(FORMAL_ESKF_PROOF_GNSS_GROUP)
#if FORMAL_ESKF_PROOF_GNSS_GROUP > 0
    auto const & group = FORMAL_ESKF_PROOF_GNSS_GROUP == 2 ? owner.m_gnss.lifecycle.m_state.velocity
                                                           : owner.m_gnss.lifecycle.m_state.horizontal_position;
    if ((group.last_fuse_time_us <= group.last_reset_time_us) != (FORMAL_ESKF_PROOF_GNSS_ORDER == 0))
    {
        return;
    }
#endif
    gnss_availability_proof::check_partition(owner, age);
#else
    gnss_availability_proof::check(owner, age);
#endif
}

int main()
{
    using namespace gnss_availability_proof;
    unsigned cases = 0;
    std::uint64_t const times[]{0, 1, 89, 90, 99, 100, 101, UINT64_MAX};
    for (unsigned controls = 0; controls < 8; ++controls)
    {
        for (bool metadata : {false, true})
        {
            for (bool velocity : {false, true})
            {
                for (auto decision :
                     {Decision::accepted, Decision::rejected, Decision::waiting, Decision::invalid_call})
                {
                    for (auto time : times)
                    {
                        Session owner{session_proof::profile::session_parameters<Session>()};
                        owner.m_time_us = 100;
                        owner.m_settings.gnss.maximum_sample_age_us = 10;
                        owner.m_gnss_fusion = {bool(controls & 1), bool(controls & 2), bool(controls & 4)};
                        owner.m_gnss.metadata_valid = metadata;
                        owner.m_gnss.input.sample.velocity_valid = velocity;
                        owner.m_gnss.quality_result.decision = decision;
                        owner.m_gnss.input.time_us = time;
                        witness(owner, 10);
                        ++cases;
                    }
                }
            }
        }
    }
    for (bool active : {false, true})
    {
        for (bool recovery : {false, true})
        {
            for (auto fuse : times)
            {
                for (auto reset : times)
                {
                    for (std::uint64_t age : {std::uint64_t{0}, std::uint64_t{10}, UINT64_MAX})
                    {
                        Session owner{session_proof::profile::session_parameters<Session>()};
                        owner.m_time_us = 100;
                        auto & position = owner.m_gnss.lifecycle.m_state.horizontal_position;
                        position.active = active;
                        position.recovery_required = recovery;
                        position.last_fuse_time_us = fuse;
                        position.last_reset_time_us = reset;
                        auto & velocity = owner.m_gnss.lifecycle.m_state.velocity;
                        velocity.active = !active;
                        velocity.recovery_required = !recovery;
                        velocity.last_fuse_time_us = reset;
                        velocity.last_reset_time_us = fuse;
                        witness(owner, age);
                        ++cases;
                    }
                }
            }
        }
    }
    std::printf("GNSS availability native cases: %u\n", cases);
}
