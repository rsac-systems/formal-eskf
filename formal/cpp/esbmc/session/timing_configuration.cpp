// SPDX-License-Identifier: BSD-3-Clause

#define FORMAL_ESKF_PROOF_DIRECT_TIMING
#include "timing_contract.hpp"

void check_session_timing_configuration(session_proof::Session & input_owner, session_timing_proof::Timing timing,
                                        session_timing_proof::Decisions outcomes)
{
    static_assert(session_proof::Layout::barometer_aiding && !session_proof::Layout::ground_effect);
    using session_timing_proof::commits;
    using session_timing_proof::preflights;
    session_timing_proof::owner = &input_owner;
    session_timing_proof::requested = timing;
    session_timing_proof::decisions = outcomes;
    preflights = commits = 0;

    auto const before = input_owner.m_configuration;
    auto const configured = input_owner.m_configured;
    auto const initialized = input_owner.m_initialized;
    auto const epoch = input_owner.m_time_us;
    auto const phase = input_owner.m_phase;
    auto const fault = input_owner.m_fault;
    auto const valid = input_owner.m_parameters_valid;

    bool const eligible = epoch == 0 && !fault && valid;
    bool const expected = eligible && outcomes.imu && outcomes.observations && outcomes.output && outcomes.height;
    unsigned const expected_preflights =
        eligible ? 1 + unsigned(outcomes.imu) + unsigned(outcomes.imu && outcomes.observations) +
                       unsigned(outcomes.imu && outcomes.observations && outcomes.output)
                 : 0;

    bool const accepted = input_owner.configure_timing(timing);

    __ESBMC_assert(
        accepted == expected && preflights == expected_preflights && commits == (expected ? 4U : 0U),
        "Timing coordination short-circuits rejected preflights and commits all participants only on acceptance");
    auto const & after = input_owner.m_configuration;
    __ESBMC_assert(input_owner.m_configured == (expected || configured) &&
                       after.revision == before.revision + expected &&
                       after.rejections == before.rejections + !expected && after.id == before.id &&
                       after.controls_revision == before.controls_revision &&
                       after.controls_after_fusion_us == before.controls_after_fusion_us &&
                       after.ready == before.ready && after.frozen == before.frozen,
                   "Timing coordination preserves prior configuration on rejection and records one accepted revision");
    __ESBMC_assert(expected ? after.error == nullptr
                            : (epoch == 0 && !fault && !valid ? after.error == before.error : after.error != nullptr),
                   "Timing coordination clears only an accepted error and preserves invalid-profile provenance");
    __ESBMC_assert(input_owner.m_initialized == initialized && input_owner.m_time_us == epoch &&
                       input_owner.m_phase == phase && input_owner.m_fault == fault &&
                       input_owner.m_parameters_valid == valid &&
                       session_timing_proof::same_timing_request(timing, session_timing_proof::requested),
                   "Timing coordination retains seed/fault/epoch premises and all signed request fields");
}

void verify_session_timing_configuration(session_proof::Session owner, session_timing_proof::Timing timing,
                                         session_timing_proof::Decisions outcomes)
{
    check_session_timing_configuration(owner, timing, outcomes);
}
