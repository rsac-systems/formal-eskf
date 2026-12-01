// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

namespace session_timing_proof
{
using session_proof::Session;
using Timing = formal_eskf::runtime::TimingParameters;

struct Decisions
{
    bool imu, observations, output, height;
};

Session * owner;
Timing requested;
Decisions decisions;
unsigned preflights, commits;

bool same_timing_request(Timing const & a, Timing const & b)
{
    return a.filter_interval_us == b.filter_interval_us && a.fusion_delay_ms == b.fusion_delay_ms &&
           a.gnss_delay_ms == b.gnss_delay_ms && a.magnetic_delay_ms == b.magnetic_delay_ms &&
           a.barometer_delay_ms == b.barometer_delay_ms;
}

void preflight(unsigned index, void const * actual, void const * expected, Timing const & timing)
{
    __ESBMC_assert(actual == expected && preflights == index && commits == 0 && same_timing_request(timing, requested),
                   "Timing preflight visits each actual participant in order before any configure call");
    ++preflights;
}

bool commit(unsigned index, void const * actual, void const * expected, Timing const & timing)
{
    __ESBMC_assert(actual == expected && preflights == 4 && commits == index && decisions.imu &&
                       decisions.observations && decisions.output && decisions.height &&
                       same_timing_request(timing, requested),
                   "Timing commits begin only after all matching participant preflights succeed");
    ++commits;

    // timing_dependencies.cpp checks the actual preflight-implies-commit relation
    // for each exact type and unrestricted request/pre-state. Other participants
    // occupy disjoint members; the single writer does not change a participant
    // between its preflight and commit. Internal storage writes are not modeled
    // or claimed by this coordinator proof.
    return true;
}
} // namespace session_timing_proof

namespace formal_eskf::runtime
{
using session_timing_proof::decisions;
using session_timing_proof::owner;
using session_timing_proof::Session;
using session_timing_proof::Timing;

template <> bool Session::imu_history_type::can_configure(Timing const & p, ImuTiming const & t) const
{
    session_timing_proof::preflight(0, this, &owner->m_imu_history, p);
    __ESBMC_assert(imu_proof::same_timing(t, owner->m_imu_timing), "IMU preflight receives every ingress timing bound");
    return decisions.imu;
}

template <> bool Session::observation_history_type::can_configure(Timing const & p, std::size_t capacity) const
{
    session_timing_proof::preflight(1, this, &owner->m_observations, p);
    __ESBMC_assert(capacity == session_proof::Layout::imu_capacity,
                   "Observation preflight receives actual IMU capacity");
    return decisions.observations;
}

template <> bool Session::output_predictor_type::can_configure(Timing const & p) const
{
    session_timing_proof::preflight(2, this, &owner->m_output, p);
    return decisions.output;
}

template <> bool Session::height_type::can_configure(Timing const & p) const
{
    session_timing_proof::preflight(3, this, &owner->m_height_aiding, p);
    return decisions.height;
}

template <> bool Session::imu_history_type::configure(Timing const & p, ImuTiming const & t)
{
    __ESBMC_assert(imu_proof::same_timing(t, owner->m_imu_timing),
                   "IMU configure retains every preflight timing bound");
    return session_timing_proof::commit(0, this, &owner->m_imu_history, p);
}

template <> bool Session::observation_history_type::configure(Timing const & p, std::size_t capacity)
{
    __ESBMC_assert(capacity == session_proof::Layout::imu_capacity,
                   "Observation configure retains the preflight capacity");
    return session_timing_proof::commit(1, this, &owner->m_observations, p);
}

template <> bool Session::output_predictor_type::configure(Timing const & p)
{
    return session_timing_proof::commit(2, this, &owner->m_output, p);
}

template <> bool Session::height_type::configure_timing(Timing const & p)
{
    return session_timing_proof::commit(3, this, &owner->m_height_aiding, p);
}
} // namespace formal_eskf::runtime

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
