// SPDX-License-Identifier: BSD-3-Clause

#pragma once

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
