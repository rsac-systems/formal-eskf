// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#include "frame_relation.hpp"

namespace continuity_heading_proof
{
using namespace session_proof;
using Owner = Session::continuity_type;
using Quaternion = Session::quaternion_type;
using Result = formal_eskf::runtime::CovarianceGuardResult;

struct Reply
{
    Covariance covariance;
    Result result;
};

Owner const * owner;
Covariance const * original;
Quaternion const * attitude;
Reply const * reply;
unsigned calls;
} // namespace continuity_heading_proof

namespace formal_eskf::runtime
{
template <>
CovarianceGuardResult regularize_heading_covariance<session_proof::Backend>(
    session_proof::Covariance const & covariance, continuity_heading_proof::Quaternion const & rotation,
    double variance_limit, double noise, session_proof::Covariance & output)
{
    using namespace continuity_heading_proof;
    __ESBMC_assert(calls++ == 0 && &covariance == original && &rotation == attitude && &output != original &&
                       frame_relation::same(variance_limit, owner->parameters().heading_variance_limit) &&
                       frame_relation::same(noise, owner->parameters().heading_noise_variance) &&
                       owner->state().heading_attempt_us == owner->state().epoch_us,
                   "Heading guard receives the original covariance and attitude after recording its own attempt clock");
    // A local caller check allows arbitrary scratch and result combinations.
    // For actual failure atomicity, the matching producer must establish that
    // failure implies applied=false; the caller does not invent that relation.
    output = reply->covariance;
    return reply->result;
}
} // namespace formal_eskf::runtime

void verify_continuity_begin(continuity_heading_proof::Owner value, std::uint64_t epoch)
{
    using namespace continuity_heading_proof;
    auto expected = value;
    bool const accepted = value.state().epoch_us != 0 && epoch > value.state().epoch_us;
    if (accepted)
    {
        expected.m_state.epoch_us = epoch;
    }
    bool const actual = value.begin(epoch);
    __ESBMC_assert(actual == accepted && frame_relation::same_continuity(value, expected),
                   "Continuity begins only a strictly newer seeded epoch and preserves every other owner field");
}

void verify_continuity_heading(continuity_heading_proof::Owner value, session_proof::Covariance covariance,
                               continuity_heading_proof::Quaternion rotation, bool aligned, bool available,
                               bool real_aiding, std::uint64_t real_time, continuity_heading_proof::Reply result)
{
    using namespace continuity_heading_proof;
    owner = &value;
    original = &covariance;
    attitude = &rotation;
    reply = &result;
    calls = 0;
    auto expected = value;
    auto const before = covariance;
    auto const rotation_before = rotation;
    auto const epoch = value.state().epoch_us;
    auto const attempt = value.state().heading_attempt_us;
    bool const newer_than_both = epoch > attempt && epoch > real_time;
    // Express the interval rule against both clocks independently. This avoids
    // copying the production std::max selection into the admission oracle.
    bool const due = aligned && !available && !real_aiding && newer_than_both &&
                     epoch - attempt > value.parameters().heading_interval_us &&
                     epoch - real_time > value.parameters().heading_interval_us;
    if (due)
    {
        expected.m_state.heading_attempt_us = epoch;
        if (result.result.applied)
        {
            expected.m_state.heading = true;
            ++expected.m_state.heading_updates;
        }
    }

    Status const actual = value.heading(covariance, rotation, aligned, available, real_aiding, real_time);

    __ESBMC_assert(actual == (due ? result.result.status : Status::success) && calls == unsigned(due),
                   "Heading guard requires tilt, no current heading aid, and a strict interval after both clocks");
    __ESBMC_assert(
        frame_relation::same_continuity(value, expected) &&
            frame_relation::same_matrix(covariance, due && result.result.applied ? result.covariance : before) &&
            frame_relation::same_matrix(rotation.coefficients(), rotation_before.coefficients()),
        "Heading guard records attempts separately and publishes covariance and numerical provenance only when "
        "applied");
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
