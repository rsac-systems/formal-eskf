// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#include "frame_relation.hpp"

namespace capability_proof
{
using namespace session_proof;
using Result = formal_eskf::runtime::InsCapabilities;
using Capability = Result::Capability;
using Vector = Session::vector3_type;
using Matrix = Session::matrix3_type;

struct Decisions
{
    bool magnetic, gnss, barometer;
    Session::FrameAdmission delayed, current, datum;
    Vector attitude_variance;
    Matrix basis;
    std::array<bool, 6> regularized;
};

Session const * owner;
Decisions const * supplied;
unsigned magnetic_calls, gnss_calls, barometer_calls, variance_calls, frame_calls, basis_calls, subspace_calls;

std::uint64_t newest(std::uint64_t a, std::uint64_t b) { return a > b ? a : b; }

bool fresh(std::uint64_t sample, std::uint64_t now, std::uint64_t limit)
{
    if (sample == 0 || sample > now)
    {
        return false;
    }
    return now - sample < limit;
}

unsigned reason(bool satisfied, Result::Reason failure) { return satisfied ? 0U : unsigned(failure); }

bool same(Capability const & a, Capability const & b)
{
    return a.available == b.available && a.aided == b.aided && a.aiding_time_us == b.aiding_time_us &&
           a.reasons == b.reasons;
}

Result identity(Session const & session)
{
    Result result;
    result.session_epoch_us = session.m_seed_time_us;
    result.frame_epoch = session.m_navigation_frame.generation();
    result.output_time_us = session.m_output.current().time_us;
    result.covariance_time_us = session.m_covariance_time_us;
    result.gnss_generation = session.m_observations.gnss_generation();
    result.magnetic_generation = session.m_observations.magnetic_generation();
    result.barometer_generation = session.m_observations.barometer_generation();
    result.seeded = session.m_initialized;
    result.geographic_attached = session.m_navigation_frame.initialized();
    result.tilt_aligned = session.m_tilt_alignment.aligned();
    result.history_ready = session.m_output.ready();
    result.heading_reference = (session.m_external_heading || session.m_heading_reference_id != 0)
                                   ? session.m_heading_reference
                                   : Result::HeadingReference::relative;
    return result;
}

bool same_identity(Result const & a, Result const & b)
{
    return a.session_epoch_us == b.session_epoch_us && a.frame_epoch == b.frame_epoch &&
           a.output_time_us == b.output_time_us && a.covariance_time_us == b.covariance_time_us &&
           a.gnss_generation == b.gnss_generation && a.magnetic_generation == b.magnetic_generation &&
           a.barometer_generation == b.barometer_generation && a.seeded == b.seeded &&
           a.geographic_attached == b.geographic_attached && a.tilt_aligned == b.tilt_aligned &&
           a.history_ready == b.history_ready && a.heading_reference == b.heading_reference;
}

} // namespace capability_proof

namespace formal_eskf::runtime
{
template <> bool session_proof::Session::magnetic_heading_aiding() const
{
    using namespace capability_proof;
    __ESBMC_assert(this == owner && magnetic_calls++ == 0 && !owner->m_external_heading,
                   "Capability heading qualification uses the live magnetic owner only without an external heading");
    return supplied->magnetic;
}

template <> bool session_proof::Session::gps_good() const
{
    using namespace capability_proof;
    __ESBMC_assert(this == owner && gnss_calls++ == 0 && basis_calls == 0,
                   "Capability real GNSS qualification precedes numerical-provenance withdrawal");
    return supplied->gnss;
}

template <> bool session_proof::Session::height_type::barometer_aiding(ObservationReceipt const & receipt) const
{
    using namespace capability_proof;
    auto const actual = owner->m_observations.barometer_receipt();
    __ESBMC_assert(this == &owner->m_height_aiding && barometer_calls++ == 0 && basis_calls == 0 &&
                       receipt.generation == actual.generation && receipt.push_time_us == actual.push_time_us &&
                       receipt.latest_time_us == actual.latest_time_us,
                   "Capability barometer activity uses the current receipt rather than a selected old sample");
    return supplied->barometer;
}

template <> capability_proof::Vector session_proof::Session::navigation_variance(std::size_t start) const
{
    using namespace capability_proof;
    __ESBMC_assert(this == owner && start == 6 && variance_calls++ == 0 && frame_calls == 0 && basis_calls == 0,
                   "Capability uncertainty queries the attitude block without manufacturing current covariance");
    return supplied->attitude_variance;
}

template <>
session_proof::Session::FrameAdmission session_proof::Session::frame_admission(vector3_type const & position,
                                                                               vector3_type const & velocity,
                                                                               std::uint64_t time) const
{
    using namespace capability_proof;
    __ESBMC_assert(this == owner && owner->m_navigation_frame.initialized() && frame_calls < 3 &&
                       time == owner->m_output.current().time_us,
                   "Capability frame admission uses the current output epoch and an attached geographic frame");
    unsigned const index = frame_calls++;
    bool const current = index == 1;
    __ESBMC_assert(&position == (current ? &owner->m_output.current().p_n : &owner->m_state.p_n) &&
                       &velocity == (current ? &owner->m_output.current().v_n : &owner->m_state.v_n) &&
                       (index == 2 ? subspace_calls == 6 : basis_calls == 0),
                   "Capability validates delayed then current estimates, and queries datum at the delayed estimate");
    return index == 0 ? supplied->delayed : index == 1 ? supplied->current : supplied->datum;
}

template <> capability_proof::Matrix session_proof::Session::continuity_basis() const
{
    using namespace capability_proof;
    __ESBMC_assert(this == owner && basis_calls++ == 0 && subspace_calls == 0,
                   "Capability obtains the numerical-provenance basis once before querying directions");
    return supplied->basis;
}

template <> bool InsContinuity<session_proof::Backend>::Subspace::affected(vector_type const & direction) const
{
    using namespace capability_proof;
    __ESBMC_assert(basis_calls == 1 && subspace_calls < 6,
                   "Capability checks all three position and velocity provenance directions");
    unsigned const index = subspace_calls++;
    unsigned const axis = index / 2;
    bool const velocity = (index % 2) != 0;
    __ESBMC_assert(this == (velocity ? &owner->m_continuity.m_state.velocity : &owner->m_continuity.m_state.position),
                   "Capability provenance query uses the correct position or velocity owner");
    for (unsigned column = 0; column < 3; ++column)
    {
        __ESBMC_assert(frame_relation::same(direction(column), supplied->basis(axis, column)),
                       "Capability provenance direction is the corresponding row of the admitted basis");
    }
    return supplied->regularized[index];
}
} // namespace formal_eskf::runtime

void check_session_capabilities(session_proof::Session & session, std::uint64_t now,
                                capability_proof::Decisions replies)
{
    using namespace capability_proof;
    owner = &session;
    supplied = &replies;
    magnetic_calls = gnss_calls = barometer_calls = variance_calls = frame_calls = basis_calls = subspace_calls = 0;
    auto const state = session.m_state;
    auto const covariance = session.m_covariance;
    auto const estimator_time = session.m_time_us;
    auto const covariance_time = session.m_covariance_time_us;
    auto const fault = session.m_fault;
    auto const & output = session.m_output;
    auto const & observations = session.m_observations;
    auto const & navigation = session.m_navigation_frame;
    auto const & settings = session.m_settings;
    bool const ready = output.m_tracking && output.m_fault == Session::output_predictor_type::Fault::none;
    bool const output_fresh =
        now >= output.current().time_us && now - output.current().time_us < settings.output.maximum_age_us;
    unsigned const attitude_reasons = reason(session.m_initialized && ready, Result::uninitialized) |
                                      reason(!fault, Result::fault) | reason(output_fresh, Result::stale) |
                                      reason(session.m_tilt_alignment.aligned(), Result::unqualified);
    bool const attached = navigation.initialized();
    bool const admitted = !attached || (replies.delayed.within_domain && replies.delayed.within_frame &&
                                        replies.current.within_domain && replies.current.within_frame);
    bool const current_gnss =
        observations.gnss_generation() == session.m_gnss.generation &&
        (observations.gnss_source().device_id != 0 || observations.gnss_source().logical_stream_id != 0);
    auto const & gps = session.m_gnss.lifecycle.state();
    auto const & magnetic = session.m_magnetic.lifecycle.state();
    auto const & barometer = session.m_height_aiding.session(Session::height_type::Source::barometer);
    auto const & height_gnss = session.m_height_aiding.session(Session::height_type::Source::gnss);
    auto const position_time =
        current_gnss ? newest(gps.horizontal_position.last_fuse_time_us, gps.horizontal_position.last_reset_time_us)
                     : 0;
    auto const velocity_time =
        current_gnss ? newest(gps.velocity.last_fuse_time_us, gps.velocity.last_reset_time_us) : 0;
    auto const barometer_time =
        barometer.generation == observations.barometer_generation() && observations.barometer_source().device_id != 0
            ? newest(barometer.fused_time, barometer.reset_time)
            : 0;
    auto const gnss_height_time = current_gnss && height_gnss.generation == observations.gnss_generation()
                                      ? newest(height_gnss.fused_time, height_gnss.reset_time)
                                      : 0;
    auto const height_time = newest(barometer_time, gnss_height_time);
    bool const barometer_active =
        replies.barometer && fresh(barometer_time, estimator_time, settings.aiding.current_age_us);
    bool const gnss_active = current_gnss && replies.gnss;
    bool const height_active =
        barometer_active ||
        (gnss_active && height_gnss.active && fresh(gnss_height_time, estimator_time, settings.aiding.current_age_us));
    Capability expected_attitude{attitude_reasons == 0, false, 0, attitude_reasons};
    auto const heading_time =
        session.m_external_heading ? 0 : newest(magnetic.last_fuse_time_us, magnetic.last_reset_time_us);
    unsigned heading_reasons =
        attitude_reasons |
        reason(session.m_external_heading || session.m_heading_reference_id != 0, Result::unreferenced) |
        reason(session.m_external_heading ||
                   fresh(heading_time, estimator_time, settings.magnetic.maximum_heading_age_us),
               Result::expired) |
        reason(session.m_external_heading ||
                   (replies.magnetic && observations.magnetic_generation() == session.m_magnetic.generation),
               Result::unqualified) |
        reason(replies.attitude_variance(2) < settings.magnetic.maximum_heading_variance, Result::uncertainty) |
        reason(!session.m_continuity.m_state.heading, Result::regularized);
    Capability expected_heading{heading_reasons == 0, heading_reasons == 0 && !session.m_external_heading, heading_time,
                                heading_reasons};

    // Independent per-capability prerequisites. Each reason is retained even
    // when another prerequisite already makes the capability unavailable.
    auto translation = [&](std::uint64_t time, bool referenced, bool aiding, bool regularized)
    {
        unsigned const reasons = attitude_reasons | reason(referenced && admitted, Result::unreferenced) |
                                 reason(time != 0, Result::uninitialized) |
                                 reason(fresh(time, estimator_time, settings.aiding.maximum_age_us), Result::expired) |
                                 reason(!regularized, Result::regularized);
        return Capability{reasons == 0,
                          reasons == 0 && aiding && fresh(time, estimator_time, settings.aiding.current_age_us), time,
                          reasons};
    };
    auto const horizontal_position = translation(position_time, attached, gnss_active && gps.horizontal_position.active,
                                                 replies.regularized[0] || replies.regularized[2]);
    auto const horizontal_velocity =
        translation(velocity_time, navigation.axes_known(), gnss_active && gps.velocity.active,
                    replies.regularized[1] || replies.regularized[3]);
    auto const vertical_position = translation(height_time, height_time != 0, height_active, replies.regularized[4]);
    auto const vertical_velocity =
        translation(session.m_velocity_seed_time_us != 0 ? newest(velocity_time, height_time) : velocity_time,
                    navigation.axes_known(),
                    (gnss_active && gps.velocity.active) ||
                        // The production policy uses height aid after frame admission,
                        // before numerical regularization withdraws its public capability.
                        translation(height_time, height_time != 0, height_active, false).aided,
                    replies.regularized[5]);
    Capability msl = vertical_position;
    bool const datum = session.m_msl_initialized && session.m_height_datum.initialized() &&
                       (!attached || replies.datum.datum_usable) &&
                       fresh(session.m_height_datum.time_us(), estimator_time, settings.origin.datum_maximum_age_us);
    msl.reasons |= reason(datum, Result::unreferenced);
    msl.available = msl.reasons == 0;
    msl.aided &= msl.available;

    auto const original_identity = identity(session);
    unsigned const datum_query =
        unsigned(attached && session.m_msl_initialized && session.m_height_datum.initialized());
    bool const external_heading = session.m_external_heading;

    auto const actual = session.capabilities(now);
    __ESBMC_assert(same(actual.attitude, expected_attitude) && same(actual.heading, expected_heading) &&
                       same(actual.horizontal_position, horizontal_position) &&
                       same(actual.horizontal_velocity, horizontal_velocity) &&
                       same(actual.vertical_position, vertical_position) &&
                       same(actual.vertical_velocity, vertical_velocity) &&
                       same(actual.global_position, horizontal_position) && same(actual.msl_altitude, msl),
                   "Capabilities require their own source, epoch, frame, uncertainty and regularization conditions");
    __ESBMC_assert(same_identity(actual, original_identity),
                   "Capability identity and provenance retain separate output, covariance and source epochs");
    __ESBMC_assert(same_identity(identity(session), original_identity),
                   "Capability evaluation retains original identity and provenance inputs");
    __ESBMC_assert(magnetic_calls == unsigned(!external_heading) && gnss_calls == unsigned(current_gnss) &&
                       barometer_calls == 1 && variance_calls == 1 &&
                       frame_calls == 2U * unsigned(attached) + datum_query && basis_calls == 1 && subspace_calls == 6,
                   "Capability decisions query each required producer without source refresh or duplicate evaluation");
    __ESBMC_assert(frame_relation::same_state(session.m_state, state) &&
                       frame_relation::same_matrix(session.m_covariance, covariance) &&
                       session.m_time_us == estimator_time && session.m_covariance_time_us == covariance_time &&
                       session.m_fault == fault,
                   "Capability evaluation preserves the main numerical estimate and estimator clocks");
}

void verify_session_capabilities(session_proof::Session session, std::uint64_t now, capability_proof::Decisions replies)
{
    check_session_capabilities(session, now, replies);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
