// SPDX-License-Identifier: BSD-3-Clause

#include "geographic_frame.hpp"
#include "context_seed_storage.hpp"

// Execute the actual seed and every participant. Only the typed context push
// uses its separately checked complete storage contract. This query checks the
// unrelated geographic write frame; admission/publication have separate queries.
bool check_session_seed_geography(session_proof::Session & owner, session_proof::State const & state,
                                  session_proof::Covariance const & covariance, session_proof::Input const & input,
                                  std::uint64_t arrival, session_proof::Session::height_type const & prepared,
                                  bool use_prior)
{
    using namespace geographic_frame_proof;
    using geographic_frame_proof::same;
    // The actual startup caller establishes fresh context-ring metadata. No
    // payload, geographic state, successful callee or valid profile is assumed.
    auto const & ring = owner.m_observations.m_context;
    __ESBMC_assume(ring.m_length == Layout::context_capacity && ring.m_count == 0 && ring.m_oldest == 0 &&
                   ring.m_write == 0);
    context_seed_storage::expected_ring = &owner.m_observations.m_context;
    auto const & context = owner.m_imu_context;
    context_seed_storage::expected_record =
        Record{Observations::snapshot({}, context.time_us, context.land, context.vehicle)};
    context_seed_storage::pushes = 0;
    auto const frame = owner.m_navigation_frame;
    auto const origin = owner.m_origin;
    auto const datum = owner.m_height_datum;
    auto const control = owner.m_origin_control;
    bool const msl = owner.m_msl_initialized;
    auto const velocity_epoch = owner.m_velocity_seed_time_us;

    bool const accepted = owner.seed(state, covariance, input, arrival, use_prior ? &prepared : nullptr);

    __ESBMC_assert(same_frame(owner.m_navigation_frame, frame) & same_origin(owner.m_origin, origin) &
                       same(owner.m_height_datum.m_separation, datum.m_separation) &
                       (owner.m_height_datum.m_time_us == datum.m_time_us) &
                       same_ned(owner.m_origin_control.datum_frame, control.datum_frame) &
                       same(owner.m_origin_control.relative_height_ellipsoid_m, control.relative_height_ellipsoid_m) &
                       same_matrix(owner.m_origin_control.output_axes, control.output_axes) &
                       (owner.m_origin_control.attempt_time_us == control.attempt_time_us) &
                       (owner.m_origin_control.success_time_us == control.success_time_us) &
                       (owner.m_msl_initialized == msl) & (owner.m_velocity_seed_time_us == velocity_epoch),
                   "Actual seed participants retain the complete unrelated geographic owner on all outcomes");
    return accepted;
}

void verify_session_seed_geography(session_proof::Session owner, session_proof::State state,
                                   session_proof::Covariance covariance, session_proof::Input input,
                                   std::uint64_t arrival, session_proof::Session::height_type prepared, bool use_prior)
{
    (void)check_session_seed_geography(owner, state, covariance, input, arrival, prepared, use_prior);
}
