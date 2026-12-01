// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/seed_geography.cpp"

using namespace session_proof;

namespace
{
enum class Stop
{
    none,
    height,
    imu,
    observation,
    output,
    continuity
};

template <typename Matrix> void fill(Matrix & matrix, double & value)
{
    for (unsigned row = 0; row < Matrix::row_count; ++row)
    {
        for (unsigned column = 0; column < Matrix::column_count; ++column)
        {
            matrix(row, column) = value++;
        }
    }
}

void fill_ned(geographic_frame_proof::Ned & frame, double & value)
{
    fill(frame.m_origin_e, value);
    fill(frame.m_C_ne, value);
    frame.m_initialized = true;
}

void distinct_geography(Session & owner)
{
    double value = 1;
    auto & frame = owner.m_navigation_frame;
    fill_ned(frame.m_working, value);
    fill_ned(frame.m_reference, value);
    fill(frame.m_to_reference.rotation, value);
    fill(frame.m_to_reference.translation, value);
    fill(frame.m_next_reference.rotation, value);
    fill(frame.m_next_reference.translation, value);
    fill_ned(frame.m_candidate.frame, value);
    fill(frame.m_candidate.transform.rotation, value);
    fill(frame.m_candidate.transform.translation, value);
    frame.m_candidate.rotation = -Session::quaternion_type::identity();
    frame.m_candidate.state.q_nb = frame.m_candidate.rotation;
    fill(frame.m_candidate.state.p_n, value);
    fill(frame.m_candidate.state.v_n, value);
    fill(frame.m_candidate.state.b_a, value);
    fill(frame.m_candidate.state.b_g, value);
    fill(frame.m_candidate.covariance, value);
    frame.m_generation = 77;
    frame.m_prepared = true;
    frame.m_candidate.covariance(13, 14) = -0.;
    frame.m_candidate.covariance(14, 13) = std::numeric_limits<double>::quiet_NaN();

    auto & projection = owner.m_origin.projection;
    projection.m_radius = 6000000.;
    projection.m_latitude = .4;
    projection.m_longitude = -.3;
    projection.m_sin_latitude = .25;
    projection.m_cos_latitude = .75;
    projection.m_time_us = 71;
    projection.m_initialized = true;
    owner.m_origin.time_us = 72;
    owner.m_origin.altitude_msl_m = 123.;
    owner.m_origin.height_ellipsoid_m = 135.;
    owner.m_height_datum.m_separation = 12.;
    owner.m_height_datum.m_time_us = 73;
    fill_ned(owner.m_origin_control.datum_frame, value);
    fill(owner.m_origin_control.output_axes, value);
    owner.m_origin_control.relative_height_ellipsoid_m = 90.;
    owner.m_origin_control.attempt_time_us = 74;
    owner.m_origin_control.success_time_us = 75;
    owner.m_msl_initialized = true;
    owner.m_velocity_seed_time_us = 76;
}

void witness(Stop stop, bool use_prior)
{
    Session owner{profile::session_parameters<Session>()};
    __ESBMC_assert(owner.configure_timing(profile::history::parameters), "Reachable geographic seed fixture");
    distinct_geography(owner);

    Input input;
    input.time_us = 1000000;
    input.angular_period_us = input.acceleration_period_us = 4000;
    input.source.accelerometer_id = 11;
    input.source.gyroscope_id = 22;
    input.delta_velocity_b(2) = -profile::gravity_m_s2 * .004;
    owner.m_time_us = input.time_us;
    owner.m_imu_context.time_us = input.time_us;
    auto prepared = owner.m_height_aiding;
    __ESBMC_assert(prepared.initialize(input.time_us, 123.) == Status::success, "Prepared geographic height fixture");
    State state;
    Covariance covariance;
    covariance(14, 14) = 3.;

    switch (stop)
    {
    case Stop::none:
        break;
    case Stop::height:
        owner.m_time_us = 0;
        break;
    case Stop::imu:
        input.angular_period_us = 0;
        break;
    case Stop::observation:
        owner.m_observations.m_configured = false;
        break;
    case Stop::output:
        state.v_n(0) = std::numeric_limits<double>::infinity();
        break;
    case Stop::continuity:
        owner.m_continuity.m_parameters.velocity_limit = 0.;
        break;
    }

    bool const accepted =
        check_session_seed_geography(owner, state, covariance, input, input.time_us + 500, prepared, use_prior);
    __ESBMC_assert(accepted == (stop == Stop::none), "Geographic seed witness reaches its selected outcome");
    bool const imu_done = stop != Stop::height && stop != Stop::imu;
    bool const observations_done = imu_done && stop != Stop::observation;
    bool const output_done = observations_done && stop != Stop::output;
    __ESBMC_assert((owner.m_imu_history.m_fusion_time_us == input.time_us) == imu_done &&
                       (owner.m_observations.m_seed_time_us == input.time_us) == observations_done &&
                       (owner.m_output.m_current.time_us == input.time_us) == output_done &&
                       (owner.m_continuity.m_state.epoch_us == input.time_us) == accepted,
                   "Geographic frame witnesses exercise actual partial participant commits");
}
} // namespace

#if FORMAL_ESKF_TEST_NATIVE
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible geographic seed witness"); }

float nondet_float() { std::abort(); }

int main()
{
    for (bool use_prior : {false, true})
    {
        for (auto stop : {Stop::none, Stop::imu, Stop::observation, Stop::output, Stop::continuity})
        {
            witness(stop, use_prior);
        }
    }
    witness(Stop::height, false);
}
#else
int main() { return 0; }
#endif
