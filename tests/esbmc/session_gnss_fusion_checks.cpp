// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/gnss_fusion.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible GNSS sequence witness"); }

float nondet_float() { std::abort(); }

template <typename Matrix> void check_matrix_frame()
{
    Matrix a;
    Matrix b;
    double const values[]{0., -0., 1., -1., NAN, INFINITY, -INFINITY, 1.e-300};
    for (unsigned row = 0; row < Matrix::row_count; ++row)
    {
        for (unsigned column = 0; column < Matrix::column_count; ++column)
        {
            for (double x : values)
            {
                for (double y : values)
                {
                    a(row, column) = x;
                    b(row, column) = y;
                    __ESBMC_assert(bool(frame_relation::same_matrix(a, b)) == contract_proof::same(x, y),
                                   "Passive frame observer distinguishes every individual coefficient and IEEE class");
                }
            }
            a(row, column) = b(row, column) = 0.;
        }
    }
}

void check_state_frame()
{
    session_proof::State a, b;
    double * left[]{&a.p_n(0), &a.p_n(1), &a.p_n(2), &a.v_n(0), &a.v_n(1), &a.v_n(2),
                    &a.b_a(0), &a.b_a(1), &a.b_a(2), &a.b_g(0), &a.b_g(1), &a.b_g(2)};
    double * right[]{&b.p_n(0), &b.p_n(1), &b.p_n(2), &b.v_n(0), &b.v_n(1), &b.v_n(2),
                     &b.b_a(0), &b.b_a(1), &b.b_a(2), &b.b_g(0), &b.b_g(1), &b.b_g(2)};
    double const values[]{0., -0., 1., -1., NAN, INFINITY, -INFINITY, 1.e-300};
    for (unsigned cell = 0; cell < 12; ++cell)
    {
        for (double x : values)
        {
            for (double y : values)
            {
                *left[cell] = x;
                *right[cell] = y;
                __ESBMC_assert(bool(frame_relation::same_state(a, b)) == contract_proof::same(x, y),
                               "Passive state observer distinguishes every vector coefficient and IEEE class");
            }
        }
        *left[cell] = *right[cell] = 0.;
    }
    using Quaternion = session_proof::State::quaternion_type;
    for (unsigned axis = 0; axis < 4; ++axis)
    {
        Quaternion::vector4_type first, second;
        first(axis) = 1.;
        second(axis) = -1.;
        startup_proof::Math::sqrt = {};
        startup_proof::Math::sqrt.first = startup_proof::Math::sqrt.second = 1.;
        __ESBMC_assert(Quaternion::from_coefficients(first, 1.e-8, a.q_nb) == session_proof::Status::success &&
                           Quaternion::from_coefficients(second, 1.e-8, b.q_nb) == session_proof::Status::success,
                       "Quaternion observer witnesses use valid normalized public construction");
        __ESBMC_assert(!frame_relation::same_state(a, b),
                       "Passive state observer distinguishes each quaternion coefficient");
        b.q_nb = a.q_nb;
        __ESBMC_assert(frame_relation::same_state(a, b), "Passive state observer accepts unchanged quaternion values");
    }
}

int main()
{
    using session_proof::Backend;
    check_state_frame();
    check_matrix_frame<formal_eskf::linalg::Matrix<Backend, 3, 1>>();
    check_matrix_frame<formal_eskf::linalg::Matrix<Backend, 4, 1>>();
    check_matrix_frame<formal_eskf::linalg::Matrix<Backend, 3, 3>>();
    check_matrix_frame<formal_eskf::linalg::Matrix<Backend, 3, 15>>();
    check_matrix_frame<formal_eskf::linalg::Matrix<Backend, 15, 15>>();
    using namespace gnss_fusion_proof;
    unsigned count = 0;
    for (unsigned mode = 0; mode < 512; ++mode)
    {
        for (unsigned failure = 0; failure < 12; ++failure)
        {
            for (bool qualified : {false, true})
            {
                Session owner{session_proof::profile::session_parameters<Session>()};
                owner.m_initialized = mode & 1;
                owner.m_tilt_alignment.m_aligned = mode & 2;
                owner.m_heading_aligned = mode & 4;
                owner.m_navigation_frame.m_working.m_initialized = mode & 8;
                owner.m_navigation_frame.m_reference.m_initialized = mode & 16;
                owner.m_gnss_fusion = {bool(mode & 64), false, bool(mode & 32)};
                owner.m_gnss.metadata_valid = mode & 128;
                owner.m_output.m_current.time_us = mode & 256 ? 102 : 0;
                owner.m_gnss.generation = 4;
                owner.m_observations.m_gnss_time.source = {1, 2, 3};
                owner.m_observations.m_gnss_time.generation = failure == 9 ? 5 : 4;
                owner.m_time_us = 101;
                owner.m_covariance_time_us = 101;
                owner.m_completed_fusion_us = 90;
                owner.m_gnss.sample = {failure == 8 ? 0U : 100U,
                                       qualified ? formal_eskf::runtime::GnssQualityDecision::accepted
                                                 : formal_eskf::runtime::GnssQualityDecision::waiting,
                                       true};
                owner.m_gnss.input.time_us = 100;
                owner.m_gnss.input.sample.velocity_valid = true;
                owner.m_gnss.input.sample.latitude_deg = 23;
                owner.m_gnss.input.sample.longitude_deg = 121;
                owner.m_gnss.input.sample.altitude_ellipsoid_m = 42;
                owner.m_gnss.quality_result.decision = owner.m_gnss.sample.quality;
                owner.m_gnss.quality_result.status = Status::success;
                owner.m_gnss.quality.m_last_fail_us = 40;
                owner.m_gnss.quality.m_last_pass_us = 80;
                owner.m_gnss.vertical_innovation = {true, NAN, -0.};
                owner.m_settings.gnss.maximum_sample_age_us = 30;
                owner.m_settings.gnss.timing = {100, 100, 100};
                auto & lifecycle = owner.m_gnss.lifecycle;
                lifecycle.m_parameters = owner.m_settings.gnss.timing;
                lifecycle.m_update_time_us = 90;
                lifecycle.m_sample_time_us = 80;
                lifecycle.m_last_quality_pass_us = 80;
                for (auto group : {Lifecycle::Group::horizontal_position, Lifecycle::Group::velocity})
                {
                    *gnss_lifecycle_proof::group(lifecycle, group) = {
                        true, Lifecycle::Action::none, false, Lifecycle::StopReason::none, 10, 80, 50};
                }
                if (failure == 3)
                {
                    owner.m_settings.gnss.timing.horizontal_timeout_us = 0;
                }
                if (failure == 10)
                {
                    owner.m_gnss.sample.time_us = 102;
                }
                owner.m_continuity.m_state.velocity.m_rank = mode & 8 ? 1 : 0;
                owner.m_fault = failure == 11;
                owner.m_fault_count = UINT64_MAX;
                owner.m_statistics.errors = UINT64_MAX;
                owner.m_failure_status = Status::ill_conditioned;
                owner.m_failure_operation = Operation::bias_reset;
                owner.m_statistics.max_fusion_age = 0;

                Results result{};
                result.heading = true;
                result.axes = owner.m_navigation_frame.m_reference;
                result.axes.m_initialized = failure != 10;
                result.axes.m_origin_e(0) = 213;
                result.axes_status = failure == 1 ? Status::domain_error : Status::success;
                result.frame_status = failure == 2 ? Status::out_of_range : Status::success;
                result.observation.status = failure == 4 ? Status::non_finite_input : Status::success;
                result.check_status = failure == 5 ? Status::non_finite_result : Status::success;
                result.affected_north = mode & 4;
                result.affected_east = mode & 32;
                result.checked_vertical = {true, -0., NAN};
                result.velocity.lifecycle = lifecycle;
                result.position.lifecycle = lifecycle;
                result.velocity.lifecycle.m_sample_time_us = 200;
                result.position.lifecycle.m_sample_time_us = 201;
                result.velocity.status = failure == 6 ? Status::out_of_range : Status::success;
                result.velocity.result = failure != 6;
                result.position.status = failure == 7 ? Status::domain_error : Status::success;
                result.position.result = failure != 7;
                result.velocity.vertical = {true, 5, 6};
                result.position.vertical = {false, 7, 8};
                result.velocity.state.p_n(0) = 345;
                result.position.state.p_n(0) = 678;
                result.observation.model.H(2, 14) = NAN;
                result.observation.velocity_n(0) = -0.;
                result.observation.conditions.speed_accuracy = NAN;
                for (unsigned row = 0; row < 15; ++row)
                {
                    for (unsigned column = 0; column < 15; ++column)
                    {
                        auto const cell = row * 15 + column;
                        owner.m_covariance(row, column) = 1000 + cell;
                        result.velocity.covariance(row, column) = 2000 + cell;
                        result.position.covariance(row, column) = 3000 + cell;
                    }
                }
                result.velocity.covariance(14, 0) = NAN;
                result.position.covariance(0, 14) = -0.;
                Session::imu_type imu{};
                imu.angular_rate_b(0) = NAN;
                imu.specific_force_b(1) = -0.;
                check(owner, imu, result);
                ++count;
            }
        }
    }
    double const values[]{0., -0., 1., -1., NAN, INFINITY, -INFINITY, 1.e-300};
    for (double a : values)
    {
        for (double b : values)
        {
            verify_session_gnss_frame_relation(a, b);
        }
    }
    std::printf("GNSS fusion sequence native cases: %u\n", count);
}
