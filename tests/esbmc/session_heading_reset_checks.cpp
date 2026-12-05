// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/heading_reset.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible heading-reset witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace heading_reset_proof;
    unsigned cases = 0;
    for (unsigned flags = 0; flags < 128; ++flags)
    {
        for (unsigned failure = 0; failure < 11; ++failure)
        {
            for (auto time : {std::uint64_t{101}, std::uint64_t{102}})
            {
#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
                formal_eskf::verification::startup_array_fixture_construction = true;
#endif
                Session session({});
#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
                formal_eskf::verification::startup_array_fixture_construction = false;
#endif
                session.m_navigation_frame.m_reference.m_initialized = (flags & 1) != 0;
                session.m_navigation_frame.m_generation = 31;
                session.m_frame_epoch = (flags & 2) != 0 ? UINT64_MAX : 17;
                session.m_external_heading = (flags & 4) != 0;
                session.m_heading_aligned = (flags & 8) != 0;
                session.m_heading_reference_id = 71;
                session.m_time_us = 200;
                session.m_covariance_time_us = 199;
                session.m_magnetic_model.m_reference_id = 73;
                session.m_magnetic_model.m_heading_source =
                    (flags & 16) != 0 ? Session::magnetic_model_type::HeadingSource::magnetic_north
                                      : Session::magnetic_model_type::HeadingSource::geographic;
                session.m_magnetic_model.m_observation = Vector::from_row_major({11., 12., 13.});
                session.m_magnetic.lifecycle.m_state.action =
                    (flags & 32) != 0 ? Lifecycle::Action::reset : Lifecycle::Action::fuse;
                session.m_magnetic.lifecycle.m_sample_time_us = 101;
                session.m_magnetic.lifecycle.m_update_time_us = 197;
                session.m_magnetic.lifecycle.m_state.start_time_us = (flags & 64) != 0 ? 0 : 40;
                session.m_magnetic.lifecycle.m_state.last_fuse_time_us = 37;
                session.m_magnetic.lifecycle.m_state.last_reset_time_us = 38;
                session.m_magnetic.lifecycle.m_heading_reset_required = true;
                session.m_magnetic.heading.m_acceleration = Vector::from_row_major({1., 2., 3.});
                session.m_magnetic.heading.m_state.innovation = 0.5;
                session.m_magnetic.heading.m_state.filtered_innovation = -0.5;
                session.m_magnetic.heading.m_state.innovation_valid = true;
                session.m_magnetic.heading.m_heading_seed_pending = true;
                session.m_tilt_alignment.m_aligned = true;
                session.m_tilt_alignment.m_variance = 0.02;
                session.m_continuity.m_state.heading = true;
                session.m_continuity.m_state.frame_epoch = 17;
                session.m_continuity.m_state.position.m_rank = 1;
                session.m_continuity.m_state.position.m_axes(2, 0) = 1.;
                session.m_state.p_n = Vector::from_row_major({3., 4., 5.});
                session.m_state.v_n = Vector::from_row_major({6., 7., 8.});
                session.m_output.m_current.p_n = Vector::from_row_major({7., 8., 9.});
                session.m_output.m_current.v_n = Vector::from_row_major({9., 10., 11.});
                session.m_output.m_output_angular_rate_b = Vector::from_row_major({2., 3., 4.});
                session.m_settings.magnetic.heading_noise_rad = 0.25;
                session.m_settings.magnetic.field.minimum_horizontal_field = 0.01;
                session.m_parameters.minimum_quaternion_norm = 0.1;
                for (unsigned axis = 0; axis < 3; ++axis)
                {
                    auto & event = session.m_innovations.magnetic[axis];
                    event = {true, true, axis == 0, 91, axis == 1 ? NAN : -0., double(axis + 1)};
                }

                Results results;
                results.reference = Vector::from_row_major({21., 22., 23.});
                startup_proof::Math::sqrt = {1., 1., 0., 0., 0};
                __ESBMC_assert(
                    Quaternion::from_coefficients(0.5, 0.5, 0.5, 0.5, 1e-6, results.delta) == Status::success &&
                        Quaternion::from_coefficients(0., 1., 0., 0., 1e-6, results.residual) == Status::success,
                    "Heading-reset witness has distinct unit gauge and residual rotations");
                results.aligned = session.m_state;
                results.rebased = session.m_state;
                results.realigned = session.m_state;
                results.aligned.p_n(0) = 30.;
                results.rebased.p_n(0) = 40.;
                results.realigned.p_n(0) = 50.;
                for (unsigned row = 0; row < 15; ++row)
                {
                    for (unsigned column = 0; column < 15; ++column)
                    {
                        double const value = row * 15 + column + 1;
                        session.m_covariance(row, column) = value;
                        results.aligned_covariance(row, column) = value + 300.;
                        results.rebased_covariance(row, column) = value + 600.;
                        results.realigned_covariance(row, column) = value + 900.;
                    }
                }
                session.m_covariance(0, 14) = NAN;
                session.m_covariance(14, 0) = -0.;
                results.heading.m_acceleration = Vector::from_row_major({4., 5., 6.});
                results.heading.m_state.observable = true;
                results.heading.m_state.horizontal_acceleration = 13.;
                results.heading.m_heading_seed_pending = true;
                results.tilt.m_aligned = false;
                results.tilt.m_variance = 0.07;
                results.continuity = session.m_continuity;
                results.continuity.m_state.frame_epoch = 31;
                results.continuity.m_state.position.m_rank = 2;
                results.before.position_n = Vector::from_row_major({61., 62., 63.});
                results.after.position_n = Vector::from_row_major({71., 72., 73.});
                results.before.epoch.sample_time_us = 180;
                results.after.epoch.sample_time_us = 181;
                results.align = failure == 1 ? Status::domain_error : Status::success;
                results.origin = failure == 2 ? Status::non_finite_input : Status::success;
                results.realign = failure == 3 ? Status::non_finite_result : Status::success;
                results.heading_status = failure == 4 ? Status::out_of_range : Status::success;
                results.continuity_status = failure == 5 ? Status::domain_error : Status::success;
                results.tilt_status = failure == 6 ? Status::non_finite_input : Status::success;
                results.before.status = failure == 7 ? Status::non_finite_result : Status::success;
                results.after.status = failure == 8 ? Status::out_of_range : Status::success;
                results.output_prepared = failure != 9;
                results.output_reset = failure != 10;
                check_session_heading_reset(session, time, results);
                ++cases;
            }
        }
    }
    std::printf("Heading-reset caller witnesses: %u\n", cases);
}
