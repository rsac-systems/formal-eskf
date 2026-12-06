// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/origin_attachment.cpp"
#include "session_navigation_fixture.hpp"

int main()
{
    using namespace origin_attachment_proof;
    unsigned cases = 0;
    // Vary admission independently. Every numerical/transaction producer also
    // gets a failing witness, including the height failure with later read-only
    // preparation, and both body failures before output-history preparation.
    for (unsigned flags = 0; flags < 4096; ++flags)
    {
#if FORMAL_ESKF_PROOF_ORIGIN_FRAME
        // These controls check retained-owner observations; the functional
        // baseline above remains exhaustive over its original flag fixtures.
        if (!(flags == 0 || flags == 1016 || flags == 1020 || flags == 2040 || flags == 4095))
        {
            continue;
        }
#endif
        for (unsigned stop = 0; stop <= count + 4; ++stop)
        {
#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
            formal_eskf::verification::startup_array_fixture_construction = true;
#endif
            Session session({});
#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
            formal_eskf::verification::startup_array_fixture_construction = false;
#endif
            session.m_navigation_frame = navigation_fixture::frame(2.);
            session.m_navigation_frame.m_working.m_initialized = false;
#if FORMAL_ESKF_PROOF_ATTACHMENT_PART == 2
            session.m_navigation_frame.m_prepared = true;
#endif
            session.m_navigation_frame.m_reference.m_initialized = (flags & 1) != 0;
            session.m_navigation_frame.m_generation = 0;
            session.m_initialized = true;
            session.m_time_us = 100;
            session.m_frame_epoch = flags & 2 ? UINT64_MAX : 5;
            session.m_msl_initialized = (flags & 4) != 0;
            session.m_output.m_fault = Output::Fault::none;
            session.m_output.m_tracking = true;
            session.m_output.m_current.time_us = 104;
            session.m_output.m_fusion_time_us = flags & 8 ? 100 : 99;
            session.m_imu_history.m_fusion_time_us = flags & 16 ? 100 : 99;
            session.m_gnss_fusion.horizontal_position = (flags & 32) != 0;
            session.m_gnss.sample.time_us = flags & 64 ? 95 : 0;
            session.m_gnss.generation = 3;
            session.m_observations.m_gnss_time.generation = flags & 128 ? 3 : 4;
            session.m_gnss.input.sample.latitude_deg = 25.;
            session.m_gnss.input.sample.longitude_deg = 121.;
            session.m_gnss.input.sample.altitude_ellipsoid_m = 223.;
            session.m_gnss.input.sample.altitude_msl_m = flags & 256 ? 201. : double(NAN);
            session.m_gnss.input.sample.stamp.time_us = 95;
            session.m_height_datum.m_time_us = flags & 1024 ? 0 : flags & 512 ? 90 : 95;
            session.m_height_datum.m_separation = 22.;
            session.m_height_aiding.m_origin_altitude = 180.;
            session.m_origin.altitude_msl_m = 180.;
            session.m_origin.height_ellipsoid_m = 202.;
            session.m_resets.position_count = 3;
            session.m_resets.height_time_us = 89;
            session.m_resets.height_delta = -0.;
            session.m_resets.vertical_velocity_delta = NAN;
            session.m_origin_control.datum_frame = navigation_fixture::ned(20., true);
            navigation_fixture::fill(session.m_state.p_n, 4.);
            navigation_fixture::fill(session.m_output.m_current.p_n, 8.);
            navigation_fixture::fill(session.m_output.m_current.v_n, 10.);
            navigation_fixture::fill(session.m_covariance, 1.);
            for (auto & event : session.m_innovations.position)
            {
                event = {false, true, true, 92, -2., .3};
            }
            for (auto & event : session.m_innovations.velocity)
            {
                event = {false, true, true, 93, NAN, -0.};
            }
            Replies outcomes;
            outcomes.rotated_offset = Vector::from_row_major({1., 2., 3.});
            outcomes.height_anchor_shift = Vector::from_row_major({4., 5., 6.});
            outcomes.output_position = Vector::from_row_major({7., 8., 9.});
            outcomes.output_velocity = Vector::from_row_major({10., 11., 12.});
            outcomes.status.fill(Status::success);
            if (stop < count)
            {
                outcomes.status[stop] = Status::non_finite_result;
            }
            outcomes.heading_valid = stop != count;
            outcomes.quality_valid = stop != count + 1;
            outcomes.output_prepared = stop != count + 2;
            outcomes.before.status = flags & 2048 ? Status::non_finite_result : Status::success;
            outcomes.after.status = stop == count + 3 ? Status::domain_error : Status::success;
            outcomes.before.position_n = Vector::from_row_major({2., 3., 4.});
            outcomes.after.position_n = Vector::from_row_major({12., 13., 14.});
            outcomes.after.rotation = Matrix::from_row_major({0., 1., 0., -1., 0., 0., 0., 0., 1.});
            outcomes.offset = Vector::from_row_major({.2, .3, -.1});
            outcomes.ecef = Vector::from_row_major({100., 200., 300.});
            outcomes.origin = {25.1, 121.2, 222.9};
            outcomes.antenna = navigation_fixture::ned(1., true);
            outcomes.destination = navigation_fixture::ned(3., true);
            outcomes.axes = Matrix::from_row_major({0., -1., 0., 1., 0., 0., 0., 0., 1.});
            outcomes.destination_axes = outcomes.after.rotation;
            outcomes.datum.m_separation = 22.1;
            outcomes.datum.m_time_us = 95;
            outcomes.msl = 200.8;
            outcomes.down = -5.2;
            auto prepared = navigation_fixture::frame(100.);
            outcomes.candidate = prepared.m_candidate;
            outcomes.reference = prepared.m_next_reference;
            outcomes.height.m_origin_altitude = 200.8;
            outcomes.height.m_sessions[0].sample_time = 81;
            outcomes.heading.m_state.observable = true;
            outcomes.tilt.m_aligned = true;
            outcomes.tilt.m_variance = .02;
            outcomes.continuity.m_state.epoch_us = 100;
            outcomes.projection.m_time_us = 100;
            outcomes.projection.m_initialized = true;
            outcomes.projection.m_radius = 6371000.;
            outcomes.reset_report = session.m_resets;
            outcomes.reset_report.position_count = 9;
            outcomes.reset_report.odometry_count = 7;
            outcomes.reset_report.position_delta = Session::vector2_type::from_row_major({3., -0.});
            outcomes.output_current = session.m_output.m_current;
            outcomes.output_current.p_n = Vector::from_row_major({-30., -20., -10.});
            check_session_origin_attachment(session, outcomes);
            ++cases;
        }
    }
    std::printf("First attachment witnesses: %u\n", cases);
}
