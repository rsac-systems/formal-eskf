// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/origin_rebase.cpp"
#include "session_navigation_fixture.hpp"

int main()
{
    using namespace origin_rebase_proof;
    double const distances[]{-INFINITY, -0., 1., 2., 2.0000000000000004, INFINITY, NAN};
    unsigned cases = 0;
    for (unsigned flags = 0; flags < 1024; ++flags)
    {
#if FORMAL_ESKF_PROOF_ORIGIN_FRAME
        // These controls check retained-owner observations; the functional
        // baseline above remains exhaustive over its original flag fixtures.
        if (!(flags == 0 || flags == 1 || flags == 1021 || flags == 1023))
        {
            continue;
        }
#endif
        for (unsigned stop = 0; stop < 6; ++stop)
        {
            for (auto distance : distances)
            {
                Session session({});
                session.m_initialized = (flags & 1) != 0;
                session.m_fault = (flags & 2) != 0;
                session.m_output.m_tracking = (flags & 4) != 0;
                session.m_height_datum.m_time_us = (flags & 8) != 0 ? 89 : 0;
                session.m_time_us = 100;
                session.m_covariance_time_us = 100;
                session.m_output.m_fusion_time_us = (flags & 16) != 0 ? 100 : 99;
                session.m_imu_history.m_fusion_time_us = (flags & 32) != 0 ? 100 : 101;
                session.m_navigation_frame = navigation_fixture::frame(1.);
                session.m_navigation_frame.m_generation = 7;
                session.m_frame_epoch = 19;
                session.m_origin_control.attempt_time_us = 71;
                session.m_origin_control.success_time_us = 61;
                session.m_origin.time_us = 11;
                session.m_origin.altitude_msl_m = 101.;
                session.m_origin.height_ellipsoid_m = 121.;
                session.m_origin_control.datum_frame.m_initialized = true;
                session.m_origin_control.datum_frame.m_origin_e(2) = 127.;
                session.m_origin_control.relative_height_ellipsoid_m = -0.;
                session.m_origin_control.output_axes = Matrix::from_row_major({0., 1., 0., -1., 0., 0., 0., 0., 1.});
                session.m_state = session.m_navigation_frame.m_candidate.state;
                session.m_covariance = session.m_navigation_frame.m_candidate.covariance;
                session.m_output.m_current.p_n = Vector::from_row_major({7., -5., 3.});
                session.m_settings.origin.maximum_distance_m = 2.;
                session.m_settings.origin.maximum_angle_rad = 2.;
                Session::FrameAdmission delayed{}, current{};
                delayed.within_domain = (flags & 64) != 0;
                current.within_domain = (flags & 128) != 0;
                delayed.datum_usable = (flags & 256) != 0;
                current.datum_usable = (flags & 512) != 0;
                current.frame.rotation = Matrix::identity();
                Replies outcomes;
                outcomes.candidate = navigation_fixture::frame(53.).m_candidate;
                outcomes.candidate.transform.rotation = Matrix::from_row_major({0., 0., 1., 0., 1., 0., -1., 0., 0.});
                outcomes.candidate.transform.translation = Vector::from_row_major({-3., 2., -1.});
                navigation_fixture::fill(outcomes.reference.rotation, -7.);
                navigation_fixture::fill(outcomes.reference.translation, -9.);
                outcomes.heading.m_acceleration = Vector::from_row_major({1., 3., 5.});
                outcomes.heading.m_state.innovation = -0.;
                outcomes.heading.m_state.filtered_innovation = NAN;
                outcomes.heading.m_state.consistent = true;
                outcomes.tilt.m_aligned = true;
                outcomes.tilt.m_variance = .7;
                outcomes.continuity.m_state.heading = true;
                outcomes.continuity.m_state.frame_epoch = 28;
                outcomes.output_current.p_n = Vector::from_row_major({107., 108., 109.});
                outcomes.output_current.time_us = 110;
                outcomes.status = {Status::success, Status::success, Status::success, Status::success};
                if (stop < 4)
                {
                    outcomes.status[stop] = Status::non_finite_input;
                }
                outcomes.output_prepared = stop != 4;
                outcomes.distance = distance;
                outcomes.angle = stop % 2 == 0 ? distance : 1.;
                check_session_origin_rebase(session, delayed, current, outcomes);
                ++cases;
            }
        }
    }
    std::printf("Origin-rebase transaction witnesses: %u\n", cases);
}
