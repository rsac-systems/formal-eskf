// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/frame_publication.cpp"
#include "session_navigation_fixture.hpp"

int main()
{
    using namespace frame_publication_proof;
    unsigned cases = 0;
    for (unsigned flags = 0; flags < 16; ++flags)
    {
        for (unsigned block : {0U, 3U, 6U, 12U})
        {
            Session session({});
            session.m_initialized = (flags & 1) != 0;
            session.m_covariance_time_us = flags & 2 ? 40 : 0;
            session.m_navigation_frame.m_working.m_initialized = (flags & 4) != 0;
            session.m_session_id = 3;
            session.m_seed_time_us = 4;
            session.m_frame_epoch = 5;
            session.m_origin.time_us = 6;
            session.m_time_us = 40;
            session.m_output.m_current.time_us = 44;
            navigation_fixture::fill(session.m_output.m_current.p_n, 10.);
            navigation_fixture::fill(session.m_output.m_current.v_n, 20.);
            navigation_fixture::fill(session.m_state.p_n, -10.);
            navigation_fixture::fill(session.m_state.v_n, -20.);
            Body reply;
            reply.geographic_available = (flags & 8) != 0;
            reply.epoch = {100, 200, 300, 400, 500};
            reply.status = flags & 1 ? Status::success : Status::non_finite_result;
            reply.position_n = Vector::from_row_major({11., 12., -0.});
            reply.velocity_n = Vector::from_row_major({21., NAN, 23.});
            Variances diagonal;
            navigation_fixture::fill(diagonal.position, 0.);
            navigation_fixture::fill(diagonal.velocity, 10.);
            navigation_fixture::fill(diagonal.attitude, 20.);
            diagonal.velocity(0) = NAN;
            diagonal.attitude(2) = -0.;
            check_session_frame_publication(session, reply, Matrix::identity(), diagonal, block);
            ++cases;
        }
    }
    std::printf("Frame publication witnesses: %u\n", cases);
}
