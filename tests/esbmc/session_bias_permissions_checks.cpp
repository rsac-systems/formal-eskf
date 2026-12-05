// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/bias_permissions.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible bias-permission witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace bias_permission_proof;
    double const values[]{0., -0., 0.5, -0.5, 0.5000000000000001, 1., INFINITY, -INFINITY, NAN};
    unsigned cases = 0;
    for (unsigned flags = 0; flags < 128; ++flags)
    {
        Capabilities support;
        support.horizontal_position.aided = (flags & 8) != 0;
        support.horizontal_velocity.aided = (flags & 16) != 0;
        support.vertical_position.aided = (flags & 32) != 0;
        support.vertical_velocity.aided = (flags & 64) != 0;
        for (unsigned permissions = 0; permissions < 64; ++permissions)
        {
            for (auto value : values)
            {
                Session session({});
                session.m_fault = (flags & 1) != 0;
                session.m_imu_context.land.known = (flags & 2) != 0;
                session.m_imu_context.land.at_rest = (flags & 4) != 0;
                session.m_continuity.m_parameters.bias_direction_cosine = 0.5;
                session.m_time_us = 101;
                session.m_covariance_time_us = 99;
                session.m_output.m_current.time_us = 109;
                session.m_bias_learning_result.specific_force_peak = NAN;
                session.m_bias_learning_result.angular_rate_peak = -0.;
                session.m_bias_learning_result.status = Status::non_finite_input;
                session.m_state.p_n(1) = NAN;
                session.m_state.v_n(2) = -0.;
                for (unsigned axis = 0; axis < 3; ++axis)
                {
                    session.m_bias_learning_result.bias_update.accelerometer[axis] = (permissions & (1U << axis)) != 0;
                    session.m_bias_learning_result.bias_update.gyroscope[axis] = (permissions & (8U << axis)) != 0;
                }

                Matrix rotation = Matrix::identity();
                rotation(2, 0) = value;
                rotation(2, 1) = -value;
                rotation(2, 2) = 0.5;
                check_session_bias_permissions(session, support, rotation);
                ++cases;
            }
        }
    }
    std::printf("Bias permission witnesses: %u\n", cases);
}
