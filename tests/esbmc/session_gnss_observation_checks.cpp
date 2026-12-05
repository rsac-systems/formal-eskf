// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/gnss_observation.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible GNSS observation witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace gnss_observation_proof;
    double const numbers[]{-0., .1, 1., -3., NAN, INFINITY, -INFINITY, 1.e300};
    Status const statuses[]{Status::success, Status::domain_error, Status::non_finite_result};
#if !FORMAL_ESKF_PROOF_SQUARE_CONTRACT
    for (double value : numbers)
    {
        verify_session_square(value);
    }
#endif
    unsigned count = 0;
    for (unsigned sample = 0; sample < 64; ++sample)
    {
        for (unsigned outcome = 0; outcome < 9; ++outcome)
        {
            Session owner({});
            owner.m_gnss.input.sample.speed_accuracy_m_s = numbers[sample % 8];
            owner.m_settings.gnss.minimum_velocity_noise_m_s = numbers[sample / 8];
            owner.m_settings.gnss.vertical_variance_multiplier = numbers[(sample + 2) % 8];
            owner.m_gnss.quality_parameters.maximum_speed_accuracy = numbers[(sample + 3) % 8];
            owner.m_vertical_health.m_state.bad_vertical_acceleration = sample & 1;
            owner.m_state.v_n = Session::vector3(7., 9., 11.);
            owner.m_gnss.input.sample.velocity_n = Session::vector3(17., -0., numbers[sample % 8]);
            owner.m_state.p_n(1) = NAN;
            owner.m_covariance(0, 14) = -0.;
            owner.m_covariance(14, 0) = NAN;
            Session::imu_type imu;
            imu.angular_rate_b = Session::vector3(3., 5., 7.);
            Results results;
            results.variance = numbers[(sample + outcome) % 8];
            results.frame_status = statuses[outcome % 3];
            results.model_status = statuses[outcome / 3];
            results.frame.rotation = Session::matrix3_type::from_row_major({1., 2., 3., 7., 11., 13., 17., 19., 23.});
            results.frame.translation = Session::vector3(31., 37., 41.);
            results.offset = Session::vector3(-0., 43., numbers[(sample + 1) % 8]);
            results.rotated_offset = Session::vector3(numbers[(sample + 2) % 8], 59., -61.);
            results.model.innovation = Session::vector3(NAN, -0., 47.);
            results.model.H(2, 14) = 53.;
            results.model.H(0, 0) = NAN;

#if !FORMAL_ESKF_PROOF_OFFSET_CONTRACT
            for (unsigned row = 0; row < 3; ++row)
            {
                check_session_rotated_offset(results.frame.rotation, results.offset, row);
            }
#endif
            check(owner, imu, results);
            ++count;
        }
    }
    std::printf("GNSS observation native cases: %u\n", count);
}
