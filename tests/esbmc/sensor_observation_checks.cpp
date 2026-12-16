// SPDX-License-Identifier: BSD-3-Clause
#define FORMAL_ESKF_TEST_NATIVE 1
#include "../../formal/cpp/esbmc/sensor_observation.cpp"
#include "integrated_checks.hpp"

int main()
{
    formal_eskf::runtime::ObservationTiming timing{};
    timing.imu.maximum_age_us = 20000;
    timing.imu.gnss_arrival_age_us = 10000;
    timing.imu.magnetic_arrival_age_us = 11000;
    timing.imu.barometer_arrival_age_us = 12000;
    timing.gnss_spacing_us = 5000;
    timing.magnetic_spacing_us = 3000;
    timing.barometer_spacing_us = 2000;
    for (unsigned stream : {0U, 1U})
    {
        for (unsigned age : {0U, 10000U, 11000U, 12000U})
        {
            for (bool replacement : {false, true})
            {
                History owner{timing};
                owner.m_configuration.gnss_delay_us = 100;
                owner.m_configuration.magnetic_delay_us = 200;
                owner.m_configuration.barometer_delay_us = 300;
                owner.m_average_period_us = 3999.75;
                owner.m_seed_time_us = 1000;
                owner.m_latest_time_us = 29000;
                owner.m_barometer_push_time_us = 5000;
                Source prior{5, 0, static_cast<std::uint8_t>(stream)};
                owner.m_barometer_time = owner.m_magnetic_time = owner.m_gnss_time = {prior, 6000, 6500, 4000, 3000, 2};
                owner.m_gnss.m_count = owner.m_gnss.get_length();
                owner.m_magnetic.m_count = owner.m_magnetic.get_length();
                owner.m_barometer.m_count = owner.m_barometer.get_length();
                Sample sample{};
                sample.stamp = {30000 - age, prior};
                sample.stamp.source.calibration_count = replacement;
                if (stream)
                {
                    sample.stamp.source.device_id = 0;
                }
#if FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 0
                sample.latitude_deg = 12;
                sample.altitude_msl_m = 42;
                sample.altitude_ellipsoid_m = 70;
                sample.velocity_n(1) = Scalar(-3);
                sample.velocity_valid = true;
#elif FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 1
                sample.field_b(1) = Scalar(-9);
#else
                sample.altitude_m = 18;
#endif
                check_observation(owner, sample, 30000, Status::success);
                bool const queued = age < 10000 + 1000 * FORMAL_ESKF_PROOF_OBSERVATION_SOURCE &&
                                    (!stream || FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 0);
                __ESBMC_assert(handoff.pushes == unsigned(queued) && handoff.resets == unsigned(replacement),
                               "Exercise admission and rejection on either side of the age limit");
                if (queued)
                {
                    __ESBMC_assert(handoff.record.half_period_us == 1999 &&
                                       handoff.record.time_us == sample.stamp.time_us - 1999 -
                                                                     100 * (FORMAL_ESKF_PROOF_OBSERVATION_SOURCE + 1),
                                   "Truncate the half period before shifting sample time");
                }
#if FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 2
                sample.stamp.time_us = 32000;
                ++sample.stamp.source.calibration_count;
                check_observation(owner, sample, 32001, Status::domain_error);
                __ESBMC_assert(!handoff.pushes && handoff.resets == 1 && owner.m_barometer_push_time_us == 0,
                               "A rejected replacement clears the old barometer receipt");
                sample.stamp.time_us = 36000;
                sample.altitude_m = std::numeric_limits<double>::quiet_NaN();
                check_observation(owner, sample, 36000, Status::success);
                __ESBMC_assert(!handoff.pushes, "Nonfinite altitude is not queued");
#endif
            }
        }
    }
}
