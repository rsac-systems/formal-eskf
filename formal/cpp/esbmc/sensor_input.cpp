// SPDX-License-Identifier: BSD-3-Clause

#include "imu_accumulation.hpp"

using namespace accumulation_proof;

void verify_sensor_input(Input sample, Input previous, std::uint64_t now, ImuTiming timing, bool initialized)
{
    __ESBMC_assume(valid_imu_timing(timing));
    auto const old = sample;
    auto const last = previous;
    auto const dt = Scalar(old.angular_period_us) * Scalar(1e-6);
    auto const dv = Scalar(old.acceleration_period_us) * Scalar(1e-6);
    bool const clip =
        old.accelerometer_clipping <= 7 && !old.gyroscope_clipping && (initialized || !old.accelerometer_clipping);
    __ESBMC_assert(imu_clipping_acceptable(old.accelerometer_clipping, old.gyroscope_clipping, initialized) == clip,
                   "Gyro clipping always rejects and acceleration clipping needs initialization");
    __ESBMC_assert(sample.source.matches(previous.source) == same_source(old.source, last.source),
                   "Both physical sensors and calibration counters determine IMU identity");
    bool valid = old.time_us != 0 && old.time_us <= now && now - old.time_us <= timing.maximum_age_us &&
                 old.angular_period_us >= timing.minimum_period_us &&
                 old.angular_period_us <= timing.maximum_period_us &&
                 old.acceleration_period_us >= timing.minimum_period_us &&
                 old.acceleration_period_us <= timing.maximum_period_us && old.accelerometer_clipping < 8 &&
                 (old.accelerometer_clipping_available || !old.accelerometer_clipping) && old.gyroscope_clipping == 0;
    if (valid)
    {
        auto const rates = sample.mean_rates();
        for (unsigned i = 0; i < 3; ++i)
        {
            auto const rate = old.delta_angle_b(i) / dt;
            auto const force = old.delta_velocity_b(i) / dv;
            __ESBMC_assert(same(rates.angular_rate_b(i), rate) && same(rates.specific_force_b(i), force),
                           "FRD increments preserve axis and sign with separate microsecond to second conversions");
            if (!std::isfinite(rate) || !std::isfinite(force))
            {
                valid = false;
            }
        }
    }
    __ESBMC_assert(valid_imu_input(sample, now, timing) == valid,
                   "IMU age, period, clipping availability and mean rates gate admission");
    auto expected = ImuHistoryFault::invalid_sample;
    if (valid && old.time_us > last.time_us)
    {
        auto const elapsed = old.time_us - last.time_us;
        expected =
            elapsed < timing.minimum_period_us || elapsed > timing.maximum_interval_us ||
                    (old.angular_period_us > elapsed && old.angular_period_us - elapsed > timing.gap_tolerance_us)
                ? ImuHistoryFault::discontinuity
                : ImuHistoryFault::none;
    }
    __ESBMC_assert(imu_input_fault(previous, sample, now, timing) == expected,
                   "Invalid input and non-increasing time precede discontinuity");
    __ESBMC_assert(same_input(old, sample) && same_input(last, previous), "Admission preserves both raw intervals");
}

void verify_sensor_aggregate(Group group)
{
    __ESBMC_assume(group.start_time_us <= group.time_us);
    auto const old = group;
    auto const increment = group.increment();
    auto const interval = group.interval();
    __ESBMC_assert(
        same_vector(increment.delta_angle_b, old.sample.delta_angle_b) &&
            same_vector(increment.delta_velocity_b, old.sample.delta_velocity_b) &&
            same(increment.angular_interval_s, Scalar(old.sample.angular_period_us) * Scalar(1e-6)) &&
            same(increment.acceleration_interval_s, Scalar(old.sample.acceleration_period_us) * Scalar(1e-6)) &&
            same(increment.elapsed_interval_s, Scalar(old.time_us - old.start_time_us) * Scalar(1e-6)),
        "Aggregate prediction receives two integrated windows and endpoint elapsed time in seconds");
    __ESBMC_assert(interval.start_time_us == old.start_time_us && interval.time_us == old.time_us &&
                       interval.arrival_time_us == old.arrival_time_us && same_input(interval.sample, old.sample) &&
                       !interval.hold_period_us && same_group(group, old),
                   "Derived observation never reintegrates a hold or changes the owner");
}
#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
