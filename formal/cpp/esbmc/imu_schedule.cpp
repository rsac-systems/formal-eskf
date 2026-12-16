// SPDX-License-Identifier: BSD-3-Clause
#include "imu_accumulation.hpp"

using namespace accumulation_proof;

void verify_imu_schedule(Owner owner)
{
    auto const prior = owner;
    auto const mean = prior.mean_interval_s();
    // Construction and reset install 5 ms. The push profile establishes
    // finiteness before a reschedule and after every committed update.
    __ESBMC_assume(std::isfinite(mean));
    auto const count = prior.m_parameters.target_interval_s / mean + Scalar{0.5};
    bool const accepted = std::isfinite(count) && count >= 0 && count < Scalar(capacity + 1);
    auto const result = owner.schedule();
    __ESBMC_assert(result == (accepted ? Status::success : Status::out_of_range),
                   "Only finite bounded counts admit a schedule");
    if (!accepted)
    {
        __ESBMC_assert(same_owner(owner, prior), "Rejected schedule preserves the complete owner");
        return;
    }
    auto const rounded = static_cast<std::size_t>(count);
    auto const n = owner.required_samples();
    __ESBMC_assert(n == (rounded < 1U ? std::size_t{1} : rounded), "Count rounding precedes the one-sample floor");
    auto const candidate = Scalar(n - 1) * mean;
    auto const half = Scalar{0.5} * mean;
    __ESBMC_assert(same(owner.target_interval_s(), Scalar(n) * mean), "Count rounding sets the target interval");
    __ESBMC_assert(same(owner.minimum_interval_s(), candidate < half ? half : candidate),
                   "Count rounding sets a minimum of at least half the mean");
    auto expected = prior;
    expected.m_target_interval_s = owner.target_interval_s();
    expected.m_minimum_interval_s = owner.minimum_interval_s();
    expected.m_required_samples = n;
    __ESBMC_assert(same_owner(owner, expected), "Only the three scheduling fields may change");
}

void verify_imu_accumulator_seed(Owner owner, std::uint64_t time, ImuSource source)
{
    __ESBMC_assume(std::isfinite(owner.mean_interval_s()));
    auto const p = owner.m_parameters;
    auto const old = owner;
    auto const original = source;
    auto const step = Scalar(p.minimum_period_us) * Scalar(1e-6);
    auto const minimum = step < Scalar(0.005) ? step : Scalar(0.005);
    auto const parameters =
        (p.producer == ImuIntegration::integrated || p.producer == ImuIntegration::integrated_with_coning) &&
        p.target_interval_s >= Scalar(0.001) && p.target_interval_s <= Scalar(0.020) && p.minimum_quaternion_norm > 0 &&
        p.minimum_quaternion_norm <= 1 && p.maximum_angle_rad > 0 &&
        p.maximum_angle_rad < Linalg::scalar_math_type::pi() && p.minimum_period_us > 0 &&
        p.maximum_period_us >= p.minimum_period_us && p.maximum_duration_us >= p.maximum_period_us &&
        p.target_interval_s / minimum + Scalar{0.5} < Scalar(capacity + 1);
    auto const valid = owner.valid_parameters();
    __ESBMC_assert(valid == parameters && same_owner(owner, old),
                   "Only configured integrated producers with a bounded schedule are admitted");
    // Compare with a direct scheduling request, including rejected schedules.
    auto candidate = old;
    auto const scheduled = candidate.schedule();
    auto const actual = owner.seed(time, source);
    auto const status = valid && time != 0 && old.endpoint() == 0 ? scheduled : Status::domain_error;
    __ESBMC_assert(actual == status && same_source(original, source),
                   "Only a first valid source and nonzero endpoint request scheduling");
    if (succeeded(actual))
    {
        candidate.m_source = original;
        candidate.m_endpoint = time;
        __ESBMC_assert(same_owner(owner, candidate), "Seed preserves the schedule and records the complete source");
    }
    else
    {
        __ESBMC_assert(same_owner(owner, old), "Seed failure leaves every field unchanged");
    }
    owner.reset();
    Owner const fresh{p};
    __ESBMC_assert(same_owner(owner, fresh) && fresh.samples() == 0 && fresh.endpoint() == 0 &&
                       fresh.m_group.sample.angular_period_us == 0 &&
                       fresh.m_group.sample.acceleration_period_us == 0 && fresh.mean_interval_s() == Scalar(0.005) &&
                       fresh.m_angle_travel == 0 && fresh.m_group.sample.accelerometer_clipping_available,
                   "Reset preserves configuration and restores empty intervals, clipping and mean");
}
#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
