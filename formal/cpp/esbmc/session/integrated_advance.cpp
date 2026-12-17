// SPDX-License-Identifier: BSD-3-Clause
#include "integrated_history.hpp"

namespace integrated_proof
{
using Increment = formal_eskf::IntegratedImu<Linalg>;
using State = Predictor::state_type;
using Settings = formal_eskf::configuration::Ins::Parameters<Linalg>;
using Limits = formal_eskf::AggregateLimits<Scalar>;
State before, reply;
Status result;
Increment received;
Settings parameters;
Limits limits;
unsigned calls;
} // namespace integrated_proof

namespace formal_eskf
{
template <>
Status predict_aggregate_nominal<contract_proof::Linalg>(integrated_proof::State const & state,
                                                         integrated_proof::Increment const & imu,
                                                         integrated_proof::Settings const & config,
                                                         integrated_proof::Limits const & domain,
                                                         integrated_proof::State & output)
{
    using namespace integrated_proof;
    ++calls;
    before = state;
    received = imu;
    parameters = config;
    limits = domain;
    output = reply;
    return result;
}
} // namespace formal_eskf

namespace integrated_proof
{
void advance(Predictor const & predictor, Sample & sample, Increment const & imu, State const & next, Status status)
{
    auto const old = sample;
    auto const p = predictor.m_parameters;
    reply = next;
    result = status;
    calls = 0;
    bool const ok = predictor.advance_integrated(sample, imu);
    __ESBMC_assert(
        calls == 1 && ok == (status == Status::success) && same_vector(before.p_n, old.p_n) &&
            same_vector(before.v_n, old.v_n) && same_vector(before.q_nb.coefficients(), old.q_nb.coefficients()) &&
            same_vector(before.b_a, predictor.m_accel_bias) && same_vector(before.b_g, predictor.m_gyro_bias),
        "Stage nominal prediction using the sample and both retained biases");
    __ESBMC_assert(same(parameters.gravity_n(0), 0) && same(parameters.gravity_n(1), 0) &&
                       same(parameters.gravity_n(2), p.gravity_m_s2) &&
                       same(parameters.minimum_quaternion_norm, p.minimum_quaternion_norm) &&
                       same(parameters.quaternion_squared_norm_tolerance, p.quaternion_squared_norm_tolerance) &&
                       same(parameters.dt_min, p.minimum_interval_s) && same(parameters.dt_max, p.maximum_interval_s) &&
                       same(limits.raw_angle_rad, p.aggregate_limits.raw_angle_rad) &&
                       same(limits.corrected_angle_rad, p.aggregate_limits.corrected_angle_rad),
                   "Forward down gravity, time domain, quaternion and aggregate bounds");
    __ESBMC_assert(same(received.angular_interval_s, imu.angular_interval_s) &&
                       same(received.acceleration_interval_s, imu.acceleration_interval_s) &&
                       same(received.elapsed_interval_s, imu.elapsed_interval_s) &&
                       same_vector(received.delta_velocity_b, imu.delta_velocity_b),
                   "Retain all three durations and the velocity increment");
    for (std::size_t i = 0; i < 3; ++i)
    {
        __ESBMC_assert(same(received.delta_angle_b(i),
                            imu.delta_angle_b(i) + predictor.m_angular_rate_correction(i) * imu.angular_interval_s),
                       "Apply feedback over the angular period on each axis");
    }
    auto expected = old;
    if (status == Status::success)
    {
        expected.q_nb = next.q_nb;
        expected.v_n = next.v_n;
        expected.p_n = next.p_n;
    }
    __ESBMC_assert(same_sample(sample, expected), "Publish only a successful nominal result and retain sample timing");
}
} // namespace integrated_proof

using namespace integrated_proof;

void verify_session_integrated_advance(Predictor predictor, Sample sample, Increment imu, State next, Status status)
{
    advance(predictor, sample, imu, next, status);
}
