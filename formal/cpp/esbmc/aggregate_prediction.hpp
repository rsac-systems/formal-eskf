// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "contracts.hpp"
#include <initializer_list>
#include <formal_eskf/eskf/aggregate_prediction.hpp>

namespace aggregate_proof
{
using namespace contract_proof;
using Ins = formal_eskf::configuration::Ins;
using State = Ins::NominalState<Linalg>;
using Parameters = Ins::Parameters<Linalg>;
using Input = formal_eskf::IntegratedImu<Linalg>;
using Limits = formal_eskf::AggregateLimits<Scalar>;

bool same_state(State const & a, State const & b)
{
    return same_vector(a.p_n, b.p_n) && same_vector(a.v_n, b.v_n) &&
           same_vector(a.q_nb.coefficients(), b.q_nb.coefficients()) && same_vector(a.b_a, b.b_a) &&
           same_vector(a.b_g, b.b_g);
}

bool same_input(Input const & a, Input const & b)
{
    return same_vector(a.delta_angle_b, b.delta_angle_b) && same_vector(a.delta_velocity_b, b.delta_velocity_b) &&
           same(a.angular_interval_s, b.angular_interval_s) &&
           same(a.acceleration_interval_s, b.acceleration_interval_s) &&
           same(a.elapsed_interval_s, b.elapsed_interval_s);
}

bool same_parameters(Parameters const & a, Parameters const & b)
{
    auto const & x = a.process_noise;
    auto const & y = b.process_noise;
    return same_vector(a.gravity_n, b.gravity_n) && same(a.dt_min, b.dt_min) && same(a.dt_max, b.dt_max) &&
           same(a.minimum_quaternion_norm, b.minimum_quaternion_norm) &&
           same(a.quaternion_squared_norm_tolerance, b.quaternion_squared_norm_tolerance) &&
           same_vector(x.specific_force_variance, y.specific_force_variance) &&
           same_vector(x.angular_rate_variance, y.angular_rate_variance) &&
           same_vector(x.accelerometer_bias_random_walk_variance_density,
                       y.accelerometer_bias_random_walk_variance_density) &&
           same_vector(x.gyroscope_bias_random_walk_variance_density, y.gyroscope_bias_random_walk_variance_density);
}
} // namespace aggregate_proof
