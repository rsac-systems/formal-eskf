// SPDX-License-Identifier: BSD-3-Clause

#include "aggregate_prediction.hpp"

namespace aggregate_proof
{
struct Replies
{
    Scalar raw, corrected;
    Status exponential, composition;
    Quaternion increment, endpoint;
    Vector3 rotated;
};

struct Calls
{
    unsigned norms, exponentials, compositions, rotations;
    Vector3 raw, corrected, angle, force;
    Quaternion left, right, attitude;
    Scalar exp_minimum, compose_minimum;
    Replies replies;
};

Calls calls;

Status duration_status(Scalar dt, Parameters const & p)
{
    if (!std::isfinite(dt))
    {
        return Status::non_finite_input;
    }
    return dt >= p.dt_min && dt <= p.dt_max ? Status::success : Status::out_of_range;
}

Status admission(State const & s, Input const & u, Parameters const & p)
{
    if (!(p.dt_min > 0 && p.dt_max >= p.dt_min && std::isfinite(p.dt_max)))
    {
        return Status::domain_error;
    }
    auto status = duration_status(u.angular_interval_s, p);
    if (status == Status::success)
    {
        status = duration_status(u.acceleration_interval_s, p);
    }
    if (status == Status::success)
    {
        status = duration_status(u.elapsed_interval_s, p);
    }
    if (status != Status::success)
    {
        return status;
    }
    if (!std::isfinite(p.minimum_quaternion_norm))
    {
        return Status::non_finite_input;
    }
    if (!(p.minimum_quaternion_norm > 0 && p.minimum_quaternion_norm <= 1))
    {
        return Status::domain_error;
    }
    auto const tolerance = p.quaternion_squared_norm_tolerance;
    if (!std::isfinite(tolerance))
    {
        return Status::non_finite_input;
    }
    if (!(tolerance > 0 && tolerance < 1))
    {
        return Status::domain_error;
    }
    auto const q = s.q_nb.coefficients();
    if (!finite_vector(q))
    {
        return Status::non_finite_input;
    }
    auto const residual = ordered_squared_norm(q) - Scalar{1};
    if (!std::isfinite(residual))
    {
        return Status::non_finite_result;
    }
    if (residual < -tolerance || residual > tolerance)
    {
        return Status::invalid_quaternion_norm;
    }
    return finite_vector(s.p_n) && finite_vector(s.v_n) && finite_vector(s.b_a) && finite_vector(s.b_g) &&
                   finite_vector(u.delta_angle_b) && finite_vector(u.delta_velocity_b) && finite_vector(p.gravity_n)
               ? Status::success
               : Status::non_finite_input;
}
} // namespace aggregate_proof

namespace formal_eskf::linalg
{
using namespace aggregate_proof;

template <> Scalar norm<Linalg, 3>(Vector3 const & v)
{
    if (calls.norms++ == 0)
    {
        calls.raw = v;
        return calls.replies.raw;
    }
    calls.corrected = v;
    return calls.replies.corrected;
}
} // namespace formal_eskf::linalg

namespace formal_eskf::so3
{
using namespace aggregate_proof;

template <> Status exp<Linalg>(Vector3 const & v, Scalar minimum, Quaternion & q)
{
    ++calls.exponentials;
    calls.angle = v;
    calls.exp_minimum = minimum;
    if (succeeded(calls.replies.exponential))
    {
        q = calls.replies.increment;
    }
    return calls.replies.exponential;
}

template <>
Status compose_normalized<Linalg>(Quaternion const & a, Quaternion const & b, Scalar minimum, Quaternion & q)
{
    ++calls.compositions;
    calls.left = a;
    calls.right = b;
    calls.compose_minimum = minimum;
    if (succeeded(calls.replies.composition))
    {
        q = calls.replies.endpoint;
    }
    return calls.replies.composition;
}

template <> Vector3 rotate<Linalg>(Quaternion const & q, Vector3 const & v)
{
    ++calls.rotations;
    calls.attitude = q;
    calls.force = v;
    return calls.replies.rotated;
}
} // namespace formal_eskf::so3

using namespace aggregate_proof;

void verify_aggregate_nominal(State state, Input input, Parameters parameters, Limits limits, Replies replies,
                              State output, bool in_place)
{
    auto const prior = state;
    auto const u = input;
    auto const p = parameters;
    auto const bounds = limits;
    auto const old = in_place ? state : output;
    calls = {};
    calls.replies = replies;
    auto & target = in_place ? state : output;
    auto const actual = formal_eskf::predict_aggregate_nominal(state, input, parameters, limits, target);
    auto expected = admission(prior, u, p);
    auto const pi = Linalg::scalar_math_type::pi();
    if (succeeded(expected) && !(bounds.raw_angle_rad > 0 && bounds.raw_angle_rad < pi &&
                                 bounds.corrected_angle_rad > 0 && bounds.corrected_angle_rad < pi))
    {
        expected = Status::domain_error;
    }
    unsigned norms = 0;
    if (succeeded(expected))
    {
        ++norms;
        __ESBMC_assert(same_vector(calls.raw, u.delta_angle_b), "Raw increment is checked before bias subtraction");
        if (!std::isfinite(replies.raw))
        {
            expected = Status::non_finite_result;
        }
        else if (replies.raw > bounds.raw_angle_rad)
        {
            expected = Status::out_of_range;
        }
    }
    Vector3 rotation, force;
    for (unsigned i = 0; i < 3; ++i)
    {
        rotation(i) = u.delta_angle_b(i) - prior.b_g(i) * u.angular_interval_s;
        force(i) = u.delta_velocity_b(i) - prior.b_a(i) * u.acceleration_interval_s;
    }
    if (succeeded(expected))
    {
        ++norms;
        __ESBMC_assert(same_vector(calls.corrected, rotation), "Gyro bias uses the angular interval");
        if (!finite_vector(rotation) || !std::isfinite(replies.corrected))
        {
            expected = Status::non_finite_result;
        }
        else if (replies.corrected > bounds.corrected_angle_rad)
        {
            expected = Status::out_of_range;
        }
    }
    __ESBMC_assert(calls.norms == norms && calls.exponentials == unsigned(succeeded(expected)),
                   "Domain failures stop before Exp");
    if (succeeded(expected))
    {
        __ESBMC_assert(same_vector(calls.angle, rotation) && same(calls.exp_minimum, p.minimum_quaternion_norm),
                       "Exp receives the admitted corrected angle");
        expected = replies.exponential;
    }
    if (succeeded(expected) && !finite_vector(force))
    {
        expected = Status::non_finite_result;
    }
    __ESBMC_assert(calls.compositions == unsigned(succeeded(expected)), "Only a finite increment reaches composition");
    if (succeeded(expected))
    {
        __ESBMC_assert(same_vector(calls.left.coefficients(), prior.q_nb.coefficients()) &&
                           same_vector(calls.right.coefficients(), replies.increment.coefficients()) &&
                           same(calls.compose_minimum, p.minimum_quaternion_norm),
                       "Right composition uses prior attitude and Exp result");
        expected = replies.composition == Status::non_finite_input ? Status::non_finite_result : replies.composition;
    }
    __ESBMC_assert(calls.rotations == unsigned(succeeded(expected)), "One rotation after successful composition");
    auto candidate = prior;
    if (succeeded(expected))
    {
        __ESBMC_assert(same_vector(calls.attitude.coefficients(), replies.endpoint.coefficients()) &&
                           same_vector(calls.force, force),
                       "Velocity uses endpoint attitude and accelerometer bias duration");
        candidate.q_nb = replies.endpoint;
        for (unsigned i = 0; i < 3; ++i)
        {
            auto const dv = replies.rotated(i) + p.gravity_n(i) * u.acceleration_interval_s;
            candidate.v_n(i) = prior.v_n(i) + dv;
            candidate.p_n(i) =
                prior.p_n(i) + (prior.v_n(i) + candidate.v_n(i)) * (Scalar{0.5} * u.acceleration_interval_s);
            if (!std::isfinite(dv))
            {
                expected = Status::non_finite_result;
            }
        }
        if (!finite_vector(candidate.v_n) || !finite_vector(candidate.p_n))
        {
            expected = Status::non_finite_result;
        }
    }
    __ESBMC_assert(actual == expected, "Aggregate admission, angle and nominal failure precedence");
    __ESBMC_assert(same_state(target, succeeded(expected) ? candidate : old) && (in_place || same_state(state, prior)),
                   "Trapezoidal position, endpoint velocity and unchanged biases publish together or not at all");
    __ESBMC_assert(same_input(input, u) && same_parameters(parameters, p) &&
                       same(limits.raw_angle_rad, bounds.raw_angle_rad) &&
                       same(limits.corrected_angle_rad, bounds.corrected_angle_rad),
                   "Nominal propagation preserves input, parameters and limits");
}
#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
