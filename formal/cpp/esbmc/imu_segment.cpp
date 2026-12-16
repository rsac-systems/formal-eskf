// SPDX-License-Identifier: BSD-3-Clause
#include "imu_accumulation.hpp"

namespace accumulation_proof
{
using Matrix3 = formal_eskf::linalg::Matrix<Linalg, 3, 3>;

struct Replies
{
    Scalar norm;
    Status exp_status, compose_status;
    Quaternion increment, rotation;
    Matrix3 basis;
};

struct Calls
{
    Replies const * replies;
    Owner const * owner;
    Vector3 const * angle;
    unsigned norms, exponentials, compositions, rotations;
};

Calls segment;
} // namespace accumulation_proof

namespace formal_eskf::linalg
{
using namespace accumulation_proof;

template <> Scalar norm<Linalg, 3>(Vector3 const & v)
{
    ++segment.norms;
    __ESBMC_assert(same_vector(v, *segment.angle), "Travel counts the current angular increment");
    return segment.replies->norm;
}
} // namespace formal_eskf::linalg

namespace formal_eskf::so3
{
using namespace accumulation_proof;

template <> Status exp<Linalg>(Vector3 const & v, Scalar minimum, Quaternion & q)
{
    ++segment.exponentials;
    __ESBMC_assert(same_vector(v, *segment.angle) && same(minimum, segment.owner->m_parameters.minimum_quaternion_norm),
                   "Exp uses this segment and the configured norm threshold");
    if (succeeded(segment.replies->exp_status))
    {
        q = segment.replies->increment;
    }
    return segment.replies->exp_status;
}

template <>
Status compose_normalized<Linalg>(Quaternion const & a, Quaternion const & b, Scalar minimum, Quaternion & q)
{
    ++segment.compositions;
    __ESBMC_assert(same_vector(a.coefficients(), segment.owner->m_rotation.coefficients()) &&
                       same_vector(b.coefficients(), segment.replies->increment.coefficients()) &&
                       same(minimum, segment.owner->m_parameters.minimum_quaternion_norm),
                   "The prior rotation acts on the left");
    if (succeeded(segment.replies->compose_status))
    {
        q = segment.replies->rotation;
    }
    return segment.replies->compose_status;
}

template <> Matrix3 to_rotation_matrix<Linalg>(Quaternion const & q)
{
    ++segment.rotations;
    __ESBMC_assert(same_vector(q.coefficients(), segment.replies->increment.coefficients()),
                   "Velocity is transported by the segment rotation");
    return segment.replies->basis;
}
} // namespace formal_eskf::so3

using namespace accumulation_proof;

void verify_imu_segment(Owner owner, Vector3 angle, Vector3 velocity, std::uint32_t gyro, std::uint32_t accel,
                        Replies replies)
{
    auto const prior = owner;
    auto expected = prior;
    auto const a = angle;
    auto const v = velocity;
    auto const & sample = prior.m_group.sample;
    auto const limit = prior.m_parameters.maximum_duration_us;
    __ESBMC_assume(sample.angular_period_us <= limit && sample.acceleration_period_us <= limit);
    segment = {&replies, &prior, &a, 0, 0, 0, 0};
    auto const actual = owner.accumulate(angle, velocity, gyro, accel);
    auto const ticks_a = std::uint64_t(sample.angular_period_us) + gyro;
    auto const ticks_v = std::uint64_t(sample.acceleration_period_us) + accel;
    auto const travel = prior.m_angle_travel + replies.norm;
    bool const fits = ticks_a <= limit && ticks_v <= limit;
    Status status = Status::success;
    if (!fits)
    {
        status = Status::out_of_range;
    }
    else if (!finite_vector(a) || !finite_vector(v) || !std::isfinite(travel))
    {
        status = Status::non_finite_result;
    }
    else if (travel > prior.m_parameters.maximum_angle_rad)
    {
        status = Status::out_of_range;
    }
    __ESBMC_assert(segment.norms == unsigned(fits) && segment.exponentials == unsigned(succeeded(status)),
                   "Independent integer duration bounds and unwrapped travel gate expensive operations");
    if (succeeded(status))
    {
        status = replies.exp_status;
    }
    __ESBMC_assert(segment.compositions == unsigned(succeeded(status)), "Composition requires Exp success");
    if (succeeded(status))
    {
        status = replies.compose_status;
    }
    __ESBMC_assert(segment.rotations == unsigned(succeeded(status)), "Only a committed rotation transports velocity");
    if (succeeded(status))
    {
        Vector3 transported;
        for (unsigned i = 0; i < 3; ++i)
        {
            Scalar previous = 0, increment = 0;
            for (unsigned j = 0; j < 3; ++j)
            {
                previous += replies.basis(j, i) * sample.delta_velocity_b(j);
                increment += replies.basis(j, i) * v(j);
            }
            transported(i) = previous + (v(i) + increment) * Scalar{0.5};
        }
        if (!finite_vector(transported))
        {
            status = Status::non_finite_result;
        }
        else
        {
            expected.m_group.sample.delta_velocity_b = transported;
            expected.m_group.sample.angular_period_us = static_cast<std::uint32_t>(ticks_a);
            expected.m_group.sample.acceleration_period_us = static_cast<std::uint32_t>(ticks_v);
            expected.m_rotation = replies.rotation;
            expected.m_angle_travel = travel;
        }
    }
    __ESBMC_assert(actual == status && same_owner(owner, expected),
                   "IMU transport, two duration sums and travel commit only together");
    __ESBMC_assert(same_vector(angle, a) && same_vector(velocity, v), "IMU transport preserves both input vectors");
}
#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
