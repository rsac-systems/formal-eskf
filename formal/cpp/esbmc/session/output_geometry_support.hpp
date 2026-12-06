// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "geographic_frame.hpp"
#include "reset_report_support.hpp"

namespace output_geometry_proof
{
using namespace geographic_frame_proof;
using Vector = Session::vector3_type;
using Matrix = Session::matrix3_type;
using Quaternion = Session::quaternion_type;
using Body = Session::BodyOutput;

struct Arguments
{
    Vector position, velocity, angular_rate;
    Quaternion attitude;
};

struct Replies
{
    Vector position_offset, velocity_offset;
    Quaternion rotation, normalized;
    Status rotation_status, normalization_status;
};

Session const * owner;
Arguments const * arguments;
Replies const * replies;
Matrix requested_rotation;
Vector original_imu_offset;
double original_minimum_norm;
unsigned rotations, frame_rotations, normalizations;

Vector cross(Vector const & a, Vector const & b)
{
    return Vector::from_row_major({a(1) * b(2) - a(2) * b(1), a(2) * b(0) - a(0) * b(2), a(0) * b(1) - a(1) * b(0)});
}

Vector product(Matrix const & matrix, Vector const & input)
{
    Vector result;
    for (unsigned row = 0; row < 3; ++row)
    {
        double value = 0.;
        for (unsigned column = 0; column < 3; ++column)
        {
            value += matrix(row, column) * input(column);
        }
        result(row) = value;
    }
    return result;
}

// ESBMC treats a function named finite as a C scalar intrinsic even
// for a user-defined matrix overload. Keep this oracle body visible.
template <typename MatrixType> bool finite_coefficients(MatrixType const & value)
{
    bool result = true;
    for (unsigned row = 0; row < MatrixType::row_count; ++row)
    {
        for (unsigned column = 0; column < MatrixType::column_count; ++column)
        {
            result &= std::isfinite(value(row, column));
        }
    }
    return result;
}

bool same_arguments(Arguments const & a, Arguments const & b)
{
    return same_matrix(a.position, b.position) && same_matrix(a.velocity, b.velocity) &&
           same_matrix(a.angular_rate, b.angular_rate) &&
           same_matrix(a.attitude.coefficients(), b.attitude.coefficients());
}

bool same_configuration(Session const & session)
{
    return same_matrix(session.m_sensor_positions.imu_b, original_imu_offset) &&
           geographic_frame_proof::same(session.m_parameters.minimum_quaternion_norm, original_minimum_norm);
}

void initialize(Session const & session, Arguments const & input, Replies const & outcomes)
{
    owner = &session;
    original_imu_offset = session.m_sensor_positions.imu_b;
    original_minimum_norm = session.m_parameters.minimum_quaternion_norm;
    arguments = &input;
    replies = &outcomes;
    rotations = frame_rotations = normalizations = 0;
}
} // namespace output_geometry_proof

namespace formal_eskf::so3
{
template <>
output_geometry_proof::Vector rotate<session_proof::Backend>(UnitQuaternion<session_proof::Backend> const & attitude,
                                                             output_geometry_proof::Vector const & input)
{
    using namespace output_geometry_proof;
    auto const expected = rotations == 0 ? original_imu_offset
                                         : output_geometry_proof::cross(arguments->angular_rate, original_imu_offset);
    __ESBMC_assert(rotations < 2 && frame_rotations == 0 && normalizations == 0 &&
                       same_matrix(attitude.coefficients(), arguments->attitude.coefficients()) &&
                       same_matrix(input, expected),
                   "Body geometry rotates both physical lever arms with the supplied attitude and angular rate");
    return rotations++ == 0 ? replies->position_offset : replies->velocity_offset;
}

template <>
Status normalize<session_proof::Backend>(UnitQuaternion<session_proof::Backend> const & input, double minimum,
                                         UnitQuaternion<session_proof::Backend> & output)
{
    using namespace output_geometry_proof;
    __ESBMC_assert(rotations == 2 && frame_rotations == 1 && normalizations++ == 0 &&
                       replies->rotation_status == Status::success &&
                       same_matrix(input.coefficients(), (replies->rotation * arguments->attitude).coefficients()) &&
                       geographic_frame_proof::same(minimum, original_minimum_norm),
                   "Body geometry composes working-to-output rotation before normalization with the configured norm");
    // The caller returns this scratch field even on failure. Preserve arbitrary
    // producer writes instead of inferring a stronger normalization contract.
    output = replies->normalized;
    return replies->normalization_status;
}
} // namespace formal_eskf::so3

namespace formal_eskf::runtime
{
template <>
Status frame_rotation<session_proof::Backend>(output_geometry_proof::Matrix const & input,
                                              output_geometry_proof::Quaternion & output)
{
    using namespace output_geometry_proof;
    __ESBMC_assert(rotations == 2 && frame_rotations++ == 0 && normalizations == 0 &&
                       same_matrix(input, requested_rotation),
                   "Body geometry converts the admitted destination axes exactly once");
    output = replies->rotation;
    return replies->rotation_status;
}
} // namespace formal_eskf::runtime
