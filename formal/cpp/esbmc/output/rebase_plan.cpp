// SPDX-License-Identifier: BSD-3-Clause

#define FORMAL_ESKF_PROOF_FRAME_FIRST 0
#define FORMAL_ESKF_PROOF_FRAME_END 0
#include "rebase_frame.hpp"

namespace
{
using namespace output_rebase_proof;
Matrix returned_axes;
Quaternion const * requested_quaternion;
unsigned rotations;
} // namespace

namespace formal_eskf::so3
{
template <>
output_rebase_proof::Matrix
to_rotation_matrix<output_proof::Backend>(UnitQuaternion<output_proof::Backend> const & quaternion)
{
    __ESBMC_assert(rotations++ == 0 && &quaternion == requested_quaternion,
                   "Output rebase derives one rotation from the complete requested quaternion");
    return returned_axes;
}
} // namespace formal_eskf::so3

#include <rebase_steps.hpp>

void check_output_rebase_plan(Output & object, Quaternion q, Vector translation, Matrix rotation, Matrix output,
                              std::size_t index)
{
    bind_parameters(object);
    owner = &object;
    metadata(object);
    capture();
    capture_rebase_frame();
    auto const original_q = q;
    auto const original_translation = translation;
    auto const original_output = output;
    auto const original_index = index;
    requested_quaternion = &q;
    returned_axes = rotation;
    rotations = 0;

    auto const coefficients = q.coefficients();
    Scalar norm{0};
    for (unsigned i = 0; i < 4; ++i)
    {
        norm += coefficients(i) * coefficients(i);
    }
    Scalar const residual = norm - Scalar{1};
    Scalar const tolerance = Scalar(profile::quaternion_squared_norm_tolerance);
    bool admitted =
        integers[field::time] != 0 && fault == Output::Fault::none && residual >= -tolerance && residual <= tolerance;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        admitted = std::isfinite(translation(axis)) & admitted;
    }
    rebase_prepared = false;
    bool finite = true;
    if (admitted)
    {
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            rebase_values[10 + axis] = object.m_error.attitude_b(axis);
            rebase_values[13 + axis] = dot(rotation, axis, object.m_error.velocity_n);
            rebase_values[16 + axis] = dot(rotation, axis, object.m_error.position_n);
            rebase_values[19 + axis] = dot(rotation, axis, object.m_velocity_error_sum);
            rebase_values[22 + axis] = dot(rotation, axis, object.m_position_error_sum);
            finite &= std::isfinite(rebase_values[13 + axis]);
            finite &= std::isfinite(rebase_values[16 + axis]);
            finite &= std::isfinite(rebase_values[19 + axis]);
            finite &= std::isfinite(rebase_values[22 + axis]);
        }
    }

    bool const actual = output_steps::rebase_plan(object, q, translation, output, index);
    __ESBMC_assert(actual == (admitted && finite) && rotations == unsigned(admitted) &&
                       index == (actual ? integers[field::oldest] : original_index),
                   "Output rebase plans every history record only after admission and finite rotated tracking state");
    __ESBMC_assert(admitted ? same_matrix(output, rotation) : same_matrix(output, original_output),
                   "Output rebase exports the rotation only after admission");
    __ESBMC_assert(same_quaternion(q, original_q) && same_matrix(translation, original_translation),
                   "Output rebase planning preserves both requested transform operands");
    check();
    check_rebase_frame();
    check_parameters(object);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
void verify_output_rebase_plan(Output object, Quaternion q, Vector translation, Matrix rotation, Matrix output,
                               std::size_t index)
{
    check_output_rebase_plan(object, q, translation, rotation, output, index);
}

int main() { return 0; }
#endif
