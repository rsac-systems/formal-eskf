// SPDX-License-Identifier: BSD-3-Clause

#include "rebase_support.hpp"

namespace
{
using namespace output_rebase_proof;
Sample * transformed;
Sample expected;
Quaternion const * requested;
Quaternion original_q, normalized_q;
formal_eskf::Status normalization_status;
unsigned compositions;

void sample_frame()
{
    __ESBMC_assert(transformed->time_us == expected.time_us && transformed->start_time_us == expected.start_time_us &&
                       transformed->angular_period_us == expected.angular_period_us,
                   "Rebase sample preserves all metadata");
    __ESBMC_assert(same(transformed->q_nb.q0(), expected.q_nb.q0()),
                   "Rebase sample preserves metadata and every transformed coefficient: q0");
    __ESBMC_assert(same(transformed->q_nb.q1(), expected.q_nb.q1()),
                   "Rebase sample preserves metadata and every transformed coefficient: q1");
    __ESBMC_assert(same(transformed->q_nb.q2(), expected.q_nb.q2()),
                   "Rebase sample preserves metadata and every transformed coefficient: q2");
    __ESBMC_assert(same(transformed->q_nb.q3(), expected.q_nb.q3()),
                   "Rebase sample preserves metadata and every transformed coefficient: q3");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(same(transformed->p_n(axis), expected.p_n(axis)),
                       "Rebase sample preserves metadata and every transformed coefficient: position");
        __ESBMC_assert(same(transformed->v_n(axis), expected.v_n(axis)),
                       "Rebase sample preserves metadata and every transformed coefficient: velocity");
    }
}
} // namespace

namespace formal_eskf::so3
{
template <>
Status compose_normalized<output_proof::Backend>(UnitQuaternion<output_proof::Backend> const & left,
                                                 UnitQuaternion<output_proof::Backend> const & right, double minimum,
                                                 UnitQuaternion<output_proof::Backend> & result)
{
    __ESBMC_assert(compositions++ == 0 && &left == requested && &right == &result && &result == &transformed->q_nb &&
                       same_quaternion(right, original_q) && same(minimum, Scalar(profile::minimum_quaternion_norm)),
                   "Rebase sample normalizes the left-composed copied attitude with the configured threshold");
    sample_frame();
    if (normalization_status == Status::success)
    {
        result = normalized_q;
    }
    return normalization_status;
}
} // namespace formal_eskf::so3

#include <rebase_steps.hpp>

void check_output_rebase_sample(Sample sample, Quaternion q, Vector translation, Matrix axes, Quaternion normalized,
                                formal_eskf::Status status)
{
    auto const before = sample;
    auto const original_axes = axes;
    auto const original_translation = translation;
    auto const original_requested = q;
    transformed = &sample;
    requested = &q;
    original_q = sample.q_nb;
    normalized_q = normalized;
    normalization_status = status;
    compositions = 0;
    expected = sample;
    unsigned finite = 1;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        expected.p_n(axis) = dot(axes, axis, before.p_n) + translation(axis);
        expected.v_n(axis) = dot(axes, axis, before.v_n);
        finite &= std::isfinite(expected.p_n(axis));
        finite &= std::isfinite(expected.v_n(axis));
    }
    bool const actual =
        output_steps::rebase_sample(sample, q, axes, translation, Scalar(profile::minimum_quaternion_norm));
    __ESBMC_assert(
        actual == (finite && status == formal_eskf::Status::success) && compositions == unsigned(finite),
        "Rebase sample rejects non-finite coordinates before normalization and propagates normalization failure");
    if (actual)
    {
        expected.q_nb = normalized;
    }
    sample_frame();
    __ESBMC_assert(same_quaternion(q, original_requested) && same_matrix(axes, original_axes) &&
                       same_matrix(translation, original_translation),
                   "Rebase sample preserves every transform input");
}

#ifndef FORMAL_ESKF_TEST_NATIVE
void verify_output_rebase_sample(Sample sample, Quaternion q, Vector translation, Matrix axes, Quaternion normalized,
                                 formal_eskf::Status status)
{
    check_output_rebase_sample(sample, q, translation, axes, normalized, status);
}

int main() { return 0; }
#endif
