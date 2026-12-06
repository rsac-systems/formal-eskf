// SPDX-License-Identifier: BSD-3-Clause

#define FORMAL_ESKF_PROOF_FRAME_FIRST 0
#define FORMAL_ESKF_PROOF_FRAME_END 0
#include "rebase_frame.hpp"

namespace
{
using namespace output_rebase_proof;
Sample * transformed_sample;
Sample original_sample, returned_sample;
Quaternion const * requested_quaternion;
Vector const * requested_translation;
Matrix const * requested_axes;
bool returned_success;
unsigned transformations;
} // namespace

namespace formal_eskf::runtime
{
template <>
bool OutputPredictor<output_proof::Backend, 64>::rebase_sample(Sample & sample, quaternion_type const & q,
                                                               linalg::Matrix<output_proof::Backend, 3, 3> const & axes,
                                                               vector3_type const & translation) const
{
    __ESBMC_assert(this == owner && transformations++ == 0 && &sample == transformed_sample &&
                       &q == requested_quaternion && &axes == requested_axes && &translation == requested_translation &&
                       same_sample(sample, original_sample) &&
                       same(Scalar(m_parameters.minimum_quaternion_norm), Scalar(profile::minimum_quaternion_norm)),
                   "Output rebase transforms exactly the copied record with the requested operands and threshold");
    check();
    check_rebase_frame();
    // The separately checked sample producer always writes position/velocity,
    // preserves metadata and only changes attitude after successful normalization.
    // Arbitrary replies overapproximate its arithmetic, including non-finite failure.
    sample.p_n = returned_sample.p_n;
    sample.v_n = returned_sample.v_n;
    if (returned_success)
    {
        sample.q_nb = returned_sample.q_nb;
    }
    return returned_success;
}
} // namespace formal_eskf::runtime

#include <rebase_steps.hpp>

void check_output_rebase_transform(Output & object, Quaternion q, Vector translation, Matrix axes, Sample reply,
                                   bool success)
{
    bind_parameters(object);
    owner = &object;
    metadata(object);
    constexpr bool finish = FORMAL_ESKF_PROOF_REBASE_FINISH != 0;
    constexpr std::size_t slot = FORMAL_ESKF_PROOF_SLOT;
    static_assert(slot < 64);
    if constexpr (!finish)
    {
        __ESBMC_assume(slot < object.m_history.m_length);
    }
    capture();
    capture_rebase_frame();
    auto const original_q = q;
    auto const original_translation = translation;
    auto const original_axes = axes;
    requested_quaternion = &q;
    requested_translation = &translation;
    requested_axes = &axes;
    returned_sample = reply;
    returned_success = success;
    transformations = 0;
    bool const transforms = !finish || object.m_history.m_count == 0;
    Sample expected;
    if constexpr (finish)
    {
        expected = object.m_current;
        transformed_sample = &object.m_rebase.current;
    }
    else
    {
        expected = object.m_history.m_samples[slot];
        transformed_sample = &object.m_staged[slot];
    }
    original_sample = expected;
    if (transforms)
    {
        if constexpr (finish)
        {
            expect_rebase_current(expected);
        }
        else
        {
            expect_staged(slot, expected);
        }
    }
    auto index = slot;
    bool actual;
    if constexpr (finish)
    {
        actual = output_steps::rebase_finish(object, q, axes, translation);
    }
    else
    {
        actual = output_steps::rebase_step(object, index, q, axes, translation);
    }
    bool const succeeds = !transforms || success;
    __ESBMC_assert(actual == succeeds && transformations == unsigned(transforms),
                   "Output rebase propagates the sample producer result without skipping or duplicating a transform");
    if constexpr (finish)
    {
        rebase_prepared = succeeds || rebase_prepared;
    }
    else
    {
        __ESBMC_assert(index == (succeeds ? (slot + 1 == integers[field::length] ? 0 : slot + 1) : slot),
                       "Output rebase advances the physical cursor only after a successful complete sample transform");
    }
    if (transforms)
    {
        expected.p_n = reply.p_n;
        expected.v_n = reply.v_n;
        if (success)
        {
            expected.q_nb = reply.q_nb;
        }
        if constexpr (finish)
        {
            expect_rebase_current(expected);
        }
        else
        {
            expect_staged(slot, expected);
        }
    }
    check();
    check_rebase_frame();
    __ESBMC_assert(same_quaternion(q, original_q) && same_matrix(axes, original_axes) &&
                       same_matrix(translation, original_translation),
                   "Output rebase preserves every external transform operand on success and failure");
    check_parameters(object);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
void verify_output_rebase_transform(Output object, Quaternion q, Vector translation, Matrix axes, Sample reply,
                                    bool success)
{
    check_output_rebase_transform(object, q, translation, axes, reply, success);
}

int main() { return 0; }
#endif
