// SPDX-License-Identifier: BSD-3-Clause

// Native traversal controls with actual StandardMath roots. The isolated support
// overlay changes only the proof backend binding; production bodies are intact.
#define private public
#include "../../formal/cpp/esbmc/contracts.hpp"
#undef private
#include <array>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace native_reset_math
{
using Scalar = contract_proof::Scalar;

struct Math : formal_eskf::scalar::StandardMath<Scalar>
{
    inline static std::array<Scalar, 64> arguments{};
    inline static unsigned calls = 0;

    static Scalar sqrt(Scalar value)
    {
        __ESBMC_assert(calls < arguments.size(), "Native reset calls at most one root per active record");
        arguments[calls++] = value;
        return formal_eskf::scalar::StandardMath<Scalar>::sqrt(value);
    }
};
} // namespace native_reset_math

#include "output_correspondence.hpp"
#include <source_steps.hpp>

void __ESBMC_assert(bool condition, char const * message)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", message);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible reset correspondence witness"); }

float nondet_float() { std::abort(); }

namespace imu_proof
{
unsigned char nondet_index() { std::abort(); }
} // namespace imu_proof

namespace
{
using namespace output_proof;
using namespace output_correspondence;
using Math = native_reset_math::Math;

bool composed_reset(Output & object, Quaternion const & rotation, Vector const & velocity, Vector const & position)
{
    output_steps::ResetPlan plan{};
    if (!output_steps::reset_plan(object, rotation, velocity, position, plan))
    {
        return false;
    }
    for (std::size_t record = 0; record < plan.count; ++record)
    {
        if (!output_steps::transform(object, plan.index, plan.seed_only, plan.identity, rotation, velocity, position))
        {
            return false;
        }
    }
    return output_steps::reset_finish(object, plan.seed_only);
}

// The production reset and the source fragments share reset_sample. Check the
// required transform independently so a defect in that producer cannot make both
// correspondence paths agree on the same wrong result. Quaternion leaves have
// separate symbolic producer proofs; this oracle checks their order and wiring.
void check_transform(Sample const & before, Sample const & after, Quaternion const & rotation, Vector const & velocity,
                     Vector const & position)
{
    __ESBMC_assert(after.time_us == before.time_us && after.start_time_us == before.start_time_us &&
                       after.angular_period_us == before.angular_period_us,
                   "Output reset preserves every transformed sample epoch");
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(same(after.v_n(axis), before.v_n(axis) + velocity(axis)),
                       "Output reset applies the declared additive NED velocity delta");
        __ESBMC_assert(same(after.p_n(axis), before.p_n(axis) + position(axis)),
                       "Output reset applies the declared additive NED position delta");
        __ESBMC_assert(std::isfinite(after.v_n(axis)) && std::isfinite(after.p_n(axis)),
                       "Successful reset publishes finite translations");
    }

    auto expected = before.q_nb;
    bool const identity = rotation.q0() == Scalar{1} && rotation.q1() == Scalar{0} && rotation.q2() == Scalar{0} &&
                          rotation.q3() == Scalar{0};
    if (!identity)
    {
        // Actual call traces were already compared. This independent leaf call
        // has its own observer interval, including when the history is full.
        Math::calls = 0;
        auto const left_product = rotation * before.q_nb;
        auto const status = Quaternion::from_coefficients(left_product.coefficients(),
                                                          Scalar(profile::minimum_quaternion_norm), expected);
        __ESBMC_assert(status == formal_eskf::Status::success,
                       "Successful reset has a normalizable declared left product");
    }
    for (std::size_t coefficient = 0; coefficient < 4; ++coefficient)
    {
        __ESBMC_assert(same(after.q_nb.coefficients()(coefficient), expected.coefficients()(coefficient)),
                       "Output reset follows the declared left quaternion transform");
    }
}

void witness(Output & input, Quaternion const & rotation, Vector const & velocity, Vector const & position)
{
    Output original{profile::output_parameters}, composed{profile::output_parameters};
    copy_fixture(input, original);
    copy_fixture(input, composed);
    auto const old_rotation = rotation;
    auto const old_velocity = velocity, old_position = position;
    Math::calls = 0;
    bool const expected = original.apply_reset(rotation, velocity, position);
    auto const expected_calls = Math::calls;
    auto const arguments = Math::arguments;
    Math::calls = 0;
    bool const actual = composed_reset(composed, rotation, velocity, position);
    __ESBMC_assert(actual == expected && Math::calls == expected_calls,
                   "Composed reset retains actual status and complete normalization call count");
    for (unsigned call = 0; call < expected_calls; ++call)
    {
        __ESBMC_assert(same(Math::arguments[call], arguments[call]),
                       "Composed reset preserves normalization order and every argument");
    }
    compare(original, composed);
    if (actual)
    {
        if (input.m_history.entries() == 0)
        {
            check_transform(input.m_current, composed.m_current, rotation, velocity, position);
        }
        else
        {
            // Nonempty publication uses the transformed newest record. Some
            // failure witnesses deliberately corrupt history without its view.
            auto const newest =
                (input.m_history.get_oldest_index() + input.m_history.entries() - 1) % input.m_history.get_length();
            __ESBMC_assert(output_boundary::same_sample(composed.m_current, composed.m_history.m_samples[newest]),
                           "Successful reset publishes the newest transformed record");
        }
        for (std::size_t rank = 0; rank < input.m_history.entries(); ++rank)
        {
            auto const index = (input.m_history.get_oldest_index() + rank) % input.m_history.get_length();
            check_transform(input.m_history.m_samples[index], composed.m_history.m_samples[index], rotation, velocity,
                            position);
        }
    }
    if (!actual)
    {
        __ESBMC_assert(output_boundary::same_sample(input.m_current, composed.m_current),
                       "Failed reset preserves the visible current output");
        for (std::size_t slot = 0; slot < 64; ++slot)
        {
            __ESBMC_assert(
                output_boundary::same_sample(input.m_history.m_samples[slot], composed.m_history.m_samples[slot]),
                "Failed reset preserves every visible history slot");
        }
    }
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(same(velocity(axis), old_velocity(axis)) && same(position(axis), old_position(axis)),
                       "Reset traversal preserves independent translation inputs");
    }
    for (std::size_t coefficient = 0; coefficient < 4; ++coefficient)
    {
        __ESBMC_assert(same(rotation.coefficients()(coefficient), old_rotation.coefficients()(coefficient)),
                       "Reset traversal preserves its independent rotation input");
    }
}
} // namespace

int main()
{
    Vector velocity, position;
    velocity(0) = Scalar{0.125};
    position(1) = Scalar{-0.25};
    Quaternion identity;
    Quaternion signed_identity;
    signed_identity.m_q2 = -Scalar{0};
    Quaternion half_turn;
    half_turn.m_q0 = Scalar{0};
    half_turn.m_q2 = Scalar{1};
    Quaternion negative_identity;
    negative_identity.m_q0 = Scalar{-1};
    Scalar const nan = std::numeric_limits<Scalar>::quiet_NaN();
    Scalar const infinity = std::numeric_limits<Scalar>::infinity();
    Scalar const maximum = std::numeric_limits<Scalar>::max();

    for (auto length : {std::size_t{2}, std::size_t{8}, std::size_t{64}})
    {
        for (std::size_t oldest = 0; oldest < length; ++oldest)
        {
            for (auto count : {std::size_t{0}, std::size_t{1}, length - 1, length})
            {
                Output base{profile::output_parameters};
                initialize(base, length, count, oldest);
                if (count == 0)
                {
                    // Seed-only reset must read current, never an inactive slot.
                    base.m_current.time_us = 100000;
                    base.m_current.q_nb.m_q3 = Scalar{0.0625};
                    base.m_current.v_n(0) += Scalar{3};
                    base.m_current.p_n(1) -= Scalar{2};
                }
                for (auto const & rotation : {identity, signed_identity, half_turn, negative_identity})
                {
                    witness(base, rotation, velocity, position);
                    // Corrupt each active record, including seed-only. Identity
                    // reset intentionally skips quaternion normalization.
                    auto const records = count == 0 ? std::size_t{1} : count;
                    for (std::size_t rank = 0; rank < records; ++rank)
                    {
                        for (Scalar invalid : {nan, infinity, maximum})
                        {
                            Output object{profile::output_parameters};
                            copy_fixture(base, object);
                            auto & sample =
                                count == 0 ? object.m_current : object.m_history.m_samples[(oldest + rank) % length];
                            sample.q_nb.m_q0 = invalid;
                            witness(object, rotation, velocity, position);
                        }
                        Output object{profile::output_parameters};
                        copy_fixture(base, object);
                        auto & sample =
                            count == 0 ? object.m_current : object.m_history.m_samples[(oldest + rank) % length];
                        sample.v_n(0) = maximum;
                        auto overflow = velocity;
                        overflow(0) = maximum;
                        witness(object, rotation, overflow, position);
                    }
                }

                auto invalid_rotation = identity;
                invalid_rotation.m_q2 = nan;
                witness(base, invalid_rotation, velocity, position);
                auto invalid_delta = velocity;
                invalid_delta(1) = infinity;
                witness(base, half_turn, invalid_delta, position);
                witness(base, half_turn, velocity, invalid_delta);
                Output invalid_owner{profile::output_parameters};
                copy_fixture(base, invalid_owner);
                invalid_owner.m_current.time_us = 0;
                witness(invalid_owner, half_turn, velocity, position);
                copy_fixture(base, invalid_owner);
                invalid_owner.m_fault = Output::Fault::numerical_failure;
                witness(invalid_owner, half_turn, velocity, position);
            }
        }
    }
}
