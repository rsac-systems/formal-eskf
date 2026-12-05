// SPDX-License-Identifier: BSD-3-Clause

// Native correspondence controls; these do not replace symbolic source claims.
#include "output_correspondence.hpp"
#include <feedback_steps.hpp>
#include <source_steps.hpp>
#include <cstdio>
#include <cstdlib>
#include <limits>

void __ESBMC_assert(bool condition, char const * message)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", message);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible output correspondence witness"); }

float nondet_float() { std::abort(); }

namespace imu_proof
{
unsigned char nondet_index() { std::abort(); }
} // namespace imu_proof

namespace
{
using namespace output_proof;
using namespace output_correspondence;
#if FORMAL_ESKF_PROOF_SESSION_OUTPUT
using Math = startup_proof::Math;

void prepare_math(Scalar root)
{
    Math::sqrt = {};
    Math::sqrt.first = root;
}

Scalar root_argument() { return Math::sqrt.argument0; }
#else
using Math = contract_proof::OpaqueMath;

void prepare_math(Scalar root) { Math::prepare(root, Scalar{0}, Scalar{1}, Scalar{0}); }

Scalar root_argument() { return Math::sqrt.argument; }
#endif

bool composed_feedback(Output & object, State const & state, std::uint64_t time)
{
    Sample const * delayed = nullptr;
    if (!output_steps::correction_plan(object, time, state, delayed))
    {
        return false;
    }
    Quaternion error;
    if (!output_steps::correction_normalize(object, state, delayed, error))
    {
        return false;
    }
    output_steps::FeedbackValues values;
    output_steps::correction_numerics(object, state, delayed, error, time, values);
    return output_steps::correction_finish(object, state, time, values);
}

bool composed_translation(Output & object, Vector const & velocity, Vector const & position)
{
    auto index = object.m_history.get_oldest_index();
    for (std::size_t count = 0; count < object.m_history.entries(); ++count)
    {
        if (!output_steps::translation(object, index, velocity, position))
        {
            return false;
        }
    }
    return true;
}

void feedback_witness(Output & input, State const & state, std::uint64_t time, Scalar root)
{
    Output original{profile::output_parameters}, composed{profile::output_parameters};
    copy_fixture(input, original);
    copy_fixture(input, composed);
    prepare_math(root);
    auto const expected = original.correct(time, state);
    auto const calls = Math::sqrt.calls;
    auto const argument = root_argument();
    prepare_math(root);
    auto const actual = composed_feedback(composed, state, time);
    __ESBMC_assert(actual == expected && Math::sqrt.calls == calls && same(root_argument(), argument),
                   "Composed feedback retains status and actual normalization calls/arguments");
    compare(original, composed);
}

void translation_witness(Output & input, Vector const & velocity, Vector const & position)
{
    Output original{profile::output_parameters}, composed{profile::output_parameters};
    copy_fixture(input, original);
    copy_fixture(input, composed);
    auto const expected = original.stage_translation(velocity, position);
    auto const actual = composed_translation(composed, velocity, position);
    __ESBMC_assert(actual == expected, "Composed translation stops at the same finite-value failure");
    compare(original, composed);

    // Publication is independent of staging success here: the commit producer
    // must copy exactly its complete active range for every retained payload.
    if (original.m_history.entries() != 0)
    {
        original.commit_history();
        auto index = composed.m_history.get_oldest_index();
        for (std::size_t count = 0; count < composed.m_history.entries(); ++count)
        {
            output_steps::commit(composed, index);
        }
        output_steps::finish(composed);
        compare(original, composed);
    }
}
} // namespace

int main()
{
    State state;
    state.v_n(0) = Scalar{2};
    state.p_n(1) = Scalar{3};
    state.b_a(2) = Scalar{0.25};
    state.b_g(0) = Scalar{0.125};
    Vector velocity, position;
    velocity(0) = Scalar{0.125};
    position(1) = Scalar{-0.25};
    Scalar const roots[]{Scalar{1}, Scalar{-1}, Scalar{0}, std::numeric_limits<Scalar>::infinity(),
                         std::numeric_limits<Scalar>::quiet_NaN()};

    for (auto length : {std::size_t{2}, std::size_t{8}, std::size_t{64}})
    {
        for (std::size_t oldest = 0; oldest < length; ++oldest)
        {
            for (auto count : {std::size_t{0}, std::size_t{1}, length - 1, length})
            {
                Output base{profile::output_parameters};
                initialize(base, length, count, oldest);
                translation_witness(base, velocity, position);
                for (std::size_t rank = 0; rank < count; ++rank)
                {
                    Output invalid{profile::output_parameters};
                    copy_fixture(base, invalid);
                    invalid.m_history.m_samples[(oldest + rank) % length].v_n(2) =
                        std::numeric_limits<Scalar>::infinity();
                    translation_witness(invalid, velocity, position);
                }

                for (auto root : roots)
                {
                    feedback_witness(base, state, 104000, root);
                }
                feedback_witness(base, state, 104001, Scalar{1});
                auto invalid_state = state;
                invalid_state.b_a(1) = std::numeric_limits<Scalar>::quiet_NaN();
                feedback_witness(base, invalid_state, 104000, Scalar{1});
                base.m_current.time_us = 104000; // Zero lag remains a numerical failure, not an assumption.
                feedback_witness(base, state, 104000, Scalar{1});
                base.m_fault = Output::Fault::numerical_failure;
                feedback_witness(base, state, 104000, Scalar{1});
                base.m_fault = Output::Fault::none;
                base.m_current.time_us = 0;
                feedback_witness(base, state, 104000, Scalar{1});
            }
        }
    }
}
