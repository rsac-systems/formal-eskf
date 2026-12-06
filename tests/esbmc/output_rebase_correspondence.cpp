// SPDX-License-Identifier: BSD-3-Clause

// Native rebase traversal controls with actual StandardMath roots. The isolated support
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
        __ESBMC_assert(calls < arguments.size(), "Native rebase calls at most one root per active record");
        arguments[calls++] = value;
        return formal_eskf::scalar::StandardMath<Scalar>::sqrt(value);
    }
};
} // namespace native_reset_math

#include "output_correspondence.hpp"
#include <rebase_steps.hpp>

void __ESBMC_assert(bool condition, char const * message)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", message);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible rebase correspondence witness"); }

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
using Matrix = formal_eskf::linalg::Matrix<Backend, 3, 3>;

bool composed_prepare(Output & object, Quaternion const & q, Vector const & translation)
{
    Matrix axes;
    std::size_t index = 0;
    if (!output_steps::rebase_plan(object, q, translation, axes, index))
    {
        return false;
    }
    for (std::size_t record = 0; record < object.m_history.entries(); ++record)
    {
        if (!output_steps::rebase_step(object, index, q, axes, translation))
        {
            return false;
        }
    }
    return output_steps::rebase_finish(object, q, axes, translation);
}

void witness(Output & input, Quaternion const & q, Vector const & translation)
{
    Output original(profile::output_parameters), composed(profile::output_parameters);
    copy_fixture(input, original);
    copy_fixture(input, composed);
    Math::calls = 0;
    bool const expected = original.prepare_rebase(q, translation);
    auto const calls = Math::calls;
    auto const arguments = Math::arguments;
    Math::calls = 0;
    bool const actual = composed_prepare(composed, q, translation);
    __ESBMC_assert(actual == expected && calls == Math::calls,
                   "Rebase decomposition preserves success and all normalization calls");
    for (unsigned i = 0; i < calls; ++i)
    {
        __ESBMC_assert(same(arguments[i], Math::arguments[i]),
                       "Rebase decomposition preserves normalization argument order");
    }
    compare(original, composed);
    original.commit_rebase();
    output_steps::rebase_commit(composed);
    compare(original, composed);
    __ESBMC_assert(!original.m_rebase.prepared,
                   "Rebase commit consumes preparation on success and cannot publish a failed preparation");
}
} // namespace

int main()
{
    unsigned cases = 0;
    for (std::size_t length : {2U, 8U, 64U})
    {
        for (std::size_t count : {std::size_t{0}, std::size_t{1}, length})
        {
            for (std::size_t oldest : {std::size_t{0}, length - 1})
            {
                for (unsigned failure = 0; failure < 8; ++failure)
                {
                    Output input(profile::output_parameters);
                    initialize(input, length, count, oldest);
                    Quaternion q;
                    q.m_q0 = Scalar{0};
                    q.m_q3 = Scalar{1};
                    Vector translation = Vector::from_row_major({Scalar{1}, Scalar{-2}, Scalar{3}});
                    auto const slot = (oldest + (count == 0 ? 0 : count - 1)) % length;
                    switch (failure)
                    {
                    case 0:
                        break;
                    case 1:
                        input.m_current.time_us = 0;
                        break;
                    case 2:
                        input.m_fault = Output::Fault::invalid_state;
                        break;
                    case 3:
                        q.m_q0 = Scalar{2};
                        break;
                    case 4:
                        translation(0) = std::numeric_limits<Scalar>::quiet_NaN();
                        break;
                    case 5:
                        input.m_velocity_error_sum(2) = std::numeric_limits<Scalar>::infinity();
                        break;
                    case 6:
                        input.m_history.m_samples[slot].p_n(2) = std::numeric_limits<Scalar>::infinity();
                        input.m_current.p_n(2) = std::numeric_limits<Scalar>::infinity();
                        break;
                    case 7:
                        input.m_history.m_samples[slot].q_nb.m_q0 = std::numeric_limits<Scalar>::quiet_NaN();
                        input.m_current.q_nb.m_q0 = std::numeric_limits<Scalar>::quiet_NaN();
                        break;
                    }
                    witness(input, q, translation);
                    ++cases;
                }
            }
        }
    }
    std::printf("Output rebase complete-loop correspondence: %u\n", cases);
}
