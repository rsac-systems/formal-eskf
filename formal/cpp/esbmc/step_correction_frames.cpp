/*
 * formal-eskf is freely redistributable under the BSD 3-Clause License.
 * See the file "LICENSE" for information on usage and redistribution of this
 * file.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "step_correction_support.hpp"

// Pure scalar-library boundary, not a libm implementation or accuracy claim.
// Keep StandardMath and the checked scalar wrappers actual. Linking these
// models avoids expanding musl range reduction for an input-frame property.
// Every invocation returns a fresh arbitrary IEEE value, including NaN/Inf;
// there is no finite, successful or argument-range assumption.
extern double nondet_double();

extern "C" float sinf(float) { return nondet_float(); }

extern "C" float cosf(float) { return nondet_float(); }

extern "C" float sqrtf(float) { return nondet_float(); }

extern "C" double sin(double) { return nondet_double(); }

extern "C" double cos(double) { return nondet_double(); }

extern "C" double sqrt(double) { return nondet_double(); }

#ifndef FORMAL_ESKF_PROOF_JACOBIAN_FRAME_CONTRACT
#define FORMAL_ESKF_PROOF_JACOBIAN_FRAME_CONTRACT 0
#endif

static_assert(FORMAL_ESKF_PROOF_JACOBIAN_FRAME_CONTRACT == 0 || FORMAL_ESKF_PROOF_JACOBIAN_FRAME_CONTRACT == 1);

namespace step_correction_proof
{
struct JacobianResult
{
    Matrix3 value;
    Status status;
    bool root_called;
};

struct JacobianFrame
{
    inline static JacobianResult result{};
    inline static Vector3 const * phi = nullptr;
    inline static unsigned calls{};
};

struct ProductResult
{
    inline static Covariance value{};
    inline static unsigned calls{};
};
} // namespace step_correction_proof

#if FORMAL_ESKF_PROOF_STEP_FRAME == 2
#if ESKF_CODEGEN && FORMAL_ESKF_PROOF_STATE_SIZE == 15
namespace formal_eskf::detail::generated
{
// Actual same-backend kernel frames are checked in correction_generated.cpp.
// Reset validation and publication remain actual. The exact Jacobian frame
// is paired with the same-backend producer below.
template <>
inline step_correction_proof::Covariance
ins_reset<step_correction_proof::Backend>(step_correction_proof::Covariance const &,
                                          step_correction_proof::Matrix3 const &)
{
    __ESBMC_assert(step_correction_proof::ProductResult::calls++ == 0U,
                   "E-STEP-CORRECT frame: at most one generated reset kernel");
    return step_correction_proof::ProductResult::value;
}
} // namespace formal_eskf::detail::generated
#else
namespace formal_eskf::linalg
{
// The same-type actual sandwich and every ordered product/input-frame producer
// are E-CORRECT dependencies. Only the numerical result is abstract here;
// reset validation, G construction, Jacobian and finalizer execute normally.
template <>
inline step_correction_proof::Covariance
sandwich<step_correction_proof::Backend, step_correction_proof::state_size, step_correction_proof::state_size>(
    step_correction_proof::Covariance const &, step_correction_proof::Covariance const &)
{
    __ESBMC_assert(step_correction_proof::ProductResult::calls++ == 0U,
                   "E-STEP-CORRECT frame: at most one covariance sandwich");
    return step_correction_proof::ProductResult::value;
}
} // namespace formal_eskf::linalg
#endif
#endif

#if FORMAL_ESKF_PROOF_JACOBIAN_FRAME_CONTRACT
namespace formal_eskf::so3
{
// The same-backend actual producer below establishes the input frame and
// zero-or-one root call. All statuses and scratch writes remain arbitrary.
template <>
inline Status right_jacobian<step_correction_proof::Backend>(step_correction_proof::Vector3 const & phi,
                                                             step_correction_proof::Matrix3 & output)
{
    using namespace step_correction_proof;
    __ESBMC_assert(JacobianFrame::calls++ == 0U && same_matrix(phi, *JacobianFrame::phi),
                   "E-STEP-CORRECT frame: one Jacobian receives the complete correction");
    solve_proof::Math::sqrt.calls += JacobianFrame::result.root_called ? 1U : 0U;
    output = JacobianFrame::result.value;
    return JacobianFrame::result.status;
}
} // namespace formal_eskf::so3
#endif

using namespace step_correction_proof;

void verify_correction_jacobian_frame(Vector3 phi, Matrix3 output, Scalar root)
{
    constexpr bool configured = FORMAL_ESKF_PROOF_STEP_FRAME == 3 && !FORMAL_ESKF_PROOF_STEP_CONTRACT &&
                                !FORMAL_ESKF_PROOF_JACOBIAN_FRAME_CONTRACT && boundaries_clear;
    __ESBMC_assert(configured, "Runner error: Jacobian input frame requires the actual same-backend producer");
    if constexpr (!configured)
    {
        return;
    }

    auto const before = phi;
    solve_proof::Math::sqrt = {};
    solve_proof::Math::sqrt.results.head = root;
    (void)formal_eskf::so3::right_jacobian(phi, output);
    __ESBMC_assert(solve_proof::Math::sqrt.calls <= 1U && same_matrix(phi, before),
                   "E-STEP-CORRECT frame: actual Jacobian preserves its input and uses at most one root");
}

void verify_correction_injection_frame(State state, Error error, Scalar minimum, State output, Scalar root)
{
    constexpr bool configured = FORMAL_ESKF_PROOF_STEP_FRAME == 1 && !FORMAL_ESKF_PROOF_STEP_CONTRACT &&
                                !FORMAL_ESKF_PROOF_JACOBIAN_FRAME_CONTRACT && boundaries_clear;
    __ESBMC_assert(configured,
                   "Runner error: correction injection frame requires actual component and quaternion code");
    if constexpr (!configured)
    {
        return;
    }

    auto const old_state = state;
    auto const old_error = error;
    solve_proof::Math::sqrt = {};
    solve_proof::Math::sqrt.results.head = root;
    // Only Exp's non-Taylor branch uses the positive-pivot root observer.
    // Quaternion norms use the actual standard-sqrt norm<4> implementation.
    (void)formal_eskf::inject_nominal(state, error, minimum, output);
    __ESBMC_assert(solve_proof::Math::sqrt.calls <= 1U && same_state(state, old_state) && same_error(error, old_error),
                   "E-STEP-CORRECT frame: actual injection preserves every nominal and error input coordinate");
}

void verify_correction_reset_frame(Error error, Covariance covariance, Covariance output, Covariance sandwich_result,
                                   Scalar root, JacobianResult jacobian)
{
    constexpr bool configured = FORMAL_ESKF_PROOF_STEP_FRAME == 2 && !FORMAL_ESKF_PROOF_STEP_CONTRACT &&
                                boundaries_clear &&
                                (!FORMAL_ESKF_PROOF_JACOBIAN_FRAME_CONTRACT || (ESKF_CODEGEN && state_size == 15U));
    __ESBMC_assert(configured,
                   "Runner error: correction reset frame requires the declared same-type producer boundaries");
    if constexpr (!configured)
    {
        return;
    }

    auto const old_error = error;
    auto const old_covariance = covariance;
    ProductResult::value = sandwich_result;
    ProductResult::calls = 0U;
    solve_proof::Math::sqrt = {};
    solve_proof::Math::sqrt.results.head = root;
#if FORMAL_ESKF_PROOF_JACOBIAN_FRAME_CONTRACT
    JacobianFrame::result = jacobian;
    JacobianFrame::phi = &old_error.delta_theta_b;
    JacobianFrame::calls = 0U;
#else
    (void)jacobian;
#endif
    auto const old_output = output;
    auto const status = formal_eskf::reset_covariance(error, covariance, output);
    __ESBMC_assert(status == Status::success || same_matrix(output, old_output),
                   "E-STEP-CORRECT frame: actual reset preserves its complete output on failure");
    __ESBMC_assert(solve_proof::Math::sqrt.calls <= 1U && same_error(error, old_error) &&
                       same_matrix(covariance, old_covariance),
                   "E-STEP-CORRECT frame: actual reset preserves every error and prior covariance coordinate");
}

int main() { return 0; }
