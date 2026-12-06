// SPDX-License-Identifier: BSD-3-Clause
#include "contracts.hpp"
#if FORMAL_ESKF_PROOF_SESSION
#include "initialization/support.hpp"
#endif
#include <formal_eskf/so3/operations.hpp>

#ifndef FORMAL_ESKF_PROOF_AXIS
#define FORMAL_ESKF_PROOF_AXIS 0
#endif

namespace origin_rotation_proof
{
#if FORMAL_ESKF_PROOF_SESSION
using Quaternion = startup_proof::Quaternion;
using Vector3 = startup_proof::Vector;
#else
using contract_proof::Quaternion;
using contract_proof::Vector3;
#endif
using contract_proof::same;
using contract_proof::Scalar;
} // namespace origin_rotation_proof

// Exact Linalg used by origin_rebase.cpp: FixedArray + NoNormObserver +
// OpaqueMath. The frame caller admits an arbitrary reconstructed matrix and
// consumes no bounded-quaternion finiteness premise. The separate DefaultMath
// rotation.cpp profiles retain that additional property and their own evidence.
void verify_origin_rotation_matrix(origin_rotation_proof::Quaternion q)
{
    using namespace origin_rotation_proof;
    static_assert(FORMAL_ESKF_PROOF_CONSTRUCTOR_CONTRACT == 0);
    constexpr unsigned row = FORMAL_ESKF_PROOF_AXIS;
    static_assert(row < 3);
    Scalar const q0 = q.q0();
    Scalar const q1 = q.q1();
    Scalar const q2 = q.q2();
    Scalar const q3 = q.q3();
    // Independent row equations from SO3.rotationMatrix (Sola (115)).
    Vector3 expected;
#if FORMAL_ESKF_PROOF_AXIS == 0
    expected(0U) = q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3;
    expected(1U) = Scalar{2} * (q1 * q2 - q0 * q3);
    expected(2U) = Scalar{2} * (q1 * q3 + q0 * q2);
#elif FORMAL_ESKF_PROOF_AXIS == 1
    expected(0U) = Scalar{2} * (q1 * q2 + q0 * q3);
    expected(1U) = q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3;
    expected(2U) = Scalar{2} * (q2 * q3 - q0 * q1);
#else
    expected(0U) = Scalar{2} * (q1 * q3 - q0 * q2);
    expected(1U) = Scalar{2} * (q2 * q3 + q0 * q1);
    expected(2U) = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
#endif
    auto const actual = formal_eskf::so3::to_rotation_matrix(q);
    for (unsigned column = 0; column < 3; ++column)
    {
        __ESBMC_assert(same(actual(row, column), expected(column)),
                       "origin rotation producer: every ordered IEEE coefficient");
    }
    __ESBMC_assert(same(q.q0(), q0) && same(q.q1(), q1) && same(q.q2(), q2) && same(q.q3(), q3),
                   "origin rotation producer: quaternion input is unchanged");
}

int main() { return 0; }
