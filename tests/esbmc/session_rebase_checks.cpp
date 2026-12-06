// SPDX-License-Identifier: BSD-3-Clause

#define main session_rebase_unused_main
#if defined(TEST_SESSION_REBASE)
#include "../../formal/cpp/esbmc/origin_rebase.cpp"
#elif defined(TEST_SESSION_ROTATION)
#include "../../formal/cpp/esbmc/origin_rotation.cpp"
#else
// The imported storage harness intentionally tests self copy/move assignment.
// Those two diagnostics do not apply to that explicit test; keep all others.
#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wself-move"
#pragma clang diagnostic ignored "-Wself-assign-overloaded"
#endif
#include "../../formal/cpp/esbmc/linalg.cpp"
#if defined(__clang__)
#pragma clang diagnostic pop
#endif
#endif
#undef main

#include <cstdio>
#include <cstdlib>
#include <limits>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible rebase witness"); }

float nondet_float() { std::abort(); }

template <typename Matrix> Matrix entries(double offset)
{
    Matrix result;
    for (unsigned row = 0; row < Matrix::row_count; ++row)
    {
        for (unsigned column = 0; column < Matrix::column_count; ++column)
        {
            result(row, column) = offset + row * Matrix::column_count + column;
        }
    }
    return result;
}

int main()
{
#if defined(TEST_SESSION_REBASE)
    using namespace rebase_proof;
#if FORMAL_ESKF_PROOF_REBASE_CALLER
    State state, output;
    state.p_n = entries<Vector3>(1);
    state.v_n = entries<Vector3>(8);
    output.p_n = entries<Vector3>(15);
    auto covariance = entries<Covariance>(2);
    auto output_P = entries<Covariance>(300);
    Transform transform;
    transform.rotation = Matrix::from_row_major({0, -1, 0, 1, 0, 0, 0, 0, 1});
    transform.translation = entries<Vector3>(10);
    auto first_rows = entries<Rows>(30);
    auto second_rows = entries<Rows>(90);
    auto first_columns = entries<Columns>(150);
    auto second_columns = entries<Columns>(210);
    auto position = entries<Vector3>(25);
    auto velocity = entries<Vector3>(40);
    for (unsigned flags = 0; flags < 8; ++flags)
    {
        for (unsigned stage = 0; stage < 2; ++stage)
        {
            for (unsigned code = 0; code < 9; ++code)
            {
                verify_origin_rebase(state, covariance, transform, 0.125, output, output_P, Quaternion{}, -Quaternion{},
                                     stage == 0 ? static_cast<Status>(code) : Status::success,
                                     stage == 1 ? static_cast<Status>(code) : Status::success, first_rows, second_rows,
                                     first_columns, second_columns, (flags & 1) != 0, (flags & 2) != 0,
                                     (flags & 4) != 0, position, velocity);
            }
        }
    }
#else
    Matrix A = Matrix::identity();
    if constexpr (FORMAL_ESKF_PROOF_ROTATION_BRANCH != 0)
    {
        A = -A;
        A(FORMAL_ESKF_PROOF_ROTATION_BRANCH - 1, FORMAL_ESKF_PROOF_ROTATION_BRANCH - 1) = 1;
    }
    A(2, 1) = 0.125;
    A(1, 2) = -0.25;
    A(0, 2) = 0.5;
    A(2, 0) = -0.125;
    auto reconstructed = entries<Matrix>(5);
    Scalar const nan = std::numeric_limits<Scalar>::quiet_NaN();
    for (Scalar root : {Scalar{2}, Scalar{0}, Scalar{-1}, nan})
    {
        for (Scalar bound : {Scalar{0}, Scalar{2}, nan})
        {
            for (unsigned stage = 0; stage < 2; ++stage)
            {
                for (unsigned code = 0; code < 9; ++code)
                {
                    verify_frame_rotation(A, Quaternion{}, root, -Quaternion{},
                                          stage == 1 ? static_cast<Status>(code) : Status::success, reconstructed,
                                          bound, bound, stage == 0 ? static_cast<Status>(code) : Status::success);
                }
            }
        }
    }
#endif
#elif defined(TEST_SESSION_ROTATION)
    verify_origin_rotation_matrix(origin_rotation_proof::Quaternion{});
    verify_origin_rotation_matrix(-origin_rotation_proof::Quaternion{});
#if FORMAL_ESKF_PROOF_SESSION
    startup_proof::Math::sqrt = {2, 0, 0, 0, 0};
#else
    contract_proof::OpaqueMath::prepare(2, 0, 0, 0);
#endif
    origin_rotation_proof::Quaternion q;
    __ESBMC_assert(origin_rotation_proof::Quaternion::from_coefficients(1, 1, 1, 1, 0.125, q) ==
                       formal_eskf::Status::success,
                   "Rotation witness: all four nonzero quaternion coordinates are constructible");
    verify_origin_rotation_matrix(q);
#else
    using namespace linalg_proof;
    auto a = entries<Matrix>(0.25);
#if defined(TEST_SESSION_REDUCTION)
    verify_linalg_reductions(a);
    a(2, 1) = std::numeric_limits<Scalar>::quiet_NaN();
    verify_linalg_reductions(a);
    a(0, 0) = -std::numeric_limits<Scalar>::infinity();
    verify_linalg_reductions(a);
#else
    using Right = formal_eskf::linalg::Matrix<Backend, 3, FORMAL_ESKF_PROOF_OTHER_COLUMNS>;
    auto b = entries<Right>(-10.5);
    verify_linalg_product(a, b);
    b(2, 0) = std::numeric_limits<Scalar>::quiet_NaN();
    verify_linalg_product(a, b);
#endif
#endif
}
