// SPDX-License-Identifier: BSD-3-Clause
#include "covariance_oracle.hpp"
#if FORMAL_ESKF_PROOF_SESSION
#include "initialization/support.hpp"
#endif
#include <formal_eskf/runtime/frames/origin_rebase.hpp>

#ifndef FORMAL_ESKF_PROOF_REBASE_CALLER
#define FORMAL_ESKF_PROOF_REBASE_CALLER 0
#endif
#ifndef FORMAL_ESKF_PROOF_ROTATION_BRANCH
#define FORMAL_ESKF_PROOF_ROTATION_BRANCH 0
#endif

#if !FORMAL_ESKF_PROOF_REBASE_CALLER
#include <cstdint>
#endif

extern void __ESBMC_assume(bool);

namespace rebase_proof
{
#if FORMAL_ESKF_PROOF_SESSION
using Linalg = startup_proof::Backend;
using Math = startup_proof::Math;
using Quaternion = startup_proof::Quaternion;
using Vector3 = startup_proof::Vector;
using Vector4 = formal_eskf::linalg::Vector<Linalg, 4>;
#else
using contract_proof::Linalg;
using Math = contract_proof::OpaqueMath;
using contract_proof::Quaternion;
using contract_proof::Vector3;
using contract_proof::Vector4;
#endif
using contract_proof::same;
using contract_proof::same_vector;
using contract_proof::Scalar;
using contract_proof::Status;
using covariance_oracle::same_matrix;
namespace runtime = formal_eskf::runtime;
using Matrix = formal_eskf::linalg::Matrix<Linalg, 3, 3>;
using Rows = formal_eskf::linalg::Matrix<Linalg, 3, 15>;
using Columns = formal_eskf::linalg::Matrix<Linalg, 15, 3>;
using Covariance = formal_eskf::linalg::Matrix<Linalg, 15, 15>;
using State = formal_eskf::configuration::Ins::NominalState<Linalg>;
using Transform = formal_eskf::geodesy::NedTransform<Linalg>;

bool same_rebased_state(State const & a, State const & b)
{
    return same_vector(a.p_n, b.p_n) && same_vector(a.v_n, b.v_n) &&
           same_vector(a.q_nb.coefficients(), b.q_nb.coefficients()) && same_vector(a.b_a, b.b_a) &&
           same_vector(a.b_g, b.b_g);
}

#if FORMAL_ESKF_PROOF_REBASE_CALLER
// Natural vector and block products are overapproximated independently.
// Actual same-type products are verified by linalg.cpp; extraction, insertion,
// transpose, cleanup and the state/P transaction remain actual.
// Select scalar coefficients instead of conditionally copying a nested object;
// the latter is outside the qualified ESBMC 8.4 aggregate-copy model.
template <typename Value> Value select_product(Value const & first, Value const & second, bool use_first)
{
    Value result;
    for (unsigned row = 0; row < Value::row_count; ++row)
    {
        for (unsigned column = 0; column < Value::column_count; ++column)
        {
            result(row, column) = use_first ? first(row, column) : second(row, column);
        }
    }
    return result;
}

struct Products
{
    inline static Matrix rotation{};
    inline static Rows first_rows{}, second_rows{};
    inline static Columns first_columns{}, second_columns{};
    inline static Scalar left_product[225]{};
    inline static unsigned calls{};
};

struct VectorProducts
{
    inline static Vector3 position{}, velocity{}, position_result{}, velocity_result{};
    inline static unsigned calls{};
};

struct Classification
{
    inline static Scalar original[225]{}, prepared[225]{};
    inline static bool input_finite{}, symmetric{}, result_finite{};
    inline static unsigned finite_calls{}, symmetry_calls{};
};

struct FrameCall
{
    inline static Matrix input{};
    inline static Quaternion result{};
    inline static Status status{};
    inline static unsigned calls{};
};

struct CompositionCall
{
    inline static Quaternion left{}, right{}, result{};
    inline static Scalar minimum{};
    inline static Status status{};
    inline static unsigned calls{};
};
#else
// Same qualified relation as tests/esbmc/frame_checks.cpp: all values, signed zeros and
// NaN class. Avoid a second floating-point equality expansion for equations.
bool same_coefficient(Scalar a, Scalar b)
{
    using Bits = std::conditional_t<sizeof(Scalar) == 8, std::uint64_t, std::uint32_t>;
    return (__builtin_bit_cast(Bits, a) == __builtin_bit_cast(Bits, b)) |
           (static_cast<unsigned>(std::isnan(a)) & static_cast<unsigned>(std::isnan(b)));
}

struct FrameConstructor
{
    inline static Matrix input{};
    inline static Scalar root{};
    inline static Quaternion result{};
    inline static Status status{};
    inline static unsigned calls{};
};

struct RootCall
{
    inline static Scalar input{}, result{};
    inline static Status status{};
    inline static unsigned calls{};
};

struct MagnitudeCall
{
    inline static Matrix first_input{}, second_input{};
    inline static Scalar first_result{}, second_result{};
    inline static unsigned calls{};
};

struct ReconstructionCall
{
    inline static Matrix result{};
    inline static Quaternion received{};
    inline static unsigned calls{};
};
#endif
} // namespace rebase_proof

#if FORMAL_ESKF_PROOF_REBASE_CALLER
namespace formal_eskf::linalg
{
// Actual 15x15 reductions and symmetry are independently verified in
// linalg.cpp. No successful classification is assumed by this caller.
template <> inline bool all_finite<rebase_proof::Linalg, 15, 15>(rebase_proof::Covariance const & input)
{
    using namespace rebase_proof;
    __ESBMC_assert(Classification::finite_calls < 2, "rebase: only prior and prepared covariance classification");
    Scalar values[225];
    covariance_oracle::flatten(input, values);
    bool forwarded = true;
    for (unsigned i = 0; i < 15; ++i)
    {
        for (unsigned j = 0; j < 15; ++j)
        {
            Scalar const expected = Classification::finite_calls == 0 ? Classification::original[i * 15 + j]
                                                                      : Classification::prepared[i * 15 + j];
            forwarded = same(values[i * 15 + j], expected) && forwarded;
        }
    }
    __ESBMC_assert(forwarded, "rebase: classify every prior/prepared covariance cell before cleanup");
    if (Classification::finite_calls != 0)
    {
        __ESBMC_assert(Products::calls == 4, "rebase: classify only the complete congruence");
    }
    ++Classification::finite_calls;
    return Classification::finite_calls == 1 ? Classification::input_finite : Classification::result_finite;
}

template <>
inline bool detail::is_symmetric_finite<rebase_proof::Linalg, 15>(rebase_proof::Covariance const & input,
                                                                  contract_proof::Scalar tolerance)
{
    using namespace rebase_proof;
    __ESBMC_assert(Classification::finite_calls == 1 && Classification::input_finite,
                   "rebase: prior finiteness established before symmetry");
    __ESBMC_assert(Classification::symmetry_calls++ == 0, "rebase: one prior symmetry classification");
    Scalar values[225];
    covariance_oracle::flatten(input, values);
    bool forwarded = same(tolerance, Scalar{0});
    for (unsigned i = 0; i < 15; ++i)
    {
        for (unsigned j = 0; j < 15; ++j)
        {
            forwarded = same(values[i * 15 + j], Classification::original[i * 15 + j]) && forwarded;
        }
    }
    __ESBMC_assert(forwarded, "rebase: exact prior covariance symmetry with zero tolerance");
    return Classification::symmetric;
}

template <>
template <>
inline rebase_proof::Vector3 Matrix<rebase_proof::Linalg, 3, 3>::operator*<1>(rebase_proof::Vector3 const & input) const
{
    using namespace rebase_proof;
    __ESBMC_assert(VectorProducts::calls < 2, "rebase: position then velocity products");
    bool forwarded = same_matrix(*this, Products::rotation);
    for (unsigned i = 0; i < 3; ++i)
    {
        Scalar const expected = VectorProducts::calls == 0 ? VectorProducts::position(i) : VectorProducts::velocity(i);
        forwarded = same(input(i), expected) && forwarded;
    }
    __ESBMC_assert(forwarded, "rebase: rotation and complete prior position/velocity forwarding");
    ++VectorProducts::calls;
    return select_product(VectorProducts::position_result, VectorProducts::velocity_result, VectorProducts::calls == 1);
}

template <>
template <>
inline rebase_proof::Rows Matrix<rebase_proof::Linalg, 3, 3>::operator*<15>(rebase_proof::Rows const & input) const
{
    using namespace rebase_proof;
    __ESBMC_assert(Products::calls < 2, "rebase: row products precede column products");
    Scalar observed[45];
    covariance_oracle::flatten(input, observed);
    bool inputs_match = same_matrix(*this, Products::rotation);
    for (unsigned i = 0; i < 3; ++i)
    {
        for (unsigned j = 0; j < 15; ++j)
        {
            unsigned const row = i + (Products::calls == 0 ? 0U : 3U);
            Scalar const expected = Classification::original[row * 15 + j];
            inputs_match = same(observed[i * 15 + j], expected) && inputs_match;
        }
    }
    __ESBMC_assert(inputs_match, "rebase: complete rotation and original position/velocity covariance rows");
    ++Products::calls;
    return select_product(Products::first_rows, Products::second_rows, Products::calls == 1);
}

template <>
template <>
inline rebase_proof::Columns Matrix<rebase_proof::Linalg, 15, 3>::operator*<3>(rebase_proof::Matrix const & input) const
{
    using namespace rebase_proof;
    __ESBMC_assert(Products::calls == 2 || Products::calls == 3, "rebase: exactly two trailing column products");
    bool inputs_match = true;
    for (unsigned i = 0; i < 3; ++i)
    {
        for (unsigned j = 0; j < 3; ++j)
        {
            inputs_match = same(input(i, j), Products::rotation(j, i)) && inputs_match;
        }
    }
    Scalar observed[45];
    covariance_oracle::flatten(*this, observed);
    for (unsigned i = 0; i < 15; ++i)
    {
        for (unsigned j = 0; j < 3; ++j)
        {
            unsigned const column = j + (Products::calls == 2 ? 0U : 3U);
            Scalar const expected = Products::left_product[i * 15 + column];
            inputs_match = same(observed[i * 3 + j], expected) && inputs_match;
        }
    }
    __ESBMC_assert(inputs_match, "rebase: complete row-transformed columns and transposed right rotation");
    ++Products::calls;
    return select_product(Products::first_columns, Products::second_columns, Products::calls == 3);
}
} // namespace formal_eskf::linalg

namespace formal_eskf::runtime
{
template <>
inline Status frame_rotation<rebase_proof::Linalg>(rebase_proof::Matrix const & A, rebase_proof::Quaternion & output)
{
    using rebase_proof::FrameCall;
    __ESBMC_assert(FrameCall::calls++ == 0, "rebase: one frame admission call");
    FrameCall::input = A;
    if (FrameCall::status == Status::success)
    {
        output = FrameCall::result;
    }
    return FrameCall::status;
}
} // namespace formal_eskf::runtime

namespace formal_eskf::so3
{
template <>
inline Status
compose_normalized<rebase_proof::Linalg>(rebase_proof::Quaternion const & left, rebase_proof::Quaternion const & right,
                                         contract_proof::Scalar minimum, rebase_proof::Quaternion & output)
{
    using rebase_proof::CompositionCall;
    __ESBMC_assert(CompositionCall::calls++ == 0, "rebase: one attitude composition call");
    CompositionCall::left = left;
    CompositionCall::right = right;
    CompositionCall::minimum = minimum;
    if (CompositionCall::status == Status::success)
    {
        output = CompositionCall::result;
    }
    return CompositionCall::status;
}
} // namespace formal_eskf::so3
#else
namespace formal_eskf::scalar
{
// The checked scalar wrapper retains its same-type source obligation. This caller
// overapproximates both its status and successful result without root accuracy.
template <> inline Status sqrt<rebase_proof::Math>(contract_proof::Scalar input, contract_proof::Scalar & output)
{
    using rebase_proof::RootCall;
    __ESBMC_assert(RootCall::calls++ == 0, "frame rotation: one checked root request");
    RootCall::input = input;
    // Deliberately allow a write even on failure. The production wrapper has a
    // stronger failure frame, but this caller must return without using root.
    output = RootCall::result;
    return RootCall::status;
}
} // namespace formal_eskf::scalar

namespace formal_eskf::linalg
{
// The actual same-type 3x3 reduction is independently proved by linalg.cpp.
// Arbitrary returns keep both threshold decisions open, including NaN/Inf.
template <> inline contract_proof::Scalar max_abs<rebase_proof::Linalg, 3, 3>(rebase_proof::Matrix const & input)
{
    using rebase_proof::MagnitudeCall;
    __ESBMC_assert(MagnitudeCall::calls < 2, "frame rotation: at most coefficient and residual reductions");
    if (MagnitudeCall::calls++ == 0)
    {
        MagnitudeCall::first_input = input;
        return MagnitudeCall::first_result;
    }
    MagnitudeCall::second_input = input;
    return MagnitudeCall::second_result;
}
} // namespace formal_eskf::linalg

namespace formal_eskf::so3
{
// Check arguments at the constructor boundary, before later conditional copies.
// The same-type actual constructor and normalization chain are dependencies.
template <>
inline Status UnitQuaternion<rebase_proof::Linalg>::from_coefficients(vector4_type const & coefficients,
                                                                      value_type minimum, UnitQuaternion & output)
{
    using namespace rebase_proof;
    __ESBMC_assert(FrameConstructor::calls++ == 0, "frame rotation: one checked constructor request");
    constexpr unsigned branch = FORMAL_ESKF_PROOF_ROTATION_BRANCH;
    constexpr unsigned axis = branch == 0 ? 0 : branch - 1;
    constexpr unsigned next = (axis + 1) % 3, last = (axis + 2) % 3;
    auto const & A = FrameConstructor::input;
    Scalar const root = FrameConstructor::root;
    Vector4 expected;
    Scalar const scale = Scalar{0.5} / root;
    if constexpr (branch == 0)
    {
        expected(0) = Scalar{0.5} * root;
        expected(1) = (A(2, 1) - A(1, 2)) * scale;
        expected(2) = (A(0, 2) - A(2, 0)) * scale;
        expected(3) = (A(1, 0) - A(0, 1)) * scale;
    }
    else
    {
        expected(0) = (A(last, next) - A(next, last)) * scale;
        expected(axis + 1) = Scalar{0.5} * root;
        expected(next + 1) = (A(next, axis) + A(axis, next)) * scale;
        expected(last + 1) = (A(last, axis) + A(axis, last)) * scale;
    }

    for (unsigned i = 0; i < 4; ++i)
    {
        __ESBMC_assert(same_coefficient(coefficients(i), expected(i)),
                       "frame rotation: every coefficient reaches the checked constructor");
    }
    __ESBMC_assert(same(minimum, Scalar{0.5}), "frame rotation: one-half norm threshold");
    if (FrameConstructor::status == Status::success)
    {
        output = FrameConstructor::result;
    }
    return FrameConstructor::status;
}

// The actual same-type coefficient equations are independently discharged by
// origin_rotation.cpp for all three rows. This caller admits every possible return.
template <> inline rebase_proof::Matrix to_rotation_matrix<rebase_proof::Linalg>(rebase_proof::Quaternion const & q)
{
    using rebase_proof::ReconstructionCall;
    __ESBMC_assert(ReconstructionCall::calls++ == 0, "frame rotation: one reconstruction request");
    ReconstructionCall::received = q;
    return ReconstructionCall::result;
}
} // namespace formal_eskf::so3

void verify_frame_rotation(rebase_proof::Matrix A, rebase_proof::Quaternion output, contract_proof::Scalar root,
                           rebase_proof::Quaternion normalized, formal_eskf::Status constructor_status,
                           rebase_proof::Matrix reconstructed, contract_proof::Scalar coefficient_bound,
                           contract_proof::Scalar residual_bound, formal_eskf::Status root_status)
{
    using namespace rebase_proof;
    static_assert(FORMAL_ESKF_PROOF_CONSTRUCTOR_CONTRACT == 0);
    constexpr unsigned branch = FORMAL_ESKF_PROOF_ROTATION_BRANCH;
    static_assert(branch < 4);
    auto const before = output;
    auto const old_A = A;
    __ESBMC_assume(covariance_oracle::finite_matrix(A)); // Public caller premise.
    Scalar const trace = (A(0, 0) + A(1, 1)) + A(2, 2);
    // Exhaustive finite-diagonal partition. Ties prefer the lower index.
    // State comparisons separately so the solver can resolve the actual dynamic
    // index before expanding the coefficient floating-point operations.
    if constexpr (branch == 0)
    {
        __ESBMC_assume(trace > 0);
    }
    else
    {
        __ESBMC_assume(!(trace > 0));
        if constexpr (branch == 1)
        {
            __ESBMC_assume(!(A(1, 1) > A(0, 0)));
            __ESBMC_assume(!(A(2, 2) > A(0, 0)));
        }
        else if constexpr (branch == 2)
        {
            __ESBMC_assume(A(1, 1) > A(0, 0));
            __ESBMC_assume(!(A(2, 2) > A(1, 1)));
        }
        else
        {
            __ESBMC_assume(A(2, 2) > A(0, 0));
            __ESBMC_assume(A(2, 2) > A(1, 1));
        }
    }
    constexpr unsigned axis = branch == 0 ? 0 : branch - 1;
    constexpr Scalar tolerance = Scalar{64} * std::numeric_limits<Scalar>::epsilon();
    bool const within_bounds = !(coefficient_bound > Scalar{1} + tolerance);
    unsigned const next = (axis + 1) % 3, last = (axis + 2) % 3;
    bool const construct = within_bounds && root_status == Status::success && root > 0;
    Status const expected = !within_bounds                          ? Status::domain_error
                            : root_status != Status::success        ? root_status
                            : !(root > 0)                           ? Status::domain_error
                            : constructor_status != Status::success ? constructor_status
                            : residual_bound > tolerance            ? Status::domain_error
                                                                    : Status::success;
    MagnitudeCall::calls = 0;
    MagnitudeCall::first_result = coefficient_bound;
    MagnitudeCall::second_result = residual_bound;
    ReconstructionCall::calls = 0;
    ReconstructionCall::result = reconstructed;
    RootCall::calls = 0;
    RootCall::result = root;
    RootCall::status = root_status;
    FrameConstructor::input = A;
    FrameConstructor::root = root;
    FrameConstructor::result = normalized;
    FrameConstructor::status = constructor_status;
    FrameConstructor::calls = 0;
    auto const status = runtime::frame_rotation(A, output);
    __ESBMC_assert(status == expected,
                   "frame rotation: bounds, root, normalization and reconstruction rejection order");
    __ESBMC_assert(RootCall::calls == unsigned(within_bounds),
                   "frame rotation: checked root follows coefficient bounds admission");
    if (RootCall::calls != 0)
    {
        Scalar const radicand =
            branch == 0 ? Scalar{1} + trace : ((Scalar{1} + A(axis, axis)) - A(next, next)) - A(last, last);
        __ESBMC_assert(same_coefficient(RootCall::input, radicand), "frame rotation: branch-specific root argument");
    }
    __ESBMC_assert(FrameConstructor::calls == unsigned(construct), "frame rotation: checked constructor call count");
    __ESBMC_assert(ReconstructionCall::calls == unsigned(construct && constructor_status == Status::success),
                   "frame rotation: reconstruct only after normalization succeeds");
    __ESBMC_assert(MagnitudeCall::calls == 1U + ReconstructionCall::calls,
                   "frame rotation: coefficients reduced first, residual only after reconstruction");
    __ESBMC_assert(same_matrix(MagnitudeCall::first_input, A),
                   "frame rotation: complete original coefficient bounds input");
    if (ReconstructionCall::calls != 0)
    {
        for (unsigned i = 0; i < 3; ++i)
        {
            for (unsigned j = 0; j < 3; ++j)
            {
                __ESBMC_assert(same(MagnitudeCall::second_input(i, j), reconstructed(i, j) - A(i, j)),
                               "frame rotation: every signed reconstruction residual before reduction");
            }
        }
        __ESBMC_assert(same_vector(ReconstructionCall::received.coefficients(), normalized.coefficients()),
                       "frame rotation: reconstruct the successful constructor output");
    }
    if (status == Status::success)
    {
        __ESBMC_assert(same_vector(output.coefficients(), normalized.coefficients()),
                       "frame rotation: complete quaternion publication");
    }
    else
    {
        __ESBMC_assert(same_vector(output.coefficients(), before.coefficients()),
                       "frame rotation: complete quaternion failure frame");
    }
    __ESBMC_assert(same_matrix(A, old_A), "frame rotation: source matrix is unchanged");
}
#endif

#if FORMAL_ESKF_PROOF_REBASE_CALLER
void verify_origin_rebase(rebase_proof::State state, rebase_proof::Covariance covariance,
                          rebase_proof::Transform transform, contract_proof::Scalar minimum,
                          rebase_proof::State state_output, rebase_proof::Covariance covariance_output,
                          rebase_proof::Quaternion frame_quaternion, rebase_proof::Quaternion attitude,
                          formal_eskf::Status frame_status, formal_eskf::Status attitude_status,
                          rebase_proof::Rows first_rows, rebase_proof::Rows second_rows,
                          rebase_proof::Columns first_columns, rebase_proof::Columns second_columns, bool input_finite,
                          bool symmetric, bool result_finite, rebase_proof::Vector3 position_product,
                          rebase_proof::Vector3 velocity_product)
{
    using namespace rebase_proof;
    constexpr unsigned alias = FORMAL_ESKF_PROOF_ALIAS;
    static_assert(alias < 4);
    auto const prior = state;
    auto const old_transform = transform;
    State * destination_state = &state_output;
    Covariance * destination_covariance = &covariance_output;
    if constexpr (alias & 1)
    {
        destination_state = &state;
    }
    if constexpr (alias & 2)
    {
        destination_covariance = &covariance;
    }

    auto const previous_state = *destination_state;
    Scalar old_P[225], previous_P[225], row_product[225], raw_P[225], actual_P[225];
    covariance_oracle::flatten(covariance, old_P);
    covariance_oracle::flatten(*destination_covariance, previous_P);
    bool const state_input_finite =
        covariance_oracle::finite_matrix(state.p_n) && covariance_oracle::finite_matrix(state.v_n) &&
        covariance_oracle::finite_matrix(state.q_nb.coefficients()) && covariance_oracle::finite_matrix(state.b_a) &&
        covariance_oracle::finite_matrix(state.b_g);
    bool const inputs_finite = state_input_finite && input_finite &&
                               covariance_oracle::finite_matrix(transform.rotation) &&
                               covariance_oracle::finite_matrix(transform.translation) && std::isfinite(minimum);
    bool domain = minimum > 0 && minimum <= 1 && symmetric;
    for (unsigned i = 0; i < 15; ++i)
    {
        domain = domain && !(old_P[i * 15 + i] < 0);
        for (unsigned j = 0; j < 15; ++j)
        {
            Classification::original[i * 15 + j] = old_P[i * 15 + j];
        }
    }
    Classification::finite_calls = 0;
    Classification::symmetry_calls = 0;
    Classification::input_finite = input_finite;
    Classification::symmetric = symmetric;
    Classification::result_finite = result_finite;

    State expected_state = state;
    bool state_finite = true;
    for (unsigned i = 0; i < 3; ++i)
    {
        expected_state.p_n(i) = position_product(i) + transform.translation(i);
        expected_state.v_n(i) = velocity_product(i);
        state_finite = state_finite && std::isfinite(expected_state.p_n(i)) && std::isfinite(velocity_product(i));
    }
    expected_state.q_nb = attitude;

    Scalar first_row_values[45], second_row_values[45];
    covariance_oracle::flatten(first_rows, first_row_values);
    covariance_oracle::flatten(second_rows, second_row_values);
    VectorProducts::calls = 0;
    VectorProducts::position = state.p_n;
    VectorProducts::velocity = state.v_n;
    VectorProducts::position_result = position_product;
    VectorProducts::velocity_result = velocity_product;
    Products::calls = 0;
    Products::rotation = transform.rotation;
    Products::first_rows = first_rows;
    Products::second_rows = second_rows;
    Products::first_columns = first_columns;
    Products::second_columns = second_columns;
    for (unsigned i = 0; i < 15; ++i)
    {
        for (unsigned j = 0; j < 15; ++j)
        {
            row_product[i * 15 + j] = i < 3   ? first_row_values[i * 15 + j]
                                      : i < 6 ? second_row_values[(i - 3) * 15 + j]
                                              : old_P[i * 15 + j];
            Products::left_product[i * 15 + j] = row_product[i * 15 + j];
        }
    }
    for (unsigned i = 0; i < 15; ++i)
    {
        for (unsigned j = 0; j < 15; ++j)
        {
            Scalar const cell = j < 3   ? first_columns(i, j)
                                : j < 6 ? second_columns(i, j - 3)
                                        : row_product[i * 15 + j];
            raw_P[i * 15 + j] = cell;
            Classification::prepared[i * 15 + j] = cell;
        }
    }

    Status const expected = !inputs_finite                       ? Status::non_finite_input
                            : !domain                            ? Status::domain_error
                            : frame_status != Status::success    ? frame_status
                            : !state_finite                      ? Status::non_finite_result
                            : attitude_status != Status::success ? attitude_status
                            : !result_finite                     ? Status::non_finite_result
                                                                 : Status::success;
    FrameCall::calls = 0;
    CompositionCall::calls = 0;
    FrameCall::result = frame_quaternion;
    FrameCall::status = frame_status;
    CompositionCall::result = attitude;
    CompositionCall::status = attitude_status;

    auto const status =
        runtime::rebase_origin(state, covariance, transform, minimum, *destination_state, *destination_covariance);
    __ESBMC_assert(status == expected, "rebase: full input/domain/numerical/callee failure precedence");
    __ESBMC_assert(FrameCall::calls == unsigned(inputs_finite && domain),
                   "rebase: frame admission only after prior admission");
    if (FrameCall::calls)
    {
        __ESBMC_assert(same_matrix(FrameCall::input, transform.rotation), "rebase: complete frame rotation forwarding");
    }
    __ESBMC_assert(VectorProducts::calls == 2U * unsigned(inputs_finite && domain && frame_status == Status::success),
                   "rebase: state products follow frame admission");
    bool const compose = inputs_finite && domain && frame_status == Status::success && state_finite;
    __ESBMC_assert(CompositionCall::calls == unsigned(compose),
                   "rebase: composition follows finite translated/rotated state");
    if (compose)
    {
        __ESBMC_assert(same_vector(CompositionCall::left.coefficients(), frame_quaternion.coefficients()) &&
                           same_vector(CompositionCall::right.coefficients(), prior.q_nb.coefficients()) &&
                           same(CompositionCall::minimum, minimum),
                       "rebase: frame quaternion multiplies prior attitude on the left");
    }
    __ESBMC_assert(Classification::finite_calls ==
                       unsigned(state_input_finite) + unsigned(compose && attitude_status == Status::success),
                   "rebase: prior and result classification call count");
    __ESBMC_assert(Classification::symmetry_calls == unsigned(inputs_finite && minimum > 0 && minimum <= 1),
                   "rebase: symmetry follows finite inputs and valid minimum");
    __ESBMC_assert(Products::calls == (compose && attitude_status == Status::success ? 4U : 0U),
                   "rebase: covariance products only after successful state preparation");
    if (status == Status::success)
    {
        __ESBMC_assert(same_rebased_state(*destination_state, expected_state),
                       "rebase: full state publication preserves body biases");
    }
    else
    {
        __ESBMC_assert(same_rebased_state(*destination_state, previous_state), "rebase: full state failure frame");
    }

    covariance_oracle::flatten(*destination_covariance, actual_P);
    for (unsigned i = 0; i < 15; ++i)
    {
        for (unsigned j = 0; j < 15; ++j)
        {
            Scalar expected_cell = previous_P[i * 15 + j];
            if (status == Status::success)
            {
                expected_cell = raw_P[i * 15 + j];
                if (i != j && (i < 6 || j < 6))
                {
                    unsigned const row = i < j ? i : j;
                    unsigned const column = i < j ? j : i;
                    expected_cell = Scalar{0.5} * raw_P[row * 15 + column] + Scalar{0.5} * raw_P[column * 15 + row];
                }
            }
            __ESBMC_assert(
                same(actual_P[i * 15 + j], expected_cell),
                "rebase: every covariance cell, affected-pair cleanup, untouched body block or prior output");
        }
    }

    if constexpr (!(alias & 1))
    {
        __ESBMC_assert(same_rebased_state(state, prior), "rebase: disjoint input state preserved");
    }
    if constexpr (!(alias & 2))
    {
        covariance_oracle::flatten(covariance, actual_P);
        bool input_preserved = true;
        for (unsigned i = 0; i < 15; ++i)
        {
            for (unsigned j = 0; j < 15; ++j)
            {
                input_preserved = same(actual_P[15 * i + j], old_P[15 * i + j]) && input_preserved;
            }
        }
        __ESBMC_assert(input_preserved, "rebase: complete disjoint covariance input preserved");
    }
    __ESBMC_assert(same_matrix(transform.rotation, old_transform.rotation) &&
                       same_vector(transform.translation, old_transform.translation),
                   "rebase: complete transform input preserved");
}
#endif

int main() { return 0; }
