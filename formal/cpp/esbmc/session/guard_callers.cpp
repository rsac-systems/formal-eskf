// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#include "frame_relation.hpp"

#ifndef FORMAL_ESKF_PROOF_GUARD_HEADING
#define FORMAL_ESKF_PROOF_GUARD_HEADING 0
#endif
#ifndef FORMAL_ESKF_PROOF_GUARD_ALIAS
#define FORMAL_ESKF_PROOF_GUARD_ALIAS 0
#endif

namespace guard_caller_proof
{
using namespace session_proof;
template <unsigned Rows, unsigned Columns> using Matrix = formal_eskf::linalg::Matrix<Backend, Rows, Columns>;
using Vector = Matrix<3, 1>;
using Column = Matrix<15, 1>;
using Row = Matrix<1, 15>;
using Rotation = Matrix<3, 3>;
using ScalarMatrix = Matrix<1, 1>;
using Quaternion = Session::quaternion_type;
using Result = formal_eskf::runtime::CovarianceGuardResult;

struct Replies
{
    Status admission, correction;
    Column cross, delta;
    Rotation rotation;
    Vector projected[2], working[2];
    double variance;
    Covariance covariance;
};

Replies const * supplied;
Covariance const * prior;
Covariance const * prior_before;
Covariance * output;
Covariance const * output_before;
Rotation const * basis;
Quaternion const * attitude;
Row expected_H;
Column expected_K;
std::array<Vector, 2> projected_gain;
double expected_noise;
unsigned validations, rotations, crosses, variances, products, corrections;

void unpublished()
{
    __ESBMC_assert(frame_relation::same_matrix(*prior, *prior_before) &&
                       frame_relation::same_matrix(*output, *output_before),
                   "Numerical guard preserves prior and output until correction publication");
}
} // namespace guard_caller_proof

namespace formal_eskf::runtime::detail
{
template <> Status guard_covariance_input<session_proof::Backend>(session_proof::Covariance const & covariance)
{
    using namespace guard_caller_proof;
    __ESBMC_assert(&covariance == prior && validations++ == 0 && rotations == 0 && crosses == 0 && variances == 0 &&
                       products == 0 && corrections == 0,
                   "Numerical guard validates the original covariance before all numerical producers");
    unpublished();
    return supplied->admission;
}
} // namespace formal_eskf::runtime::detail

#if FORMAL_ESKF_PROOF_GUARD_HEADING
namespace formal_eskf::so3
{
template <>
guard_caller_proof::Rotation to_rotation_matrix<session_proof::Backend>(guard_caller_proof::Quaternion const & q)
{
    using namespace guard_caller_proof;
    __ESBMC_assert(&q == attitude && validations == 1 && rotations++ == 0 && crosses == 0,
                   "Heading guard rotates the original admitted attitude before constructing its Down row");
    unpublished();
    return supplied->rotation;
}
} // namespace formal_eskf::so3
#endif

namespace formal_eskf::linalg
{
#if FORMAL_ESKF_PROOF_GUARD_HEADING
// These matrix results are unconstrained. Their arithmetic contracts remain
// separate dependencies; the caller must wire every coefficient and failure.
template <>
template <>
guard_caller_proof::Row Matrix<session_proof::Backend, 1, 15>::operator*
    <15>(session_proof::Covariance const & right) const
{
    using namespace guard_caller_proof;
    __ESBMC_assert(validations == 1 && rotations == 1 && crosses++ == 0 && variances == 0 && &right == prior &&
                       frame_relation::same_matrix(*this, expected_H),
                   "Heading variance starts with the Down-axis observation and the original full covariance");
    unpublished();
    Row result;
    for (unsigned i = 0; i < 15; ++i)
    {
        result(0, i) = supplied->cross(i);
    }
    return result;
}
#else
template <>
template <>
guard_caller_proof::Column Matrix<session_proof::Backend, 15, 15>::operator*
    <1>(guard_caller_proof::Column const & right) const
{
    using namespace guard_caller_proof;
    bool correct = true;
    for (unsigned i = 0; i < 15; ++i)
    {
        correct &= frame_relation::same(right(i), expected_H(0, i));
    }
    __ESBMC_assert(this == prior && validations == 1 && crosses++ == 0 && variances == 0 && correct,
                   "Translation cross covariance uses the original full prior and exact selected observation row");
    unpublished();
    return supplied->cross;
}

template <>
template <>
guard_caller_proof::Vector Matrix<session_proof::Backend, 3, 3>::operator*
    <1>(guard_caller_proof::Vector const & right) const
{
    using namespace guard_caller_proof;
    __ESBMC_assert(products < 4 && variances == 1 && corrections == 0,
                   "Translation projects and returns each gain block exactly once before correction");
    unsigned const block = products / 2;
    bool const inverse = products++ % 2 != 0;
    bool correct = true;
    for (unsigned row = 0; row < 3; ++row)
    {
        double const wanted = inverse ? projected_gain[block](row) : supplied->cross(3 * block + row);
        correct &= frame_relation::same(right(row), wanted);
        for (unsigned column = 0; column < 3; ++column)
        {
            correct &=
                frame_relation::same((*this)(row, column), inverse ? (*basis)(column, row) : (*basis)(row, column));
        }
    }
    __ESBMC_assert(correct,
                   "Translation gain applies the mask in local axes and returns it through the transposed basis");
    unpublished();
    return inverse ? supplied->working[block] : supplied->projected[block];
}
#endif

template <>
template <>
guard_caller_proof::ScalarMatrix Matrix<session_proof::Backend, 1, 15>::operator*
    <1>(guard_caller_proof::Column const & right) const
{
    using namespace guard_caller_proof;
    bool correct = true;
    for (unsigned i = 0; i < 15; ++i)
    {
#if FORMAL_ESKF_PROOF_GUARD_HEADING
        correct &= frame_relation::same((*this)(0, i), supplied->cross(i));
        correct &= frame_relation::same(right(i), expected_H(0, i));
#else
        correct &= frame_relation::same((*this)(0, i), expected_H(0, i));
        correct &= frame_relation::same(right(i), supplied->cross(i));
#endif
    }
    __ESBMC_assert(crosses == 1 && variances++ == 0 && products == 0 && corrections == 0 && correct,
                   "Guard variance completes the ordered observation-prior-observation product");
    unpublished();
    return ScalarMatrix::from_row_major({supplied->variance});
}
} // namespace formal_eskf::linalg

namespace formal_eskf::detail
{
template <>
Status apply_correction_gain<session_proof::Backend, 15, 1, CorrectionModel::arbitrary_h>(
    session_proof::Covariance const & covariance, guard_caller_proof::ScalarMatrix const & innovation,
    guard_caller_proof::Row const & H, guard_caller_proof::ScalarMatrix const & noise,
    guard_caller_proof::Column const & K, guard_caller_proof::Column & correction_output,
    session_proof::Covariance & covariance_output)
{
    using namespace guard_caller_proof;
    __ESBMC_assert(&covariance == prior && &covariance_output == output && corrections++ == 0 && variances == 1 &&
                       products == (FORMAL_ESKF_PROOF_GUARD_HEADING ? 0 : 4) &&
                       frame_relation::same(innovation(0), 0.) && frame_relation::same(noise(0), expected_noise) &&
                       frame_relation::same_matrix(H, expected_H) && frame_relation::same_matrix(K, expected_K),
                   "Guard correction uses zero innovation, exact noise, constrained gain and the original prior");
    unpublished();
    // The existing correction transaction owns success-only publication. Its
    // matching producer proof is required; no PSD or numerical accuracy is assumed.
    if (succeeded(supplied->correction))
    {
        correction_output = supplied->delta;
        covariance_output = supplied->covariance;
    }
    return supplied->correction;
}
} // namespace formal_eskf::detail

void verify_continuity_guard_caller(session_proof::Covariance covariance, session_proof::Covariance initial_output,
                                    guard_caller_proof::Rotation rotation, guard_caller_proof::Quaternion q,
                                    std::array<bool, 6> unavailable, std::size_t axis, double limit, double noise,
                                    guard_caller_proof::Replies replies)
{
    using namespace guard_caller_proof;
    static_assert(FORMAL_ESKF_PROOF_GUARD_HEADING == 0 || FORMAL_ESKF_PROOF_GUARD_HEADING == 1);
    static_assert(FORMAL_ESKF_PROOF_GUARD_ALIAS == 0 || FORMAL_ESKF_PROOF_GUARD_ALIAS == 1);
    auto const covariance_before = covariance;
    auto const initial_before = initial_output;
    auto const q_before = q;
    auto const rotation_before = rotation;
    auto const mask_before = unavailable;
    Covariance & destination = FORMAL_ESKF_PROOF_GUARD_ALIAS ? covariance : initial_output;
    auto const destination_before = destination;
    supplied = &replies;
    prior = &covariance;
    prior_before = &covariance_before;
    output = &destination;
    output_before = &destination_before;
    basis = &rotation;
    attitude = &q;
    expected_H = {};
    expected_K = {};
    projected_gain = {};
    validations = rotations = crosses = variances = products = corrections = 0;
    Result expected;
    expected.status = replies.admission;
    unsigned wanted_variances = 0, wanted_products = 0, wanted_rotations = 0, wanted_corrections = 0;

    bool finite_input = std::isfinite(limit);
#if FORMAL_ESKF_PROOF_GUARD_HEADING
    finite_input &= std::isfinite(noise);
    for (unsigned i = 0; i < 4; ++i)
    {
        finite_input &= std::isfinite(q.coefficients()(i));
    }
    bool const valid = limit >= 0. && noise > 0.;
#else
    for (unsigned i = 0; i < 3; ++i)
    {
        for (unsigned j = 0; j < 3; ++j)
        {
            finite_input &= std::isfinite(rotation(i, j));
        }
    }
    bool const valid = axis < 6 && limit > 0.;
#endif
    if (succeeded(expected.status))
    {
        if (!finite_input)
        {
            expected.status = Status::non_finite_input;
        }
        else if (!valid)
        {
            expected.status = Status::domain_error;
        }
#if !FORMAL_ESKF_PROOF_GUARD_HEADING
        else if (!unavailable[axis])
        {
        }
#endif
        else
        {
            wanted_variances = 1;
#if FORMAL_ESKF_PROOF_GUARD_HEADING
            wanted_rotations = 1;
            for (unsigned i = 0; i < 3; ++i)
            {
                expected_H(0, 6 + i) = replies.rotation(2, i);
            }
#else
            for (unsigned i = 0; i < 3; ++i)
            {
                expected_H(0, 3 * (axis / 3) + i) = rotation(axis % 3, i);
            }
#endif
            if (!std::isfinite(replies.variance))
            {
                expected.status = Status::non_finite_result;
            }
            else if (replies.variance < 0.)
            {
                expected.status = Status::domain_error;
            }
            else if (replies.variance > limit)
            {
                expected_noise = FORMAL_ESKF_PROOF_GUARD_HEADING ? noise : 10. * replies.variance;
                double const innovation = replies.variance + expected_noise;
                if (!std::isfinite(innovation) || !(innovation > 0.))
                {
                    expected.status = Status::non_finite_result;
                }
                else
                {
#if FORMAL_ESKF_PROOF_GUARD_HEADING
                    for (unsigned i = 0; i < 3; ++i)
                    {
                        expected_K(6 + i) = replies.rotation(2, i) * (replies.variance / innovation);
                    }
#else
                    wanted_products = 4;
                    for (unsigned block = 0; block < 2; ++block)
                    {
                        for (unsigned i = 0; i < 3; ++i)
                        {
                            projected_gain[block](i) =
                                unavailable[3 * block + i] ? replies.projected[block](i) / innovation : 0.;
                            expected.affected[3 * block + i] = projected_gain[block](i) != 0.;
                            expected_K(3 * block + i) = replies.working[block](i);
                        }
                    }
#endif
                    wanted_corrections = 1;
                    expected.status = replies.correction;
                    expected.applied = succeeded(expected.status);
                    if (!expected.applied)
                    {
                        expected.affected = {};
                    }
                }
            }
        }
    }

#if FORMAL_ESKF_PROOF_GUARD_HEADING
    auto const actual = formal_eskf::runtime::regularize_heading_covariance(covariance, q, limit, noise, destination);
    (void)axis;
#else
    auto const actual = formal_eskf::runtime::regularize_translation_covariance(covariance, rotation, unavailable, axis,
                                                                                limit, destination);
    (void)noise;
#endif
    __ESBMC_assert(
        actual.status == expected.status && actual.applied == expected.applied &&
            actual.affected == expected.affected && validations == 1 && rotations == wanted_rotations &&
            crosses == wanted_variances && variances == wanted_variances && products == wanted_products &&
            corrections == wanted_corrections,
        "Numerical guard preserves admission/no-op/failure precedence and exact affected-direction reporting");
    __ESBMC_assert(
        frame_relation::same_matrix(destination, expected.applied ? replies.covariance : destination_before) &&
            (FORMAL_ESKF_PROOF_GUARD_ALIAS ? frame_relation::same_matrix(initial_output, initial_before)
                                           : frame_relation::same_matrix(covariance, covariance_before)),
        "Numerical guard publishes only a successful correction and preserves its other covariance owner");
    __ESBMC_assert(frame_relation::same_matrix(rotation, rotation_before) && unavailable == mask_before &&
                       frame_relation::same_matrix(q.coefficients(), q_before.coefficients()),
                   "Numerical guard retains every borrowed basis, mask and attitude field");
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
