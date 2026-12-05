// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#include "frame_relation.hpp"

#ifndef FORMAL_ESKF_PROOF_GUARD_ALIAS
#define FORMAL_ESKF_PROOF_GUARD_ALIAS 0
#endif

namespace guard_apply_proof
{
using namespace session_proof;
using Column = formal_eskf::linalg::Matrix<Backend, 15, 1>;
using Row = formal_eskf::linalg::Matrix<Backend, 1, 15>;
using ScalarMatrix = formal_eskf::linalg::Matrix<Backend, 1, 1>;

struct Replies
{
    Column delta;
    Covariance gain_product, joseph, finished;
    Status finish_status;
};

Replies const * replies;
Covariance const * prior;
Covariance const * prior_before;
Covariance * output;
Covariance const * output_before;
Column const * gain;
Column * delta_output;
Column const * delta_before;
Row const * observation;
ScalarMatrix const * residual;
ScalarMatrix const * noise;
Covariance expected_transform;
unsigned products, joseph_calls, finish_calls;

void unpublished()
{
    __ESBMC_assert(frame_relation::same_matrix(*prior, *prior_before) &&
                       frame_relation::same_matrix(*output, *output_before) &&
                       frame_relation::same_matrix(*delta_output, *delta_before),
                   "Guard apply retains prior and both outputs until all producers succeed");
}
} // namespace guard_apply_proof

namespace formal_eskf::linalg
{
template <>
template <>
guard_apply_proof::Column Matrix<session_proof::Backend, 15, 1>::operator*
    <1>(guard_apply_proof::ScalarMatrix const & right) const
{
    using namespace guard_apply_proof;
    __ESBMC_assert(this == gain && &right == residual && products++ == 0 && joseph_calls == 0 && finish_calls == 0,
                   "Guard apply forms the error with the original final gain and residual");
    unpublished();
    return replies->delta;
}

template <>
template <>
session_proof::Covariance Matrix<session_proof::Backend, 15, 1>::operator*
    <15>(guard_apply_proof::Row const & right) const
{
    using namespace guard_apply_proof;
    __ESBMC_assert(this == gain && &right == observation && products++ == 1 && joseph_calls == 0 && finish_calls == 0,
                   "Guard apply forms its transform with the same final gain and original observation");
    unpublished();
    return replies->gain_product;
}
} // namespace formal_eskf::linalg

namespace formal_eskf::detail
{
template <>
session_proof::Covariance correction_joseph<CorrectionModel::arbitrary_h, session_proof::Backend, 15, 1>(
    session_proof::Covariance const & covariance, session_proof::Covariance const & transform,
    guard_apply_proof::Column const & K, guard_apply_proof::ScalarMatrix const & V)
{
    using namespace guard_apply_proof;
    __ESBMC_assert(&covariance == prior && &K == gain && &V == noise &&
                       frame_relation::same_matrix(transform, expected_transform) && products == 2 &&
                       joseph_calls++ == 0 && finish_calls == 0,
                   "Guard apply sends the original prior gain noise and identity-minus-gain observation to Joseph");
    unpublished();
    return replies->joseph;
}

template <>
Status finish_covariance<session_proof::Backend, 15>(session_proof::Covariance & candidate,
                                                     session_proof::Covariance & result)
{
    using namespace guard_apply_proof;
    __ESBMC_assert(&candidate == &result && &candidate != prior && &candidate != output &&
                       frame_relation::same_matrix(candidate, replies->joseph) && joseph_calls == 1 &&
                       finish_calls++ == 0,
                   "Guard apply finishes a private Joseph candidate before publishing either output");
    unpublished();
    // A producer may modify its private scratch even on failure. The caller
    // must not publish it merely because the candidate was written.
    candidate = replies->finished;
    return replies->finish_status;
}
} // namespace formal_eskf::detail

void verify_continuity_guard_apply(session_proof::Covariance covariance, session_proof::Covariance previous,
                                   guard_apply_proof::Column K, guard_apply_proof::Row H,
                                   guard_apply_proof::ScalarMatrix r, guard_apply_proof::ScalarMatrix V,
                                   guard_apply_proof::Column delta, guard_apply_proof::Replies supplied)
{
    using namespace guard_apply_proof;
    auto const old_covariance = covariance;
    auto const old_K = K;
    auto const old_H = H;
    auto const old_r = r;
    auto const old_V = V;
    auto const old_delta = delta;
#if FORMAL_ESKF_PROOF_GUARD_ALIAS
    auto & covariance_output = covariance;
#else
    auto & covariance_output = previous;
#endif
    auto const old_output = covariance_output;
    bool admissible = true;
    for (unsigned row = 0; row < 15; ++row)
    {
        admissible &= std::isfinite(supplied.delta(row));
        for (unsigned column = 0; column < 15; ++column)
        {
            double const coefficient = (row == column ? 1. : 0.) - supplied.gain_product(row, column);
            expected_transform(row, column) = coefficient;
            admissible &= std::isfinite(coefficient);
        }
    }

    replies = &supplied;
    prior = &covariance;
    prior_before = &old_covariance;
    output = &covariance_output;
    output_before = &old_output;
    gain = &K;
    observation = &H;
    residual = &r;
    noise = &V;
    delta_output = &delta;
    delta_before = &old_delta;
    products = joseph_calls = finish_calls = 0;
    auto const status = formal_eskf::detail::apply_correction_gain(covariance, r, H, V, K, delta, covariance_output);
    auto const expected_status = admissible ? supplied.finish_status : Status::non_finite_result;
    __ESBMC_assert(status == expected_status && products == 2 && joseph_calls == unsigned(admissible) &&
                       finish_calls == unsigned(admissible),
                   "Guard apply checks finite error and transform before Joseph and preserves finish status");
    __ESBMC_assert(status == Status::success ? frame_relation::same_matrix(delta, supplied.delta) &&
                                                   frame_relation::same_matrix(covariance_output, supplied.finished)
                                             : frame_relation::same_matrix(delta, old_delta) &&
                                                   frame_relation::same_matrix(covariance_output, old_output),
                   "Guard apply publishes both complete outputs only on success including an aliased prior");
    __ESBMC_assert(frame_relation::same_matrix(K, old_K) && frame_relation::same_matrix(H, old_H) &&
                       frame_relation::same_matrix(r, old_r) && frame_relation::same_matrix(V, old_V),
                   "Guard apply retains every borrowed gain observation residual and noise coefficient");
#if !FORMAL_ESKF_PROOF_GUARD_ALIAS
    __ESBMC_assert(frame_relation::same_matrix(covariance, old_covariance),
                   "Guard apply retains the disjoint original prior");
#else
    (void)previous;
#endif
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
