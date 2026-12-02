// SPDX-License-Identifier: BSD-3-Clause
#define FORMAL_ESKF_PROOF_NAVIGATION 1
#if FORMAL_ESKF_PROOF_STARTUP_FRAME
#include "startup_frame.hpp"
#endif
#include "storage_zero.hpp"
#include "prior_contract.hpp"

void verify_session_prior_navigation(Session owner, Session::InitialNavigation prior, Input input,
                                     std::uint64_t arrival, Session::ContextInput context, startup_proof::Imu rates,
                                     State state, Covariance covariance, Tilt tilt, Status build, Status alignment,
                                     bool seeded, unsigned cell, Scalar norm, navigation_proof::Ned origin,
                                     Status geographic, session_proof::Height height, Status height_result,
                                     Scalar speed, Scalar sine, Scalar cosine)
{
    navigation_proof::produced_origin = origin;
    navigation_proof::origin_status = geographic;
    navigation_proof::produced_height = height;
    navigation_proof::height_status = height_result;
    startup_proof::Math::sqrt.first = speed;
    startup_proof::Math::sin.first = sine;
    startup_proof::Math::cos.first = cosine;
    check_session_prior(owner, prior, input, arrival, context, rates, state, covariance, tilt, build, alignment, seeded,
                        cell, norm);
}
