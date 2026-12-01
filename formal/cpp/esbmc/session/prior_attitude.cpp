// SPDX-License-Identifier: BSD-3-Clause

#include "prior_contract.hpp"

void verify_session_prior_attitude(Session owner, Session::InitialAttitude prior, Input input, std::uint64_t arrival,
                                   Session::ContextInput context, startup_proof::Imu rates, State state,
                                   Covariance covariance, Tilt tilt, Status build, Status alignment, bool seeded,
                                   unsigned cell, Scalar norm)
{
    check_session_prior(owner, prior, input, arrival, context, rates, state, covariance, tilt, build, alignment, seeded,
                        cell, norm);
}
