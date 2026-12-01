// SPDX-License-Identifier: BSD-3-Clause
#include "height_frame.hpp"

using namespace session_proof;

void check_session_prior_height(Height & owner, std::uint64_t epoch, Scalar altitude)
{
    auto const before = owner;
    bool const eligible = epoch != 0 && before.valid_parameters() && before.valid_altitude(altitude);
    auto const status = owner.initialize(epoch, altitude);
    __ESBMC_assert(status == (eligible ? Status::success : Status::domain_error),
                   "Prior height initialization uses its configuration, time and altitude admission predicates");
    if (status == Status::success)
    {
        check_empty_height(owner, before, epoch, altitude);
    }
    else
    {
        __ESBMC_assert(same_height(owner, before), "Rejected prior height initialization preserves every field");
    }
}

void verify_session_prior_height(Height owner, std::uint64_t epoch, Scalar altitude)
{
    check_session_prior_height(owner, epoch, altitude);
}
