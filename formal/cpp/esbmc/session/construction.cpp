// SPDX-License-Identifier: BSD-3-Clause

#define FORMAL_ESKF_PROOF_CONSTRUCTION_SUMMARIES 1
#include "construction_support.hpp"

void check_session_construction(session_proof::Session::Parameters const & parameters, bool accepted_parameters,
                                double lower_power, double upper_power)
{
    using namespace construction_proof;
    parameters_accepted = accepted_parameters;
    requested_parameters = &parameters;
    parameter_calls = scalar_zeros = vector_zeros = rotation_zeros = covariance_zeros = 0;
    power = {lower_power, upper_power};

    Session owner{parameters};

    __ESBMC_assert(parameter_calls == 1 && scalar_zeros > 0 && vector_zeros > 0 && rotation_zeros > 0 &&
                       covariance_zeros > 0,
                   "Construction exercises its qualified validator and storage boundaries");
    __ESBMC_assert(!owner.m_initialized && !owner.m_configured && owner.m_time_us == 0 && owner.m_seed_time_us == 0 &&
                       owner.m_covariance_time_us == 0 && owner.m_phase == Session::Phase::idle &&
                       owner.m_imu_admissions == 0 && owner.m_imu_context.time_us == 0,
                   "Construction establishes unseeded epochs and the idle startup boundary");
    auto const & ring = owner.m_observations.m_context;
    __ESBMC_assert(ring.m_length == session_proof::Layout::context_capacity && ring.m_count == 0 &&
                       ring.m_oldest == 0 && ring.m_write == 0,
                   "Construction establishes the fresh context-ring metadata required by seeding");
    __ESBMC_assert(owner.m_imu_history.m_previous.time_us == 0 && owner.m_observations.m_seed_time_us == 0 &&
                       owner.m_output.m_current.time_us == 0 && owner.m_continuity.m_state.epoch_us == 0,
                   "Construction leaves every seed participant without an epoch");
}

void verify_session_construction(session_proof::Session::Parameters parameters, bool accepted_parameters,
                                 double lower_power, double upper_power)
{
    check_session_construction(parameters, accepted_parameters, lower_power, upper_power);
}
