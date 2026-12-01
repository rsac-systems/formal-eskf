// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#include "vertical_reset_contract.hpp"

using session_proof::Input;
using session_proof::same;
using session_proof::same_context;
using session_proof::same_source;
using session_proof::Scalar;
using session_proof::Session;

void check_session_admission_frame(Session & owner, Input input, std::uint64_t arrival, unsigned cell)
{
    __ESBMC_assume(cell < 225);
    auto const state = owner.m_state;
    Scalar covariance[225];
    covariance_oracle::flatten(owner.m_covariance, covariance);
    startup_proof::Snapshot startup;
    startup_proof::capture(owner.m_startup, startup);
    auto const context = owner.m_context;
    auto const imu_context = owner.m_imu_context;
    auto const source = owner.m_filtered_imu_source;
    auto const diagnostic_source = owner.m_diagnostic_imu_source;
    auto const admissions = owner.m_imu_admissions;
    auto const rejections = owner.m_imu_rejections;
    auto const raw_time = owner.m_imu_raw_time_us;
    auto const arrival_time = owner.m_imu_arrival_time_us;
    auto const seed_time = owner.m_seed_time_us;
    auto const covariance_time = owner.m_covariance_time_us;
    auto const operation = owner.m_operation;
    auto const configured = owner.m_configured;
    auto const length = owner.m_observations.m_context.m_length;
    auto const count = owner.m_observations.m_context.m_count;
    auto const oldest = owner.m_observations.m_context.m_oldest;
    auto const write = owner.m_observations.m_context.m_write;

    (void)owner.accept_imu(input, arrival);

    Scalar actual[225];
    covariance_oracle::flatten(owner.m_covariance, actual);
    __ESBMC_assert(startup_proof::same_state(owner.m_state, state) && same(actual[cell], covariance[cell]) &&
                       owner.m_seed_time_us == seed_time && owner.m_covariance_time_us == covariance_time,
                   "Admission preserves every main estimate coefficient and seed epoch");
    startup_proof::same_owner(owner.m_startup, startup);
    __ESBMC_assert(
        same_context(owner.m_imu_context, imu_context) &&
            same_context({0, owner.m_context.land, owner.m_context.vehicle}, {0, context.land, context.vehicle}) &&
            same_source(owner.m_filtered_imu_source, source) &&
            same_source(owner.m_diagnostic_imu_source, diagnostic_source),
        "Admission preserves startup source and complete land/vehicle context");
    __ESBMC_assert(owner.m_imu_admissions == admissions && owner.m_imu_rejections == rejections &&
                       owner.m_imu_raw_time_us == raw_time && owner.m_imu_arrival_time_us == arrival_time &&
                       owner.m_operation == operation && owner.m_configured == configured,
                   "Admission leaves caller diagnostics and configuration ownership unchanged");
    auto const & ring = owner.m_observations.m_context;
    __ESBMC_assert(ring.m_length == length && ring.m_count == count && ring.m_oldest == oldest && ring.m_write == write,
                   "Admission preserves the context storage metadata used by the later seed transaction");
}

void verify_session_admission_frame(Session owner, Input input, std::uint64_t arrival, unsigned cell)
{
    check_session_admission_frame(owner, input, arrival, cell);
}
