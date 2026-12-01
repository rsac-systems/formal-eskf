// SPDX-License-Identifier: BSD-3-Clause

#include "timing_oracle.hpp"
#include "support.hpp"

namespace imu_configuration_proof
{
using session_proof::Layout;
using Owner = session_proof::Session::imu_history_type;
using Timing = formal_eskf::runtime::TimingParameters;
using Profile = formal_eskf::runtime::ImuTiming;

bool check_configuration(Owner & owner, Timing request, Profile timing)
{
    auto const configuration = owner.m_configuration;
    auto const previous_timing = owner.m_timing;
    auto const length = owner.m_samples.m_length;
    auto expected = configuration;
    // The independent timing proof supplies the numerical domain and result.
    // This caller query executes both the real producer and the real configure.
    bool const eligible = owner.m_previous.time_us == 0 && owner.m_fault == Owner::Fault::none &&
                          formal_eskf::runtime::configure_timing(request, timing, Layout::imu_capacity, expected);

    bool const accepted = owner.configure(request, timing);
    __ESBMC_assert(accepted == eligible, "IMU configure admits exactly unstarted fault-free timing requests");
    if (accepted)
    {
        __ESBMC_assert(timing_proof::same(owner.m_configuration, expected) &&
                           imu_proof::same_timing(owner.m_timing, timing) &&
                           owner.m_samples.m_length == expected.imu_length && expected.imu_length >= 2 &&
                           expected.imu_length <= Layout::imu_capacity,
                       "IMU configure publishes all timing fields and the bounded active ring length");
    }
    else
    {
        __ESBMC_assert(timing_proof::same(owner.m_configuration, configuration) &&
                           imu_proof::same_timing(owner.m_timing, previous_timing) &&
                           owner.m_samples.m_length == length,
                       "Rejected IMU configure preserves all timing fields and the active ring length");
    }
    return accepted;
}
} // namespace imu_configuration_proof

void verify_session_imu_configuration(imu_configuration_proof::Owner owner,
                                      formal_eskf::runtime::TimingParameters request,
                                      formal_eskf::runtime::ImuTiming timing)
{
    imu_configuration_proof::check_configuration(owner, request, timing);
}
