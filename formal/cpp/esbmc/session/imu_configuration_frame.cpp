// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

namespace configuration_frame_proof
{
using Imu = session_proof::Session::imu_history_type;
using Timing = formal_eskf::runtime::TimingParameters;

bool check_imu(Imu & owner, Timing request, formal_eskf::runtime::ImuTiming timing)
{
    auto const previous = owner.m_previous;
    auto const fusion = owner.m_fusion_time_us;
    auto const fault = owner.m_fault;
    auto const length = owner.m_samples.m_length;
    auto const count = owner.m_samples.m_count;
    auto const oldest = owner.m_samples.m_oldest;
    auto const write = owner.m_samples.m_write;

    bool const accepted = owner.configure(request, timing);
    __ESBMC_assert(session_proof::same_input(owner.m_previous, previous) && owner.m_fusion_time_us == fusion &&
                       owner.m_fault == fault,
                   "IMU configuration retains the complete previous input, fusion epoch and fault");
    if (accepted && length != owner.m_configuration.imu_length)
    {
        __ESBMC_assert(owner.m_samples.m_count == 0 && owner.m_samples.m_oldest == 0 && owner.m_samples.m_write == 0,
                       "Changed IMU allocation clears every ring cursor");
    }
    else
    {
        __ESBMC_assert(owner.m_samples.m_count == count && owner.m_samples.m_oldest == oldest &&
                           owner.m_samples.m_write == write,
                       "Rejected or unchanged IMU allocation retains every ring cursor");
    }
    return accepted;
}

} // namespace configuration_frame_proof

void verify_session_imu_configuration_frame(configuration_frame_proof::Imu owner,
                                            formal_eskf::runtime::TimingParameters request,
                                            formal_eskf::runtime::ImuTiming timing)
{
    configuration_frame_proof::check_imu(owner, request, timing);
}
