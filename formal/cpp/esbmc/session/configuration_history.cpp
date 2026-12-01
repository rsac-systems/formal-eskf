// SPDX-License-Identifier: BSD-3-Clause

#include "configuration_array.hpp"
#include "configuration_samples.hpp"

namespace configuration_history_proof
{
using Imu = session_proof::Session::imu_history_type;
using Output = session_proof::Session::output_predictor_type;
using Timing = formal_eskf::runtime::TimingParameters;

bool check_imu(Imu & owner, Timing request, formal_eskf::runtime::ImuTiming timing)
{
    static_assert(
        std::is_same_v<decltype(owner.m_samples.m_samples), std::FormalEskfConfigurationArray<Imu::interval_type, 64>>);
    auto const length = owner.m_samples.m_length;
    owner.m_samples.m_samples.fill_calls = 0; // Observation starts at this call boundary.

    bool const accepted = owner.configure(request, timing);
    bool const changed = accepted && length != owner.m_samples.m_length;
    __ESBMC_assert(owner.m_samples.m_samples.fill_calls == static_cast<unsigned>(changed),
                   "IMU configuration fills the complete array exactly on accepted length change");
    if (changed)
    {
        __ESBMC_assert(configuration_storage_proof::default_sample(owner.m_samples.m_samples.last_fill),
                       "IMU whole-array fill forwards every required default");
    }
    return accepted;
}

bool check_output(Output & owner, Timing request)
{
    static_assert(
        std::is_same_v<decltype(owner.m_history.m_samples), std::FormalEskfConfigurationArray<Output::Sample, 64>>);
    auto const length = owner.m_history.m_length;
    owner.m_history.m_samples.fill_calls = 0;

    bool const accepted = owner.configure(request);
    bool const changed = accepted && length != owner.m_history.m_length;
    __ESBMC_assert(owner.m_history.m_samples.fill_calls == static_cast<unsigned>(changed),
                   "Output configuration fills the complete array exactly on accepted length change");
    if (changed)
    {
        __ESBMC_assert(configuration_storage_proof::default_sample(owner.m_history.m_samples.last_fill),
                       "Output whole-array fill forwards every required default");
    }
    return accepted;
}
} // namespace configuration_history_proof

void verify_session_imu_configuration_history(configuration_history_proof::Imu owner,
                                              formal_eskf::runtime::TimingParameters request,
                                              formal_eskf::runtime::ImuTiming timing)
{
    configuration_history_proof::check_imu(owner, request, timing);
}

void verify_session_output_configuration_history(configuration_history_proof::Output owner,
                                                 formal_eskf::runtime::TimingParameters request)
{
    configuration_history_proof::check_output(owner, request);
}
