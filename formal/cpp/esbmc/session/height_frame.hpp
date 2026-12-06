// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "support.hpp"
#include "../height_state_support.hpp"

namespace session_proof
{
using Height = Session::height_type;
static_assert(std::is_same_v<Height::Parameters, height_proof::Manager::Parameters>);

inline bool same_height_aid(Height::Session const & a, Height::Session const & b)
{
    auto const & x = a.fusion;
    auto const & y = b.fusion;
    unsigned equal = height_proof::same_bias(a.bias, b.bias);
    equal &= (x.status == y.status);
    equal &= (x.decision == y.decision);
    equal &= (x.diagnostics_valid == y.diagnostics_valid);
    equal &= (same(x.innovation(0), y.innovation(0)));
    equal &= (same(x.innovation_variance(0), y.innovation_variance(0)));
    equal &= (same(x.test_ratio(0), y.test_ratio(0)));
    equal &= (same(a.fusion_innovation, b.fusion_innovation));
    equal &= (a.innovation_limited == b.innovation_limited);
    equal &= (a.sample_time == b.sample_time);
    equal &= (a.data_time == b.data_time);
    equal &= (a.progress_time == b.progress_time);
    equal &= (a.fused_time == b.fused_time);
    equal &= (a.reset_time == b.reset_time);
    equal &= (a.logical_stream_id == b.logical_stream_id);
    equal &= (a.device_id == b.device_id);
    equal &= (a.calibration_count == b.calibration_count);
    equal &= (a.generation == b.generation);
    equal &= (a.active == b.active);
    equal &= (a.fusion_reset == b.fusion_reset);
    equal &= (a.fault == b.fault);
    equal &= (a.stop_reason == b.stop_reason);
    return equal;
}

inline bool same_height(Height const & a, Height const & b)
{
    unsigned equal = height_proof::same_parameters(a.m_parameters, b.m_parameters);
    equal &= (same_height_aid(a.m_sessions[0], b.m_sessions[0]));
    equal &= (same_height_aid(a.m_sessions[1], b.m_sessions[1]));
    equal &= (a.m_reference == b.m_reference);
    equal &= (same(a.m_origin_altitude, b.m_origin_altitude));
    equal &= (same(a.m_barometer_lpf, b.m_barometer_lpf));
    equal &= (a.m_barometer_samples == b.m_barometer_samples);
    equal &= (a.m_started == b.m_started);
    equal &= (a.m_tick == b.m_tick);
    equal &= (a.m_last_height_progress == b.m_last_height_progress);
    equal &= (a.m_gnss_reference_initialized == b.m_gnss_reference_initialized);
    equal &= (height_proof::same_precision(a.m_precision, b.m_precision));
    return equal;
}

inline void check_empty_height(Height const & height, Height const & before, std::uint64_t epoch, Scalar origin = 0)
{
    __ESBMC_assert(height_proof::same_parameters(height.m_parameters, before.m_parameters) &&
                       height_proof::same_precision(height.m_precision, before.m_precision) &&
                       height.m_reference == Height::Source::none && same(height.m_origin_altitude, origin) &&
                       same(height.m_barometer_lpf, Scalar{0}) && height.m_barometer_samples == 0 &&
                       height.m_started == epoch && height.m_tick == 0 && height.m_last_height_progress == 0 &&
                       !height.m_gnss_reference_initialized,
                   "Prepared startup height uses its supplied origin without fabricating aiding progress");
    for (unsigned source = 0; source < 2; ++source)
    {
        auto const & aid = height.m_sessions[source];
        auto const & bias = aid.bias;
        __ESBMC_assert(
            same(bias.value, Scalar{0}) && same(bias.variance, Scalar{0}) &&
                same(bias.maximum_variance, before.m_parameters.bias.initial_maximum_variance) &&
                same(bias.dt, before.m_parameters.bias.initial_interval_s) && same(bias.signed_ratio, Scalar{0}) &&
                same(bias.positive_time, Scalar{0}) && same(bias.negative_time, Scalar{0}) &&
                aid.fusion.status == Status::success &&
                aid.fusion.decision == formal_eskf::runtime::FusionDecision::failed && !aid.fusion.diagnostics_valid &&
                same(aid.fusion.innovation(0), Scalar{0}) && same(aid.fusion.innovation_variance(0), Scalar{0}) &&
                same(aid.fusion.test_ratio(0), Scalar{0}) && same(aid.fusion_innovation, Scalar{0}) &&
                !aid.innovation_limited && aid.sample_time == 0 && aid.data_time == 0 && aid.progress_time == 0 &&
                aid.fused_time == 0 && aid.reset_time == 0 && aid.logical_stream_id == 0 && aid.device_id == 0 &&
                aid.calibration_count == 0 && aid.generation == 0 && !aid.active && !aid.fusion_reset && !aid.fault &&
                aid.stop_reason == Height::StopReason::none,
            "Prepared startup height clears both source histories and uses the configured initial bias values");
    }
}
} // namespace session_proof
