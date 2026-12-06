// SPDX-License-Identifier: BSD-3-Clause

#define main height_process_unused_main
#include "../../formal/cpp/esbmc/height_process.cpp"
#undef main
#include <cstdio>
#include <cstdlib>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible session height-process witness"); }

float nondet_float() { std::abort(); }

int main()
{
    for (unsigned scenario = 0; scenario < 13; ++scenario)
    {
        Manager owner{height_proof::parameters()};
        owner.m_origin_altitude = 100;
        owner.m_started = owner.m_tick = owner.m_last_height_progress = 1;
        owner.m_barometer_lpf = 5;
        owner.m_barometer_samples = height_proof::warmup_samples + 1;
        owner.m_reference = barometer ? Source::gnss : Source::barometer;
        for (auto & aid : owner.m_sessions)
        {
            aid.active = true;
            aid.bias.value = 7;
            aid.bias.variance = 2;
            aid.sample_time = aid.data_time = aid.progress_time = 1;
        }
        if (scenario == 8)
        {
            owner.m_sessions[FORMAL_ESKF_PROOF_HEIGHT_SOURCE].active = false;
            owner.m_reference = Source::none;
        }
        State state, fused, limited;
        Covariance P, fused_P;
        for (unsigned row = 0; row < 15; ++row)
        {
            for (unsigned column = 0; column < 15; ++column)
            {
                P(row, column) = Scalar(1 + row * 15 + column);
                fused_P(row, column) = Scalar(501 + row * 15 + column);
            }
        }
        state.p_n = decltype(state.p_n)::from_row_major({1, 2, 3});
        fused.p_n = decltype(state.p_n)::from_row_major({4, 5, 6});
        limited.p_n = decltype(state.p_n)::from_row_major({7, 8, 9});
        Scalar const height_variance = scenario == 10   ? std::numeric_limits<Scalar>::quiet_NaN()
                                       : scenario == 11 ? Scalar{-1}
                                       : scenario == 12 ? Scalar{0}
                                                        : Scalar{17};
#if !FORMAL_ESKF_PROOF_HEIGHT_GEOGRAPHIC
        P(2, 2) = height_variance;
#endif
        Sample sample;
        sample.time_us = 100;
        sample.device_id = 17;
        sample.altitude = 5;
        sample.variance = 1;
        Result result;
        Management admitted, prepared;
        admitted.manager = prepared.manager = owner;
        Phase reset, recovered;
        reset.manager = recovered.manager = owner;
        reset.state = fused;
        reset.covariance = fused_P;
        Measurement measurement;
        measurement.fusion.status = scenario == 2 ? Status::non_finite_result : Status::success;
        measurement.fusion.decision = scenario == 1 ? formal_eskf::runtime::FusionDecision::rejected
                                                    : formal_eskf::runtime::FusionDecision::fused;
        measurement.fusion.diagnostics_valid = true;
        measurement.fusion.innovation(0) = 9;
        measurement.fusion_innovation(0) = 8;
        measurement.fusion.test_ratio(0) = Scalar{0.25};
        Bias learned{height_proof::parameters().bias};
        learned.value = 20;
        auto const limit = scenario == 9 ? Status::non_finite_result : Status::success;
        auto const prediction = scenario == 4 ? Status::non_finite_input : Status::success;
        auto const observation = scenario == 6 ? Status::domain_error : Status::success;
#if FORMAL_ESKF_PROOF_HEIGHT_GEOGRAPHIC
        Projection projection;
        projection.reference = 123;
        projection.variance = height_variance;
        for (unsigned column = 0; column < 15; ++column)
        {
            projection.H(0, column) = Scalar(11 + column);
            projection.product(0, column) = Scalar(41 + column);
        }
#endif
        verify_height_process(owner, state, P, sample, 100, result, Permissions{}, Acceleration{}, false, true,
                              admitted, prepared, reset, recovered, measurement, fused, fused_P, limited, limit,
                              learned, scenario != 3, scenario != 5, true, scenario == 7, prediction, Scalar{98},
                              observation, Scalar{100}
#if FORMAL_ESKF_PROOF_HEIGHT_GEOGRAPHIC
                              ,
                              projection
#endif
        );
    }
}
