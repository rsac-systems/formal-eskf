// SPDX-License-Identifier: BSD-3-Clause

// Fixed, reachable controls for the symbolic process oracle. These do not
// replace arbitrary-input owner or producer proofs.
#define main height_unused_main
#include "../../formal/cpp/esbmc/height_process.cpp"
#undef main

void verify_height_process_witness()
{
    Manager owner{height_proof::parameters()};
    owner.m_origin_altitude = Scalar{100};
    owner.m_started = owner.m_tick = owner.m_last_height_progress = 1;
    owner.m_barometer_lpf = Scalar{5};
    owner.m_barometer_samples = height_proof::warmup_samples + 1;
    owner.m_reference = barometer ? Source::gnss : Source::barometer;
    for (auto & aid : owner.m_sessions)
    {
        aid.active = true;
        aid.bias.value = Scalar{7};
        aid.bias.variance = Scalar{2};
        aid.sample_time = aid.data_time = aid.progress_time = 1;
    }

    State state, fused, limited;
    Covariance P, fused_P;
    state.p_n(2) = Scalar{2};
    P(2, 2) = Scalar{1};
    fused.p_n(2) = Scalar{3};
    limited.p_n(2) = Scalar{4};
    fused_P(2, 2) = Scalar{0.5};
    Sample sample;
    sample.time_us = 100;
    sample.device_id = 17;
    sample.altitude = Scalar{5};
    sample.variance = Scalar{1};
    sample.qualified = true;
    Result result;
    Management admitted, prepared;
    Phase reset, recovered;
    Measurement measurement;
    measurement.fusion.status = Status::success;
    measurement.fusion.decision = formal_eskf::runtime::FusionDecision::fused;
    measurement.fusion.diagnostics_valid = true;
    measurement.fusion.innovation(0) = Scalar{9};
    measurement.fusion_innovation(0) = Scalar{8};
    measurement.fusion.test_ratio(0) = Scalar{0.25};
    Bias learned{height_proof::parameters().bias};
    learned.value = Scalar{20};

    bool const stale = FORMAL_ESKF_PROOF_WITNESS == 3;
    if (stale)
    {
        owner.m_sessions[FORMAL_ESKF_PROOF_HEIGHT_SOURCE].active = false;
        owner.m_reference = Source::none;
    }
    admitted.manager = prepared.manager = owner;
    auto const limit_status = FORMAL_ESKF_PROOF_WITNESS == 1 ? Status::non_finite_result : Status::success;
    bool const numerical_reset = FORMAL_ESKF_PROOF_WITNESS == 2;
    reset.manager = owner;
    reset.state = fused;
    reset.covariance = fused_P;

    __ESBMC_assert(height_proof::history_domain(owner, 100) && height_proof::history_domain(admitted.manager, 100) &&
                       height_proof::history_domain(prepared.manager, 100) &&
                       height_proof::history_domain(reset.manager, 100) &&
                       height_proof::history_domain(recovered.manager, 100) && height_proof::bias_domain(learned),
                   "Height witness: chronology and producer domains are feasible");
    __ESBMC_assert(height_proof::control_domain(owner) && height_proof::control_domain(admitted.manager) &&
                       height_proof::control_domain(prepared.manager) && height_proof::control_domain(reset.manager) &&
                       height_proof::control_domain(recovered.manager),
                   "Height witness: all owner premises are feasible");

    verify_height_process(owner, state, P, sample, 100, result, Permissions{}, Acceleration{}, false, true, admitted,
                          prepared, reset, recovered, measurement, fused, fused_P, limited, limit_status, learned, true,
                          true, !stale, numerical_reset, Status::success, Scalar{98}, Status::success, Scalar{100});
}

#if FORMAL_ESKF_TEST_NATIVE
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "infeasible height witness"); }

// No transcendental summary is needed by this fixed owner witness.
float nondet_float() { std::abort(); }

int main() { verify_height_process_witness(); }
#else
int main() { return 0; }
#endif
