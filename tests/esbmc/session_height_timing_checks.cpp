// SPDX-License-Identifier: BSD-3-Clause

// Both proof-support includes must resolve the same public header, including
// the deliberately mutated overlay used by semantic negative controls.
#define FORMAL_ESKF_PROOF_HEIGHT_HEADER <formal_eskf/runtime/sensors/height/height_aiding.hpp>
#include "../../formal/cpp/esbmc/session/height_timing.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible height timing witness"); }

float nondet_float() { std::abort(); }

struct Case
{
    char const * name;
    std::int32_t period_us, lag_ms;
    bool accepted;
    unsigned count;
};

void witness(Case const & test)
{
    using namespace session_proof;
    formal_eskf::runtime::TimingParameters request{test.period_us, test.lag_ms, -1, 0, 1};
    // Source offsets belong to the shared timing validator, not warmup sizing.
    verify_session_height_warmup(request, 37);
    unsigned count = 37;
    bool const accepted = Height::warmup_count(request, count);
    __ESBMC_assert(accepted == test.accepted && count == (accepted ? test.count : 37), test.name);

    for (auto started : {std::uint64_t{0}, std::uint64_t{17}})
    {
        Height owner{profile::height_parameters<Height>()};
        owner.m_parameters.barometer_warmup_samples = 37;
        owner.m_parameters.bias.minimum_variance = -0.;
        owner.m_parameters.gate_sigma = std::numeric_limits<double>::infinity();
        owner.m_started = started;
        owner.m_reference = Height::Source::gnss;
        owner.m_gnss_reference_initialized = true;
        owner.m_origin_altitude = 123.;
        owner.m_barometer_lpf = -0.;
        owner.m_barometer_samples = 23;
        owner.m_tick = 29;
        owner.m_last_height_progress = 31;
        owner.m_precision = {-0., std::numeric_limits<double>::quiet_NaN()};
        for (unsigned source = 0; source < 2; ++source)
        {
            auto & aid = owner.m_sessions[source];
            aid.bias.variance = 41 + source;
            aid.generation = 43 + source;
            aid.logical_stream_id = static_cast<std::uint8_t>(47 + source);
            aid.active = true;
            aid.fusion.diagnostics_valid = true;
            aid.fusion.innovation(0) = -0.;
        }
        height_timing_proof::check_configuration(owner, request);
    }
}

int main()
{
    constexpr Case cases[]{
        {"250 Hz baseline warmup", 4000, 200, true, 50},
        {"Partial final IMU interval", 4000, 201, true, 51},
        {"Observation cap below the two-IMU minimum", 3000, 1, true, 1},
        {"Half observation rounds upward", 1000, 1, true, 2},
        {"IMU count caps observations", 500, 1, true, 2},
        {"Rounded zero is rejected", 4000, 1, false, 0},
        {"Zero period is rejected", 0, 200, false, 0},
        {"Negative period is rejected", -1, 200, false, 0},
        {"Zero lag is rejected", 4000, 0, false, 0},
        {"Negative lag is rejected", 4000, -1, false, 0},
        {"Largest accepted unsigned count", 499, 2143188679, true, 4294967293U},
        {"First reserved count is rejected", 498, 2138893712, false, 0},
        {"Unsigned maximum count is rejected", 496, 2130303778, false, 0},
        {"Widened millisecond conversion", 2147483647, 2147483647, true, 1000},
        {"Unrepresentable count is rejected", 1, 2147483647, false, 0},
    };
    for (auto const & test : cases)
    {
        witness(test);
    }
    std::puts("Height timing controls: pass");
}
