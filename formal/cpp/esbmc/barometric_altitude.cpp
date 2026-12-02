// SPDX-License-Identifier: BSD-3-Clause
#include "scalar_support.hpp"

extern void __ESBMC_assume(bool);

#ifndef FORMAL_ESKF_PROOF_CONFIG_REGION
#define FORMAL_ESKF_PROOF_CONFIG_REGION 0
#endif

// Proof-only visibility for arbitrary owner states and full cached-field frames.
// Dependencies were included above; neither method bodies nor layout change.
#ifdef __clang__
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wkeyword-macro"
#endif
#define private public
#ifdef __clang__
#pragma clang diagnostic pop
#endif
#include <formal_eskf/runtime/sensors/height/barometric_altitude.hpp>
#undef private
#include "barometric_configuration.hpp"

namespace barometric_proof
{
using formal_eskf::Status;
using scalar_proof::same;

struct PowerCall
{
    Scalar first{}, second{}, lower_base{}, upper_base{}, lower_exponent{}, upper_exponent{};
    unsigned calls{};

    Scalar operator()(Scalar b, Scalar e)
    {
        __ESBMC_assert(calls < 2, "barometer: no more than two requested powers");
        if (calls++ == 0)
        {
            lower_base = b;
            lower_exponent = e;
            return first;
        }
        upper_base = b;
        upper_exponent = e;
        return second;
    }
};

struct Math : scalar_proof::Math
{
    inline static PowerCall pow{};
};

using Model = formal_eskf::runtime::BarometricAltitude<Math>;

bool unchanged(Model const & a, Model const & b)
{
    return a.m_configured == b.m_configured && same(a.m_reference_pressure_pa, b.m_reference_pressure_pa) &&
           same(a.m_height_scale, b.m_height_scale) && same(a.m_exponent, b.m_exponent) &&
           same(a.minimum_pressure_pa(), b.minimum_pressure_pa()) &&
           same(a.maximum_pressure_pa(), b.maximum_pressure_pa()) &&
           same(a.minimum_altitude_m(), b.minimum_altitude_m()) && same(a.maximum_altitude_m(), b.maximum_altitude_m());
}

} // namespace barometric_proof

void verify_barometric_initialization()
{
    using namespace barometric_proof;
    Model const model;
    __ESBMC_assert(!model.configured() && same(model.m_reference_pressure_pa, Scalar{0}) &&
                       same(model.m_height_scale, Scalar{0}) && same(model.m_exponent, Scalar{0}) &&
                       same(model.minimum_pressure_pa(), Scalar{0}) && same(model.maximum_pressure_pa(), Scalar{0}) &&
                       same(model.minimum_altitude_m(), Scalar{0}) && same(model.maximum_altitude_m(), Scalar{0}),
                   "barometer: default model is unavailable with fully initialized cache");
}

void verify_barometric_configure(barometric_proof::Model model, barometric_proof::Parameters p,
                                 barometric_proof::Limits limits, scalar_proof::Scalar first,
                                 scalar_proof::Scalar second)
{
    using namespace barometric_proof;
    Model const before = model;
    static_assert(FORMAL_ESKF_PROOF_CONFIG_REGION <= 2);
    // Three disjoint regions exhaust every parameter value. The final region
    // still includes every finite valid setting and unrestricted power results.
    if constexpr (FORMAL_ESKF_PROOF_CONFIG_REGION == 0)
    {
        __ESBMC_assume(!parameter_fields_finite(p, limits));
    }
    else
    {
        __ESBMC_assume(parameter_fields_finite(p, limits));
        __ESBMC_assume(parameter_domain(p, limits) == (FORMAL_ESKF_PROOF_CONFIG_REGION == 2));
    }

    Configuration const expected(p, limits, first, second);
    Math::pow = {first, second};
    auto const status = model.configure(p, limits);
    __ESBMC_assert(status == expected.status, "barometer: complete configuration failure precedence");
    __ESBMC_assert(Math::pow.calls == expected.powers, "barometer: configuration power call count");
    if (Math::pow.calls != 0)
    {
        __ESBMC_assert(same(Math::pow.lower_base, expected.lower_base) &&
                           same(Math::pow.lower_exponent, expected.inverse_exponent),
                       "barometer: lower pressure uses upper altitude and reciprocal exponent");
    }
    if (Math::pow.calls == 2)
    {
        __ESBMC_assert(same(Math::pow.upper_base, expected.upper_base) &&
                           same(Math::pow.upper_exponent, expected.inverse_exponent),
                       "barometer: upper pressure uses lower altitude and reciprocal exponent");
    }
    if (status == Status::success)
    {
        __ESBMC_assert(model.configured(), "barometer: configured flag matches profile");
        __ESBMC_assert(same(model.m_reference_pressure_pa, p.reference_pressure_pa),
                       "barometer: configured reference pressure matches profile");
        __ESBMC_assert(same(model.m_height_scale, expected.scale),
                       "barometer: configured height scale matches profile");
        __ESBMC_assert(same(model.m_exponent, expected.exponent), "barometer: configured exponent matches profile");
        __ESBMC_assert(same(model.minimum_altitude_m(), expected.minimum_altitude),
                       "barometer: configured minimum altitude matches profile");
        __ESBMC_assert(same(model.maximum_altitude_m(), expected.maximum_altitude),
                       "barometer: configured maximum altitude matches profile");
        __ESBMC_assert(same(model.minimum_pressure_pa(), expected.minimum_pressure),
                       "barometer: configured minimum pressure matches profile");
        __ESBMC_assert(same(model.maximum_pressure_pa(), expected.maximum_pressure),
                       "barometer: configured maximum pressure matches profile");
    }
    else
    {
        __ESBMC_assert(unchanged(model, before), "barometer: rejected reconfiguration preserves all old settings");
    }
}

void verify_barometric_pressure(barometric_proof::Model model, scalar_proof::Scalar input, scalar_proof::Scalar output,
                                scalar_proof::Scalar power)
{
    using namespace barometric_proof;
    static_assert(scalar_proof::alias <= 1);
    Model const before = model;
    Scalar const pressure = input, old_output = output;
    Scalar * destination = &output;
    if constexpr (scalar_proof::alias == 1)
    {
        destination = &input;
    }
    Scalar const previous = *destination;
    Scalar const ratio = pressure / model.m_reference_pressure_pa;
    Scalar const candidate = model.m_height_scale * (Scalar{1} - power);
    Status const expected = !std::isfinite(pressure)               ? Status::non_finite_input
                            : !model.configured() || pressure <= 0 ? Status::domain_error
                            : pressure < model.minimum_pressure_pa() || pressure > model.maximum_pressure_pa()
                                ? Status::out_of_range
                            : !std::isfinite(ratio)                              ? Status::non_finite_result
                            : ratio <= 0                                         ? Status::zero_or_unsafe_divisor
                            : !std::isfinite(model.m_exponent)                   ? Status::non_finite_input
                            : !std::isfinite(power) || !std::isfinite(candidate) ? Status::non_finite_result
                                                                                 : Status::success;
    bool const call = std::isfinite(pressure) && model.configured() && pressure > 0 &&
                      !(pressure < model.minimum_pressure_pa() || pressure > model.maximum_pressure_pa()) &&
                      std::isfinite(ratio) && ratio > 0 && std::isfinite(model.m_exponent);
    Math::pow = {power};
    auto const status = model.from_pressure(input, *destination);
    __ESBMC_assert(status == expected && same(*destination, expected == Status::success ? candidate : previous),
                   "barometer: raw pressure admission, checked power and atomic evaluated altitude");
    __ESBMC_assert(Math::pow.calls == unsigned(call) && (!call || (same(Math::pow.lower_base, ratio) &&
                                                                   same(Math::pow.lower_exponent, before.m_exponent))),
                   "barometer: power sees the pressure ratio and cached exponent only after admission");
    __ESBMC_assert(unchanged(model, before) && (scalar_proof::alias == 1 || same(input, pressure)) &&
                       (scalar_proof::alias == 0 || same(output, old_output)),
                   "barometer: pressure conversion preserves cache and disjoint arguments");
}

void verify_barometric_altitude(barometric_proof::Model model, scalar_proof::Scalar input, scalar_proof::Scalar output)
{
    using namespace barometric_proof;
    static_assert(scalar_proof::alias <= 1);
    Model const before = model;
    Scalar const altitude = input, old_output = output;
    Scalar * destination = &output;
    if constexpr (scalar_proof::alias == 1)
    {
        destination = &input;
    }
    Scalar const previous = *destination;
    auto const expected = !std::isfinite(altitude) ? Status::non_finite_input
                          : !model.configured()    ? Status::domain_error
                          : altitude < model.minimum_altitude_m() || altitude > model.maximum_altitude_m()
                              ? Status::out_of_range
                              : Status::success;
    Math::pow = {};
    auto const status = model.admit_altitude(input, *destination);
    __ESBMC_assert(status == expected && same(*destination, expected == Status::success ? altitude : previous),
                   "barometer: supplied altitude uses inclusive bounds and unchanged payload");
    __ESBMC_assert(Math::pow.calls == 0 && unchanged(model, before) &&
                       (scalar_proof::alias == 1 || same(input, altitude)) &&
                       (scalar_proof::alias == 0 || same(output, old_output)),
                   "barometer: supplied altitude does not call power or mutate model/disjoint arguments");
}

int main() { return 0; }
