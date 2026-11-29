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

namespace barometric_proof
{
using formal_eskf::Status;
using scalar_proof::same;
using scalar_proof::Scalar;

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
using Parameters = Model::parameters_type;
using Limits = Model::limits_type;

bool unchanged(Model const & a, Model const & b)
{
    return a.m_configured == b.m_configured && same(a.m_reference_pressure_pa, b.m_reference_pressure_pa) &&
           same(a.m_height_scale, b.m_height_scale) && same(a.m_exponent, b.m_exponent) &&
           same(a.minimum_pressure_pa(), b.minimum_pressure_pa()) &&
           same(a.maximum_pressure_pa(), b.maximum_pressure_pa()) &&
           same(a.minimum_altitude_m(), b.minimum_altitude_m()) && same(a.maximum_altitude_m(), b.maximum_altitude_m());
}

bool parameter_fields_finite(Parameters const & p, Limits const & s)
{
    return std::isfinite(p.reference_pressure_pa) && std::isfinite(p.reference_temperature_k) &&
           std::isfinite(p.lapse_rate_k_per_m) && std::isfinite(p.gas_constant) && std::isfinite(p.gravity_m_s2) &&
           std::isfinite(p.minimum_altitude_m) && std::isfinite(p.maximum_altitude_m) &&
           std::isfinite(s.minimum_pressure_pa) && std::isfinite(s.maximum_pressure_pa) &&
           std::isfinite(s.minimum_altitude_m) && std::isfinite(s.maximum_altitude_m);
}

bool parameter_domain(Parameters const & p, Limits const & s)
{
    return !(p.reference_pressure_pa <= 0 || p.reference_temperature_k <= 0 || p.lapse_rate_k_per_m <= 0 ||
             p.gas_constant <= 0 || p.gravity_m_s2 <= 0 || p.minimum_altitude_m > p.maximum_altitude_m ||
             s.minimum_pressure_pa < 0 || s.maximum_pressure_pa <= 0 || s.minimum_pressure_pa > s.maximum_pressure_pa ||
             s.minimum_altitude_m > s.maximum_altitude_m);
}

// Profile equations and ordered rejection classes. No production converter is
// called by the oracle; pow results are independent, unrestricted IEEE values.
struct Configuration
{
    Scalar scale, exponent, minimum_altitude, maximum_altitude, inverse_exponent, lower_base, upper_base;
    Scalar lower, upper, minimum_pressure, maximum_pressure;
    Status status;
    unsigned powers;

    Configuration(Parameters const & p, Limits const & s, Scalar first, Scalar second)
        : scale(p.reference_temperature_k / p.lapse_rate_k_per_m),
          exponent((p.gas_constant * p.lapse_rate_k_per_m) / p.gravity_m_s2),
          minimum_altitude(p.minimum_altitude_m > s.minimum_altitude_m ? p.minimum_altitude_m : s.minimum_altitude_m),
          maximum_altitude(p.maximum_altitude_m < s.maximum_altitude_m ? p.maximum_altitude_m : s.maximum_altitude_m),
          inverse_exponent(Scalar{1} / exponent), lower_base(Scalar{1} - maximum_altitude / scale),
          upper_base(Scalar{1} - minimum_altitude / scale), lower(p.reference_pressure_pa * first),
          upper(p.reference_pressure_pa * second),
          minimum_pressure(lower > s.minimum_pressure_pa ? lower : s.minimum_pressure_pa),
          maximum_pressure(upper < s.maximum_pressure_pa ? upper : s.maximum_pressure_pa), status(Status::success),
          powers(0)
    {
        if (!parameter_fields_finite(p, s))
        {
            status = Status::non_finite_input;
        }
        else if (!parameter_domain(p, s))
        {
            status = Status::domain_error;
        }
        else if (!std::isfinite(scale) || !std::isfinite(exponent))
        {
            status = Status::non_finite_result;
        }
        else if (scale <= 0 || exponent <= 0)
        {
            status = Status::zero_or_unsafe_divisor;
        }
        else if (p.maximum_altitude_m >= scale)
        {
            status = Status::domain_error;
        }
        else if (minimum_altitude > maximum_altitude)
        {
            status = Status::out_of_range;
        }
        else if (!std::isfinite(inverse_exponent) || !std::isfinite(lower_base) || !std::isfinite(upper_base))
        {
            status = Status::non_finite_result;
        }
        else if (lower_base <= 0 || upper_base <= 0)
        {
            status = Status::zero_or_unsafe_divisor;
        }
        else
        {
            powers = std::isfinite(first) ? 2 : 1;
            if (!std::isfinite(first) || !std::isfinite(second) || !std::isfinite(lower) || !std::isfinite(upper))
            {
                status = Status::non_finite_result;
            }
            else if (lower <= 0 || upper <= 0)
            {
                status = Status::zero_or_unsafe_divisor;
            }
            else if (minimum_pressure > maximum_pressure)
            {
                status = Status::out_of_range;
            }
        }
    }
};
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
