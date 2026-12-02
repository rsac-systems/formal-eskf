// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "scalar_support.hpp"
#include <formal_eskf/runtime/sensors/height/barometric_altitude.hpp>

namespace barometric_proof
{
using Scalar = scalar_proof::Scalar;
using formal_eskf::Status;
using Parameters = formal_eskf::runtime::BarometricParameters<Scalar>;
using Limits = formal_eskf::runtime::BarometricSensorLimits<Scalar>;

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
