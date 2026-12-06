// SPDX-License-Identifier: BSD-3-Clause
#include "../support.hpp"
#include "../../../../integrations/px4/module/DeploymentProfile.hpp"
#include <formal_eskf/runtime/sensors/magnetic/magnetic_reference.hpp>
#include "optional.hpp"

extern float nondet_float();
extern double nondet_double();
extern bool nondet_bool();

namespace
{
namespace profile = formal_eskf::px4::profile;
using Backend = formal_eskf::verification::FixedArrayLinalg<double>;
using Sample = formal_eskf::runtime::MagneticReference<Backend>::Sample;

bool same(double a, double b)
{
    return (a == b && (a != 0. || std::signbit(a) == std::signbit(b))) || (std::isnan(a) && std::isnan(b));
}

struct Request
{
    double latitude_deg, longitude_deg, origin_latitude_deg, origin_longitude_deg;
};

Request expected;
float external_values[3];
double radian_values[2];
unsigned external_calls[3], radian_calls, transform_calls;
bool transform_ok;
Sample transformed;

float external(unsigned index, double latitude, double longitude)
{
    __ESBMC_assert(external_calls[index]++ == 0 && same(latitude, expected.latitude_deg) &&
                       same(longitude, expected.longitude_deg),
                   "Every WMM field is queried once at the requested geographic location");
    return external_values[index];
}

float get_mag_declination_degrees(double latitude, double longitude) { return external(0, latitude, longitude); }

float get_mag_inclination_degrees(double latitude, double longitude) { return external(1, latitude, longitude); }

float get_mag_strength_gauss(double latitude, double longitude) { return external(2, latitude, longitude); }

namespace math
{
double radians(double degrees)
{
    __ESBMC_assert(radian_calls < 2 && same(degrees, double(external_values[radian_calls])),
                   "Both angular model fields are converted from degrees in order");
    return radian_values[radian_calls++];
}
} // namespace math

struct Model
{
    using sample_type = Sample;

    static formal_eskf::Status to_origin_frame(Sample const & local, double latitude, double longitude,
                                               double origin_latitude, double origin_longitude, Sample & output)
    {
        ++transform_calls;
        __ESBMC_assert(radian_calls == 2 && same(local.declination, radian_values[0]) &&
                           same(local.inclination, radian_values[1]) &&
                           same(local.strength, double(external_values[2]) * 100.) &&
                           same(latitude, expected.latitude_deg) && same(longitude, expected.longitude_deg) &&
                           same(origin_latitude, expected.origin_latitude_deg) &&
                           same(origin_longitude, expected.origin_longitude_deg),
                       "Provider rotates the converted field from its lookup location to the requested working origin");
        output = transformed; // All callee outputs, including partial failure values, are allowed.
        return transform_ok ? formal_eskf::Status::success : formal_eskf::Status::domain_error;
    }
};

struct Session
{
    using ModelRequest = Request;
};

struct FormalEskf
{
    using magnetic_model_type = Model;
    using session_type = Session;
    std::optional<Sample> lookup_magnetic_model(Request const & request) const;
};

#include "px4_provider.inc"
} // namespace

extern "C" void verify_module_provider(Request request)
{
    expected = request;
    for (unsigned i = 0; i < 3; ++i)
    {
        external_values[i] = nondet_float();
        external_calls[i] = 0;
    }
    radian_values[0] = nondet_double();
    radian_values[1] = nondet_double();
    radian_calls = transform_calls = 0;
    transform_ok = nondet_bool();
    transformed = {nondet_double(), nondet_double(), nondet_double()};
    FormalEskf module;
    auto const output = module.lookup_magnetic_model(request);
    bool const queried = profile::magnetic::use_model && std::isfinite(request.latitude_deg) &&
                         std::isfinite(request.longitude_deg) && std::abs(request.latitude_deg) <= 90. &&
                         std::abs(request.longitude_deg) <= 180.;
    __ESBMC_assert(external_calls[0] == unsigned(queried) && external_calls[1] == unsigned(queried) &&
                       external_calls[2] == unsigned(queried) && transform_calls == unsigned(queried) &&
                       radian_calls == 2 * unsigned(queried),
                   "Disabled/out-of-domain requests never call the external provider or frame transform");
    __ESBMC_assert(output.has_value() == (queried && transform_ok), "Failed frame conversion never publishes a model");
    if (output)
    {
        __ESBMC_assert(same((*output).declination, transformed.declination) &&
                           same((*output).inclination, transformed.inclination) &&
                           same((*output).strength, transformed.strength),
                       "Successful model forwarding retains all transformed fields");
    }
}

extern "C" void verify_caller_model_optional(Sample payload, bool available)
{
    std::optional<Sample> source = available ? std::optional<Sample>{payload} : std::nullopt;
    std::optional<Sample> destination;
    destination = source;
    __ESBMC_assert(destination.has_value() == available && source.has_value() == available,
                   "Model optional assignment preserves source engagement");
    if (available)
    {
        __ESBMC_assert(same((*destination).declination, payload.declination) &&
                           same((*destination).inclination, payload.inclination) &&
                           same((*destination).strength, payload.strength),
                       "Model optional assignment preserves all IEEE fields");
    }
    auto const * alias = &destination;
    destination = *alias;
    if (available)
    {
        __ESBMC_assert(same((*destination).declination, payload.declination) &&
                           same((*destination).inclination, payload.inclination) &&
                           same((*destination).strength, payload.strength),
                       "Model optional self assignment preserves all IEEE fields");
    }
    destination = std::optional<Sample>{payload};
    __ESBMC_assert(destination.has_value() && same((*destination).declination, payload.declination) &&
                       same((*destination).inclination, payload.inclination) &&
                       same((*destination).strength, payload.strength),
                   "Temporary model optional retains all IEEE fields");
    destination = std::nullopt;
    __ESBMC_assert(!destination.has_value() && source.has_value() == available,
                   "Clearing a model optional does not clear its source");
}
