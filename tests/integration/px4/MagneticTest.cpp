// SPDX-License-Identifier: BSD-3-Clause
#include "ModuleTest.hpp"

#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <matrix/matrix/math.hpp>
#include <px4_platform_common/param.h>

namespace
{
// Observe the real external boundary; only the named unavailable-provider case
// injects a nonfinite strength. Normal calls delegate to the pinned PX4 table.
struct ModelCalls
{
    unsigned declination{}, inclination{}, strength{};
    float latitude{}, longitude{};
    bool unavailable{};
    float declination_offset{};
} model_calls;
} // namespace

extern "C" float __real__Z27get_mag_declination_degreesff(float, float);
extern "C" float __real__Z27get_mag_inclination_degreesff(float, float);
extern "C" float __real__Z22get_mag_strength_gaussff(float, float);

extern "C" float __wrap__Z27get_mag_declination_degreesff(float latitude, float longitude)
{
    ++model_calls.declination;
    model_calls.latitude = latitude;
    model_calls.longitude = longitude;
    return __real__Z27get_mag_declination_degreesff(latitude, longitude) + model_calls.declination_offset;
}

extern "C" float __wrap__Z27get_mag_inclination_degreesff(float latitude, float longitude)
{
    ++model_calls.inclination;
    return __real__Z27get_mag_inclination_degreesff(latitude, longitude);
}

extern "C" float __wrap__Z22get_mag_strength_gaussff(float latitude, float longitude)
{
    ++model_calls.strength;
    return model_calls.unavailable ? std::numeric_limits<float>::quiet_NaN()
                                   : __real__Z22get_mag_strength_gaussff(latitude, longitude);
}

namespace formal_eskf::testing
{
namespace
{
using Heading = FormalEskf::magnetic_model_type::HeadingSource;

class MagneticFixture
{
public:
    MagneticFixture()
    {
        gps.device_id = 201;
        gps.fix_type = 3;
        gps.satellites_used = 12;
        gps.latitude_deg = 47.397742;
        gps.longitude_deg = 8.545594;
        gps.altitude_msl_m = 488.;
        gps.altitude_ellipsoid_m = 535.;
        gps.hdop = gps.vdop = .7f;
        gps.eph = .7f;
        gps.epv = 1.f;
        gps.s_variance_m_s = .2f;
        gps.vel_ned_valid = true;
        magnetic.device_id = 301;
        magnetic.magnetometer_ga[0] = .22f;
        magnetic.magnetometer_ga[1] = .15f;
        magnetic.magnetometer_ga[2] = .43f;
        land.landed = land.at_rest = true;
    }

    void step()
    {
        ++ticks;
        auto const epoch = input.imu.timestamp_sample + 4000;
        if (known_land)
        {
            land.timestamp = epoch;
            expect(land_pub.publish(land), "publish magnetic historical flight/rest context");
        }
        if (send_gps && ticks % 13 == 0)
        {
            gps.timestamp = gps.timestamp_sample = epoch;
            expect(gps_pub.publish(gps), "publish genuine GNSS qualification and aiding stream");
        }
        if (send_magnetic && ticks % 3 == 0)
        {
            publish_magnetic(epoch);
        }
        input.step();
        expect(!input.filter.m_session.fault(), "external magnetic rejection does not latch a numerical fault");
    }

    void publish_magnetic(std::uint64_t time)
    {
        magnetic.timestamp = magnetic.timestamp_sample = time;
        expect(magnetic_pub.publish(magnetic), "publish calibrated body-FRD magnetic sample");
    }

    void advance(unsigned milliseconds)
    {
        for (unsigned i = 0; i < milliseconds / 4; ++i)
        {
            step();
        }
    }

    void navigate()
    {
        qualify_gnss();
        send_magnetic = true;
        advance(4000);
        expect(input.filter.m_session.navigation_frame().initialized() &&
                   input.filter.m_session.m_magnetic.corrections > 0,
               "real qualified magnetic/GNSS streams establish navigation before disturbance");
    }

    void qualify_gnss()
    {
        advance(13000);
        auto const & session = input.filter.m_session;
        expect(session.gnss_state().quality_result.decision == runtime::GnssQualityDecision::accepted &&
                   session.tilt_alignment().aligned() && !session.heading_aligned() &&
                   !session.navigation_frame().initialized(),
               "real qualified GNSS and tilt precede magnetic heading and geographic attachment");
    }

    ImuFixture input;
    sensor_gps_s gps{};
    vehicle_magnetometer_s magnetic{};
    vehicle_land_detected_s land{};
    bool send_gps = true, send_magnetic{}, known_land = true;
    unsigned ticks{};
    uORB::Publication<sensor_gps_s> gps_pub{ORB_ID(vehicle_gps_position)};
    uORB::Publication<vehicle_magnetometer_s> magnetic_pub{ORB_ID(vehicle_magnetometer)};
    uORB::Publication<vehicle_land_detected_s> land_pub{ORB_ID(vehicle_land_detected)};
};

matrix::Vector3<double> table_field(double latitude, double longitude)
{
    double const radians = std::numbers::pi / 180.;
    double const declination =
        double(__real__Z27get_mag_declination_degreesff(float(latitude), float(longitude))) * radians;
    double const inclination =
        double(__real__Z27get_mag_inclination_degreesff(float(latitude), float(longitude))) * radians;
    double const strength = double(__real__Z22get_mag_strength_gaussff(float(latitude), float(longitude))) * 100.;
    return {strength * std::cos(inclination) * std::cos(declination),
            strength * std::cos(inclination) * std::sin(declination), strength * std::sin(inclination)};
}
} // namespace

void magnetic_declination(unsigned mask, bool nonzero)
{
    std::int32_t const selection = std::int32_t(mask);
    float const saved_degrees = nonzero ? 17.f : 0.f;
    expect(param_set_no_notification(param_find("FESKF_DECL_TYPE"), &selection) == 0 &&
               param_set_no_notification(param_find("FESKF_MAG_DECL"), &saved_degrees) == 0,
           "configure actual saved declination and its complete source-selection mask");
    MagneticFixture test;
    test.qualify_gnss();
    auto & session = test.input.filter.m_session;
    test.send_magnetic = true;
    for (unsigned i = 0; i < 100 && session.m_magnetic_model.reference_id() == 0; ++i)
    {
        test.step();
    }
    auto const & model = session.m_magnetic_model;
    bool const geographic = (mask & 1U) != 0 && ESKF_CFG_WMM;
    bool const saved = !geographic && (mask & 2U) != 0 && nonzero;
    double const expected_declination = geographic ? double(__real__Z27get_mag_declination_degreesff(
                                                         float(test.gps.latitude_deg), float(test.gps.longitude_deg))) *
                                                         std::numbers::pi / 180.
                                                   : double(saved ? saved_degrees : 0.f) * std::numbers::pi / 180.;
    expect(model.reference_id() != 0 && model.available() == bool(ESKF_CFG_WMM) &&
               model.heading_source() == (geographic ? Heading::geographic
                                          : saved    ? Heading::saved
                                                     : Heading::magnetic_north) &&
               std::abs(model.declination() - expected_declination) < 1e-12 && !session.heading_aligned() &&
               !session.navigation_frame().initialized(),
           "selected heading follows geographic/saved/nonzero fallback precedence; lookup alone grants no alignment");
    expect(model_calls.declination == unsigned(ESKF_CFG_WMM) && model_calls.inclination == unsigned(ESKF_CFG_WMM) &&
               model_calls.strength == unsigned(ESKF_CFG_WMM),
           "first candidate consumes exactly one complete external model lookup, or none when compiled out");
    if (ESKF_CFG_WMM)
    {
        expect(model_calls.latitude == float(test.gps.latitude_deg) &&
                   model_calls.longitude == float(test.gps.longitude_deg),
               "pre-attachment lookup uses the qualified candidate coordinates");
        auto const expected = table_field(test.gps.latitude_deg, test.gps.longitude_deg);
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            expect(std::abs(model.health_n()(axis) - expected(axis)) < 1e-10,
                   "host degrees and gauss reach the health reference as radians and microtesla");
        }
    }
    else
    {
        expect(!session.model_request().required, "compiled exclusion makes no external lookup request");
    }
    if (!geographic)
    {
        double const x = double(test.magnetic.magnetometer_ga[0]) * 100.;
        double const y = double(test.magnetic.magnetometer_ga[1]) * 100.;
        std::array<double, 3> const expected{std::hypot(x, y) * std::cos(expected_declination),
                                             std::hypot(x, y) * std::sin(expected_declination),
                                             double(test.magnetic.magnetometer_ga[2]) * 100.};
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            expect(std::abs(model.observation_n()(axis) - expected[axis]) < 1e-5,
                   "saved/zero observation uses the level seed, independently of the geographic health field");
        }
    }

    test.advance(4000);
    expect(session.heading_aligned() && session.navigation_frame().initialized() == (geographic || saved) &&
               session.m_magnetic.corrections > 0,
           "qualified magnetic heading permits correction; attachment additionally requires declared North");
}

void magnetic_provider_geometry()
{
    FormalEskf filter;
    for (auto const & location : std::array<std::array<double, 4>, 3>{
             {{47.4, 8.5, 47.4, 8.5}, {44., 179.9, 45., -179.9}, {-32., -179.9, -30., 179.9}}})
    {
        auto const model = filter.lookup_magnetic_model({true, location[0], location[1], location[2], location[3]});
        expect(model.has_value() == bool(ESKF_CFG_WMM), "provider presence follows the compiled model option");
        if (!model)
        {
            continue;
        }
        auto basis = [](double latitude, double longitude)
        {
            double const a = latitude * std::numbers::pi / 180., b = longitude * std::numbers::pi / 180.;
            matrix::Dcm<double> result;
            result(0, 0) = -std::sin(a) * std::cos(b);
            result(0, 1) = -std::sin(a) * std::sin(b);
            result(0, 2) = std::cos(a);
            result(1, 0) = -std::sin(b);
            result(1, 1) = std::cos(b);
            result(1, 2) = 0.;
            result(2, 0) = -std::cos(a) * std::cos(b);
            result(2, 1) = -std::cos(a) * std::sin(b);
            result(2, 2) = -std::sin(a);
            return result;
        };
        auto const expected = basis(location[2], location[3]) * basis(location[0], location[1]).transpose() *
                              table_field(location[0], location[1]);
        matrix::Vector3<double> const actual{
            model->strength * std::cos(model->inclination) * std::cos(model->declination),
            model->strength * std::cos(model->inclination) * std::sin(model->declination),
            model->strength * std::sin(model->inclination)};
        expect((actual - expected).norm() < 1e-10,
               "provider field rotates through ECEF into the requested common NED, including dateline crossings");
    }

    auto const calls = model_calls.declination;
    expect(!filter.lookup_magnetic_model({true, NAN, 8., 47., 8.}) &&
               !filter.lookup_magnetic_model({true, 91., 8., 47., 8.}) &&
               !filter.lookup_magnetic_model({true, 47., 181., 47., 8.}) && model_calls.declination == calls,
           "invalid query coordinates do not call the external table");
    expect(!filter.lookup_magnetic_model({true, 47., 8., NAN, 8.}),
           "invalid reference coordinates cannot produce an adopted field");
}

void service_failure_composition()
{
    if (!ESKF_CFG_WMM)
    {
        std::int32_t const selection = 2;
        float const declination = 17.f;
        expect(param_set_no_notification(param_find("FESKF_DECL_TYPE"), &selection) == 0 &&
                   param_set_no_notification(param_find("FESKF_MAG_DECL"), &declination) == 0,
               "WMM-excluded navigation declares an explicit saved true-North reference");
    }
    MagneticFixture test;
    test.navigate();
    auto & filter = test.input.filter;
    auto & session = filter.m_session;
    auto const predictions = session.statistics().predictions;
    auto const missing = session.statistics().mag_model_unavailable;
    auto const rejected = session.statistics().rejections;
    auto const published = filter.m_publication_failures;
    auto const skipped = filter.m_diagnostics_skipped;
    auto const generation_loss = filter.m_generation_loss;
    auto const model_revision = session.m_magnetic_model.model_revision();
    auto const last_lookup = session.m_magnetic_model.last_lookup_time();
    auto const lookups = model_calls.strength;
    unsigned busy = 0;
    model_calls.unavailable = true;
    dependency_failures.publication = ORB_ID(vehicle_odometry);

    for (unsigned tick = 0; tick < 3000; ++tick)
    {
        // Invalid GNSS quality is recoverable, independently of absent WMM
        // refreshes, failed external delivery and a busy diagnostic reader.
        test.gps.fix_type = tick < 200 ? 2 : 3;
        bool const locked = tick % 11 == 0;
        if (locked)
        {
            expect(pthread_mutex_lock(&filter.m_diagnostics_mutex) == 0, "hold only the snapshot exchange");
            ++busy;
        }
        test.step();
        if (locked)
        {
            expect(pthread_mutex_unlock(&filter.m_diagnostics_mutex) == 0, "release snapshot reader after Run");
        }
        expect(!session.fault() && session.statistics().errors == 0,
               "simultaneous source/service failures do not fabricate a terminal estimator fault");
    }
    dependency_failures.publication = nullptr;
    model_calls.unavailable = false;

    // This fixture supplies one magnetic sample every three 4 ms ticks.
    // A failed attempt consumes the interval. Equality is not yet eligible.
    constexpr std::uint64_t sample_us = 12000;
    constexpr auto interval_us = std::uint64_t{ESKF_CFG_WMM_INTERVAL_MS} * 1000;
    constexpr auto attempt_period_us = (interval_us / sample_us + 1) * sample_us;
    auto const attempts = ESKF_CFG_WMM ? (session.fusion_time_us() - last_lookup) / attempt_period_us : 0;
    expect(model_calls.strength == lookups + attempts &&
               session.statistics().mag_model_unavailable == missing + attempts,
           "every scheduled provider attempt reports exactly one unavailable model");
    expect(session.statistics().predictions == predictions + 3000 &&
               session.m_magnetic_model.model_revision() == model_revision &&
               filter.m_publication_failures > published && filter.m_diagnostics_skipped == skipped + busy &&
               filter.m_generation_loss == generation_loss && session.statistics().rejections > rejected &&
               session.gnss_state().quality_result.decision == runtime::GnssQualityDecision::accepted,
           "healthy IMU progresses while failures retain separate provider, quality, delivery and reader evidence");

    auto const delivery_failures = filter.m_publication_failures;
    auto const output_before = filter.m_last_output;
    test.advance(1200);
    expect(!session.fault() && filter.m_publication_failures == delivery_failures &&
               filter.m_last_output > output_before && session.gnss_state().corrections > 0,
           "removing external delivery contention restores publication without resetting the estimator");
}

void magnetic_lookup_timing(bool unavailable)
{
    MagneticFixture test;
    test.navigate();
    auto & session = test.input.filter.m_session;
    auto const & model = session.m_magnetic_model;
    auto const previous = model.last_lookup_time();
    auto const due = previous + std::uint64_t(ESKF_CFG_WMM_INTERVAL_MS) * 1000;
    auto const calls = model_calls.declination;
    auto const revision = model.model_revision();
    auto const reference = model.reference_id();
    auto const observation = model.observation_n();
    auto const health = model.health_n();
    auto const resets = session.resets().attitude_count;
    auto const missing = session.statistics().mag_model_unavailable;

    // Publish two real samples whose effective selection times straddle the
    // strict boundary. Arrival still precedes delayed consumption by 212 ms.
    while (test.input.imu.timestamp_sample < due - 20000)
    {
        test.step();
    }
    auto const expected_latitude = float(test.gps.latitude_deg);
    test.gps.latitude_deg += .01; // Rejected incoming fix must not become the WMM query position.
    test.send_magnetic = false;
    model_calls.unavailable = unavailable;
    bool first{}, second{}, equality_checked{};
    while (session.fusion_time_us() < due + 12000)
    {
        auto const next = test.input.imu.timestamp_sample + 4000;
        if (!first && next >= due + 2000)
        {
            test.publish_magnetic(due + 2000);
            first = true;
        }
        if (!second && next >= due + 14000)
        {
            test.publish_magnetic(due + 14000);
            second = true;
        }
        test.step();
        if (session.fusion_time_us() == due)
        {
            equality_checked = true;
            expect(first && model.last_lookup_time() == previous && model_calls.declination == calls,
                   "exact attempt-interval equality consumes the sample without querying the provider");
        }
    }
    expect(first && second && equality_checked && model.last_lookup_time() == due + 12000 &&
               model_calls.declination == calls + 1 &&
               session.statistics().mag_model_unavailable == missing + unsigned(unavailable),
           "first eligible post-boundary sample consumes exactly one successful or unavailable attempt");
    expect(model.model_revision() == revision && model.reference_id() == reference &&
               linalg::max_abs(model.observation_n() - observation) == 0. &&
               linalg::max_abs(model.health_n() - health) == 0. && session.resets().attitude_count == resets,
           "unchanged or unavailable model cannot alter either reference or authorize a reset");
    expect(model_calls.latitude == expected_latitude && model_calls.latitude != float(test.gps.latitude_deg) &&
               model_calls.longitude == float(test.gps.longitude_deg),
           "provider uses the retained stationary estimate, not the distinct rejected incoming fix");

    test.send_magnetic = true;
    test.advance(500);
    expect(model_calls.declination == calls + 1,
           "fresh subsequent samples cannot immediately retry an unavailable or successful lookup");
}

void magnetic_missing_model()
{
    model_calls.unavailable = true;
    MagneticFixture test;
    test.qualify_gnss();
    test.send_magnetic = true;
    test.advance(4000);
    auto & session = test.input.filter.m_session;
    auto const & model = session.m_magnetic_model;
    expect(!model.available() && model.heading_source() == Heading::magnetic_north,
           "failed initial provider has no WMM health model and selects magnetic-north fallback");
    expect(session.heading_aligned() == !bool(ESKF_CFG_MAG_REQUIRE_WMM) &&
               (session.m_magnetic.corrections > 0) == !bool(ESKF_CFG_MAG_REQUIRE_WMM) &&
               !session.navigation_frame().initialized(),
           "required-model mode inhibits aiding; optional fallback can serve compass heading but not true-North "
           "navigation");
    if (ESKF_CFG_MAG_REQUIRE_WMM)
    {
        expect(session.m_diagnostic_magnetic_quality.failures.reference,
               "missing independent model reports its specific field rejection");
    }
    model_calls.unavailable = false;
    if (ESKF_CFG_WMM)
    {
        test.advance(12000);
        expect(model.available() && model.heading_source() == Heading::geographic && session.heading_aligned() &&
                   session.navigation_frame().initialized() && session.m_magnetic.corrections > 0,
               "later real lookup and qualification recover navigation through a real heading reset");
    }
}

void magnetic_field_rejection(MagneticField scenario)
{
    MagneticFixture test;
    test.navigate();
    auto & session = test.input.filter.m_session;
    auto const original = test.magnetic;
    if (scenario == MagneticField::strength)
    {
        for (auto & value : test.magnetic.magnetometer_ga)
        {
            value *= 3.f;
        }
    }
    else if (scenario == MagneticField::inclination)
    {
        test.magnetic.magnetometer_ga[2] *= -1.f;
    }
    else
    {
        test.magnetic.magnetometer_ga[0] = test.magnetic.magnetometer_ga[1] = 0.f;
    }
    test.advance(300);
    auto const field = session.m_diagnostic_magnetic_quality;
    bool const rejected = scenario != MagneticField::inclination || bool(ESKF_CFG_MAG_CHECK_INCLINATION);
    expect(field.diagnostics_valid && !session.fault() && field.accepted == !rejected &&
               (scenario != MagneticField::strength || field.failures.strength) &&
               (scenario != MagneticField::inclination ||
                field.failures.inclination == bool(ESKF_CFG_MAG_CHECK_INCLINATION)) &&
               (scenario != MagneticField::horizontal || field.failures.horizontal_field),
           "real delayed magnetic field reports selected physical checks and unconditional horizontal observability");
    auto const corrections = session.m_magnetic.corrections;
    test.advance(100);
    if (rejected)
    {
        expect(session.m_magnetic.corrections == corrections,
               "rejected physical field cannot reach correction or be counted as progress");
    }
    test.magnetic = original;
    test.advance(4000);
    expect(session.m_diagnostic_magnetic_quality.accepted,
           "fresh healthy data clears the physical field rejection without a numerical fault");
    if (scenario == MagneticField::horizontal)
    {
        expect(!session.m_magnetic.heading.state().consistent && session.m_magnetic.corrections == corrections,
               "restored horizontal field alone cannot bypass the independent heading-consistency latch");
    }
    else
    {
        expect(session.m_magnetic.corrections > corrections, "healthy field resumes real magnetic correction");
    }
}

void magnetic_projection()
{
    MagneticFixture test;
    test.navigate();
    auto & session = test.input.filter.m_session;
    // Isolate the real magnetic caller after genuine startup. This controlled
    // tilted prior tests gain projection, not a physically simulated maneuver.
    expect(succeeded(so3::exp(FormalEskf::vector3(.3, -.2, .4), 1e-6, session.m_state.q_nb)),
           "prepare a nonzero-tilt unit prior");
    session.m_covariance = FormalEskf::covariance_type::identity() * .01;
    auto const before = session.state().q_nb;
    auto const down = so3::inverse_rotate(before, FormalEskf::vector3(0., 0., 1.));
    FormalEskf::session_type::MagneticSample sample;
    sample.field_b = so3::inverse_rotate(before, session.magnetic_reference(session.m_magnetic_model.observation_n())) +
                     FormalEskf::vector3(1., 2., 3.);
    sample.time_us = session.fusion_time_us() + 12000;
    sample.source = session.m_magnetic.source;
    sample.fresh = sample.usable = true;
    auto conditions = session.magnetic_conditions();
    conditions.heading_aligned = conditions.heading_consistent = conditions.ready = true;
    runtime::MagnetometerFusion::Sample event;
    expect(succeeded(session.prepare_magnetic_observation(sample, conditions, event)) && event.field_accepted &&
               succeeded(session.m_magnetic.lifecycle.update(sample.time_us, conditions,
                                                             session.m_settings.magnetic.timing, event)) &&
               session.m_magnetic.lifecycle.state().action == runtime::MagnetometerFusion::Action::fuse,
           "real field preparation and lifecycle authorize the isolated correction");
    expect(session.fuse_magnetic_observation(sample) &&
               session.m_magnetic.observation.fusion.decision == runtime::FusionDecision::fused,
           "actual session caller reaches core correction with compiled projection selection");
    double const tilt_change =
        linalg::norm(so3::inverse_rotate(session.state().q_nb, FormalEskf::vector3(0., 0., 1.)) - down);
    expect(linalg::max_abs(session.state().q_nb.coefficients() - before.coefficients()) > 1e-5 &&
               (ESKF_MAG_TILT ? tilt_change < 1e-12 : tilt_change > 1e-4),
           "protected correction preserves navigation Down in body; full correction responds in tilt too");
}

void magnetic_source_sequence(bool calibration, bool airborne)
{
    MagneticFixture test;
    test.navigate();
    auto & session = test.input.filter.m_session;
    if (airborne)
    {
        test.land.landed = test.land.at_rest = false;
        test.advance(400);
    }
    auto const before = session.report(FormalEskf::session_type::Group::magnetic).counts.resets;
    auto const corrections = session.m_magnetic.corrections;
    auto const generation = session.m_magnetic.generation;
    if (calibration)
    {
        ++test.magnetic.calibration_count;
    }
    else
    {
        ++test.magnetic.device_id;
    }
    bool changed{}, alignment_lost{};
    for (unsigned i = 0; i < 1000; ++i)
    {
        auto const reset_count = session.report(FormalEskf::session_type::Group::magnetic).counts.resets;
        auto const correction_count = session.m_magnetic.corrections;
        test.step();
        if (session.report(FormalEskf::session_type::Group::magnetic).counts.resets != reset_count)
        {
            expect(session.m_magnetic.corrections == correction_count,
                   "real heading reset does not also correct the same magnetic sample");
        }
        changed |= session.m_magnetic.generation != generation;
        alignment_lost |= !session.heading_aligned();
    }
    expect(changed && session.m_magnetic.source.device_id == test.magnetic.device_id &&
               session.m_magnetic.source.calibration_count == test.magnetic.calibration_count &&
               session.m_magnetic.corrections > corrections && session.heading_aligned(),
           "replacement drains old generation and requalifies the selected physical/calibrated source");
    auto const resets = session.report(FormalEskf::session_type::Group::magnetic).counts.resets;
    expect(airborne ? (!alignment_lost && resets == before) : (alignment_lost && resets == before + 1),
           "aided in-air source change preserves heading; ground replacement performs one real magnetic reset");
}

void magnetic_adoption(bool geographic)
{
    std::int32_t const selection = geographic ? 3 : 2;
    float const declination = 17.f;
    expect(param_set_no_notification(param_find("FESKF_DECL_TYPE"), &selection) == 0 &&
               param_set_no_notification(param_find("FESKF_MAG_DECL"), &declination) == 0,
           "configure geographic or saved heading for independent model-adoption checks");
    MagneticFixture test;
    test.navigate();
    auto & session = test.input.filter.m_session;
    auto const & model = session.m_magnetic_model;
    auto const reference = model.reference_id();
    auto const revision = model.model_revision();
    auto const observation = model.observation_n();
    auto const check_time = model.m_model.state().last_check_time_us;
    auto const calls = model_calls.declination;
    auto const resets = session.report(FormalEskf::session_type::Group::magnetic).counts.resets;
    model_calls.declination_offset = 5.f; // External result injection, not a changed WMM table or oracle.
    for (unsigned i = 0; i < 1500 && model_calls.declination == calls; ++i)
    {
        test.step();
    }
    expect(model_calls.declination == calls + 1 && model.last_lookup_time() - check_time < 10000000 &&
               model.m_model.state().last_check_time_us == check_time && model.model_revision() == revision &&
               model.reference_id() == reference,
           "five-second successful lookup cannot bypass the separate ten-second adoption clock");
    for (unsigned i = 0; i < 1500 && model_calls.declination == calls + 1; ++i)
    {
        test.step();
    }
    expect(model_calls.declination == calls + 2 && model.m_model.state().last_check_time_us - check_time > 10000000 &&
               model.model_revision() == revision + 1 && model.reference_id() == reference + unsigned(geographic),
           "eligible above-threshold model advances health revision, and only geographic mode advances observation");
    expect(geographic ? linalg::norm(model.observation_n() - observation) > 1.
                      : linalg::max_abs(model.observation_n() - observation) == 0.,
           "health-only adoption preserves the exact saved-heading observation");
    expect(session.report(FormalEskf::session_type::Group::magnetic).counts.resets == resets + unsigned(geographic),
           "only changed geographic observation requests the real qualified ground heading reset");
}

void magnetic_tilted_reset()
{
    float const x = 1.2f, y = -.4f, z = .3f;
    expect(param_set_no_notification(param_find("FESKF_IMU_POS_X"), &x) == 0 &&
               param_set_no_notification(param_find("FESKF_IMU_POS_Y"), &y) == 0 &&
               param_set_no_notification(param_find("FESKF_IMU_POS_Z"), &z) == 0,
           "configure a nonzero body-point lever arm before real module startup");
    MagneticFixture test;
    matrix::Dcm<double> const rotation(matrix::Euler<double>(.3, -.2, .6));
    matrix::Vector3<double> const force = rotation.transpose() * matrix::Vector3<double>(0., 0., -9.80665);
    matrix::Vector3<double> const field =
        rotation.transpose() * table_field(test.gps.latitude_deg, test.gps.longitude_deg);
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        test.input.imu.delta_velocity[axis] = float(force(axis) * .004);
        test.magnetic.magnetometer_ga[axis] = float(field(axis) / 100.);
    }
    test.qualify_gnss();
    auto & session = test.input.filter.m_session;
    int const attitude_sub = orb_subscribe(ORB_ID(vehicle_attitude));
    int const local_sub = orb_subscribe(ORB_ID(vehicle_local_position));
    int const odometry_sub = orb_subscribe(ORB_ID(vehicle_odometry));
    expect(attitude_sub >= 0 && local_sub >= 0 && odometry_sub >= 0, "subscribe real reset notifications");
    test.send_magnetic = true;
    bool reset{};
    vehicle_attitude_s before{}, after{};
    for (unsigned i = 0; i < 1000 && !reset; ++i)
    {
        auto const reports = session.report(FormalEskf::session_type::Group::magnetic).counts.resets;
        auto const corrections = session.m_magnetic.corrections;
        auto const positions = session.resets().position_count;
        test.step();
        reset = session.report(FormalEskf::session_type::Group::magnetic).counts.resets != reports;
        if (reset)
        {
            expect(orb_copy(ORB_ID(vehicle_attitude), attitude_sub, &before) == 0,
                   "observe pre-fusion fast attitude from the reset callback");
            expect(session.m_magnetic.corrections == corrections && session.resets().position_count != positions &&
                       linalg::norm(session.resets().position_delta) > .1,
                   "first real tilted heading reset moves the offset body point and does not also correct");
        }
    }
    expect(reset && session.report(FormalEskf::session_type::Group::magnetic).counts.resets == 1 &&
               std::abs(session.state().q_nb.coefficients()(1)) > .05 &&
               std::abs(session.state().q_nb.coefficients()(2)) > .02,
           "one actual heading reset retains nonzero tilt");
    auto const count = session.resets().attitude_count;
    auto const delta = session.resets().attitude_delta;
    test.step();
    expect(orb_copy(ORB_ID(vehicle_attitude), attitude_sub, &after) == 0 && after.quat_reset_counter == count &&
               before.quat_reset_counter != count,
           "the next fast publication acknowledges the delayed reset exactly once");
    matrix::Quaternion<double> const q_before(double(before.q[0]), double(before.q[1]), double(before.q[2]),
                                              double(before.q[3]));
    matrix::Quaternion<double> const dq(delta.coefficients()(0), delta.coefficients()(1), delta.coefficients()(2),
                                        delta.coefficients()(3));
    auto const expected = dq * q_before;
    double error{};
    for (unsigned axis = 0; axis < 4; ++axis)
    {
        error = std::max(error, std::abs(double(after.q[axis]) - expected(axis)));
        expect(after.delta_q_reset[axis] == float(delta.coefficients()(axis)),
               "fast attitude publishes the stored actual quaternion reset delta");
    }
    expect(error < 2e-5,
           "reset delta maps preceding fast attitude to current output within the stationary step/float allowance");
    test.advance(40);
    vehicle_local_position_s local{};
    vehicle_odometry_s odometry{};
    expect(orb_copy(ORB_ID(vehicle_local_position), local_sub, &local) == 0 &&
               orb_copy(ORB_ID(vehicle_odometry), odometry_sub, &odometry) == 0 &&
               local.heading_reset_counter == session.resets().attitude_count &&
               odometry.reset_counter == session.resets().odometry_count &&
               session.report(FormalEskf::session_type::Group::magnetic).counts.resets == 1,
           "cadenced local/odometry publications deliver current counters without a second magnetic reset");
    orb_unsubscribe(attitude_sub);
    orb_unsubscribe(local_sub);
    orb_unsubscribe(odometry_sub);
}

void magnetic_reset_dependency()
{
    MagneticFixture test;
    test.navigate();
    auto & session = test.input.filter.m_session;
    auto conditions = session.magnetic_conditions();
    conditions.heading_aligned = false;
    conditions.ready = true; // The sample below supplies validated finite geometry.
    FormalEskf::session_type::MagneticSample sample;
    sample.source = session.m_magnetic.source;
    ++sample.source.calibration_count;
    sample.field_b = session.m_magnetic.filter.field_b() + FormalEskf::vector3(0., 2., 0.);
    sample.fresh = sample.usable = true;
    // This owner-boundary fixture retains real histories, but directly supplies
    // four replacement events to expose the transaction after reset permission.
    for (unsigned i = 0; i < 4; ++i)
    {
        session.m_time_us += 12000;
        sample.time_us = session.m_time_us;
        runtime::MagnetometerFusion::Sample event;
        expect(succeeded(session.prepare_magnetic_observation(sample, conditions, event)) && event.field_accepted &&
                   succeeded(session.m_magnetic.lifecycle.update(sample.time_us, conditions,
                                                                 session.m_settings.magnetic.timing, event)) &&
                   succeeded(session.m_magnetic.filter.update(sample.field_b)),
               "real field/lifecycle/filter prepare the replacement heading reset");
    }
    expect(session.m_magnetic.lifecycle.state().action == runtime::MagnetometerFusion::Action::reset,
           "the failing participant is reached only after actual reset permission");
    auto const state = session.state();
    auto const P = session.covariance();
    auto const resets = session.resets();
    auto const current = session.m_output.current();
    auto const history = session.m_output.m_history.m_samples;
    auto const entries = session.m_output.m_history.entries();
    auto const oldest = session.m_output.m_history.get_oldest_index();
    auto const length = session.m_output.m_history.get_length();
    expect(!session.m_output.apply_reset({}, {}, FormalEskf::vector3(NAN, 0., 0.)),
           "checked output operation latches a dependency fault without rewriting its history");
    auto const status = session.reset_magnetic_heading(sample.time_us);
    expect(!succeeded(status) &&
               session.m_magnetic.lifecycle.state().recovery_reason ==
                   runtime::MagnetometerFusion::RecoveryReason::reset_failed &&
               linalg::max_abs(session.state().q_nb.coefficients() - state.q_nb.coefficients()) == 0. &&
               linalg::max_abs(session.state().p_n - state.p_n) == 0. &&
               linalg::max_abs(session.state().v_n - state.v_n) == 0. &&
               linalg::max_abs(session.state().b_a - state.b_a) == 0. &&
               linalg::max_abs(session.state().b_g - state.b_g) == 0. &&
               linalg::max_abs(session.covariance() - P) == 0.,
           "failed output preparation preserves all nominal fields and P, and reports reset failure");
    auto same_output = [](auto const & a, auto const & b)
    {
        return a.time_us == b.time_us && a.start_time_us == b.start_time_us &&
               a.angular_period_us == b.angular_period_us && linalg::max_abs(a.p_n - b.p_n) == 0. &&
               linalg::max_abs(a.v_n - b.v_n) == 0. &&
               linalg::max_abs(a.q_nb.coefficients() - b.q_nb.coefficients()) == 0.;
    };
    auto const & retained = session.m_output.m_history;
    expect(same_output(session.m_output.current(), current) && retained.entries() == entries &&
               retained.get_oldest_index() == oldest && session.resets().attitude_count == resets.attitude_count &&
               session.resets().position_count == resets.position_count &&
               session.resets().velocity_count == resets.velocity_count &&
               session.resets().height_count == resets.height_count &&
               session.resets().vertical_velocity_count == resets.vertical_velocity_count &&
               session.resets().odometry_count == resets.odometry_count,
           "failed participant preserves current output, retained ownership and every reset counter");
    for (std::size_t i = 0; i < entries; ++i)
    {
        auto const index = (oldest + i) % length;
        expect(same_output(retained[index], history[index]),
               "all retained output payloads survive failed heading reset");
    }
}

} // namespace formal_eskf::testing
