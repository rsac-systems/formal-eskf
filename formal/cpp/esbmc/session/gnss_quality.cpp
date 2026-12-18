// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "support.hpp"
#include "diagnostic_contract.hpp"
#include "observation_frame.hpp"

#include "innovation_contract.hpp"

namespace session_gnss_quality_proof
{
using namespace session_proof;
using Quality = formal_eskf::runtime::GnssQuality<Backend>;
using Sample = Quality::sample_type;
using Result = Quality::result_type;
using Decision = formal_eskf::runtime::GnssQualityDecision;
using Motion = formal_eskf::runtime::GnssQualityMotion;
using Selection = Session::QualitySelection;

struct Results
{
    Sample sample;
    Status conversion;
    Result quality;
    Quality monitor;
    bool datum;
    Session::height_datum_type datum_candidate;
    Session::geographic_frame_type frame_candidate;
    Scalar sine, cosine;
};

Session * caller;
Results supplied;
unsigned samples, datums, updates;
Sample observed_sample;
Motion observed_motion;

bool same_checks(formal_eskf::runtime::GnssQualityChecks const & a, formal_eskf::runtime::GnssQualityChecks const & b)
{
    return a.satellites == b.satellites && a.pdop == b.pdop && a.horizontal_accuracy == b.horizontal_accuracy &&
           a.vertical_accuracy == b.vertical_accuracy && a.speed_accuracy == b.speed_accuracy &&
           a.horizontal_drift == b.horizontal_drift && a.vertical_drift == b.vertical_drift &&
           a.horizontal_speed == b.horizontal_speed && a.vertical_speed == b.vertical_speed && a.spoofed == b.spoofed;
}

bool same_result(Result const & a, Result const & b)
{
    return a.decision == b.decision && a.status == b.status && same_checks(a.failures, b.failures) &&
           a.invalid_fix == b.invalid_fix && a.qualified == b.qualified && a.drift_valid == b.drift_valid &&
           same(a.horizontal_drift, b.horizontal_drift) && same(a.vertical_drift, b.vertical_drift) &&
           same(a.horizontal_speed, b.horizontal_speed) && same(a.vertical_speed, b.vertical_speed) &&
           a.last_fail_us == b.last_fail_us && a.last_pass_us == b.last_pass_us;
}

bool same_monitor(Quality const & a, Quality const & b)
{
    return covariance_oracle::same_matrix(a.m_position_rate, b.m_position_rate) &&
           covariance_oracle::same_matrix(a.m_velocity, b.m_velocity) && a.m_sample_time_us == b.m_sample_time_us &&
           a.m_update_time_us == b.m_update_time_us && a.m_last_fail_us == b.m_last_fail_us &&
           a.m_last_pass_us == b.m_last_pass_us && same_checks(a.m_failures, b.m_failures) &&
           a.m_previous_position_valid == b.m_previous_position_valid && a.m_qualified == b.m_qualified;
}

bool same_group(Session::gnss_lifecycle_type::GroupState const & a, Session::gnss_lifecycle_type::GroupState const & b)
{
    return a.active == b.active && a.action == b.action && a.recovery_required == b.recovery_required &&
           a.stop_reason == b.stop_reason && a.start_time_us == b.start_time_us &&
           a.last_fuse_time_us == b.last_fuse_time_us && a.last_reset_time_us == b.last_reset_time_us;
}

bool same_lifecycle(Session::gnss_lifecycle_type const & a, Session::gnss_lifecycle_type const & b)
{
    return same_group(a.m_state.horizontal_position, b.m_state.horizontal_position) &&
           same_group(a.m_state.vertical_position, b.m_state.vertical_position) &&
           same_group(a.m_state.velocity, b.m_state.velocity) &&
           a.m_state.vertical_velocity_reset_reason == b.m_state.vertical_velocity_reset_reason &&
           a.m_state.last_vertical_velocity_reset_time_us == b.m_state.last_vertical_velocity_reset_time_us &&
           a.m_state.restart_quality == b.m_state.restart_quality &&
           a.m_parameters.horizontal_timeout_us == b.m_parameters.horizontal_timeout_us &&
           a.m_parameters.height_data_timeout_us == b.m_parameters.height_data_timeout_us &&
           a.m_parameters.height_fusion_timeout_us == b.m_parameters.height_fusion_timeout_us &&
           a.m_update_time_us == b.m_update_time_us && a.m_sample_time_us == b.m_sample_time_us &&
           a.m_last_quality_pass_us == b.m_last_quality_pass_us &&
           a.m_vertical_velocity_reset_pending == b.m_vertical_velocity_reset_pending;
}

bool same_sample(Sample const & a, Sample const & b)
{
    return a.time_us == b.time_us && a.fix_type == b.fix_type && a.satellites == b.satellites && same(a.pdop, b.pdop) &&
           same(a.horizontal_accuracy, b.horizontal_accuracy) && same(a.vertical_accuracy, b.vertical_accuracy) &&
           same(a.speed_accuracy, b.speed_accuracy) && a.spoofed == b.spoofed &&
           covariance_oracle::same_matrix(a.velocity_n, b.velocity_n) &&
           covariance_oracle::same_matrix(a.position_delta_n, b.position_delta_n) &&
           a.position_reference_time_us == b.position_reference_time_us;
}

bool nonnegative(double value) { return std::isfinite(value) && value >= 0; }

template <std::size_t Size>
void check_events(std::array<Session::InnovationEvent, Size> const & after,
                  std::array<Session::InnovationEvent, Size> const & before, bool cleared)
{
    for (std::size_t index = 0; index < Size; ++index)
    {
        auto const & event = after[index];
        auto expected = before[index];
        if (cleared)
        {
            expected = {};
            expected.clear = true;
        }
        __ESBMC_assert(event.clear == expected.clear && event.measurement == expected.measurement &&
                           event.reset == expected.reset && event.time_us == expected.time_us &&
                           same(event.innovation, expected.innovation) && same(event.test_ratio, expected.test_ratio),
                       "GNSS source changes clear every position/velocity event without a fictitious measurement");
    }
}
} // namespace session_gnss_quality_proof

namespace formal_eskf::runtime
{
template <> Status session_proof::Session::gnss_quality_sample(GnssQualitySample<backend_type> & output) const
{
    using namespace session_gnss_quality_proof;
    __ESBMC_assert(this == caller && samples++ == 0 && datums == 0 && updates == 0 && m_gnss.metadata_valid &&
                       m_gnss.sample.time_us == m_gnss.input.time_us,
                   "GNSS quality constructs one sample after selected-time and metadata admission");
    // Conversion is an output-local producer, including arbitrary scratch on failure.
    output = supplied.sample;
    return supplied.conversion;
}

template <>
bool session_proof::Session::update_height_datum(std::uint64_t time, geodesy::GeodeticPosition const & position,
                                                 double altitude)
{
    using namespace session_gnss_quality_proof;
    auto const & gps = caller->m_gnss.input.sample;
    __ESBMC_assert(
        this == caller && samples == 1 && datums++ == 0 && updates == 0 && time == gps.stamp.time_us &&
            same(position.latitude_deg, gps.latitude_deg) && same(position.longitude_deg, gps.longitude_deg) &&
            same(position.height_ellipsoid_m, gps.altitude_ellipsoid_m) && same(altitude, gps.altitude_msl_m),
        "GNSS datum admission forwards the raw physical epoch and both height datums before quality");
    // The following caller path does not consume these geographic participants.
    // Allow arbitrary writes on either result, rather than assuming atomicity;
    // their own value/publication contract belongs to T-42.
    m_height_datum = supplied.datum_candidate;
    m_origin_control.datum_frame = supplied.frame_candidate;
    return supplied.datum;
}

template <>
session_gnss_quality_proof::Result
session_gnss_quality_proof::Quality::update(sample_type const & sample, GnssQualityMotion motion, std::uint64_t now,
                                            parameters_type const & parameters)
{
    using namespace session_gnss_quality_proof;
    __ESBMC_assert(this == &caller->m_gnss.quality && samples == 1 && updates++ == 0 &&
                       supplied.conversion == Status::success && same_sample(sample, supplied.sample) &&
                       now == caller->m_time_us && &parameters == &caller->m_gnss.quality_parameters,
                   "GNSS quality monitor receives the complete conversion result, delayed epoch and owned settings");
    observed_sample = sample;
    observed_motion = motion;
    // Every status, decision and complete mutable monitor outcome is admitted.
    // The caller must not assume an invalid-call or rejection rolls it back.
    *this = supplied.monitor;
    return supplied.quality;
}
} // namespace formal_eskf::runtime

namespace session_gnss_quality_proof
{
void check(Session & owner, Results results)
{
    caller = &owner;
    supplied = results;
    samples = datums = updates = 0;
    startup_proof::Math::sin = {results.sine, results.sine, 0, 0, 0};
    startup_proof::Math::cos = {results.cosine, results.cosine, 0, 0, 0};
    auto const before = owner.m_gnss;
    auto const position_events = owner.m_innovations.position;
    auto const velocity_events = owner.m_innovations.velocity;
    auto const state = owner.m_state;
    auto const covariance = owner.m_covariance;
    auto const time = owner.m_time_us;
    auto const covariance_time = owner.m_covariance_time_us;
    auto const completion = owner.m_completed_fusion_us;
    auto const session = owner.m_session_id;
    auto const frame = owner.m_frame_epoch;
    auto const order = owner.m_evaluation_order;
    auto const diagnostic = owner.m_diagnostic_gnss_quality;
    auto const epoch = owner.m_gnss_quality_epoch;
    auto const motion = owner.m_gnss_quality_motion;
    auto const evaluated = owner.m_gnss_quality_evaluated;
    auto const selection = owner.m_gnss_selection;
    auto const rejects = owner.m_statistics.rejections;
    auto const errors = owner.m_statistics.errors;
    auto const faults = owner.m_fault_count;
    auto const fault = owner.m_fault;
    auto const failure = owner.m_failure_status;
    auto const failure_operation = owner.m_failure_operation;
    auto const & gps = before.input.sample;

    bool const new_sample = before.input.time_us > before.sample_time_us && before.input.time_us <= time;
    bool const changed =
        new_sample && (before.input.generation != before.generation ||
                       (gps.stamp.source.logical_stream_id == 0 && gps.stamp.source.device_id != before.device_id));
    bool const fresh = new_sample && gps.velocity_valid && before.input.time_us != 0 &&
                       time - before.input.time_us <= owner.m_settings.gnss.maximum_sample_age_us;
    bool const metadata = std::isfinite(gps.latitude_deg) && gps.latitude_deg >= -90. && gps.latitude_deg <= 90. &&
                          std::isfinite(gps.longitude_deg) && gps.longitude_deg >= -180. && gps.longitude_deg <= 180. &&
                          std::isfinite(gps.altitude_ellipsoid_m) && nonnegative(gps.hdop) && nonnegative(gps.vdop);
    bool const conversion = fresh && metadata;
    bool const complete = results.conversion == Status::success &&
                          covariance_oracle::finite_matrix(results.sample.position_delta_n) && gps.fix_type >= 3 &&
                          covariance_oracle::finite_matrix(gps.velocity_n) && nonnegative(gps.horizontal_accuracy_m) &&
                          nonnegative(gps.vertical_accuracy_m) && nonnegative(gps.speed_accuracy_m_s);
    double const separation = gps.altitude_ellipsoid_m - gps.altitude_msl_m;
    double const change = separation - owner.m_height_datum.separation_m();
    bool const datum = conversion && complete && owner.m_initialized && !gps.spoofed &&
                       gps.stamp.time_us > owner.m_height_datum.time_us() &&
                       gps.vertical_accuracy_m <= before.quality_parameters.maximum_vertical_accuracy &&
                       separation >= -120. && separation <= 120. &&
                       (!owner.m_height_datum.initialized() || (change >= -5. && change <= 5.));
    bool const admitted = conversion && (!datum || results.datum);
    bool const enabled =
        owner.m_gnss_fusion.horizontal_position || owner.m_gnss_fusion.height || owner.m_gnss_fusion.velocity;
    bool const horizontal_enabled = owner.m_gnss_fusion.horizontal_position;
    bool const quality = admitted && enabled;
    bool const monitor = quality && results.conversion == Status::success;
    Result expected_result = changed ? Result{} : before.quality_result;
    if (fresh && (!metadata || (datum && !results.datum)) && enabled)
    {
        // A datum rejection does not reset a previously qualified monitor.
        if (!metadata)
        {
            expected_result = {};
        }
    }
    if (quality)
    {
        expected_result =
            monitor ? results.quality : Result{.decision = Decision::rejected, .status = results.conversion};
    }
    Quality expected_monitor = changed ? Quality{} : before.quality;
    if ((fresh && !metadata && enabled) || (quality && !monitor))
    {
        expected_monitor = Quality{};
    }
    if (monitor)
    {
        expected_monitor = results.monitor;
    }
    bool const invalid_call = quality && expected_result.decision == Decision::invalid_call;
    bool const failure_new = invalid_call && expected_result.status != Status::success;
    Selection expected_selection = selection;
    if (new_sample && !fresh)
    {
        expected_selection = gps.velocity_valid ? Selection::expired : Selection::velocity_unavailable;
    }
    else if (fresh && !admitted)
    {
        expected_selection = Selection::invalid_metadata;
    }
    else if (admitted && !enabled)
    {
        expected_selection = Selection::disabled;
    }
    else if (quality)
    {
        expected_selection = Selection::evaluated;
    }

    owner.update_gps_quality();
    __ESBMC_assert(samples == unsigned(conversion) && datums == unsigned(datum) && updates == unsigned(monitor),
                   "GNSS admission orders conversion, optional datum and enabled quality evaluation exactly once");
    __ESBMC_assert(owner.m_gnss.sample_time_us == (new_sample ? before.input.time_us : before.sample_time_us) &&
                       owner.m_gnss.device_id == (new_sample ? gps.stamp.source.device_id : before.device_id) &&
                       owner.m_gnss.generation == (changed ? before.input.generation : before.generation),
                   "GNSS consumed and source watermarks advance only for a new nonfuture selected sample");
    __ESBMC_assert(
        same_lifecycle(owner.m_gnss.lifecycle, changed ? Session::gnss_lifecycle_type{} : before.lifecycle) &&
            same_monitor(owner.m_gnss.quality, expected_monitor),
        "GNSS source/metadata changes reset only the required owners and retain each monitor outcome");
    check_events(owner.m_innovations.position, position_events, changed);
    check_events(owner.m_innovations.velocity, velocity_events, changed);
    __ESBMC_assert(owner.m_gnss.position_rejected == (!changed && before.position_rejected) &&
                       owner.m_gnss.velocity_rejected == (!changed && before.velocity_rejected) &&
                       same(owner.m_gnss.position_test_ratio, changed ? double(NAN) : before.position_test_ratio) &&
                       construction_proof::same_quality(owner.m_gnss.quality_parameters, before.quality_parameters),
                   "GNSS source changes invalidate retained rejection ratios without changing quality settings");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(
            same(owner.m_gnss.velocity_test_ratios(axis), changed ? double(NAN) : before.velocity_test_ratios(axis)),
            "GNSS source changes invalidate every velocity ratio");
    }
    bool const consumed_fix = quality && !invalid_call;
    bool const cleared_fix = changed || (fresh && !metadata && enabled);
    auto const projected_time = results.conversion == Status::success ? results.sample.time_us : before.input.time_us;
    __ESBMC_assert(
        owner.m_gnss.previous_fix.time_us() == (consumed_fix  ? projected_time
                                                : cleared_fix ? 0
                                                              : before.previous_fix.time_us()) &&
            same(owner.m_gnss.previous_altitude, consumed_fix ? gps.altitude_msl_m : before.previous_altitude) &&
            same(owner.m_gnss.previous_ellipsoid_altitude,
                 consumed_fix ? gps.altitude_ellipsoid_m : before.previous_ellipsoid_altitude),
        "GNSS reference advances after a consumed quality result, never after invalid-call or skipped data");
    auto const sample_time = fresh && enabled ? before.input.time_us : 0;
    bool const establish_reference = consumed_fix && horizontal_enabled &&
                                     expected_result.decision == Decision::accepted &&
                                     before.reference_stamp.time_us == 0;
    auto const & reference_stamp = establish_reference ? gps.stamp : before.reference_stamp;
    __ESBMC_assert(
        owner.m_gnss.reference_stamp.time_us == reference_stamp.time_us &&
            observation_configuration_proof::same_source(owner.m_gnss.reference_stamp.source, reference_stamp.source) &&
            owner.m_gnss.reference_generation ==
                (establish_reference ? before.input.generation : before.reference_generation) &&
            same(owner.m_gnss.reference.latitude_deg,
                 establish_reference ? gps.latitude_deg : before.reference.latitude_deg) &&
            same(owner.m_gnss.reference.longitude_deg,
                 establish_reference ? gps.longitude_deg : before.reference.longitude_deg) &&
            same(owner.m_gnss.reference.height_ellipsoid_m,
                 establish_reference ? gps.altitude_ellipsoid_m : before.reference.height_ellipsoid_m),
        "Only qualified horizontal aiding establishes a missing geographic reference with raw source identity");
    auto const sample_quality = quality && !invalid_call ? expected_result.decision : Decision::invalid_call;
    bool const sample_available = !(fresh && enabled && !admitted);
    __ESBMC_assert(
        owner.m_gnss.sample.time_us == sample_time && owner.m_gnss.sample.quality == sample_quality &&
            owner.m_gnss.sample.quality_available == sample_available &&
            owner.m_gnss.metadata_valid == (fresh     ? admitted
                                            : changed ? false
                                                      : before.metadata_valid) &&
            same_result(owner.m_gnss.quality_result, expected_result) && owner.m_gnss_selection == expected_selection,
        "GNSS quality publishes only the admitted sample and distinguishes disabled, invalid and evaluated data");
    __ESBMC_assert(owner.m_gnss_quality_evaluated == (quality || evaluated) &&
                       same_result(owner.m_diagnostic_gnss_quality, quality ? expected_result : diagnostic),
                   "GNSS diagnostic results change only when quality was evaluated");
    if (quality)
    {
        formal_eskf::runtime::EvaluationEpoch expected_epoch;
        expected_epoch.session_id = session;
        expected_epoch.raw_time_us = gps.stamp.time_us;
        expected_epoch.arrival_time_us = before.input.arrival_time_us;
        expected_epoch.selection_time_us = before.input.time_us;
        expected_epoch.evaluation_time_us = time;
        expected_epoch.source_generation = before.input.generation;
        expected_epoch.frame_epoch = frame;
        expected_epoch.order = order + 1;
        expected_epoch.device_id = gps.stamp.source.device_id;
        expected_epoch.calibration_count = gps.stamp.source.calibration_count;
        __ESBMC_assert(diagnostic_proof::same(owner.m_gnss_quality_epoch, expected_epoch),
                       "GNSS quality diagnostics retain raw, arrival, selection, evaluation and source epochs");
        bool const in_air = before.context.land.known ? !before.context.land.landed
                                                      : before.context.vehicle.known && before.context.vehicle.armed;
        bool const at_rest = before.context.land.known && before.context.land.at_rest;
        __ESBMC_assert(
            owner.m_gnss_quality_motion.in_air == in_air && owner.m_gnss_quality_motion.vehicle_at_rest == at_rest &&
                (!monitor || (observed_motion.in_air == in_air && observed_motion.vehicle_at_rest == at_rest)),
            "GNSS quality uses selected land/vehicle context with explicit land precedence");
    }
    else
    {
        __ESBMC_assert(diagnostic_proof::same(owner.m_gnss_quality_epoch, epoch) &&
                           owner.m_gnss_quality_motion.in_air == motion.in_air &&
                           owner.m_gnss_quality_motion.vehicle_at_rest == motion.vehicle_at_rest,
                       "GNSS skipped quality retains prior diagnostic epochs and motion");
    }
    __ESBMC_assert(owner.m_session_id == session && owner.m_frame_epoch == frame &&
                       owner.m_evaluation_order == order + unsigned(quality),
                   "GNSS quality allocates exactly one evaluation order and preserves session/frame identity");
    bool const rejected = (fresh && !admitted) || (quality && expected_result.decision == Decision::rejected);
    __ESBMC_assert(
        owner.m_statistics.rejections == rejects + unsigned(rejected) && owner.m_fault == (fault || failure_new) &&
            owner.m_statistics.errors == errors + unsigned(!fault && failure_new) &&
            owner.m_fault_count == faults + unsigned(!fault && failure_new) &&
            owner.m_failure_status == (!fault && failure_new ? expected_result.status : failure) &&
            owner.m_failure_operation == (!fault && failure_new ? Operation::gnss_quality : failure_operation) &&
            owner.m_operation == Operation::gnss_quality,
        "GNSS invalid-call faults retain first-failure provenance while data rejection is counted separately");
    __ESBMC_assert(
        startup_proof::same_state(owner.m_state, state) &&
            covariance_oracle::same_matrix(owner.m_covariance, covariance) && owner.m_time_us == time &&
            owner.m_covariance_time_us == covariance_time && owner.m_completed_fusion_us == completion &&
            observation_configuration_proof::same_gnss(owner.m_gnss.input, before.input) &&
            owner.m_gnss.corrections == before.corrections,
        "GNSS quality alone neither corrects state/P nor rewrites the selected observation or fusion epochs");
}
} // namespace session_gnss_quality_proof

void verify_session_gnss_quality(session_proof::Session owner, session_gnss_quality_proof::Results results)
{
    session_gnss_quality_proof::check(owner, results);
}
