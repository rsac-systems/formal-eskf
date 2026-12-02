// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_SETTINGS_ARRAY
#include "configuration_array.hpp"
#endif
#include "support.hpp"
#include "diagnostic_contract.hpp"

#ifndef FORMAL_ESKF_PROOF_REPORT_GROUP
#define FORMAL_ESKF_PROOF_REPORT_GROUP 0
#endif
static_assert(FORMAL_ESKF_PROOF_REPORT_GROUP >= 0 && FORMAL_ESKF_PROOF_REPORT_GROUP < 6);

#ifndef FORMAL_ESKF_PROOF_REPORT_SOURCE
#define FORMAL_ESKF_PROOF_REPORT_SOURCE 0
#endif
static_assert(FORMAL_ESKF_PROOF_REPORT_SOURCE >= 0 && FORMAL_ESKF_PROOF_REPORT_SOURCE < 3);

namespace reporting_proof
{
using diagnostic_proof::Diagnostic;
using diagnostic_proof::Epoch;
using diagnostic_proof::Outcome;
using diagnostic_proof::same;
using session_proof::Observations;
using session_proof::Session;
using session_proof::Status;
using Source = Observations::SourceStamp;
using Admission = Observations::Admission;
using Selection = Observations::Selection;

unsigned same(Source const & a, Source const & b)
{
    return (a.time_us == b.time_us) & (a.source.device_id == b.source.device_id) &
           (a.source.calibration_count == b.source.calibration_count) &
           (a.source.logical_stream_id == b.source.logical_stream_id);
}

unsigned same(Observations::PushResult const & a, Observations::PushResult const & b)
{
    return (a.decision == b.decision) & (a.source_changed == b.source_changed) &
           (a.source_discarded == b.source_discarded) & (a.overwritten == b.overwritten);
}

unsigned same(Session::AdmissionReport const & a, Session::AdmissionReport const & b)
{
    return (same(a.input, b.input)) & (same(a.result, b.result)) & (a.arrival_time_us == b.arrival_time_us) &
           (a.attempts == b.attempts) & (a.accepted == b.accepted) & (a.rejected == b.rejected) &
           (a.selected == b.selected) & (a.superseded == b.superseded) & (a.expired == b.expired) &
           (a.source_discarded == b.source_discarded) & (a.overflow == b.overflow);
}

unsigned same(formal_eskf::runtime::GnssQualityResult<double> const & a,
              formal_eskf::runtime::GnssQualityResult<double> const & b)
{
    return (a.decision == b.decision) & (a.status == b.status) & (a.failures.satellites == b.failures.satellites) &
           (a.failures.pdop == b.failures.pdop) & (a.failures.horizontal_accuracy == b.failures.horizontal_accuracy) &
           (a.failures.vertical_accuracy == b.failures.vertical_accuracy) &
           (a.failures.speed_accuracy == b.failures.speed_accuracy) &
           (a.failures.horizontal_drift == b.failures.horizontal_drift) &
           (a.failures.vertical_drift == b.failures.vertical_drift) &
           (a.failures.horizontal_speed == b.failures.horizontal_speed) &
           (a.failures.vertical_speed == b.failures.vertical_speed) & (a.failures.spoofed == b.failures.spoofed) &
           (a.invalid_fix == b.invalid_fix) & (a.qualified == b.qualified) & (a.drift_valid == b.drift_valid) &
           (same(a.horizontal_drift, b.horizontal_drift)) & (same(a.vertical_drift, b.vertical_drift)) &
           (same(a.horizontal_speed, b.horizontal_speed)) & (same(a.vertical_speed, b.vertical_speed)) &
           (a.last_fail_us == b.last_fail_us) & (a.last_pass_us == b.last_pass_us);
}

unsigned same(formal_eskf::runtime::MagneticFieldCheck<double> const & a,
              formal_eskf::runtime::MagneticFieldCheck<double> const & b)
{
    return (a.status == b.status) & (a.accepted == b.accepted) & (a.diagnostics_valid == b.diagnostics_valid) &
           (a.strength_checked == b.strength_checked) & (a.inclination_checked == b.inclination_checked) &
           (a.heading_checked == b.heading_checked) & (a.failures.reference == b.failures.reference) &
           (a.failures.strength == b.failures.strength) & (a.failures.inclination == b.failures.inclination) &
           (a.failures.horizontal_field == b.failures.horizontal_field) & (a.failures.heading == b.failures.heading) &
           (same(a.strength, b.strength)) & (same(a.reference_strength, b.reference_strength)) &
           (same(a.inclination_error, b.inclination_error)) & (same(a.heading_error, b.heading_error));
}

// Expected epochs are assembled from the source contract, including fields that
// must remain unavailable (zero). Sensor timestamp and selected time are distinct.
template <typename Input> Epoch expected_epoch(Session const & owner, Input const & input, std::uint64_t order)
{
    return {owner.m_session_id,
            input.sample.stamp.time_us,
            input.arrival_time_us,
            input.time_us,
            owner.m_time_us,
            input.generation,
            owner.m_frame_epoch,
            order,
            0,
            input.sample.stamp.source.device_id,
            0,
            input.sample.stamp.source.calibration_count};
}

template <typename Input> void epoch(Session & owner, Input const & input)
{
    auto const expected = expected_epoch(owner, input, owner.m_evaluation_order + 1);
    auto const actual = owner.evaluation_epoch(input);
    __ESBMC_assert(same(actual, expected) && owner.m_evaluation_order == expected.order,
                   "Evaluation epochs retain raw, receipt, selected and estimator clocks with one sequence increment");
}

void gravity(Session & owner, session_proof::Input const & input, std::uint64_t interval, bool clipping)
{
    Epoch const expected{owner.m_session_id,
                         input.time_us,
                         owner.m_delayed_imu_arrival_us,
                         input.time_us,
                         owner.m_time_us,
                         0,
                         owner.m_frame_epoch,
                         owner.m_evaluation_order + 1,
                         interval,
                         input.source.accelerometer_id,
                         0,
                         input.source.accelerometer_calibration};
    auto const before = input;
    auto const actual = owner.gravity_epoch(input, interval, clipping);
    __ESBMC_assert(same(actual, expected) && owner.m_evaluation_order == expected.order &&
                       session_proof::same_source(owner.m_gravity_source, input.source) &&
                       owner.m_gravity_clipping_available == clipping && session_proof::same_input(input, before),
                   "Gravity reporting binds the completed interval source, clipping availability and all clocks");
}

void selection(Session & owner, unsigned source, Observations::PopResult const & input)
{
    __ESBMC_assume(source < 3);
    Session::AdmissionReport expected[3];
    for (unsigned i = 0; i < 3; ++i)
    {
        expected[i] = owner.m_admissions[i];
    }
    expected[source].selected += input.decision == Selection::selected;
    expected[source].superseded += input.decision == Selection::selected ? input.retired : 0;
    expected[source].expired += input.decision == Selection::empty ? input.retired : 0;
    owner.record_selection(source, input);
    for (unsigned i = 0; i < 3; ++i)
    {
        __ESBMC_assert(same(owner.m_admissions[i], expected[i]),
                       "Selection counts only the selected source and distinguishes superseded from expired records");
    }
}

void admission(Session & owner, unsigned source, Source const & stamp, std::uint64_t arrival,
               Observations::PushResult const & result)
{
    __ESBMC_assume(source < 3);
    Session::AdmissionReport expected[3];
    Diagnostic reports[6];
    for (unsigned i = 0; i < 3; ++i)
    {
        expected[i] = owner.m_admissions[i];
    }
    for (unsigned i = 0; i < 6; ++i)
    {
        reports[i] = owner.m_reports[i];
        bool const replaced = result.source_changed && (source == 0 ? i < 3 : i == (source == 1 ? 5 : 3));
        if (replaced)
        {
            auto const counts = reports[i].counts;
            reports[i] = {};
            reports[i].counts = counts;
        }
    }
    auto & entry = expected[source];
    entry.input = stamp;
    entry.arrival_time_us = arrival;
    entry.result = result;
    entry.attempts += 1;
    entry.accepted += result.decision == Admission::queued;
    entry.rejected += result.decision != Admission::queued;
    entry.source_discarded += result.source_discarded;
    entry.overflow += result.overwritten;
    auto const totals = owner.m_statistics;
    auto const gps_epoch = source == 0 && result.source_changed ? Epoch{} : owner.m_gnss_quality_epoch;
    auto const mag_epoch = source == 1 && result.source_changed ? Epoch{} : owner.m_magnetic_quality_epoch;
    auto const gps = source == 0 && result.source_changed ? decltype(owner.m_diagnostic_gnss_quality){}
                                                          : owner.m_diagnostic_gnss_quality;
    auto const mag = source == 1 && result.source_changed ? decltype(owner.m_diagnostic_magnetic_quality){}
                                                          : owner.m_diagnostic_magnetic_quality;
    bool const gps_valid = !(source == 0 && result.source_changed) && owner.m_gnss_quality_evaluated;
    bool const mag_valid = !(source == 1 && result.source_changed) && owner.m_magnetic_quality_evaluated;
    auto const gps_selection =
        source == 0 && result.source_changed ? Session::QualitySelection::none : owner.m_gnss_selection;
    owner.record_admission(source, stamp, arrival, result);
    for (unsigned i = 0; i < 3; ++i)
    {
        __ESBMC_assert(same(owner.m_admissions[i], expected[i]), "Admission binds receipt, source, outcome and totals");
    }
    for (unsigned i = 0; i < 6; ++i)
    {
        diagnostic_proof::check_same(
            owner.m_reports[i], reports[i],
            "Source replacement clears only its diagnostic groups and retains their lifetime counts");
    }
    __ESBMC_assert(same(owner.m_gnss_quality_epoch, gps_epoch) && same(owner.m_magnetic_quality_epoch, mag_epoch) &&
                       same(owner.m_diagnostic_gnss_quality, gps) && same(owner.m_diagnostic_magnetic_quality, mag) &&
                       owner.m_gnss_quality_evaluated == gps_valid && owner.m_magnetic_quality_evaluated == mag_valid &&
                       owner.m_gnss_selection == gps_selection,
                   "Source replacement invalidates only the matching quality evidence and selection decision");
    auto const & actual = owner.m_statistics;
    __ESBMC_assert(actual.arrival_rejections == totals.arrival_rejections + (result.decision != Admission::queued) &&
                       actual.rate_rejections == totals.rate_rejections + (result.decision == Admission::too_fast) &&
                       actual.stale_arrivals == totals.stale_arrivals + (result.decision == Admission::stale ||
                                                                         result.decision == Admission::imu_stale) &&
                       actual.source_discards == totals.source_discards + result.source_discarded &&
                       actual.overflows == totals.overflows + result.overwritten &&
                       actual.retired_observations == totals.retired_observations &&
                       actual.max_fusion_age == totals.max_fusion_age && actual.predictions == totals.predictions &&
                       actual.baro_updates == totals.baro_updates && actual.rejections == totals.rejections &&
                       actual.errors == totals.errors && actual.gaps == totals.gaps &&
                       actual.mag_model_unavailable == totals.mag_model_unavailable,
                   "Admission updates exactly the five aggregate admission counters with modulo accounting");
}

void height(Session & owner, Session::height_type::Result const & result, bool committed, unsigned group)
{
    __ESBMC_assume(group < 6);
    Diagnostic expected = owner.m_reports[group];
    auto order = owner.m_evaluation_order;
    for (unsigned source = 0; source < 2; ++source)
    {
        auto const & input = result.evidence[source];
        if (input.evaluated || input.reset_attempted)
        {
            ++order;
            if (group != (source == 0 ? 3U : 2U))
            {
                continue;
            }
            auto const when = source == 0 ? expected_epoch(owner, owner.m_barometer, order)
                                          : expected_epoch(owner, owner.m_gnss.input, order);
            auto & output = expected;
            if (input.evaluated)
            {
                auto const decision = input.fusion.decision;
                auto const action = decision == formal_eskf::runtime::FusionDecision::fused
                                        ? (committed ? Outcome::corrected : Outcome::rolled_back)
                                    : decision == formal_eskf::runtime::FusionDecision::rejected ? Outcome::rejected
                                                                                                 : Outcome::failed;
                output = diagnostic_proof::evaluation(output, when, action, input.fusion.status, true);
                output.gate_valid = input.fusion.diagnostics_valid;
                output.dimension = 1;
                if (input.fusion.diagnostics_valid)
                {
                    output.innovation[0] = input.fusion.innovation(0);
                    output.variance[0] = input.fusion.innovation_variance(0);
                    output.test_ratio[0] = input.fusion.test_ratio(0);
                }
                output.fusion_innovation[0] = input.fusion_innovation;
                output.innovation_limited = input.limited;
                output.transaction_status = committed                          ? Status::success
                                            : result.status == Status::success ? owner.m_failure_status
                                                                               : result.status;
            }
            if (input.reset_attempted)
            {
                bool const reset = committed && input.reset_status == Status::success;
                output.reset = {when, input.reset_status, true, reset};
                output.counts.resets += reset;
                output.counts.reset_failures += !reset;
                if (reset)
                {
                    output.last_reset_us = when.evaluation_time_us;
                }
            }
        }
    }
    owner.record_height(result, committed);
    __ESBMC_assert(owner.m_evaluation_order == order, "Height reporting allocates one epoch per participating source");
    diagnostic_proof::check_same(
        owner.m_reports[group], expected,
        "Height reporting preserves attempted evidence across rollback without inventing committed resets");
}

unsigned same(Session::InnovationEvent const & a, Session::InnovationEvent const & b)
{
    return (a.clear == b.clear) & (a.measurement == b.measurement) & (a.reset == b.reset) & (a.time_us == b.time_us) &
           (same(a.innovation, b.innovation)) & (same(a.test_ratio, b.test_ratio));
}

unsigned same(Session::Innovations const & a, Session::Innovations const & b)
{
    unsigned equal = a.clear_height == b.clear_height;
    for (unsigned i = 0; i < 3; ++i)
    {
        equal &= same(a.velocity[i], b.velocity[i]) && same(a.magnetic[i], b.magnetic[i]);
        if (i < 2)
        {
            auto const & x = a.height[i];
            auto const & y = b.height[i];
            equal &= same(a.position[i], b.position[i]) && x.time_us == y.time_us && same(x.innovation, y.innovation) &&
                     same(x.test_ratio, y.test_ratio) && x.valid == y.valid && x.source_changed == y.source_changed &&
                     x.measurement == y.measurement && x.reset == y.reset;
        }
    }
    return (equal);
}

// Keep each typed event independent; conditional references across arrays
// create unnecessary alias expressions in the verifier's array encoding.
void check_event(Session::InnovationEvent const & actual, Session::InnovationEvent const & expected)
{
    __ESBMC_assert(actual.time_us == expected.time_us && actual.clear == expected.clear &&
                       actual.measurement == expected.measurement && actual.reset == expected.reset,
                   "Innovation drain retains every event timestamp and independent flag");
    __ESBMC_assert(same(actual.innovation, expected.innovation), "Innovation drain retains every residual");
    __ESBMC_assert(same(actual.test_ratio, expected.test_ratio), "Innovation drain retains every test ratio");
}

void check_events(Session::Innovations const & actual, Session::Innovations const & expected)
{
    __ESBMC_assert(actual.clear_height == expected.clear_height, "Innovation drain preserves the height clear flag");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        check_event(actual.velocity[axis], expected.velocity[axis]);
        check_event(actual.magnetic[axis], expected.magnetic[axis]);
    }
    for (unsigned axis = 0; axis < 2; ++axis)
    {
        check_event(actual.position[axis], expected.position[axis]);
        auto const & a = actual.height[axis];
        auto const & b = expected.height[axis];
        __ESBMC_assert(a.time_us == b.time_us && a.valid == b.valid && a.source_changed == b.source_changed &&
                           a.measurement == b.measurement && a.reset == b.reset,
                       "Innovation drain retains every height timestamp and independent flag");
        __ESBMC_assert(same(a.innovation, b.innovation), "Innovation drain retains both height residuals");
        __ESBMC_assert(same(a.test_ratio, b.test_ratio), "Innovation drain retains both height test ratios");
    }
}

void consume(Session & owner)
{
    auto const before = owner.m_innovations;
    auto const first = owner.take_innovations();
    check_events(first, before);
    check_events(owner.m_innovations, Session::Innovations{});
    // The arbitrary pre-state includes an empty mailbox. Reapplying this
    // one-step contract proves repeated drains; native controls exercise the
    // explicit two-call sequence and independent returned value.
}

void innovation(Session::InnovationEvent & owner, std::uint64_t time, double residual, double ratio, bool reset)
{
    auto expected = owner;
    if (reset)
    {
        expected.reset = true;
        expected.time_us = time;
        owner.record_reset(time);
    }
    else
    {
        expected.measurement = true;
        expected.time_us = time;
        expected.innovation = residual;
        expected.test_ratio = ratio;
        owner.record(time, residual, ratio);
    }
    __ESBMC_assert(same(owner, expected), "Innovation events retain independent clear, measurement and reset facts");
}
} // namespace reporting_proof

void verify_session_reporting_gnss_epoch(session_proof::Session owner,
                                         session_proof::Observations::GnssObservation input)
{
    reporting_proof::epoch(owner, input);
}

void verify_session_reporting_magnetic_epoch(session_proof::Session owner,
                                             session_proof::Observations::MagneticObservation input)
{
    reporting_proof::epoch(owner, input);
}

void verify_session_reporting_barometer_epoch(session_proof::Session owner,
                                              session_proof::Observations::BarometerObservation input)
{
    reporting_proof::epoch(owner, input);
}

void verify_session_reporting_gravity_epoch(session_proof::Session owner, session_proof::Input input,
                                            std::uint64_t interval, bool clipping)
{
    reporting_proof::gravity(owner, input, interval, clipping);
}

void verify_session_reporting_selection(session_proof::Session owner, session_proof::Observations::PopResult input)
{
    reporting_proof::selection(owner, FORMAL_ESKF_PROOF_REPORT_SOURCE, input);
}

void verify_session_reporting_admission(session_proof::Session owner, reporting_proof::Source stamp,
                                        std::uint64_t arrival, session_proof::Observations::PushResult result)
{
    reporting_proof::admission(owner, FORMAL_ESKF_PROOF_REPORT_SOURCE, stamp, arrival, result);
}

void verify_session_reporting_height(session_proof::Session owner, session_proof::Session::height_type::Result result,
                                     bool committed)
{
    reporting_proof::height(owner, result, committed, FORMAL_ESKF_PROOF_REPORT_GROUP);
}

void verify_session_reporting_consume(session_proof::Session owner) { reporting_proof::consume(owner); }

void verify_session_reporting_innovation(session_proof::Session::InnovationEvent owner, std::uint64_t time,
                                         double residual, double ratio, bool reset)
{
    reporting_proof::innovation(owner, time, residual, ratio, reset);
}
