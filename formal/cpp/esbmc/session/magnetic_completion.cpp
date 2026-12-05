// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "magnetic_contract.hpp"
#include "geographic_frame.hpp"
#include "frame_relation.hpp"
#include "diagnostic_contract.hpp"
#include "../magnetometer_lifecycle_support.hpp"

#include "innovation_contract.hpp"

namespace magnetic_completion_proof
{
using namespace session_proof;
using magnetic_contract::Conditions;
using magnetic_contract::Lifecycle;
using magnetic_contract::same_conditions;
using magnetic_contract::same_lifecycle;
using magnetic_contract::same_sample;
using magnetic_contract::Sample;
using Action = Lifecycle::Action;
using Decision = formal_eskf::runtime::FusionDecision;
using Filter = formal_eskf::runtime::MagnetometerFilter<Backend>;
using Model = Session::magnetic_model_type;
using Diagnostic = formal_eskf::runtime::FusionDiagnostic;

struct Estimate
{
    State state;
    Covariance covariance;
};

struct Results
{
    Status model_status, preparation, filter_status, fusion_status, reset_status;
    std::uint32_t reference;
    Model::HeadingSource heading_source;
    bool prepared_heading, field_accepted, fusion_return, reset_heading, reset_external;
    bool consistent;
    Lifecycle::Sample event{};
    Lifecycle fused, reset;
    Filter filtered;
    Decision decision;
    Estimate fused_estimate, reset_estimate;
    Diagnostic fused_report;
    std::uint64_t fused_order, reset_frame;
};

Session * caller;
Results const * supplied;
std::optional<Model::sample_type> const * provider;
Sample captured;
Conditions captured_conditions;
unsigned models, preparations, filters, fusions, reset_calls;
Lifecycle expected_update;
Status update_status;
bool lifecycle_reached;

void check_sample(Sample const & sample)
{
    auto expected = captured;
    expected.source.reference_id = supplied->reference;
    __ESBMC_assert(same_sample(sample, expected),
                   "Magnetic completion forwards its captured sample and adopted reference");
}

void clear_events_match(Session const & owner)
{
    if (!expected_update.m_state.filter_reset)
    {
        return;
    }
    static_assert(decltype(owner.m_innovations.magnetic){}.size() == 3);
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        auto const & event = owner.m_innovations.magnetic[axis];
        __ESBMC_assert(event.clear && !event.measurement && !event.reset && event.time_us == 0 &&
                           frame_relation::same(event.innovation, 0.) && frame_relation::same(event.test_ratio, 0.),
                       "Magnetic lifecycle filter reset clears all innovation evidence before later producers");
    }
}
} // namespace magnetic_completion_proof

namespace formal_eskf::runtime
{
template <>
void session_proof::Session::apply_magnetic_model(
    std::optional<session_proof::Session::magnetic_model_type::sample_type> const & model)
{
    using namespace magnetic_completion_proof;
    __ESBMC_assert(this == caller && &model == provider && models++ == 0 && preparations == 0 &&
                       m_operation == Operation::magnetic,
                   "Magnetic completion applies the actual provider before examining its reference");
    m_magnetic_model.m_reference_id = supplied->reference;
    m_magnetic_model.m_heading_source = supplied->heading_source;
    if (supplied->model_status != Status::success)
    {
        static_cast<void>(check(supplied->model_status));
    }
}

template <>
Status session_proof::Session::prepare_magnetic_observation(MagneticSample const & sample,
                                                            magnetic_lifecycle_type::Conditions const & conditions,
                                                            magnetic_lifecycle_type::Sample & event)
{
    using namespace magnetic_completion_proof;
    __ESBMC_assert(this == caller && models == 1 && preparations++ == 0 && sample.fresh &&
                       same_conditions(conditions, captured_conditions) && !m_fault,
                   "Magnetic observation preparation occurs only for a fresh captured sample before lifecycle");
    check_sample(sample);
    m_heading_aligned = supplied->prepared_heading;
    m_magnetic.heading.m_state.consistent = supplied->consistent;
    m_magnetic.observation.field.accepted = supplied->field_accepted;
    event = supplied->event;
    return supplied->preparation;
}

template <> Status magnetic_completion_proof::Filter::update(vector_type const & field, bool reseed)
{
    using namespace magnetic_completion_proof;
    __ESBMC_assert(this == &caller->m_magnetic.filter && lifecycle_reached &&
                       same_lifecycle(caller->m_magnetic.lifecycle, expected_update) && filters++ == 0 &&
                       fusions == 0 && reset_calls == 0 && captured.usable && !reseed &&
                       frame_relation::same_matrix(field, captured.field_b),
                   "Magnetic completion filters usable body measurements once after lifecycle acceptance");
    clear_events_match(*caller);
    *this = supplied->filtered;
    return supplied->filter_status;
}

template <> bool session_proof::Session::fuse_magnetic_observation(MagneticSample const & sample)
{
    using namespace magnetic_completion_proof;
    __ESBMC_assert(this == caller && lifecycle_reached && same_lifecycle(m_magnetic.lifecycle, expected_update) &&
                       fusions++ == 0 && reset_calls == 0 && filters == unsigned(captured.usable) &&
                       m_magnetic.lifecycle.m_state.action == Action::fuse && !m_fault,
                   "Magnetic completion fuses once only after accepted lifecycle and required filter");
    check_sample(sample);
    clear_events_match(*caller);
    m_state = supplied->fused_estimate.state;
    m_covariance = supplied->fused_estimate.covariance;
    m_magnetic.lifecycle = supplied->fused;
    m_magnetic.observation.fusion.decision = supplied->decision;
    report(Group::magnetic) = supplied->fused_report;
    m_evaluation_order = supplied->fused_order;
    if (supplied->fusion_status != Status::success)
    {
        static_cast<void>(check(supplied->fusion_status));
    }
    // A false return need not imply rollback. A broad producer outcome is
    // deliberate; no finite successful state/P or successful correction is assumed.
    return supplied->fusion_return;
}

template <> Status session_proof::Session::reset_magnetic_heading(std::uint64_t sample_time)
{
    using namespace magnetic_completion_proof;
    auto const expected_time = captured.fresh ? supplied->event.time_us : 0;
    __ESBMC_assert(this == caller && lifecycle_reached && reset_calls++ == 0 && sample_time == expected_time &&
                       m_magnetic.lifecycle.m_state.action == Action::reset &&
                       fusions == unsigned(expected_update.m_state.action == Action::fuse),
                   "Magnetic completion observes the post-feedback action and resets the exact lifecycle event");
    if (fusions == 0)
    {
        clear_events_match(*caller);
    }
    m_state = supplied->reset_estimate.state;
    m_covariance = supplied->reset_estimate.covariance;
    m_magnetic.lifecycle = supplied->reset;
    m_heading_aligned = supplied->reset_heading;
    m_external_heading = supplied->reset_external;
    m_frame_epoch = supplied->reset_frame;
    return supplied->reset_status;
}
} // namespace formal_eskf::runtime

namespace magnetic_completion_proof
{
void check(Session & owner, Results results, std::optional<Model::sample_type> const & input)
{
    caller = &owner;
    supplied = &results;
    provider = &input;
    captured = owner.m_pending_magnetic;
    captured_conditions = owner.m_pending_conditions;
    models = preparations = filters = fusions = reset_calls = 0;
    auto const state = owner.m_state;
    auto const covariance = owner.m_covariance;
    auto const lifecycle = owner.m_magnetic.lifecycle;
    auto const filter = owner.m_magnetic.filter;
    auto const diagnostic = owner.report(Session::Group::magnetic);
    auto const time = owner.m_time_us;
    auto const covariance_time = owner.m_covariance_time_us;
    auto const completion = owner.m_completed_fusion_us;
    auto const phase = owner.m_phase;
    auto const heading = owner.m_heading_aligned;
    auto const external = owner.m_external_heading;
    auto const horizontal = owner.m_magnetic.horizontal_aiding;
    auto const corrections = owner.m_magnetic.corrections;
    auto const rejections = owner.m_statistics.rejections;
    auto const errors = owner.m_statistics.errors;
    auto const faults = owner.m_fault_count;
    auto const fault = owner.m_fault;
    auto const failure = owner.m_failure_status;
    auto const operation = owner.m_failure_operation;
    auto const order = owner.m_evaluation_order;
    auto const frame = owner.m_frame_epoch;
    bool const tilt = owner.m_tilt_alignment.aligned();
    bool const ready = tilt && results.reference != 0 && !fault && results.model_status == Status::success;
    bool const prepare = ready && captured.fresh;
    bool const update = ready && (!prepare || results.preparation == Status::success);
    // Reuse the independent lifecycle transition oracle; production update
    // executes its real body here, including invalid-call partial writes.
    auto conditions = captured_conditions;
    conditions.ready = !captured.fresh || captured.usable;
    conditions.heading_consistent = prepare ? results.consistent : owner.m_magnetic.heading.m_state.consistent;
    conditions.heading_aligned =
        (prepare ? results.prepared_heading : heading) && !external && !owner.m_continuity.m_state.heading;
    conditions.enabled &= !external || results.heading_source != Model::HeadingSource::magnetic_north;
    Lifecycle::Sample event;
    if (captured.fresh)
    {
        event = results.event;
    }
    expected_update = lifecycle;
    update_status =
        mag_lifecycle_proof::input_status(lifecycle, time, conditions, owner.m_settings.magnetic.timing, event);
    if (update)
    {
        __ESBMC_assume(mag_lifecycle_proof::invariant(lifecycle));
        mag_lifecycle_proof::update_oracle(expected_update, time, conditions, owner.m_settings.magnetic.timing, event);
    }
    lifecycle_reached = update;
    bool const control = update && update_status == Status::success;
    bool const filtering = control && captured.usable;
    bool const act = control && (!filtering || results.filter_status == Status::success);
    bool const fuse = act && expected_update.m_state.action == Action::fuse;
    bool const post_fusion = act && (!fuse || results.fusion_return);
    bool const reset = post_fusion && (fuse ? results.fused.m_state.action == Action::reset
                                            : expected_update.m_state.action == Action::reset);
    bool const completed = post_fusion && (!reset || results.reset_status == Status::success);
    auto expected_lifecycle = lifecycle;
    if (reset)
    {
        expected_lifecycle = results.reset;
    }
    else if (fuse)
    {
        expected_lifecycle = results.fused;
    }
    else if (update)
    {
        expected_lifecycle = expected_update;
    }
    auto expected_filter = filter;
    if (control && expected_update.m_state.filter_reset)
    {
        expected_filter = {};
    }
    if (filtering)
    {
        expected_filter = results.filtered;
    }
    bool expected_heading = prepare ? results.prepared_heading : heading;
    bool const lost_before = control && lifecycle.m_state.active && !expected_update.m_state.active &&
                             !captured_conditions.horizontal_aiding && !external;
    if (lost_before)
    {
        expected_heading = false;
    }
    bool const expected_external = reset ? results.reset_external : external;
    if (reset)
    {
        expected_heading = results.reset_heading;
    }
    if (post_fusion && lifecycle.m_state.active && !expected_lifecycle.m_state.active &&
        !captured_conditions.horizontal_aiding && !expected_external)
    {
        expected_heading = false;
    }
    Status expected_failure = Status::success;
    if (tilt && results.model_status != Status::success)
    {
        expected_failure = results.model_status;
    }
    else if (prepare && results.preparation != Status::success)
    {
        expected_failure = results.preparation;
    }
    else if (update && update_status != Status::success)
    {
        expected_failure = update_status;
    }
    else if (filtering && results.filter_status != Status::success)
    {
        expected_failure = results.filter_status;
    }
    else if (fuse && results.fusion_status != Status::success)
    {
        expected_failure = results.fusion_status;
    }
    else if (reset && results.reset_status != Status::success)
    {
        expected_failure = results.reset_status;
    }
    bool const failed = expected_failure != Status::success;
    bool const rejected = fuse      ? results.decision == Decision::rejected
                          : prepare ? !captured.usable || !results.event.field_accepted
                                    : captured.time_us != 0 && !captured.fresh;

    owner.complete_magnetic(input);
    __ESBMC_assert(models == unsigned(tilt) && preparations == unsigned(prepare) && filters == unsigned(filtering) &&
                       fusions == unsigned(fuse) && reset_calls == unsigned(reset),
                   "Magnetic completion follows every guard and first producer failure without duplicate calls");
    __ESBMC_assert(
        same_lifecycle(owner.m_magnetic.lifecycle, expected_lifecycle) &&
            (reset  ? frame_relation::same_state(owner.m_state, results.reset_estimate.state)
             : fuse ? frame_relation::same_state(owner.m_state, results.fused_estimate.state)
                    : frame_relation::same_state(owner.m_state, state)) &&
            (reset  ? frame_relation::same_matrix(owner.m_covariance, results.reset_estimate.covariance)
             : fuse ? frame_relation::same_matrix(owner.m_covariance, results.fused_estimate.covariance)
                    : frame_relation::same_matrix(owner.m_covariance, covariance)) &&
            owner.m_magnetic.filter.m_initialized == expected_filter.m_initialized &&
            frame_relation::same_matrix(owner.m_magnetic.filter.m_field_b, expected_filter.m_field_b),
        "Magnetic completion retains the latest complete producer state/P/lifecycle/filter including failures");
    __ESBMC_assert(
        owner.m_heading_aligned == expected_heading && owner.m_external_heading == expected_external &&
            owner.m_magnetic.horizontal_aiding == (ready ? captured_conditions.horizontal_aiding : horizontal),
        "Magnetic completion revokes heading at both lifecycle transitions and preserves external authority");
    __ESBMC_assert(owner.m_magnetic.corrections ==
                           corrections + unsigned(completed && fuse && results.decision == Decision::fused) &&
                       owner.m_statistics.rejections == rejections + unsigned(completed && rejected),
                   "Magnetic completion counts outcomes only after the complete permitted sequence");
    __ESBMC_assert(owner.m_fault == (fault || failed) && owner.m_fault_count == faults + unsigned(!fault && failed) &&
                       owner.m_statistics.errors == errors + unsigned(!fault && failed) &&
                       owner.m_failure_status == (!fault && failed ? expected_failure : failure) &&
                       owner.m_failure_operation == (!fault && failed ? Operation::magnetic : operation) &&
                       owner.m_operation == Operation::magnetic,
                   "Magnetic completion preserves first-failure provenance and counts each new fault once");
    __ESBMC_assert(owner.m_time_us == time && owner.m_covariance_time_us == covariance_time &&
                       owner.m_completed_fusion_us == completion && owner.m_phase == phase &&
                       same_sample(owner.m_pending_magnetic, captured) &&
                       same_conditions(owner.m_pending_conditions, captured_conditions),
                   "Magnetic completion retains captured input/context and prediction/phase epochs");
    auto expected_report = diagnostic;
    if (fuse)
    {
        expected_report = results.fused_report;
    }
    if (reset)
    {
        formal_eskf::runtime::EvaluationEpoch epoch;
        auto const & selection = owner.m_magnetic.input;
        epoch.session_id = owner.m_session_id;
        epoch.raw_time_us = selection.sample.stamp.time_us;
        epoch.arrival_time_us = selection.arrival_time_us;
        epoch.selection_time_us = selection.time_us;
        epoch.evaluation_time_us = time;
        epoch.source_generation = selection.generation;
        epoch.frame_epoch = results.reset_frame;
        epoch.order = (fuse ? results.fused_order : order) + 1;
        epoch.device_id = selection.sample.stamp.source.device_id;
        epoch.calibration_count = selection.sample.stamp.source.calibration_count;
        epoch.reference_id = results.reference;
        expected_report.reset = {epoch, results.reset_status, true, results.reset_status == Status::success};
        expected_report.counts.resets += results.reset_status == Status::success;
        expected_report.counts.reset_failures += results.reset_status != Status::success;
        if (results.reset_status == Status::success)
        {
            expected_report.last_reset_us = time;
        }
    }
    __ESBMC_assert(
        diagnostic_proof::same(owner.report(Session::Group::magnetic), expected_report) &&
            owner.m_evaluation_order == (fuse ? results.fused_order : order) + unsigned(reset) &&
            owner.m_frame_epoch == (reset ? results.reset_frame : frame),
        "Magnetic completion reports the actual reset result and post-reset frame without fictitious success");
}
} // namespace magnetic_completion_proof

void verify_session_magnetic_completion(session_proof::Session owner, magnetic_completion_proof::Results results,
                                        std::optional<session_proof::Session::magnetic_model_type::sample_type> model,
                                        unsigned witness_row, unsigned witness_column)
{
#if FORMAL_ESKF_PROOF_COVARIANCE_WITNESS
    __ESBMC_assume(witness_row < 15 && witness_column < 15);
    frame_relation::select_covariance(witness_row, witness_column);
#else
    (void)witness_row;
    (void)witness_column;
#endif
    magnetic_completion_proof::check(owner, results, model);
}
