/*
 * formal-eskf is freely redistributable under the BSD 3-Clause License.
 * See the file "LICENSE" for information on usage and redistribution of this
 * file.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "magnetometer_lifecycle_support.hpp"

void verify_mag_lifecycle_initialization(mag_lifecycle_proof::Controller controller, mag_lifecycle_proof::Source source)
{
    using namespace mag_lifecycle_proof;
    Controller fresh;
    State zero;
    Parameters parameters;
    Source empty;
    __ESBMC_assert(
        same_state(fresh.state(), zero) && same_parameters(fresh.m_parameters, parameters) &&
            same_source(fresh.m_source, empty) && fresh.m_update_time_us == 0U && fresh.m_sample_time_us == 0U &&
            fresh.m_sample_count == 0U && !fresh.m_reset_on_timeout && !fresh.m_reset_sample_qualified &&
            !fresh.m_heading_reset_required && invariant(fresh),
        "R-MAGNETOMETER-LIFECYCLE: constructor establishes every state field and timeline/permission invariants");

    auto reset = controller;
    reset.reset(source);
    auto expected = fresh;
    expected.m_source = source;
    __ESBMC_assert(
        same_controller(reset, expected) && invariant(reset),
        "R-MAGNETOMETER-LIFECYCLE: reset clears every clock/permission and binds only requested initial source");

    __ESBMC_assume(invariant(controller));
    expected = controller;
    expected.m_state = State{};
    expected.m_sample_count = 0U;
    expected.m_heading_reset_required = false;
    controller.restart();
    auto const & state = controller.state();
    __ESBMC_assert(same_controller(controller, expected) && invariant(controller) && &state == &controller.m_state,
                   "R-MAGNETOMETER-LIFECYCLE: explicit restart preserves source/time/configuration watermarks and "
                   "clears session authority");
}

void verify_mag_lifecycle_update(mag_lifecycle_proof::Controller controller, mag_lifecycle_proof::Time now,
                                 mag_lifecycle_proof::Conditions conditions, mag_lifecycle_proof::Parameters parameters,
                                 mag_lifecycle_proof::Sample sample)
{
    using namespace mag_lifecycle_proof;
    __ESBMC_assume(invariant(controller));
    auto const before = controller;
    auto const old_conditions = conditions;
    auto const old_parameters = parameters;
    auto const old_sample = sample;
    auto expected = controller;
    Status const wanted = input_status(controller, now, conditions, parameters, sample);
    update_oracle(expected, now, conditions, parameters, sample);
    auto const status = controller.update(now, conditions, parameters, sample);
    __ESBMC_assert(status == wanted && same_controller(controller, expected),
                   "R-MAGNETOMETER-LIFECYCLE: actual update matches source, qualification, timeout, recovery and "
                   "heading permissions");
    __ESBMC_assert(invariant(controller), "R-MAGNETOMETER-LIFECYCLE: every update preserves ordered clocks, saturated "
                                          "count and legitimate one-sample authority");
    __ESBMC_assert(controller.m_state.last_fuse_time_us == before.m_state.last_fuse_time_us ||
                       controller.m_state.last_fuse_time_us == 0U,
                   "R-MAGNETOMETER-LIFECYCLE: permission never fabricates fused progress");
    __ESBMC_assert(controller.m_state.last_reset_time_us == before.m_state.last_reset_time_us ||
                       controller.m_state.last_reset_time_us == 0U,
                   "R-MAGNETOMETER-LIFECYCLE: permission never fabricates successful reset progress");
    __ESBMC_assert(same_conditions(conditions, old_conditions) && same_parameters(parameters, old_parameters) &&
                       same_source(sample.source, old_sample.source) && sample.time_us == old_sample.time_us &&
                       sample.field_accepted == old_sample.field_accepted,
                   "R-MAGNETOMETER-LIFECYCLE: borrowed configuration, conditions and sample remain unchanged");
}

void verify_mag_lifecycle_fusion(mag_lifecycle_proof::Controller controller, mag_lifecycle_proof::Time sample_time,
                                 mag_lifecycle_proof::Decision decision)
{
    using namespace mag_lifecycle_proof;
    __ESBMC_assume(invariant(controller));
    auto expected = controller;
    bool const valid = decision == Decision::fused || decision == Decision::failed || decision == Decision::rejected;
    bool const permission = controller.m_state.action == Action::fuse && sample_time == controller.m_sample_time_us;
    Status const wanted = !valid ? Status::domain_error : !permission ? Status::out_of_range : Status::success;
    if (wanted == Status::success)
    {
        auto & s = expected.m_state;
        s.action = Action::none;
        if (decision == Decision::fused)
        {
            if (!s.active)
            {
                s.start_time_us = expected.m_update_time_us;
            }

            s.active = true;
            s.last_fuse_time_us = expected.m_update_time_us;
            s.stop_reason = Reason::none;
        }
        else if (decision == Decision::failed)
        {
            recovery(s, Recovery::fusion_failed);
        }
        else
        {
            s.stop_reason = Reason::innovation_rejected;
            timeout(expected);
        }
    }

    Status const status = controller.record_fusion(sample_time, decision);
    __ESBMC_assert(status == wanted, "R-MAGNETOMETER-LIFECYCLE: exact feedback status");
    __ESBMC_assert(same_controller(controller, expected), "R-MAGNETOMETER-LIFECYCLE: exact feedback and timeout frame");
    __ESBMC_assert(invariant(controller),
                   "R-MAGNETOMETER-LIFECYCLE: feedback preserves timeline and authority invariant");

    if (status == Status::success)
    {
        __ESBMC_assert(controller.m_state.action != Action::fuse,
                       "R-MAGNETOMETER-LIFECYCLE: consumed fusion authority cannot authorize repeated feedback");
    }
}

void verify_mag_lifecycle_reset(mag_lifecycle_proof::Controller controller, mag_lifecycle_proof::Time sample_time,
                                bool succeeded)
{
    using namespace mag_lifecycle_proof;
    __ESBMC_assume(invariant(controller));
    auto expected = controller;
    bool const permitted = controller.m_state.action == Action::reset && sample_time == controller.m_sample_time_us;
    Status const wanted = permitted ? Status::success : Status::out_of_range;
    if (permitted)
    {
        auto & s = expected.m_state;
        s.action = Action::none;
        if (succeeded)
        {
            if (s.start_time_us == 0U)
            {
                s.start_time_us = expected.m_update_time_us;
            }

            s.active = true;
            s.recovery_reason = Recovery::none;
            s.stop_reason = Reason::none;
            s.last_reset_time_us = expected.m_update_time_us;
            expected.m_heading_reset_required = false;
        }
        else
        {
            s.recovery_reason = Recovery::reset_failed;
            stop(s, Reason::recovery_required);
        }
    }

    Status const status = controller.record_reset(sample_time, succeeded);
    __ESBMC_assert(status == wanted && same_controller(controller, expected) && invariant(controller),
                   "R-MAGNETOMETER-LIFECYCLE: reset feedback is one-use, atomic on invalid call and never fabricates "
                   "fusion progress");

    if (status == Status::success)
    {
        __ESBMC_assert(controller.m_state.action != Action::reset,
                       "R-MAGNETOMETER-LIFECYCLE: consumed reset authority cannot authorize repeated feedback");
    }
}

int main() { return 0; }
