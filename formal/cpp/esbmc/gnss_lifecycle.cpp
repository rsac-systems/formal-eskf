/*
 * formal-eskf is freely redistributable under the BSD 3-Clause License.
 * See the file "LICENSE" for information on usage and redistribution of this
 * file.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "gnss_lifecycle_support.hpp"

using namespace gnss_lifecycle_proof;

void verify_gnss_lifecycle_initialization(Controller c)
{
    Controller initial;
    __ESBMC_assert(invariant(initial) && initial.m_update_time_us == 0U && initial.m_sample_time_us == 0U &&
                       initial.m_last_quality_pass_us == 0U && !initial.m_state.horizontal_position.active &&
                       !initial.m_state.vertical_position.active && !initial.m_state.velocity.active,
                   "GNSS lifecycle: construction establishes empty ordered history and no permissions");
    c.reset();
    __ESBMC_assert(same_controller(c, initial), "GNSS lifecycle: reset restores every persistent field");
}

void verify_gnss_lifecycle_update(Controller c, Time now, Conditions conditions, Parameters p, Sample sample)
{
    __ESBMC_assume(invariant(c));
    auto expected = c;
    auto const old_conditions = conditions;
    auto const old_parameters = p;
    auto const old_sample = sample;
    auto const status = validation(c, now, conditions, p, sample);
    revoke(expected);
    if (status == Status::success)
    {
        update_oracle(expected, now, conditions, p, sample);
    }
    auto const actual = c.update(now, conditions, p, sample);
    __ESBMC_assert(
        actual == status && same_controller(c, expected),
        "GNSS lifecycle: exact validation, freshness, quality/timeout priorities, three-group permissions and history");
    __ESBMC_assert(same_conditions(conditions, old_conditions) && same_parameters(p, old_parameters) &&
                       sample.time_us == old_sample.time_us && sample.quality == old_sample.quality &&
                       sample.quality_available == old_sample.quality_available,
                   "GNSS lifecycle: update preserves all borrowed conditions, parameters and sample fields");
    __ESBMC_assert(invariant(c),
                   "GNSS lifecycle: every public update preserves ordered progress and one-operation permissions");
}

void verify_gnss_lifecycle_fusion(Controller c, Group selected, Time sample_time, Fusion decision, Health health)
{
    __ESBMC_assume(invariant(c));
    auto expected = c;
    auto const old_health = health;
    auto const status = fusion_oracle(expected, selected, sample_time, decision, health);
    auto const actual = c.record_fusion(selected, sample_time, decision, health);
    __ESBMC_assert(actual == status && same_controller(c, expected) && invariant(c) &&
                       health.update_time_us == old_health.update_time_us &&
                       health.last_good_time_us == old_health.last_good_time_us,
                   "GNSS lifecycle: only actual fused feedback advances fusion time; rejection/failure, height health "
                   "and Down-reset handoff are exact");
    if (actual == Status::success)
    {
        auto const * consumed = group(c, selected);
        __ESBMC_assert(consumed != nullptr && consumed->action != Action::fuse,
                       "GNSS lifecycle: successful acknowledgment consumes fusion authority");
    }
}

void verify_gnss_lifecycle_reset_feedback(Controller c, Group selected, Time sample_time, bool success)
{
    __ESBMC_assume(invariant(c));
    auto expected = c;
    auto * target = group(expected, selected);
    bool const waiting = expected.m_vertical_velocity_reset_pending != Reason::none ||
                         expected.m_state.vertical_velocity_reset_reason != Reason::none;
    Status status = Status::success;
    if (target == nullptr)
    {
        status = Status::domain_error;
    }
    else if (target->action != Action::reset || sample_time != expected.m_sample_time_us ||
             (selected == Group::vertical_position && waiting))
    {
        status = Status::out_of_range;
    }
    else
    {
        target->action = Action::none;
        if (!success)
        {
            target->stop_reason = Reason::reset_failed;
            stop(*target, Reason::reset_failed);
            target->recovery_required = true;
        }
        else
        {
            if (!target->active)
            {
                target->start_time_us = expected.m_update_time_us;
            }
            target->active = true;
            target->recovery_required = false;
            target->stop_reason = Reason::none;
            target->last_reset_time_us = expected.m_update_time_us;
        }
    }
    auto const actual = c.record_reset(selected, sample_time, success);
    __ESBMC_assert(
        actual == status && same_controller(c, expected) && invariant(c),
        "GNSS lifecycle: reset acknowledgment is one-use, distinct from fusion progress, with exact recovery failure");
    if (actual == Status::success)
    {
        auto const * consumed = group(c, selected);
        __ESBMC_assert(consumed != nullptr && consumed->action != Action::reset,
                       "GNSS lifecycle: successful acknowledgment consumes reset authority");
    }
}

void verify_gnss_lifecycle_vertical_feedback(Controller c, Time sample_time, bool success)
{
    __ESBMC_assume(invariant(c));
    auto expected = c;
    Status status = Status::out_of_range;
    if (expected.m_state.vertical_velocity_reset_reason != Reason::none && sample_time == expected.m_sample_time_us)
    {
        status = Status::success;
        expected.m_state.vertical_velocity_reset_reason = Reason::none;
        expected.m_vertical_velocity_reset_pending = Reason::none;
        if (success)
        {
            expected.m_state.last_vertical_velocity_reset_time_us = expected.m_update_time_us;
        }
        else
        {
            stop(expected.m_state.velocity, Reason::reset_failed);
            expected.m_state.velocity.recovery_required = true;
        }
    }
    auto const actual = c.record_vertical_velocity_reset(sample_time, success);
    __ESBMC_assert(
        actual == status && same_controller(c, expected) && invariant(c),
        "GNSS lifecycle: Down-only reset acknowledgment preserves 3D/horizontal progress and revokes its permission");
    if (actual == Status::success)
    {
        __ESBMC_assert(c.m_state.vertical_velocity_reset_reason == Reason::none &&
                           c.m_vertical_velocity_reset_pending == Reason::none,
                       "GNSS lifecycle: successful Down acknowledgment consumes its authority");
    }
}

void verify_gnss_lifecycle_restart(Controller c, Group selected)
{
    __ESBMC_assume(invariant(c));
    auto expected = c;
    auto * target = group(expected, selected);
    Status const status = target == nullptr ? Status::domain_error : Status::success;
    if (target != nullptr)
    {
        *target = GroupState{};
        if (selected == Group::vertical_position || selected == Group::velocity)
        {
            expected.m_vertical_velocity_reset_pending = Reason::none;
            expected.m_state.vertical_velocity_reset_reason = Reason::none;
        }
        if (selected == Group::velocity)
        {
            expected.m_state.last_vertical_velocity_reset_time_us = 0U;
        }
    }
    auto const actual = c.restart(selected);
    __ESBMC_assert(
        actual == status && same_controller(c, expected) && invariant(c),
        "GNSS lifecycle: explicit caller-authorized restart resets only selected session and linked recovery metadata");
}

void verify_gnss_lifecycle_health(Health health, Time now)
{
    auto const before = health;
    __ESBMC_assert(health.reset_required(now) == bad_acceleration(health, now) &&
                       health.update_time_us == before.update_time_us &&
                       health.last_good_time_us == before.last_good_time_us,
                   "GNSS lifecycle: known ordered health and strict half-second bad-acceleration threshold; "
                   "unavailable is not failure");
}

int main() { return 0; }
