// SPDX-License-Identifier: BSD-3-Clause

#define main gnss_proof_main
#include "../../formal/cpp/esbmc/gnss_lifecycle.cpp"
#undef main
#include <cstdio>
#include <cstdlib>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible GNSS lifecycle witness"); }

float nondet_float() { std::abort(); }

int main()
{
    unsigned count = 0;
    Parameters const parameters{100, 80, 200};
    for (unsigned mask = 0; mask < 4096; ++mask)
    {
        auto const conditions_for = [](unsigned bits) {
            return Controller::GroupConditions{bool(bits & 1), bool(bits & 2), bool(bits & 4), bool(bits & 8)};
        };
        Conditions conditions{
            conditions_for(mask), conditions_for(mask >> 4), conditions_for(mask >> 8), true, {100, 90}};
        for (auto reason :
             {Reason::none, Reason::numerical_intervention, Reason::initialization_required, Reason::fusion_timeout,
              Reason::bad_vertical_acceleration, Reason::fusion_failed, Reason::reset_failed})
        {
            Controller owner;
            owner.m_update_time_us = 100;
            owner.m_sample_time_us = 90;
            owner.m_last_quality_pass_us = 90;
            owner.m_parameters = parameters;
            for (auto selected : {Group::horizontal_position, Group::vertical_position, Group::velocity})
            {
                *group(owner, selected) = {true, Action::none, reason != Reason::none, reason, 20, 80, 70};
            }

            for (auto decision : {Decision::accepted, Decision::waiting, Decision::rejected})
            {
                for (Time stamp : {Time{0}, Time{89}, Time{90}, Time{99}, Time{101}, Time{102}})
                {
                    for (bool available : {false, true})
                    {
                        Sample const sample{stamp, decision, available};
                        verify_gnss_lifecycle_update(owner, 101, conditions, parameters, sample);
                        auto updated = owner;
                        static_cast<void>(updated.update(101, conditions, parameters, sample));
                        verify_gnss_lifecycle_initialization(updated);
                        for (auto selected : {Group::horizontal_position, Group::vertical_position, Group::velocity})
                        {
                            verify_gnss_lifecycle_restart(updated, selected);
                            for (bool success : {false, true})
                            {
                                verify_gnss_lifecycle_reset_feedback(updated, selected, stamp, success);
                                verify_gnss_lifecycle_vertical_feedback(updated, stamp, success);
                            }
                            for (auto result : {Fusion::fused, Fusion::rejected, Fusion::failed})
                            {
                                verify_gnss_lifecycle_fusion(updated, selected, stamp, result, {101, 90});
                            }
                        }
                        ++count;
                    }
                }
            }
        }
    }

    // Cold owners, strict freshness boundaries and the complete timestamp range.
    for (Time now : {Time{0}, Time{1}, Time{80}, Time{100}, Time{101}, UINT64_MAX})
    {
        for (Time stamp : {Time{0}, Time{1}, Time{80}, Time{100}, Time{101}, UINT64_MAX})
        {
            Conditions const conditions{
                {true, true, true, true}, {true, true, true, true}, {true, true, true, true}, false, {0, 0}};
            verify_gnss_lifecycle_update(Controller{}, now, conditions, parameters, {stamp, Decision::accepted, true});
            verify_gnss_lifecycle_health({stamp, stamp}, now);
        }
    }

    // Each newly added condition is part of the borrowed-input frame.
    Conditions original{};
    for (auto selected : {0U, 1U, 2U})
    {
        auto changed = original;
        auto & target = selected == 0   ? changed.horizontal_position
                        : selected == 1 ? changed.vertical_position
                                        : changed.velocity;
        target.numerical_reset_required = true;
        __ESBMC_assert(!same_conditions(original, changed), "GNSS condition frame includes numerical recovery");
    }
    std::printf("GNSS lifecycle native cases: %u\n", count);
}
