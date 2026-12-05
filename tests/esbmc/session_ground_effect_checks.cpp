// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_GROUND_STEPS
#include "../../formal/cpp/esbmc/ground_loop.cpp"
#else
#include "../../formal/cpp/esbmc/ground_effect.cpp"
#endif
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible ground-effect witness"); }

namespace
{
using namespace ground_effect_proof;

void seed(Owner & owner, unsigned length, unsigned oldest, unsigned count)
{
    auto & ring = owner.m_history;
    ring.m_length = length;
    ring.m_oldest = oldest;
    ring.m_count = count;
    ring.m_write = slot(oldest, count, length);
    for (unsigned index = 0; index < capacity; ++index)
    {
        ring.m_samples[index] = {0,
                                 2000 + index,
                                 3000 + index,
                                 index + 1,
                                 static_cast<std::uint8_t>(index % 16),
                                 bool(index % 2),
                                 bool(index % 3),
                                 bool(index % 5)};
    }
    for (unsigned offset = 0; offset < count; ++offset)
    {
        auto & event = ring.m_samples[slot(oldest, offset, length)];
        event.time_us = 100000 + offset;
        event.in_air = true;
        event.fixed_wing = false;
        event.request = true;
    }
    owner.m_state = {{90000, 1, 2, 3, 4, true, false, false}, 90000, 80000, 89000, true};
    owner.m_hold_us = 1000;
    owner.m_last_processing_us = 120000;
    owner.m_last_selection_us = 110000;
    owner.m_counts = {UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX};
}

unsigned configuration_cases()
{
    unsigned cases = 0;
    std::uint64_t const delays[]{0, 1, 4000, 8000, 9000, 128000, 252000, 256000, 260000, UINT64_MAX / 3, UINT64_MAX};
    for (auto delay : delays)
    {
        for (std::uint32_t period : {0U, 1U, 4000U, UINT32_MAX})
        {
            check_length(delay, period);
            for (std::uint64_t hold : {0U, 1U, 10000000U})
            {
                for (unsigned active = 0; active < 4; ++active)
                {
                    Owner owner;
                    seed(owner, 64, 63, 7);
                    owner.m_state.evaluation_time_us = active & 1;
                    owner.m_counts.admitted = active & 2;
                    check_configuration(owner, delay, period, hold);
                    ++cases;
                }
            }
        }
    }
    for (std::size_t length : {std::size_t{0}, std::numeric_limits<std::size_t>::max()})
    {
        Owner owner;
        seed(owner, 64, 63, 7);
        owner.m_history.m_length = length;
        owner.m_history.m_count = owner.m_history.m_oldest = owner.m_history.m_write =
            std::numeric_limits<std::size_t>::max();
        owner.m_state.evaluation_time_us = 0;
        owner.m_counts.admitted = 0;
        check_configuration(owner, 8000, 4000, 10000000);
        ++cases;
    }
    return cases;
}

unsigned metadata_cases()
{
    Owner owner;
    seed(owner, 64, 63, 7);
    Snapshot const before(owner);
    unsigned cases = 0;
    for (unsigned length = 2; length <= capacity; ++length)
    {
        for (unsigned oldest = 0; oldest < length; ++oldest)
        {
            for (unsigned count = 0; count <= length; ++count)
            {
                set_metadata(owner, {static_cast<std::uint8_t>(length), static_cast<std::uint8_t>(oldest),
                                     static_cast<std::uint8_t>(count)});
                auto const & ring = owner.m_history;
                __ESBMC_assert(ring.m_length == length && ring.m_oldest == oldest && ring.m_count == count &&
                                   ring.m_write == (oldest + count) % length,
                               "Byte metadata represents every valid full-capacity cursor tuple");
                ++cases;
            }
        }
    }
    __ESBMC_assert(same_state(owner.m_state, before.state) && same_counts(owner.m_counts, before.counts) &&
                       owner.m_hold_us == before.hold && owner.m_last_processing_us == before.processing &&
                       owner.m_last_selection_us == before.selection,
                   "Metadata encoding retains all noncursor policy fields");
    for (unsigned index = 0; index < capacity; ++index)
    {
        __ESBMC_assert(same_event(owner.m_history.m_samples[index], before.events[index]),
                       "Metadata encoding preserves every active and inactive payload");
    }
    __ESBMC_assert(cases == 91518, "All valid lengths, oldest positions and occupancies were enumerated");
    return cases;
}

enum class AdmissionCase
{
    accepted,
    unconfigured,
    already_shifted,
    shift_underflow,
    duplicate_processing,
    no_source_update,
    unknown_source,
    duplicate_selection,
    rate_equality,
    rate_rejected,
    first_selection,
    maximum_time,
    vehicle_only,
    grounded_fixed_wing
};

unsigned push_cases()
{
    unsigned cases = 0;
    for (unsigned length : {2U, 3U, 16U, 64U})
    {
        for (unsigned oldest : {0U, length / 2, length - 1})
        {
            for (unsigned count : {0U, 1U, length - 1, length})
            {
                for (auto variant :
                     {AdmissionCase::accepted, AdmissionCase::unconfigured, AdmissionCase::already_shifted,
                      AdmissionCase::shift_underflow, AdmissionCase::duplicate_processing,
                      AdmissionCase::no_source_update, AdmissionCase::unknown_source,
                      AdmissionCase::duplicate_selection, AdmissionCase::rate_equality, AdmissionCase::rate_rejected,
                      AdmissionCase::first_selection, AdmissionCase::maximum_time, AdmissionCase::vehicle_only,
                      AdmissionCase::grounded_fixed_wing})
                {
                    Owner owner;
                    seed(owner, length, oldest, count);
                    Event event{130000, 128000, 127000, 0, Event::land_updated | Event::vehicle_available,
                                true,   false,  true};
                    std::uint32_t half = 2000;
                    std::uint64_t lag = 10000;
                    switch (variant)
                    {
                    case AdmissionCase::accepted:
                        break;
                    case AdmissionCase::unconfigured:
                        owner.m_hold_us = 0;
                        break;
                    case AdmissionCase::already_shifted:
                        event.half_period_us = 1;
                        break;
                    case AdmissionCase::shift_underflow:
                        event.time_us = half;
                        break;
                    case AdmissionCase::duplicate_processing:
                        event.time_us = owner.m_last_processing_us;
                        break;
                    case AdmissionCase::no_source_update:
                        event.sources = Event::land_available | Event::vehicle_available;
                        break;
                    case AdmissionCase::unknown_source:
                        event.sources |= 128;
                        break;
                    case AdmissionCase::duplicate_selection:
                        half = 20000;
                        break;
                    case AdmissionCase::rate_equality:
                        lag = 18000 * (length - 1);
                        break;
                    case AdmissionCase::rate_rejected:
                        lag = 18001 * (length - 1);
                        break;
                    case AdmissionCase::first_selection:
                        owner.m_last_selection_us = 0;
                        break;
                    case AdmissionCase::maximum_time:
                        event.time_us = UINT64_MAX;
                        break;
                    case AdmissionCase::vehicle_only:
                        event.sources = Event::vehicle_updated;
                        event.request = false;
                        break;
                    case AdmissionCase::grounded_fixed_wing:
                        event.in_air = false;
                        event.fixed_wing = true;
                        break;
                    }
                    Snapshot const before(owner);
                    check_push(owner, event, half, lag);
                    for (unsigned observed = 0; observed < capacity; ++observed)
                    {
                        Owner projected;
                        restore(projected, before);
                        check_push(projected, event, half, lag, observed);
                    }
                    ++cases;
                }
            }
        }
    }
    return cases;
}

unsigned update_cases()
{
    unsigned cases = 0;
    for (unsigned length : {2U, 3U, 16U, 64U})
    {
        for (unsigned oldest : {0U, length / 2, length - 1})
        {
            for (unsigned count : {0U, 1U, length - 1, length})
            {
                for (std::uint64_t time : {std::uint64_t{0}, std::uint64_t{90000}, std::uint64_t{90001},
                                           std::uint64_t{100000}, std::uint64_t{100001}, std::uint64_t{199999},
                                           std::uint64_t{200000}, std::uint64_t{200064}, UINT64_MAX})
                {
                    for (unsigned decisions = 0; decisions < 8; ++decisions)
                    {
                        Owner owner;
                        seed(owner, length, oldest, count);
                        for (auto & event : owner.m_history.m_samples)
                        {
                            event.in_air = bool(decisions & 1);
                            event.fixed_wing = bool(decisions & 2);
                            event.request = bool(decisions & 4);
                        }
                        owner.m_state.event.in_air = bool(decisions & 1);
                        owner.m_state.event.fixed_wing = bool(decisions & 2);
                        check_update(owner, time);
                        ++cases;
                    }
                }
                Owner owner;
                seed(owner, length, oldest, count);
                check_reset(owner);
                ++cases;
            }
        }
    }
    // No newly selected event: equality retains the old hold; one later expires.
    // A negative newly selected event must likewise not clear a valid hold.
    for (bool negative_event : {false, true})
    {
        for (std::uint64_t time : {100999U, 101000U, 101001U})
        {
            Owner owner;
            seed(owner, 64, 63, negative_event ? 1 : 0);
            owner.m_history.m_samples[63].request = false;
            owner.m_state.evaluation_time_us = 100000;
            owner.m_state.last_detection_us = 100000;
            owner.m_state.event.request = !negative_event;
            check_update(owner, time);
            ++cases;
        }
    }
    Owner disabled;
    seed(disabled, 64, 63, 3);
    disabled.m_hold_us = 0;
    check_update(disabled, 200000);
    Owner arbitrary;
    seed(arbitrary, 64, 63, 7);
    arbitrary.m_history.m_length = arbitrary.m_history.m_count = arbitrary.m_history.m_oldest =
        arbitrary.m_history.m_write = std::numeric_limits<std::size_t>::max();
    check_reset(arbitrary);
    return cases + 2;
}

#if FORMAL_ESKF_PROOF_GROUND_STEPS
unsigned step_cases()
{
    unsigned cases = 0;
    for (unsigned length : {2U, 3U, 16U, 64U})
    {
        for (unsigned oldest : {0U, length / 2, length - 1})
        {
            for (unsigned count : {0U, 1U, length})
            {
                Owner owner;
                seed(owner, length, oldest, count);
                Snapshot const prior(owner);
                Metadata metadata{static_cast<std::uint8_t>(length), static_cast<std::uint8_t>(oldest),
                                  static_cast<std::uint8_t>(count)};
                Event output{77, 78, 79, 80, 3, false, true, false};
                for (std::uint64_t time : {0U, 90000U, 100000U, 100001U, 200000U})
                {
                    for (std::uint8_t watched = 0; watched < capacity; ++watched)
                    {
                        restore(owner, prior);
                        ground_loop_proof::check_initialize(owner, time, 19, watched);
                        restore(owner, prior);
                        ground_loop_proof::check_ring_initialize(owner, metadata, watched);
                        restore(owner, prior);
                        ground_loop_proof::check_ring_empty(owner, output, time, watched);
                        restore(owner, prior);
                        ground_loop_proof::check_ring_retire(owner, metadata, 0, watched);
                        restore(owner, prior);
                        ground_loop_proof::check_ring_finish(owner, metadata, 0, metadata.count, false, watched);
                        restore(owner, prior);
                        ground_loop_proof::check_ring_finish(owner, metadata, 0, 0, true, watched);
                        if (count != 0)
                        {
                            auto const last = static_cast<std::uint8_t>(count - 1);
                            restore(owner, prior);
                            ground_loop_proof::check_count_step(owner, metadata, time, 0, watched, 0);
                            restore(owner, prior);
                            ground_loop_proof::check_count_step(owner, metadata, time, last, watched, last);
                            restore(owner, prior);
                            ground_loop_proof::check_ring_search(owner, metadata, output, time, 0, 0, watched);
                            restore(owner, prior);
                            ground_loop_proof::check_ring_search(owner, metadata, output, time, metadata.length - 1,
                                                                 last, watched);
                        }
                        if (time > owner.m_state.evaluation_time_us)
                        {
                            restore(owner, prior);
                            ground_loop_proof::check_policy_finish(owner, output, time, false, 0, watched);
                            restore(owner, prior);
                            ground_loop_proof::check_policy_finish(owner, output, time, true, 1, watched);
                            restore(owner, prior);
                            ground_loop_proof::check_policy_finish(owner, output, time, true, capacity, watched);
                        }
                        ++cases;
                    }
                }
            }
        }
    }
    return cases;
}
#endif
} // namespace

int main()
{
    std::printf("Ground-effect metadata tuples: %u\n", metadata_cases());
    std::printf("Ground-effect native cases: %u configuration, %u admission, %u selection/reset\n",
                configuration_cases(), push_cases(), update_cases());
#if FORMAL_ESKF_PROOF_GROUND_STEPS
    std::printf("Ground-effect source-step cases: %u\n", step_cases());
#endif
}
