// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "support.hpp"

namespace innovation_reset_proof
{
using Event = session_proof::Session::InnovationEvent;
#ifndef FORMAL_ESKF_PROOF_EVENT_COUNT
#define FORMAL_ESKF_PROOF_EVENT_COUNT 3
#endif
constexpr unsigned event_count = FORMAL_ESKF_PROOF_EVENT_COUNT;
static_assert(event_count == 2 || event_count == 3);

struct Owner
{
    std::uint64_t prefix;
    std::array<Event, event_count> events;
    std::uint64_t suffix;
};

void check(Owner & owner)
{
    auto const prefix = owner.prefix;
    auto const suffix = owner.suffix;
    // Actual production range loop, with no method or iterator summary.
    session_proof::Session::clear_innovations(owner.events);
    for (unsigned index = 0; index < event_count; ++index)
    {
        auto const & event = owner.events[index];
        __ESBMC_assert(event.clear && !event.measurement && !event.reset && event.time_us == 0 &&
                           session_proof::same(event.innovation, 0.) && session_proof::same(event.test_ratio, 0.),
                       "Innovation clearing establishes all event fields, including positive-zero coefficients");
    }
    __ESBMC_assert(owner.prefix == prefix && owner.suffix == suffix,
                   "Innovation clearing preserves storage surrounding the exact array extent");
}
} // namespace innovation_reset_proof

void verify_session_innovation_reset(innovation_reset_proof::Owner owner) { innovation_reset_proof::check(owner); }
