// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "support.hpp"

namespace session_ground_proof
{
using namespace session_proof;

struct EnabledLayout : Layout
{
    static constexpr bool ground_effect = true;
};

using EnabledSession = formal_eskf::runtime::InsSession<Backend, EnabledLayout>;
using History = Session::imu_history_type;
using Interval = History::interval_type;
using Event = formal_eskf::runtime::GroundEffectEvent;
using Ground = formal_eskf::runtime::GroundEffect<64>;
static_assert(EnabledSession::ground_effect_capacity == 64 && Session::ground_effect_capacity == 1);

struct Results
{
    Interval latest, delayed;
    bool has_latest, has_delayed, push_result, update_result;
    std::uint32_t half_period;
    Ground::State after_push, after_update;
    Ground::Counts push_counts, update_counts;
};

Results supplied;
History const * history;
Observations const * observations;
Ground * ground;
Event captured;
std::uint64_t fusion_time;
unsigned latest_calls, delayed_calls, period_calls, pushes, updates;

bool same_event(Event const & a, Event const & b)
{
    return a.time_us == b.time_us && a.land_time_us == b.land_time_us && a.vehicle_time_us == b.vehicle_time_us &&
           a.half_period_us == b.half_period_us && a.sources == b.sources && a.in_air == b.in_air &&
           a.fixed_wing == b.fixed_wing && a.request == b.request;
}

bool same_state(Ground::State const & a, Ground::State const & b)
{
    return same_event(a.event, b.event) && a.evaluation_time_us == b.evaluation_time_us &&
           a.adoption_time_us == b.adoption_time_us && a.last_detection_us == b.last_detection_us &&
           a.active == b.active;
}

bool same_counts(Ground::Counts const & a, Ground::Counts const & b)
{
    return a.admitted == b.admitted && a.rejected == b.rejected && a.rate_rejected == b.rate_rejected &&
           a.overwritten == b.overwritten && a.expired == b.expired && a.superseded == b.superseded &&
           a.selected == b.selected;
}
} // namespace session_ground_proof

namespace formal_eskf::runtime
{
template <> session_ground_proof::History::interval_type const * session_ground_proof::History::latest() const
{
    using namespace session_ground_proof;
    __ESBMC_assert(this == history && latest_calls++ == 0 && delayed_calls == 0 && pushes == 0,
                   "Ground-effect ingress queries the actual IMU owner before examining the event");
    return supplied.has_latest ? &supplied.latest : nullptr;
}

template <> session_ground_proof::History::interval_type const * session_ground_proof::History::delayed() const
{
    using namespace session_ground_proof;
    __ESBMC_assert(this == history && latest_calls == 1 && delayed_calls++ == 0 && pushes == 0,
                   "Ground-effect ingress queries delayed history only after current-event admission");
    return supplied.has_delayed ? &supplied.delayed : nullptr;
}

template <> std::uint32_t session_proof::Observations::half_period_us() const
{
    using namespace session_ground_proof;
    __ESBMC_assert(this == observations && period_calls++ == 0 && delayed_calls == 1 && pushes == 0,
                   "Ground-effect ingress forwards the observation owner's captured selection half-period");
    return supplied.half_period;
}

template <> bool GroundEffect<64>::push(GroundEffectEvent event, std::uint32_t half_period, std::uint64_t lag)
{
    using namespace session_ground_proof;
    auto const horizon = supplied.has_delayed ? supplied.delayed.time_us : fusion_time;
    __ESBMC_assert(this == ground && pushes++ == 0 && latest_calls == 1 && delayed_calls == 1 && period_calls == 1 &&
                       same_event(event, captured) && half_period == supplied.half_period &&
                       lag == supplied.latest.time_us - horizon,
                   "Ground-effect ingress preserves every provenance field and uses the available pre-fusion lag");
    // Full physical storage is a separate GroundEffect producer obligation.
    // The parent consumes no push result or storage afterward. Permit arbitrary
    // visible owner/counter effects on either status, including rejection.
    m_state = supplied.after_push;
    m_counts = supplied.push_counts;
    return supplied.push_result;
}

template <> bool GroundEffect<64>::update(std::uint64_t now)
{
    using namespace session_ground_proof;
    __ESBMC_assert(this == ground && updates++ == 0 && now == fusion_time,
                   "Ground-effect delayed update uses the actual estimator horizon exactly once");
    m_state = supplied.after_update;
    m_counts = supplied.update_counts;
    return supplied.update_result;
}
} // namespace formal_eskf::runtime

namespace session_ground_proof
{
template <typename Owner> void check(Owner & owner, Event const & event, Results const & results)
{
    constexpr bool enabled = Owner::ground_effect_capacity == 64;
    supplied = results;
    history = &owner.m_imu_history;
    observations = &owner.m_observations;
    if constexpr (enabled)
    {
        ground = &owner.m_ground_effect;
    }
    captured = event;
    fusion_time = owner.m_time_us;
    latest_calls = delayed_calls = period_calls = pushes = updates = 0;
    auto const fault = owner.m_fault;
    auto const faults = owner.m_fault_count;
    auto const errors = owner.m_statistics.errors;
    auto const status = owner.m_failure_status;
    auto const operation = owner.m_failure_operation;
    auto const active_operation = owner.m_operation;
    auto const state = owner.m_state;
    auto const covariance = owner.m_covariance;
    auto const covariance_time = owner.m_covariance_time_us;
    auto const completed = owner.m_completed_fusion_us;
    bool const admitted =
        enabled && owner.m_initialized && !fault && results.has_latest && event.time_us == results.latest.time_us;
    // Chronology is supplied by the history/common-epoch contracts, not by the
    // event timestamp alone. The caller needs this only when it computes lag.
    if (admitted)
    {
        __ESBMC_assume(results.latest.time_us >= (results.has_delayed ? results.delayed.time_us : fusion_time));
    }

    owner.receive_ground_effect(event);
    __ESBMC_assert(latest_calls == unsigned(enabled) && delayed_calls == unsigned(admitted) &&
                       period_calls == unsigned(admitted) && pushes == unsigned(admitted) && updates == 0 &&
                       owner.m_fault == fault && owner.m_fault_count == faults && owner.m_statistics.errors == errors,
                   "Ground-effect receipt is optional, rejects wrong IMU epochs and does not fault on owner rejection");
    if constexpr (enabled)
    {
        if (admitted)
        {
            __ESBMC_assert(same_state(owner.m_ground_effect.m_state, results.after_push) &&
                               same_counts(owner.m_ground_effect.m_counts, results.push_counts),
                           "Ground-effect receipt retains the producer's visible rejection or admission effects");
        }
    }
    owner.update_ground_effect();
    bool const failed = enabled && !results.update_result;
    __ESBMC_assert(updates == unsigned(enabled) && owner.m_fault == (fault || failed) &&
                       owner.m_fault_count == faults + unsigned(!fault && failed) &&
                       owner.m_statistics.errors == errors + unsigned(!fault && failed) &&
                       owner.m_failure_status == (!fault && failed ? Status::out_of_range : status) &&
                       owner.m_failure_operation == (!fault && failed ? active_operation : operation),
                   "Ground-effect delayed failure latches one timing fault and preserves an existing first failure");
    if constexpr (enabled)
    {
        __ESBMC_assert(same_state(owner.m_ground_effect.m_state, results.after_update) &&
                           same_counts(owner.m_ground_effect.m_counts, results.update_counts),
                       "Ground-effect delayed update retains the producer's event, epochs, latch and counters");
    }
    __ESBMC_assert(same_event(event, captured) && startup_proof::same_state(owner.m_state, state) &&
                       covariance_oracle::same_matrix(owner.m_covariance, covariance) &&
                       owner.m_time_us == fusion_time && owner.m_covariance_time_us == covariance_time &&
                       owner.m_completed_fusion_us == completed,
                   "Ground-effect receipt and delayed policy preserve state/P, borrowed provenance and fusion epochs");
}
} // namespace session_ground_proof

#if FORMAL_ESKF_PROOF_GROUND_ENABLED
using GroundSession = session_ground_proof::EnabledSession;
#else
using GroundSession = session_proof::Session;
#endif
void verify_session_ground_effect(GroundSession owner, session_ground_proof::Event event,
                                  session_ground_proof::Results results)
{
    session_ground_proof::check(owner, event, results);
}
