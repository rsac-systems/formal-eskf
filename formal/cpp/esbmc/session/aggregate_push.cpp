// SPDX-License-Identifier: BSD-3-Clause

#include "integrated_history.hpp"

namespace integrated_proof
{
// Replies at separately checked producer boundaries. Even a rejected push
// may dirty its local accumulator and payload. Neither may then escape.
struct Replies
{
    Group pending, oldest, payload;
    Owner after{{}};
    Owner::Result result{};
    bool found, admitted;
    formal_eskf::ImuSample<Linalg> rate;
};

Replies reply;
History * target;
Input const * input;
std::uint64_t arrival;
unsigned admissions, searches, pushes, stores;
Interval expected;

void clear_counts() { admissions = searches = pushes = stores = 0; }
} // namespace integrated_proof

namespace formal_eskf::runtime
{
using namespace integrated_proof;

template <> bool valid_imu_input<Linalg>(Input const & sample, std::uint64_t now, ImuTiming const & timing)
{
    __ESBMC_assert(&sample == input && now == arrival && &timing == &target->m_producer && !pushes && !stores,
                   "Admit the raw sample before advancing the accumulator");
    ++admissions;
    return reply.admitted;
}

template <> ImuSample<Linalg> Input::mean_rates() const
{
    __ESBMC_assert(this == &target->m_previous, "Only the previous input supplies hold rates");
    return reply.rate;
}

template <> Group const * History::pending() const
{
    __ESBMC_assert(this == target && admissions == 1 && !pushes && !stores, "Check pending lag before accumulation");
    ++searches;
    return reply.found ? &reply.pending : nullptr;
}

template <> Group const & Ring::get_oldest() const
{
    __ESBMC_assert(this == &target->m_samples && m_count == m_length && pushes == 1 && !stores,
                   "Only inspect overwrite risk for a full ring before commit");
    return reply.oldest;
}

template <> Owner::Result Owner::push(Interval const & interval, Group & output)
{
    __ESBMC_assert(this != &target->m_accumulator && same_owner(*this, target->m_accumulator) &&
                       same_interval(interval, expected) && searches == 1 && !stores,
                   "Stage the admitted real interval and optional hold on a private copy");
    ++pushes;
    *this = reply.after;
    output = reply.payload;
    return reply.result;
}

template <> void Ring::push(Group const & value)
{
    __ESBMC_assert(this == &target->m_samples && pushes == 1 && same_group(value, reply.payload),
                   "Forward the complete aggregate and source metadata to owned storage");
    ++stores;
}
} // namespace formal_eskf::runtime

namespace integrated_proof
{
void check_push(History & h, Cursors c, Input const & raw, std::uint64_t now, Replies const & r)
{
    auto & ring = h.m_samples;
    populate(ring, c);
    target = &h;
    input = &raw;
    arrival = now;
    reply = r;
    auto const old = h.m_accumulator;
    auto const previous = h.m_previous;
    auto const latest = h.m_latest;
    auto const fusion = h.m_fusion_time_us;
    auto const emitted = h.m_emitted;
    auto const status = h.m_status;
    auto const fault = h.m_fault;
    auto const write = ring.m_write;
    auto const retention = h.m_retention;
    auto const & a = r.payload;
    if (r.found)
    {
        __ESBMC_assume(r.pending.time_us > fusion && r.pending.time_us <= previous.time_us);
    }
    if (r.result.emitted)
    {
        __ESBMC_assume(a.start_time_us <= a.time_us);
    }

    clear_counts();
    auto reason = imu_input_fault(h.m_previous, raw, now, h.m_producer);
    bool const admitted = previous.time_us && fault == Fault::none && reason == Fault::none;
    bool const lag = r.found && admitted && raw.time_us - r.pending.time_us > retention.maximum_lag_us;
    bool const stage = admitted && !lag;
    bool const produced = stage && r.result.status == Status::success && r.result.emitted;
    auto rejection = Status::out_of_range;
    if (!admitted)
    {
        if (reason == Fault::none)
        {
            reason = Fault::invalid_sample;
        }
    }
    else if (lag)
    {
        reason = Fault::lag_out_of_range;
    }
    else if (r.result.status != Status::success)
    {
        rejection = r.result.status;
        reason = Fault::invalid_sample;
    }
    else if (produced)
    {
        auto const low = retention.minimum_period_us;
        auto const high = retention.maximum_period_us;
        auto const duration = a.time_us - a.start_time_us;
        if (c.count == c.length && r.oldest.time_us > fusion)
        {
            reason = Fault::history_loss;
        }
        else if (a.sample.angular_period_us < low || high < a.sample.angular_period_us ||
                 a.sample.acceleration_period_us < low || high < a.sample.acceleration_period_us || duration < low ||
                 retention.maximum_interval_us < duration)
        {
            reason = Fault::discontinuity;
        }
    }
    bool const ok = reason == Fault::none;
    if (stage)
    {
        expected = imu_interval(h.m_previous, raw, now, h.m_producer);
    }
    clear_counts();
    bool const preflight = h.can_push(raw, now);
    __ESBMC_assert(preflight == ok && admissions == 1 && searches == unsigned(admitted) && pushes == unsigned(stage) &&
                       !stores && h.status() == status && h.fault() == fault && h.m_emitted == emitted &&
                       same_input(h.m_previous, previous) && same_interval(h.m_latest, latest) &&
                       same_owner(h.m_accumulator, old),
                   "Preflight makes the same decision without publication");
    clear_counts();
    bool const accepted = h.push(raw, now);
    __ESBMC_assert(accepted == ok && admissions == 1 && searches == unsigned(admitted) && pushes == unsigned(stage) &&
                       stores == unsigned(ok && produced) && h.status() == (ok ? status : rejection) &&
                       h.fault() == (ok ? fault : reason),
                   "Reject in order and retain the first failure without enqueuing");
    __ESBMC_assert(h.m_emitted == (ok ? produced : emitted) && same_input(h.m_previous, ok ? raw : previous) &&
                       same_interval(h.m_latest, ok ? expected : latest) &&
                       same_owner(h.m_accumulator, ok ? r.after : old),
                   "Commit every accepted raw interval and only its matching accumulator state");
    __ESBMC_assert(h.fusion_time_us() == fusion && ring.m_write == write && ring.m_length == c.length &&
                       ring.m_count == c.count && ring.m_oldest == c.oldest,
                   "Only storage may change cursors and push never acknowledges fusion");
}
} // namespace integrated_proof

using namespace integrated_proof;

void verify_session_aggregate_push(History history, Cursors bounds, Input sample, std::uint64_t now, Replies replies)
{
    check_push(history, bounds, sample, now, replies);
}
