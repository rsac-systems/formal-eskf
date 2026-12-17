// SPDX-License-Identifier: BSD-3-Clause
#include "../imu_owner_support.hpp"
#include "aggregate_scan.hpp"

namespace integrated_proof
{
using Increment = formal_eskf::IntegratedImu<Linalg>;
using Reason = Predictor::Fault;

struct OutputReplies
{
    Sample newest, oldest, pending, hold, real;
    bool hold_ok, real_ok;
    Vector3 mean;
};

OutputReplies reply;
Scan<Sample> scan;
Predictor * target;
Interval const * raw;
unsigned calls, stores, rates;
Sample retained, prior;

// Every integer microsecond interval maps to a finite duration, including zero.
bool same_duration(Scalar actual, Scalar expected)
{
    return __builtin_bit_cast(std::uint64_t, actual) == __builtin_bit_cast(std::uint64_t, expected);
}

Sample copy_pose(Sample sample, Sample const & pose)
{
    sample.p_n = pose.p_n;
    sample.v_n = pose.v_n;
    sample.q_nb = pose.q_nb;
    return sample;
}
} // namespace integrated_proof

namespace formal_eskf::runtime
{
using namespace integrated_proof;

template <> integrated_proof::Sample & Snapshots::operator[](std::size_t)
{
    // The physical order is checked by verify_session_integrated_order.
    return scan.next(this);
}

template <> integrated_proof::Sample const & Snapshots::get_oldest() const
{
    __ESBMC_assert(this == scan.ring && m_count == m_length, "Check oldest only when full");
    return reply.oldest;
}

template <> integrated_proof::Sample const & Snapshots::get_newest() const
{
    __ESBMC_assert(this == scan.ring && m_count > 0, "Predecessor is a retained endpoint");
    return reply.newest;
}

template <> bool Predictor::advance_integrated(Sample & output, Increment imu) const
{
    bool const hold = raw->hold_period_us && calls == 0;
    __ESBMC_assert(this == target && &output != &m_current && !stores && !rates && calls < 2,
                   "Advance on a private sample before publishing");
    ++calls;
    if (hold)
    {
        auto const dt = Scalar(raw->hold_period_us) * Scalar(1e-6);
        __ESBMC_assert(same_duration(imu.angular_interval_s, dt) && same_duration(imu.acceleration_interval_s, dt) &&
                           same_duration(imu.elapsed_interval_s, dt),
                       "All hold durations use the gap");
        for (std::size_t i = 0; i < 3; ++i)
        {
            __ESBMC_assert(imu_proof::same(imu.delta_angle_b(i), raw->held_rate.angular_rate_b(i) * dt) &&
                               imu_proof::same(imu.delta_velocity_b(i), raw->held_rate.specific_force_b(i) * dt),
                           "Integrate both held rates over the hold");
        }
        __ESBMC_assert(same_sample(output, prior), "Begin a hold from the current output");
        output = copy_pose(output, reply.hold);
        return reply.hold_ok;
    }
    auto const & sample = raw->sample;
    auto const elapsed = raw->time_us - raw->start_time_us;
    __ESBMC_assert(same_vector(imu.delta_angle_b, sample.delta_angle_b) &&
                       same_vector(imu.delta_velocity_b, sample.delta_velocity_b),
                   "Forward the measured increments unchanged");
    __ESBMC_assert(same_duration(imu.angular_interval_s, Scalar(sample.angular_period_us) * Scalar(1e-6)),
                   "Keep the gyroscope integration window");
    __ESBMC_assert(same_duration(imu.acceleration_interval_s, Scalar(sample.acceleration_period_us) * Scalar(1e-6)),
                   "Keep the accelerometer integration window");
    __ESBMC_assert(same_duration(imu.elapsed_interval_s, Scalar(elapsed - raw->hold_period_us) * Scalar(1e-6)),
                   "Keep sensor windows independent and remove only the hold from elapsed time");
    __ESBMC_assert(same_sample(output, raw->hold_period_us ? copy_pose(prior, reply.hold) : prior),
                   "Stage the real increment after the optional hold");
    output = copy_pose(output, reply.real);
    return reply.real_ok;
}

template <> void Snapshots::push(Sample const & value)
{
    __ESBMC_assert(this == scan.ring && calls && !rates, "Store the completed endpoint before updating the rate");
    ++stores;
    retained = value;
}

template <> ImuSample<Linalg> Input::mean_rates() const
{
    __ESBMC_assert(this == &raw->sample, "Output rate comes from the real input");
    ++rates;
    return {{}, reply.mean};
}
} // namespace formal_eskf::runtime

namespace integrated_proof
{
void check(Predictor & p, Cursors c, Search search, Interval const & interval, Group const & group, bool emit,
           OutputReplies const & r)
{
    populate(p.m_history, c);
    auto const fusion = p.m_fusion_time_us;
    auto const rate = p.m_output_angular_rate_b;
    auto const bias = p.m_gyro_bias;
    auto const feedback = p.m_angular_rate_correction;
    auto const prior_fault = p.m_fault;
    prior = p.m_current;
    target = &p;
    raw = &interval;
    reply = r;
    calls = stores = rates = 0;
    scan.start(p.m_history, search, fusion, prior.time_us, r.pending);
    auto const time = interval.time_us;
    auto const start = interval.start_time_us;
    auto const predecessor = c.count ? r.newest.time_us : fusion;
    bool const active = prior.time_us && prior_fault == Reason::none;
    bool const aligned = start == prior.time_us && time == interval.sample.time_us && time > start &&
                         (!emit || (group.time_us == time && group.start_time_us == predecessor));
    bool const loss = emit && c.count == c.length && r.oldest.time_us > fusion;
    bool const walked = active && aligned && !loss;
    bool const expired = walked && scan.found() && time - r.pending.time_us > p.m_retention.maximum_lag_us;
    bool const advance = walked && !expired;
    bool const hold = advance && interval.hold_period_us != 0;
    bool const failed_hold = hold && !r.hold_ok;
    bool const real = advance && !failed_hold && interval.hold_period_us < time - start;
    bool const ok = real && r.real_ok;
    auto reason = prior_fault;
    if (active && !aligned)
    {
        reason = Reason::epoch_mismatch;
    }
    else if (active && loss)
    {
        reason = Reason::history_loss;
    }
    else if (expired)
    {
        reason = Reason::lag_out_of_range;
    }
    else if (failed_hold || (real && !r.real_ok))
    {
        reason = Reason::numerical_failure;
    }
    else if (advance && !real)
    {
        reason = Reason::epoch_mismatch;
    }

    Vector3 expected_rate;
    for (std::size_t i = 0; i < 3; ++i)
    {
        expected_rate(i) = r.mean(i) + feedback(i) - bias(i);
    }

    bool const success = p.predict(interval, emit ? &group : nullptr);
    if (walked)
    {
        scan.finish();
    }
    else
    {
        __ESBMC_assert(!scan.visits, "Do not read history after a failed precondition");
    }
    __ESBMC_assert(success == ok && p.fault() == reason && !p.m_rebase.prepared && p.fusion_time_us() == fusion &&
                       calls == unsigned(hold) + unsigned(real) && stores == unsigned(ok && emit) &&
                       rates == unsigned(ok),
                   "Check endpoint, overwrite, lag and segment failures before publication");

    auto next = copy_pose(prior, r.real);
    next.time_us = time;
    next.start_time_us = start;
    next.angular_period_us = interval.sample.angular_period_us;
    __ESBMC_assert(same_sample(p.current(), success ? next : prior),
                   "Publish the staged real output even between aggregate endpoints");
    if (ok && emit)
    {
        next.start_time_us = group.start_time_us;
        next.angular_period_us = group.sample.angular_period_us;
        __ESBMC_assert(same_sample(retained, next), "Store only the endpoint with aggregate timing");
    }
    __ESBMC_assert(same_vector(p.angular_rate_b(), success ? expected_rate : rate),
                   "Publish corrected real angular rate only on success");
}
} // namespace integrated_proof

using namespace integrated_proof;

void verify_session_integrated_predict(Predictor predictor, Cursors bounds, Search search, Interval interval,
                                       Group group, bool emit, OutputReplies replies)
{
    check(predictor, bounds, search, interval, group, emit, replies);
}
