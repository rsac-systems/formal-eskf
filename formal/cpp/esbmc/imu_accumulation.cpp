// SPDX-License-Identifier: BSD-3-Clause
#include "imu_accumulation.hpp"

namespace accumulation_proof
{
struct Segment
{
    Status status;
    Vector3 velocity;
    Quaternion rotation;
    Scalar travel;
};

struct Replies
{
    Segment hold, real;
    Status logarithm;
    Vector3 angle;
    bool scheduled;
    std::size_t required;
    Scalar target, minimum, elapsed;
};

struct Trace
{
    Interval const * input;
    Replies const * reply;
    std::uint32_t prior_angular_us;
    unsigned calls, conversions, logs, schedules;
    Quaternion final_rotation;
    Scalar mean;
};

Trace trace;

bool beyond(std::uint64_t a, std::uint64_t b, std::uint32_t maximum)
{
    return a > b ? a - b > maximum : b - a > maximum;
}

Status admission(Owner const & owner, Interval const & interval)
{
    auto const & p = owner.m_parameters;
    auto const & s = interval.sample;
    auto const & g = owner.m_group;
    auto const start = owner.m_endpoint;
    if (!start)
    {
        return Status::domain_error;
    }
    if (interval.start_time_us != start || interval.time_us != s.time_us || start >= s.time_us ||
        s.time_us > interval.arrival_time_us || s.angular_period_us < p.minimum_period_us ||
        s.acceleration_period_us < p.minimum_period_us || s.angular_period_us > p.maximum_period_us ||
        s.acceleration_period_us > p.maximum_period_us ||
        s.accelerometer_clipping > (s.accelerometer_clipping_available ? 7 : 0) || s.gyroscope_clipping != 0)
    {
        return Status::out_of_range;
    }
    if (!finite_vector(s.delta_velocity_b) || !finite_vector(s.delta_angle_b))
    {
        return Status::non_finite_input;
    }
    auto const gyro = std::uint64_t(s.angular_period_us) + interval.hold_period_us;
    auto const accel = std::uint64_t(s.acceleration_period_us) + interval.hold_period_us;
    auto const dt = s.time_us - start;
    auto const total = s.time_us - (g.samples ? g.start_time_us : start);
    auto const a = gyro + g.sample.angular_period_us;
    auto const v = accel + g.sample.acceleration_period_us;
    if (g.samples >= capacity || total > p.maximum_duration_us || beyond(gyro, accel, p.maximum_window_skew_us) ||
        beyond(gyro, dt, p.maximum_endpoint_skew_us) || beyond(accel, dt, p.maximum_endpoint_skew_us) ||
        beyond(a, v, p.maximum_aggregate_window_skew_us) || beyond(a, total, p.maximum_aggregate_endpoint_skew_us) ||
        beyond(v, total, p.maximum_aggregate_endpoint_skew_us))
    {
        return Status::out_of_range;
    }
    return Status::success;
}

} // namespace accumulation_proof

namespace formal_eskf::runtime
{
using namespace accumulation_proof;

// verify_sensor_aggregate checks the duration conversion. Separate the
// cadence decision from the integer overflow checks on its input.
template <> Scalar ImuInput<Linalg>::angular_interval_s() const
{
    auto const & u = *trace.input;
    if (++trace.conversions == 1)
    {
        __ESBMC_assert(angular_period_us == u.sample.angular_period_us, "The period mean excludes any hold");
        return Scalar(angular_period_us) * Scalar(1e-6);
    }
    auto const sum = std::uint64_t(trace.prior_angular_us) + u.hold_period_us + u.sample.angular_period_us;
    __ESBMC_assert(angular_period_us == sum, "Cadence uses the full angular window without overflow");
    return trace.reply->elapsed;
}

// verify_imu_segment checks this write set and the two overflow guards.
// The body below deliberately accepts any transport result within those guards.
template <>
Status ImuAccumulator<Linalg, capacity>::accumulate(Vector3 const & angle, Vector3 const & velocity, std::uint32_t gyro,
                                                    std::uint32_t accel)
{
    auto const & u = *trace.input;
    bool const held = trace.calls++ == 0 && u.hold_period_us != 0;
    if (held)
    {
        auto const dt = Scalar(u.hold_period_us) * Scalar(1e-6);
        __ESBMC_assert(gyro == u.hold_period_us && accel == gyro, "Hold uses the gap once for both windows");
        for (unsigned i = 0; i < 3; ++i)
        {
            __ESBMC_assert(same(angle(i), u.held_rate.angular_rate_b(i) * dt) &&
                               same(velocity(i), u.held_rate.specific_force_b(i) * dt),
                           "Hold integrates the previous rates in seconds");
        }
    }
    else
    {
        __ESBMC_assert(gyro == u.sample.angular_period_us && accel == u.sample.acceleration_period_us &&
                           same_vector(angle, u.sample.delta_angle_b) &&
                           same_vector(velocity, u.sample.delta_velocity_b),
                       "Real increments pass without re-integration and retain each duration");
        if (u.hold_period_us != 0)
        {
            __ESBMC_assert(same_vector(m_rotation.coefficients(), trace.reply->hold.rotation.coefficients()) &&
                               same_vector(m_group.sample.delta_velocity_b, trace.reply->hold.velocity) &&
                               same(m_angle_travel, trace.reply->hold.travel),
                           "The real segment continues from the held rotation and velocity");
        }
    }
    auto & s = m_group.sample;
    if (gyro > m_parameters.maximum_duration_us - s.angular_period_us ||
        accel > m_parameters.maximum_duration_us - s.acceleration_period_us)
    {
        return Status::out_of_range;
    }
    auto const & result = held ? trace.reply->hold : trace.reply->real;
    if (succeeded(result.status))
    {
        m_rotation = result.rotation;
        s.delta_velocity_b = result.velocity;
        m_angle_travel = result.travel;
        s.angular_period_us += gyro;
        s.acceleration_period_us += accel;
    }
    return result.status;
}

template <> Status ImuAccumulator<Linalg, capacity>::schedule()
{
    ++trace.schedules;
    __ESBMC_assert(std::isfinite(m_mean_interval_s), "Every emitted group enters scheduling with a finite mean");
    trace.mean = m_mean_interval_s;
    if (!trace.reply->scheduled)
    {
        return Status::out_of_range;
    }
    m_required_samples = trace.reply->required;
    m_target_interval_s = trace.reply->target;
    m_minimum_interval_s = trace.reply->minimum;
    return Status::success;
}
} // namespace formal_eskf::runtime

namespace formal_eskf::so3
{
using namespace accumulation_proof;

template <> Status log<Linalg>(Quaternion const & q, Vector3 & output)
{
    ++trace.logs;
    trace.final_rotation = q;
    if (succeeded(trace.reply->logarithm))
    {
        output = trace.reply->angle;
    }
    return trace.reply->logarithm;
}
} // namespace formal_eskf::so3

using namespace accumulation_proof;

void verify_imu_accumulation(Owner owner, Interval input, Group output, Replies replies)
{
    auto const prior = owner;
    auto const old = output;
    auto const u = input;
    auto const & sample = u.sample;
    auto const & source = prior.m_source;
    auto const & current = sample.source;
    auto const & g = prior.m_group;
    auto const limit = prior.m_parameters.maximum_duration_us;
    __ESBMC_assume(std::isfinite(prior.mean_interval_s()) && g.sample.angular_period_us <= limit &&
                   g.sample.acceleration_period_us <= limit && (!g.samples || g.start_time_us <= prior.m_endpoint));
    trace = {&u, &replies, g.sample.angular_period_us, 0, 0, 0, 0, {}, 0};
    auto const actual = owner.push(input, output);
    auto expected = prior;
    auto & next = expected.m_group;
    auto status = admission(prior, u);
    auto const hold = u.hold_period_us;
    auto const angular = std::uint64_t(g.sample.angular_period_us) + hold;
    auto const acceleration = std::uint64_t(g.sample.acceleration_period_us) + hold;
    auto const a = angular + sample.angular_period_us;
    auto const v = acceleration + sample.acceleration_period_us;
    unsigned calls = 0;
    if (succeeded(status) && hold)
    {
        ++calls;
        status = angular > limit || acceleration > limit ? Status::out_of_range : replies.hold.status;
    }
    if (succeeded(status))
    {
        ++calls;
        status = a > limit || v > limit ? Status::out_of_range : replies.real.status;
    }
    __ESBMC_assert(trace.calls == calls, "No transport after failed admission or hold");

    // Compute the successful window independently of the staged updates.
    // Only a successful append may use this window or test its cadence.
    next.sample.angular_period_us = static_cast<std::uint32_t>(a);
    next.sample.acceleration_period_us = static_cast<std::uint32_t>(v);
    next.sample.delta_velocity_b = replies.real.velocity;
    expected.m_rotation = replies.real.rotation;
    expected.m_angle_travel = replies.real.travel;
    if (!g.samples)
    {
        next.start_time_us = prior.m_endpoint;
        next.first_source = u.hold_period_us ? source : current;
    }
    next.samples = g.samples + 1;
    next.has_hold = g.has_hold || u.hold_period_us != 0;
    next.accelerometer_changed = g.accelerometer_changed || source.accelerometer_id != current.accelerometer_id ||
                                 source.accelerometer_calibration != current.accelerometer_calibration;
    next.gyroscope_changed = g.gyroscope_changed || source.gyroscope_id != current.gyroscope_id ||
                             source.gyroscope_calibration != current.gyroscope_calibration;
    next.accelerometer_clipping = g.accelerometer_clipping | sample.accelerometer_clipping;
    next.sample.accelerometer_clipping_available =
        g.sample.accelerometer_clipping_available && sample.accelerometer_clipping_available;
    next.sample.accelerometer_clipping = next.sample.accelerometer_clipping_available ? next.accelerometer_clipping : 0;
    next.sample.source = current;
    next.sample.time_us = u.time_us;
    next.arrival_time_us = u.arrival_time_us;
    next.time_us = u.time_us;
    expected.m_source = current;
    expected.m_endpoint = u.time_us;
    expected.m_mean_interval_s =
        Scalar(0.9) * prior.mean_interval_s() + Scalar(0.1) * (Scalar(sample.angular_period_us) * Scalar(1e-6));
    __ESBMC_assert(trace.conversions == (succeeded(status) ? 2U : 0U),
                   "Only a successful append computes the mean and cadence");
    auto const elapsed = replies.elapsed;
    bool const ready =
        succeeded(status) && (elapsed > prior.target_interval_s() ||
                              (elapsed > prior.minimum_interval_s() && next.samples >= prior.required_samples()));
    __ESBMC_assert(trace.logs == unsigned(ready), "A completed angular window emits once at the strict cadence");
    bool const reschedule = ready && succeeded(replies.logarithm);
    __ESBMC_assert(trace.schedules == unsigned(reschedule), "Only successful Log advances the schedule");
    if (trace.logs)
    {
        __ESBMC_assert(same_vector(trace.final_rotation.coefficients(), replies.real.rotation.coefficients()),
                       "Log receives the final accumulated rotation");
        status = replies.logarithm;
    }
    if (trace.schedules)
    {
        __ESBMC_assert(same(trace.mean, expected.m_mean_interval_s), "Scheduling uses the updated real-period mean");
        if (!replies.scheduled)
        {
            status = Status::out_of_range;
        }
    }
    __ESBMC_assert(actual.status == status, "Return the first failure");
    __ESBMC_assert(actual.emitted == (trace.schedules == 1 && replies.scheduled),
                   "Emit only after both Log and schedule succeed");
    if (actual.emitted)
    {
        next.sample.delta_angle_b = replies.angle;
        __ESBMC_assert(same_group(output, next),
                       "Emission retains the full window, distinct durations, clipping and source provenance");
        next = {};
        expected.m_rotation = {};
        expected.m_angle_travel = 0;
        expected.m_required_samples = replies.required;
        expected.m_target_interval_s = replies.target;
        expected.m_minimum_interval_s = replies.minimum;
    }
    else
    {
        __ESBMC_assert(same_group(output, old), "Partial and failed pushes preserve all output fields");
    }
    if (succeeded(actual.status))
    {
        __ESBMC_assert(same_owner(owner, expected),
                       "Success retains all partial progress or resets the released window");
    }
    else
    {
        __ESBMC_assert(same_owner(owner, prior), "Failure ends with rollback even after a successful hold");
    }
    __ESBMC_assert(same_input(input.sample, u.sample) && input.time_us == u.time_us &&
                       input.start_time_us == u.start_time_us && input.arrival_time_us == u.arrival_time_us &&
                       input.hold_period_us == u.hold_period_us &&
                       same_vector(input.held_rate.specific_force_b, u.held_rate.specific_force_b) &&
                       same_vector(input.held_rate.angular_rate_b, u.held_rate.angular_rate_b),
                   "Interval input remains caller owned");
    __ESBMC_assert(std::isfinite(owner.mean_interval_s()) && owner.m_group.sample.angular_period_us <= limit &&
                       owner.m_group.sample.acceleration_period_us <= limit &&
                       (!owner.samples() || owner.m_group.start_time_us <= owner.endpoint()),
                   "Duration and start-time premises are inductive");
}
#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
