// SPDX-License-Identifier: BSD-3-Clause

#include "geographic_frame.hpp"

namespace inertial_proof
{
using namespace session_proof;
using Bias = Session::bias_learning_type;
using Health = Session::vertical_health_type;
using Innovation = Health::Innovation;
using Imu = Session::imu_type;
static_assert(profile::imu::minimum_interval_ratio == 0.5 && profile::imu::maximum_interval_ratio == 2. &&
              profile::imu::interval_history_weight == 0.99 && profile::imu::interval_sample_weight == 0.01 &&
              profile::imu::nominal_interval_s == 0.004);
using Height = Session::height_type;

struct AggregateLayout : Layout
{
    static constexpr std::size_t imu_accumulation_capacity = 32, imu_capacity = 32, context_capacity = 192;
    static constexpr std::size_t magnetic_capacity = 80, barometer_capacity = 160;
};

using Integrated = formal_eskf::runtime::InsSession<Backend, AggregateLayout>;
static_assert(Integrated::accumulated_imu && !Session::accumulated_imu);
using geographic_frame_proof::same;
Bias * policy;
State const * prior;
Imu const * rates;
double gyro, accel;
bool rest, bad;
int mask;
unsigned calls;
Bias::Result reply;
Health * health;
std::uint64_t epoch;
double mean;
Health::Observations aids;
Status verdict;

bool equal(Innovation const & a, Innovation const & b)
{
    return a.active == b.active && same(a.innovation, b.innovation) && same(a.variance, b.variance);
}

Innovation height(Height::Session const & source)
{
    if (source.active && !source.fusion_reset && source.fusion.diagnostics_valid)
    {
        return {true, -source.fusion_innovation, source.fusion.innovation_variance(0)};
    }
    return {};
}
} // namespace inertial_proof

namespace formal_eskf::runtime
{
using namespace inertial_proof;

template <>
Bias::Result Bias::update(double dt_g, double dt_a, state_type const & state, Imu const & imu,
                          Conditions const & conditions)
{
    __ESBMC_assert(this == policy && !calls && &state == prior && &imu == rates &&
                       geographic_frame_proof::same(dt_g, gyro) && geographic_frame_proof::same(dt_a, accel),
                   "Use separate gyro and force periods with the delayed prior and actual rates");
    __ESBMC_assert(conditions.at_rest == rest && conditions.bad_vertical_acceleration == bad &&
                       !conditions.fake_height && !conditions.fake_position &&
                       conditions.accelerometer_clipping == mask,
                   "Use known delayed rest, the preceding health verdict and all supplied clipping bits");
    ++calls;
    return reply;
}

template <> Status Health::update(Sample const & sample, Observations const & observations)
{
    __ESBMC_assert(this == health && !calls && sample.clipping_available && sample.time_us == epoch &&
                       geographic_frame_proof::same(sample.average_interval_s, mean),
                   "Use the estimator horizon and the updated average when clipping is reported");
    __ESBMC_assert(sample.clipped[0] == bool(mask & 1) && sample.clipped[1] == bool(mask & 2) &&
                       sample.clipped[2] == bool(mask & 4),
                   "Each clipping bit retains its body axis");
    __ESBMC_assert(equal(observations.barometer_height, aids.barometer_height) &&
                       equal(observations.gnss_height, aids.gnss_height) &&
                       equal(observations.gnss_velocity_down, aids.gnss_velocity_down) &&
                       equal(observations.range_height, {}) && equal(observations.vision_height, {}) &&
                       equal(observations.vision_velocity_down, {}),
                   "Use active preceding heights and lifecycle-qualified current down velocity only");
    ++calls;
    return verdict;
}
} // namespace formal_eskf::runtime

namespace inertial_proof
{
template <typename Owner> void bias(Owner & session, Input const & sample, Imu const & imu, Bias::Result const & answer)
{
    auto & settings = session.m_settings.imu;
    settings.interval_history_weight = 0.99;
    settings.interval_sample_weight = 0.01;
    settings.nominal_interval_s = 0.004;
    settings.minimum_interval_ratio = 0.5;
    settings.maximum_interval_ratio = 2.;
    gyro = double(sample.angular_period_us) * 1e-6;
    accel = double(sample.acceleration_period_us) * 1e-6;
    double duration = 0.5 * (gyro + accel);
    if constexpr (std::is_same_v<Owner, Session>)
    {
        duration = std::clamp<double>(duration, 0.002, 0.008);
    }
    auto const average = 0.99 * session.m_average_imu_interval + 0.01 * duration;
    policy = &session.m_bias_learning;
    prior = &session.m_state;
    rates = &imu;
    rest = session.m_imu_context.land.known && session.m_imu_context.land.at_rest;
    bad = session.m_vertical_health.m_state.bad_vertical_acceleration;
    mask = sample.accelerometer_clipping;
    calls = 0;
    reply = answer;
    auto const accepted = session.update_imu_bias(sample, imu);
    auto const & result = session.m_bias_learning_result;
    __ESBMC_assert(calls == 1 && accepted == (answer.status == Status::success) && result.status == answer.status &&
                       same(session.m_average_imu_interval, average),
                   "Publish the selected mean and propagate inhibition status even on failure");
    __ESBMC_assert(result.high_dynamics == answer.high_dynamics &&
                       same(result.specific_force_peak, answer.specific_force_peak) &&
                       same(result.angular_rate_peak, answer.angular_rate_peak),
                   "Preserve both motion peaks and the dynamic verdict");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(result.bias_update.accelerometer[axis] == answer.bias_update.accelerometer[axis] &&
                           result.bias_update.gyroscope[axis] == answer.bias_update.gyroscope[axis],
                       "Forward all six bias permissions");
    }
    policy = nullptr;
    prior = nullptr;
    rates = nullptr;
}

template <typename Owner> void vertical(Owner & session, Input const & sample, Status answer)
{
    health = &session.m_vertical_health;
    epoch = session.m_time_us;
    mean = session.m_average_imu_interval;
    mask = sample.accelerometer_clipping;
    auto const & previous = session.m_height_aiding.m_sessions;
    aids.barometer_height = height(previous[0]);
    aids.gnss_height = height(previous[1]);
    aids.gnss_velocity_down = session.m_gnss.vertical_innovation;
    if (!session.m_gnss.lifecycle.m_state.velocity.active)
        aids.gnss_velocity_down.active = false;
    calls = 0;
    verdict = answer;
    bool const accepted = session.update_imu_health(sample);
    bool const reported = sample.accelerometer_clipping_available;
    __ESBMC_assert(calls == unsigned(reported) && accepted == (!reported || answer == Status::success),
                   "Unknown clipping skips health evaluation and reported clipping propagates the policy verdict");
    health = nullptr;
}
} // namespace inertial_proof

using namespace inertial_proof;

void verify_session_direct_bias(Session session, Input sample, Imu imu, Bias::Result answer, double duration)
{
    // Discharge the scalar reference operation for any duration, independently
    // of the two integer-to-seconds conversions and the weighted mean.
    auto const limited = std::clamp<double>(duration, 0.002, 0.008);
    auto const expected = duration < 0.002 ? 0.002 : duration > 0.008 ? 0.008 : duration;
    __ESBMC_assert(geographic_frame_proof::same(limited, expected),
                   "Direct interval saturation has inclusive endpoints");
    bias(session, sample, imu, answer);
}

void verify_session_integrated_bias(Integrated session, Input sample, Imu imu, Bias::Result answer)
{
    bias(session, sample, imu, answer);
}

void verify_session_direct_vertical(Session session, Input sample, Status answer) { vertical(session, sample, answer); }

void verify_session_integrated_vertical(Integrated session, Input sample, Status answer)
{
    vertical(session, sample, answer);
}
