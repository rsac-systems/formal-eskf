// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#define private public
#include <formal_eskf/linalg/matrix.hpp>
#undef private
#include "contracts.hpp"
#include <formal_eskf/runtime/sensors/imu/imu.hpp>
#define private public
#include "../../../apps/px4/module/DeploymentProfile.hpp"
#undef private
#define private public
#include <formal_eskf/runtime/history/imu_history.hpp>
#undef private

namespace imu_proof
{
using Backend = contract_proof::Linalg;
using Scalar = contract_proof::Scalar;
// Only timing admission is checked with the larger direct-input histories.
// Storage and history proofs retain their original 64-slot bound.
#if defined(FORMAL_ESKF_PROOF_DIRECT_TIMING)
constexpr std::size_t capacity = ESKF_CFG_INPUT_400 ? 86 : (ESKF_CFG_INPUT_500 ? 107 : 64);
#else
constexpr std::size_t capacity = 64;
#endif
using Imu = formal_eskf::runtime::ImuHistory<Backend, capacity>;
using Input = Imu::input_type;
using Interval = Imu::interval_type;
using Ring = formal_eskf::runtime::RingBuffer<Interval, capacity>;
using Configuration = formal_eskf::runtime::TimingConfiguration;
static_assert(formal_eskf::px4::profile::history::imu_capacity == capacity);
extern unsigned char nondet_index();

inline void metadata(Ring & ring)
{
    auto const length = nondet_index();
    auto const count = nondet_index();
    auto const oldest = nondet_index();
    __ESBMC_assume(length <= capacity && count <= length && (length == 0 ? oldest == 0 : oldest < length));
    ring.m_length = length;
    ring.m_count = count;
    ring.m_oldest = oldest;
    auto const sum = static_cast<std::size_t>(oldest) + count;
    ring.m_write = sum < length ? sum : sum - length;
}

inline bool same(Scalar a, Scalar b)
{
#if FORMAL_ESKF_PROOF_BINARY64
    using Bits = std::uint64_t;
#else
    using Bits = std::uint32_t;
#endif
    return static_cast<unsigned>(__builtin_bit_cast(Bits, a) == __builtin_bit_cast(Bits, b)) |
           (static_cast<unsigned>(std::isnan(a)) & static_cast<unsigned>(std::isnan(b)));
}

inline bool same_source(formal_eskf::runtime::ImuSource const & a, formal_eskf::runtime::ImuSource const & b)
{
    return a.accelerometer_id == b.accelerometer_id && a.gyroscope_id == b.gyroscope_id &&
           a.accelerometer_calibration == b.accelerometer_calibration &&
           a.gyroscope_calibration == b.gyroscope_calibration;
}

inline bool same_input(Input const & a, Input const & b)
{
    bool result =
        a.time_us == b.time_us && a.angular_period_us == b.angular_period_us &&
        a.acceleration_period_us == b.acceleration_period_us && a.accelerometer_clipping == b.accelerometer_clipping &&
        a.gyroscope_clipping == b.gyroscope_clipping &&
        a.accelerometer_clipping_available == b.accelerometer_clipping_available && same_source(a.source, b.source);
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        result = static_cast<unsigned>(same(a.delta_angle_b(axis), b.delta_angle_b(axis))) &
                 static_cast<unsigned>(same(a.delta_velocity_b(axis), b.delta_velocity_b(axis))) & result;
    }
    return result;
}

inline bool same_timing(formal_eskf::runtime::ImuTiming const & a, formal_eskf::runtime::ImuTiming const & b)
{
    return a.filter_interval_us == b.filter_interval_us && a.minimum_period_us == b.minimum_period_us &&
           a.maximum_period_us == b.maximum_period_us && a.maximum_interval_us == b.maximum_interval_us &&
           a.gap_tolerance_us == b.gap_tolerance_us && a.maximum_age_us == b.maximum_age_us &&
           a.maximum_lag_us == b.maximum_lag_us && a.gnss_arrival_age_us == b.gnss_arrival_age_us &&
           a.magnetic_arrival_age_us == b.magnetic_arrival_age_us &&
           a.barometer_arrival_age_us == b.barometer_arrival_age_us;
}

inline bool same_configuration(Configuration const & a, Configuration const & b)
{
    return a.minimum_lag_us == b.minimum_lag_us && a.gnss_delay_us == b.gnss_delay_us &&
           a.magnetic_delay_us == b.magnetic_delay_us && a.barometer_delay_us == b.barometer_delay_us &&
           a.imu_length == b.imu_length;
}

// Keep large homogeneous snapshot arrays directly in the entry-point scope.
// ESBMC's nested snapshot objects/references expand aliases or exhaust the
// solver even for a no-op. Explicit field frames preserve the complete domain.
// Passive predicates inspect the proof backend's complete scalar storage. They
// establish positive zero directly, without extra accessor paths or NaN cases.
inline bool zero_vector(formal_eskf::linalg::Matrix<Backend, 3, 1> const & vector)
{
#if FORMAL_ESKF_PROOF_BINARY64
    using Bits = std::uint64_t;
#else
    using Bits = std::uint32_t;
#endif
    auto const & values = formal_eskf::linalg::detail::MatrixAccess::storage(vector).values;
    return (__builtin_bit_cast(Bits, values.head) == Bits{0}) &
           (__builtin_bit_cast(Bits, values.tail.head) == Bits{0}) &
           (__builtin_bit_cast(Bits, values.tail.tail.head) == Bits{0});
}

inline bool default_input_metadata(Input const & input)
{
    return (input.time_us == 0) & (input.angular_period_us == 0) & (input.acceleration_period_us == 0) &
           (input.accelerometer_clipping == 0) & (input.gyroscope_clipping == 0) &
           (input.source.accelerometer_id == 0) & (input.source.gyroscope_id == 0) &
           (input.source.accelerometer_calibration == 0) & (input.source.gyroscope_calibration == 0) &
           input.accelerometer_clipping_available;
}

inline void check_zero_input(Input const & input)
{
    __ESBMC_assert(default_input_metadata(input), "IMU empty input has zero integer fields");
    __ESBMC_assert(zero_vector(input.delta_angle_b) && zero_vector(input.delta_velocity_b),
                   "IMU empty input has positive-zero coefficients");
}

inline void check_zero_storage(Ring const & ring)
{
    unsigned integers = 1, inputs = 1, samples = 1, rates = 1;
    for (std::size_t i = 0; i < capacity; ++i)
    {
        auto const & interval = ring.m_samples[i];
        integers &= (interval.time_us == 0) & (interval.start_time_us == 0) & (interval.hold_period_us == 0) &
                    (interval.arrival_time_us == 0);
        inputs &= default_input_metadata(interval.sample);
        samples &= static_cast<unsigned>(zero_vector(interval.sample.delta_angle_b)) &
                   static_cast<unsigned>(zero_vector(interval.sample.delta_velocity_b));
        rates &= static_cast<unsigned>(zero_vector(interval.held_rate.specific_force_b)) &
                 static_cast<unsigned>(zero_vector(interval.held_rate.angular_rate_b));
    }
    __ESBMC_assert(integers, "IMU empty interval integers");
    __ESBMC_assert(inputs, "IMU empty input has zero integer fields");
    __ESBMC_assert(samples, "IMU empty input has positive-zero coefficients");
    __ESBMC_assert(rates, "IMU empty interval held-rate coefficients");
}
} // namespace imu_proof
