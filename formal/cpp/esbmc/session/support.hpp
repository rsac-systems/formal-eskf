// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <algorithm>
#include <optional>
#include "../initialization/support.hpp"
#include "../height_support.hpp"
#include "../imu_owner_support.hpp"

namespace std
{
#if defined(__ESBMC_ARRAY_CONSTEXPR_17)
// Standard homogeneous array deduction; missing in the verifier library model.
template <typename T, typename... U>
requires(std::is_same_v<T, U> &&...) array(T, U...)
->array<T, 1 + sizeof...(U)>;
#endif
// Missing from ESBMC 8.4's algorithm model. A sequential standard-library
// contract, qualified separately; not an assumption about the session result.
template <typename Iterator, typename Predicate>
bool formal_eskf_proof_all_of(Iterator first, Iterator last, Predicate predicate)
{
    for (; first != last; ++first)
    {
        if (!predicate(*first))
        {
            return false;
        }
    }
    return true;
}

// Startup/reset of the pinned 10 ms gravity sampler evaluates round(2).
// Assert the exact argument so this cannot silently model a general update.
inline double formal_eskf_proof_startup_round(double value)
{
    __ESBMC_assert(value == 2., "Startup gravity constructor rounds the exact integer two");
    return 2.;
}
} // namespace std

#define private public
#include "../../../../apps/px4/module/DeploymentProfile.hpp"
// Load height dependencies before applying the existing two-source value model.
// Seed executes no min/max path; no unrelated library overload is substituted.
#include <formal_eskf/runtime/sensors/height/height_observation.hpp>
#include <formal_eskf/runtime/history/timing.hpp>
#include <formal_eskf/runtime/sensors/gnss/gnss_lifecycle.hpp>
#include <formal_eskf/runtime/fusion/navigation.hpp>
#include <formal_eskf/runtime/fusion/frame_navigation.hpp>
#include <formal_eskf/runtime/sensors/imu/vertical_acceleration_health.hpp>
#define round formal_eskf_proof_startup_round
#include <formal_eskf/runtime/sensors/gravity/accelerometer.hpp>
#undef round
#include "../height_sessions.hpp"
#define array FormalEskfHeightSessions
#define any_of formal_eskf_proof_any_of
#define finite formal_eskf_proof_finite
#include <formal_eskf/runtime/sensors/height/height_aiding.hpp>
#undef array
#undef any_of
#undef finite

#define all_of formal_eskf_proof_all_of
#define any_of formal_eskf_proof_any_of
#define finite formal_eskf_proof_finite
#include <formal_eskf/runtime/session/ins_session.hpp>
#undef finite
#undef any_of
#undef all_of
#undef private

namespace session_proof
{
using startup_proof::Backend;
using startup_proof::same;
using startup_proof::Scalar;
using startup_proof::Status;
namespace profile = formal_eskf::px4::profile;
using Layout = profile::InsLayout;
using Session = formal_eskf::runtime::InsSession<Backend, Layout>;
using Input = Session::ImuInput;
using State = Session::state_type;
using Covariance = Session::covariance_type;
using Observations = Session::observation_history_type;
using Context = Observations::Context;
using Record = Observations::ContextRecord;
using Operation = formal_eskf::runtime::InsOperation;
static_assert(std::is_same_v<Scalar, double>);
static_assert(Layout::imu_capacity == imu_proof::capacity && Layout::imu_accumulation_capacity == 0 &&
              Layout::gnss_capacity == 16 && Layout::magnetic_capacity == 64 && Layout::barometer_capacity == 128 &&
              Layout::gravity_interval_us == 10000);
#if defined(FORMAL_ESKF_PROOF_DIRECT_TIMING)
static_assert((ESKF_CFG_INPUT_250 && profile::input_period_us == 4000 && Layout::context_capacity == 128) ||
              (ESKF_CFG_INPUT_400 && profile::input_period_us == 2500 && Layout::context_capacity == 191) ||
              (ESKF_CFG_INPUT_500 && profile::input_period_us == 2000 && Layout::context_capacity == 238));
#else
static_assert(ESKF_CFG_INPUT_250 && Layout::context_capacity == 128);
#endif
static_assert(ESKF_CODEGEN == 1 && ESKF_QUAT_APPROX == 0 && ESKF_RESET_APPROX == 0 && ESKF_MAG_TILT == 1);

inline bool same_source(formal_eskf::runtime::ImuSource const & a, formal_eskf::runtime::ImuSource const & b)
{
    return a.accelerometer_id == b.accelerometer_id && a.gyroscope_id == b.gyroscope_id &&
           a.accelerometer_calibration == b.accelerometer_calibration &&
           a.gyroscope_calibration == b.gyroscope_calibration;
}

inline bool same_input(Input const & a, Input const & b)
{
    bool equal = same_source(a.source, b.source) && a.time_us == b.time_us &&
                 a.angular_period_us == b.angular_period_us && a.acceleration_period_us == b.acceleration_period_us &&
                 a.accelerometer_clipping == b.accelerometer_clipping && a.gyroscope_clipping == b.gyroscope_clipping &&
                 a.accelerometer_clipping_available == b.accelerometer_clipping_available;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        equal = equal && same(a.delta_angle_b(axis), b.delta_angle_b(axis)) &&
                same(a.delta_velocity_b(axis), b.delta_velocity_b(axis));
    }
    return equal;
}

inline bool same_context(Context const & a, Context const & b)
{
    return a.time_us == b.time_us && a.land.time_us == b.land.time_us && a.land.known == b.land.known &&
           a.land.landed == b.land.landed && a.land.at_rest == b.land.at_rest &&
           a.land.in_ground_effect == b.land.in_ground_effect && a.vehicle.time_us == b.vehicle.time_us &&
           a.vehicle.known == b.vehicle.known && a.vehicle.armed == b.vehicle.armed &&
           a.vehicle.fixed_wing == b.vehicle.fixed_wing;
}

inline bool same_record(Record const & a, Record const & b)
{
    return a.time_us == b.time_us && a.land_time_us == b.land_time_us && a.vehicle_time_us == b.vehicle_time_us &&
           a.land_known == b.land_known && a.landed == b.landed && a.at_rest == b.at_rest &&
           a.in_ground_effect == b.in_ground_effect && a.vehicle_known == b.vehicle_known && a.armed == b.armed &&
           a.fixed_wing == b.fixed_wing;
}
} // namespace session_proof
