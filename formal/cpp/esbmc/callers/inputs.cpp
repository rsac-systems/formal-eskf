// SPDX-License-Identifier: BSD-3-Clause

// Original PX4 wire declarations are supplied by the pinned host checkout.
// Symbolic fields use the existing fixed-array linalg contract; native controls
// instantiate the deployed PX4 backend. Backend refinement is a separate claim.
#include <cmath>
#include <cstdint>
#include <uORB/topics/vehicle_imu.h>
#include <uORB/topics/sensor_gps.h>
#include <uORB/topics/vehicle_magnetometer.h>
#include <uORB/topics/vehicle_air_data.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_status.h>
#ifdef FORMAL_ESKF_CALLER_NATIVE_PX4
#include <formal_eskf/linalg/backend/px4_matrix.hpp>
#else
#include "../support.hpp"
#endif
#include <formal_eskf/runtime/history/observation_history.hpp>
#include "../../../../integrations/px4/module/DeploymentProfile.hpp"

extern void __ESBMC_assert(bool, char const *);

namespace
{
namespace profile = formal_eskf::px4::profile;
#ifdef FORMAL_ESKF_CALLER_NATIVE_PX4
using Backend = formal_eskf::linalg::Px4MatrixBackend<double>;
#else
using Backend = formal_eskf::verification::FixedArrayLinalg<double>;
#endif
using History = formal_eskf::runtime::ObservationHistory<Backend, 16, 64, 128, 128>;

bool same(double a, double b)
{
    return (a == b && (a != 0. || std::signbit(a) == std::signbit(b))) || (std::isnan(a) && std::isnan(b));
}

struct FormalEskf
{
    using ImuInput = formal_eskf::runtime::ImuInput<Backend>;
    using observation_history_type = History;
    using vector3_type = formal_eskf::linalg::Vector<Backend, 3>;
    vehicle_land_detected_s m_land{};
    vehicle_status_s m_vehicle_status{};

#include "px4_vector.inc"

    static ImuInput decode_imu(vehicle_imu_s const & sample);
    static History::GnssSample decode_gnss(sensor_gps_s const & sample);
    static History::BarometerSample decode_barometer(vehicle_air_data_s const & sample);
    static History::MagneticSample decode_magnetic(vehicle_magnetometer_s const & sample);
    History::LandState land_state() const;
    History::VehicleState vehicle_state() const;
};

#include "px4_decode.inc"
} // namespace

extern "C" void verify_module_decode_imu(vehicle_imu_s sample)
{
    auto const input = FormalEskf::decode_imu(sample);
    __ESBMC_assert(input.time_us == sample.timestamp_sample && input.angular_period_us == sample.delta_angle_dt &&
                       input.acceleration_period_us == sample.delta_velocity_dt,
                   "IMU uses raw sample time and the distinct angle/velocity integration periods");
    __ESBMC_assert(input.source.accelerometer_id == sample.accel_device_id &&
                       input.source.gyroscope_id == sample.gyro_device_id &&
                       input.source.accelerometer_calibration == sample.accel_calibration_count &&
                       input.source.gyroscope_calibration == sample.gyro_calibration_count,
                   "IMU retains both device identities and calibration generations");
    __ESBMC_assert(input.accelerometer_clipping_available &&
                       input.accelerometer_clipping == sample.delta_velocity_clipping &&
                       input.gyroscope_clipping == sample.delta_angle_clipping,
                   "Current PX4 IMU clipping metadata is reported without inventing clean samples");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(same(input.delta_angle_b(axis), double(sample.delta_angle[axis])) &&
                           same(input.delta_velocity_b(axis), double(sample.delta_velocity[axis])),
                       "All FRD increments are widened without division or axis permutation");
    }
}

extern "C" void verify_module_decode_gnss(sensor_gps_s sample)
{
    auto const input = FormalEskf::decode_gnss(sample);
    __ESBMC_assert(input.stamp.time_us == sample.timestamp_sample && input.stamp.source.device_id == sample.device_id &&
                       input.stamp.source.calibration_count == 0 &&
                       input.stamp.source.logical_stream_id == profile::gnss::selected_stream_id,
                   "GNSS retains raw time, physical device and the declared selected-stream identity");
    __ESBMC_assert(same(input.latitude_deg, sample.latitude_deg) && same(input.longitude_deg, sample.longitude_deg) &&
                       same(input.altitude_msl_m, sample.altitude_msl_m) &&
                       same(input.altitude_ellipsoid_m, sample.altitude_ellipsoid_m),
                   "GNSS geographic fields keep degrees and distinct MSL/ellipsoid metres");
    __ESBMC_assert(same(input.velocity_n(0), double(sample.vel_n_m_s)) &&
                       same(input.velocity_n(1), double(sample.vel_e_m_s)) &&
                       same(input.velocity_n(2), double(sample.vel_d_m_s)),
                   "GNSS velocity retains North/East/Down metres per second");
    __ESBMC_assert(same(input.horizontal_accuracy_m, double(sample.eph)) &&
                       same(input.vertical_accuracy_m, double(sample.epv)) &&
                       same(input.speed_accuracy_m_s, double(sample.s_variance_m_s)) &&
                       same(input.hdop, double(sample.hdop)) && same(input.vdop, double(sample.vdop)),
                   "GNSS accuracy and DOP metadata are forwarded without variance or unit substitution");
    __ESBMC_assert(input.fix_type == sample.fix_type && input.satellites == sample.satellites_used &&
                       input.velocity_valid == sample.vel_ned_valid &&
                       input.spoofed == (sample.spoofing_state == sensor_gps_s::SPOOFING_STATE_MULTIPLE),
                   "GNSS quality receives the actual fix, satellite, velocity and spoofing flags");
}

extern "C" void verify_module_decode_magnetic(vehicle_magnetometer_s sample)
{
    auto const input = FormalEskf::decode_magnetic(sample);
    __ESBMC_assert(input.stamp.time_us == sample.timestamp_sample && input.stamp.source.device_id == sample.device_id &&
                       input.stamp.source.calibration_count == sample.calibration_count &&
                       input.stamp.source.logical_stream_id == 0,
                   "Magnetic input retains raw sample time and physical calibration generation");
    static_assert(profile::microtesla_per_gauss == 100.);
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(same(input.field_b(axis), double(sample.magnetometer_ga[axis]) * 100.),
                       "Every magnetic FRD component converts gauss to microtesla once");
    }
}

extern "C" void verify_module_decode_barometer(vehicle_air_data_s sample)
{
    auto const input = FormalEskf::decode_barometer(sample);
    __ESBMC_assert(
        input.stamp.time_us == sample.timestamp_sample && input.stamp.source.device_id == sample.baro_device_id &&
            input.stamp.source.calibration_count == sample.calibration_count &&
            input.stamp.source.logical_stream_id == 0 && same(input.altitude_m, double(sample.baro_alt_meter)),
        "Barometer forwards producer altitude, raw epoch and device/calibration without pressure reconversion");
}

extern "C" void verify_module_decode_context(vehicle_land_detected_s land, vehicle_status_s vehicle)
{
    FormalEskf module;
    module.m_land = land;
    module.m_vehicle_status = vehicle;
    auto const l = module.land_state();
    auto const v = module.vehicle_state();
    __ESBMC_assert(l.time_us == land.timestamp && l.known == (land.timestamp != 0) && l.landed == land.landed &&
                       l.at_rest == land.at_rest && l.in_ground_effect == land.in_ground_effect,
                   "Land context retains its original availability, time and flags");
    __ESBMC_assert(v.time_us == vehicle.timestamp && v.known == (vehicle.timestamp != 0) &&
                       v.armed == (vehicle.arming_state == vehicle_status_s::ARMING_STATE_ARMED) &&
                       v.fixed_wing == (vehicle.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING),
                   "Vehicle context retains its own time and named PX4 armed/fixed-wing classification");
}
