// SPDX-License-Identifier: BSD-3-Clause
#include "publication_support.hpp"
#include <algorithm>
#include <cmath>

#if defined(__ESBMC_ARRAY_CONSTEXPR_17)
namespace std
{
using ::fmax;

template <typename T> T max(std::initializer_list<T> values)
{
    __ESBMC_assert(values.size() == 3, "Heading ratio combines three magnetic components");
    auto it = values.begin();
    auto result = *it++;
    for (; it != values.end(); ++it)
    {
        if (result < *it)
        {
            result = *it;
        }
    }
    return result;
}
} // namespace std
#endif

// Pure numerical helper contracts. The complete publication bodies execute;
// conversion accuracy, angle wrapping and bias norm criteria remain producers.
namespace matrix
{
float quaternion_arguments[2][4], heading_results[2];
unsigned headings;
double longitude_argument, longitude_result;

struct Quatf
{
    Quatf(float q0, float q1, float q2, float q3)
    {
        __ESBMC_assert(headings < 2, "Local publication evaluates heading and reset heading once each");
        quaternion_arguments[headings][0] = q0;
        quaternion_arguments[headings][1] = q1;
        quaternion_arguments[headings][2] = q2;
        quaternion_arguments[headings][3] = q3;
    }
};

struct Eulerf
{
    explicit Eulerf(Quatf const &) {}

    float psi() const
    {
        auto const result = nondet_float();
        heading_results[headings++] = result;
        return result;
    }
};

struct Vector3f
{
    float values[3];

    explicit Vector3f(float const * input)
    {
        for (unsigned i = 0; i < 3; ++i)
        {
            values[i] = input[i];
        }
    }

    float operator()(unsigned axis) const { return values[axis]; }

    bool longerThan(float) const { return nondet_bool(); }
};

double wrap(double value, double lower, double upper)
{
    __ESBMC_assert(lower == -180. && upper == 180., "Longitude uses the degree wrapping interval");
    longitude_argument = value;
    longitude_result = nondet_double();
    return longitude_result;
}
} // namespace matrix

namespace
{
namespace profile = formal_eskf::px4::profile;
using namespace caller_publication;
std::uint64_t clock_time;

std::uint64_t hrt_absolute_time() { return clock_time; }

struct FormalEskf
{
    using BodyOutput = Body;
    using OutputValidity = Validity;
    using NavigationVariance = Variance;
    using imu_type = Api::imu_type;
    using height_type = Api::height_type;
    using vector3_type = Vector;
    Session m_session;
    Publication<vehicle_attitude_s> m_attitude_pub;
    Publication<vehicle_local_position_s> m_local_pub;
    Publication<vehicle_global_position_s> m_global_pub;
    Publication<vehicle_odometry_s> m_odometry_pub;
    Publication<estimator_status_s> m_status_pub;
    Publication<estimator_status_flags_s> m_flags_pub;
    Publication<estimator_sensor_bias_s> m_bias_pub;
    std::uint64_t m_last_output{}, m_publication_failures{};

    struct Ratio
    {
        double filtered{};
    } m_magnetic_ratios[3], m_velocity_ratios[3], m_position_ratios[2], m_height_ratios[2];

    struct Changes
    {
        std::uint64_t control{};
        std::uint32_t fault{};
        std::uint16_t innovation{};
        std::uint32_t control_count{}, fault_count{}, innovation_count{};
    } m_status_changes;

    std::uint16_t gps_failure_flags() const;

#include "px4_vector.inc"
    bool prepare_publications();
    void record_publication(bool delivered);
    void publish(imu_type const & imu);
    void publish_attitude(std::uint64_t now);
    vehicle_local_position_s publish_local_position(std::uint64_t, imu_type const &, BodyOutput const &,
                                                    OutputValidity const &, NavigationVariance const &);
    void publish_global_position(std::uint64_t, vehicle_local_position_s const &, BodyOutput const &,
                                 OutputValidity const &);
    void publish_odometry(std::uint64_t, imu_type const &, BodyOutput const &, OutputValidity const &,
                          NavigationVariance const &);
    estimator_status_s publish_estimator_status(std::uint64_t, OutputValidity const &,
                                                estimator_status_flags_s const &);
    estimator_status_flags_s status_flags(std::uint64_t, OutputValidity const &) const;
    void publish_sensor_bias(std::uint64_t, bool);
    void update_status_changes(std::uint64_t);
    void publish_status(std::uint64_t);
};

#include "px4_output_helpers.inc"
#include "px4_publication.inc"
#include "px4_messages.inc"
#include "px4_status_publication.inc"

bool same(double a, double b) { return session_proof::same(a, b); }
} // namespace

extern "C" void verify_module_attitude(Session session, std::uint64_t now, bool delivered)
{
    FormalEskf module;
    module.m_session = session;
    module.m_attitude_pub.delivered = delivered;
    module.m_session.preparations = 0;
    module.publish_attitude(now);
    bool const prepared = session.validity.capabilities.attitude.available;
    bool const published = prepared && session.preparation_ok;
    __ESBMC_assert(module.m_session.preparations == unsigned(prepared) &&
                       module.m_attitude_pub.calls == unsigned(published) &&
                       module.m_publication_failures == unsigned(published && !delivered),
                   "Attitude publication requires capability and prepared output; failure is accounted once");
    if (published)
    {
        auto const & wire = module.m_attitude_pub.message;
        __ESBMC_assert(wire.timestamp == now && wire.timestamp_sample == session.output.sample.time_us &&
                           wire.quat_reset_counter == session.report.attitude_count,
                       "Attitude uses current output time and retained reset counter");
        for (unsigned i = 0; i < 4; ++i)
        {
            __ESBMC_assert(same(wire.q[i], float(session.body.q_nb.coefficients()(i))) &&
                               same(wire.delta_q_reset[i], float(session.report.attitude_delta.coefficients()(i))),
                           "Attitude forwards scalar-first quaternion and complete reset delta");
        }
    }
}

extern "C" void verify_module_navigation(Session session, Api::imu_type imu, std::uint64_t now, std::uint64_t last)
{
    FormalEskf module;
    module.m_session = session;
    module.m_session.preparations = 0;
    module.m_last_output = last;
    clock_time = now;
    matrix::headings = 0;
    module.m_local_pub.delivered = nondet_bool();
    module.m_global_pub.delivered = nondet_bool();
    module.m_odometry_pub.delivered = nondet_bool();
    module.publish(imu);
    bool const eligible =
        session.validity.healthy && session.output.sample.time_us - last >= profile::output::navigation_interval_us;
    bool const published = eligible && session.preparation_ok;
    bool const global = published && session.frame.ready && session.heading_value;
    __ESBMC_assert(
        module.m_session.preparations == unsigned(eligible) && module.m_local_pub.calls == unsigned(published) &&
            module.m_global_pub.calls == unsigned(global) && module.m_odometry_pub.calls == unsigned(published) &&
            module.m_last_output == (published ? session.output.sample.time_us : last),
        "Navigation gates on health, output-time cadence and preparation; global output additionally requires "
        "attachment and heading");
    __ESBMC_assert(module.m_publication_failures == unsigned(published && !module.m_local_pub.delivered) +
                                                        unsigned(global && !module.m_global_pub.delivered) +
                                                        unsigned(published && !module.m_odometry_pub.delivered),
                   "Delivery failure is counted separately for each attempted topic without suppressing later topics");
    if (published)
    {
        __ESBMC_assert(module.m_local_pub.message.timestamp == now && module.m_odometry_pub.message.timestamp == now &&
                           module.m_local_pub.message.timestamp_sample == session.output.sample.time_us &&
                           module.m_odometry_pub.message.timestamp_sample == session.output.sample.time_us,
                       "Local and odometry output retain current sample and independent publication clocks");
    }
    if (global)
    {
        __ESBMC_assert(module.m_global_pub.message.timestamp == now &&
                           module.m_global_pub.message.timestamp_sample == session.output.sample.time_us,
                       "Global output retains the same current output epoch");
    }
}

extern "C" void verify_module_local(Session session, Body body, Validity validity, Variance variance, Api::imu_type imu,
                                    std::uint64_t now)
{
    FormalEskf module;
    module.m_session = session;
    matrix::headings = 0;
    auto const wire = module.publish_local_position(now, imu, body, validity, variance);
    __ESBMC_assert(matrix::headings == 2 && same(wire.heading, matrix::heading_results[0]) &&
                       same(wire.delta_heading, matrix::heading_results[1]),
                   "Local headings forward both independent conversion results");
    for (unsigned i = 0; i < 4; ++i)
    {
        __ESBMC_assert(
            same(matrix::quaternion_arguments[0][i], float(body.q_nb.coefficients()(i))) &&
                same(matrix::quaternion_arguments[1][i], float(session.report.attitude_delta.coefficients()(i))),
            "Heading conversion receives scalar-first body and reset quaternions separately");
    }
    __ESBMC_assert(wire.xy_valid == validity.gps_position && wire.v_xy_valid == validity.gps_velocity &&
                       wire.z_valid == (validity.height || validity.vertical_velocity) &&
                       wire.v_z_valid == wire.z_valid && wire.heading_good_for_control == validity.magnetic &&
                       wire.dead_reckoning == validity.dead_reckoning,
                   "Local validity retains separate horizontal and shared PX4 vertical capabilities");
    __ESBMC_assert(same(wire.x, float(body.position_n(0))) && same(wire.y, float(body.position_n(1))) &&
                       same(wire.z, float(body.position_n(2))) && same(wire.vx, float(body.velocity_n(0))) &&
                       same(wire.vy, float(body.velocity_n(1))) && same(wire.vz, float(body.velocity_n(2))) &&
                       same(wire.z_deriv, wire.vz),
                   "Local NED position/velocity use the prepared body point without axis or sign changes");
    __ESBMC_assert(wire.xy_reset_counter == session.report.position_count &&
                       wire.vxy_reset_counter == session.report.velocity_count &&
                       wire.z_reset_counter == session.report.height_count &&
                       wire.vz_reset_counter == session.report.vertical_velocity_count &&
                       wire.heading_reset_counter == session.report.attitude_count &&
                       same(wire.delta_z, float(session.report.height_delta)) &&
                       same(wire.delta_vz, float(session.report.vertical_velocity_delta)),
                   "Local reset counters and vertical deltas retain their producer values");
    for (unsigned i = 0; i < 2; ++i)
    {
        __ESBMC_assert(same(wire.delta_xy[i], float(session.report.position_delta(i))) &&
                           same(wire.delta_vxy[i], float(session.report.velocity_delta(i))),
                       "Horizontal reset deltas retain both components");
    }
    __ESBMC_assert(
        wire.xy_global == body.geographic_available && wire.z_global == body.msl_available &&
            wire.ref_timestamp == (body.geographic_available ? session.origin.time_us : 0) &&
            (body.geographic_available ? same(wire.ref_lat, session.origin.projection.latitude) &&
                                             same(wire.ref_lon, session.origin.projection.longitude)
                                       : std::isnan(wire.ref_lat) && std::isnan(wire.ref_lon)) &&
            (body.msl_available ? same(wire.ref_alt, float(session.origin.altitude_msl_m)) : std::isnan(wire.ref_alt)),
        "Local reference publications expose only the admitted fixed geographic and MSL references");
    __ESBMC_assert(std::isnan(wire.dist_bottom) && std::isnan(wire.dist_bottom_var) && std::isnan(wire.unaided_heading),
                   "Unavailable terrain and unaided heading are not fabricated as zero");
}

extern "C" void verify_module_global(Session session, Body body, Validity validity, vehicle_local_position_s local,
                                     std::uint64_t now)
{
    FormalEskf module;
    module.m_session = session;
    module.publish_global_position(now, local, body, validity);
    bool const published = session.frame.ready && session.heading_value;
    __ESBMC_assert(module.m_global_pub.calls == unsigned(published),
                   "Global publication requires geographic attachment and absolute heading");
    if (!published)
    {
        return;
    }
    auto const & wire = module.m_global_pub.message;
    __ESBMC_assert(same(matrix::longitude_argument, body.geographic.longitude_deg) &&
                       same(wire.lon, matrix::longitude_result),
                   "Global longitude forwards the geographic angle through the wrapping producer");
    bool const missing = !body.msl_available || (validity.capabilities.msl_altitude.reasons &
                                                 formal_eskf::runtime::InsCapabilities::unreferenced);
    __ESBMC_assert(wire.lat_lon_valid == (local.xy_valid && body.geographic_available) &&
                       wire.alt_valid == (validity.capabilities.msl_altitude.available && !missing),
                   "Global position and MSL altitude retain independent validity");
    __ESBMC_assert(same(wire.lat, body.geographic.latitude_deg) &&
                       (missing ? std::isnan(wire.alt) : same(wire.alt, float(body.altitude_msl_m))) &&
                       same(wire.alt_ellipsoid, float(body.geographic.height_ellipsoid_m)) &&
                       same(wire.delta_alt, -local.delta_z) && wire.alt_reset_counter == local.z_reset_counter &&
                       wire.lat_lon_reset_counter == session.report.position_count,
                   "Global fields retain separate MSL/ellipsoid heights and convert Down reset to altitude sign");
    __ESBMC_assert(same(wire.eph, local.eph) && same(wire.epv, local.epv) &&
                       wire.dead_reckoning == local.dead_reckoning && std::isnan(wire.terrain_alt),
                   "Global output inherits local uncertainty/status and does not invent terrain");
}

extern "C" void verify_module_odometry(Session session, Body body, Validity validity, Variance variance,
                                       Api::imu_type imu, std::uint64_t now)
{
    FormalEskf module;
    module.m_session = session;
    module.publish_odometry(now, imu, body, validity, variance);
    auto const & wire = module.m_odometry_pub.message;
    __ESBMC_assert(wire.pose_frame == vehicle_odometry_s::POSE_FRAME_NED &&
                       wire.velocity_frame == vehicle_odometry_s::VELOCITY_FRAME_NED &&
                       wire.reset_counter == session.report.odometry_count &&
                       wire.quality == (validity.navigation ? 0 : -1),
                   "Odometry declares NED frames, reset epoch and independent navigation quality");
    for (unsigned i = 0; i < 4; ++i)
    {
        __ESBMC_assert(validity.capabilities.attitude.available ? same(wire.q[i], float(body.q_nb.coefficients()(i)))
                                                                : std::isnan(wire.q[i]),
                       "Unavailable odometry attitude is NaN, not a valid identity quaternion");
    }
    for (unsigned i = 0; i < 3; ++i)
    {
        bool const p = i == 2 ? validity.height : validity.gps_position;
        bool const v = i == 2 ? validity.vertical_velocity : validity.gps_velocity;
        __ESBMC_assert(p ? same(wire.position[i], float(body.position_n(i))) &&
                               same(wire.position_variance[i], float(variance.position(i)))
                         : std::isnan(wire.position[i]) && std::isnan(wire.position_variance[i]),
                       "Odometry masks every unavailable position axis and its variance");
        __ESBMC_assert(v ? same(wire.velocity[i], float(body.velocity_n(i))) &&
                               same(wire.velocity_variance[i], float(variance.velocity(i)))
                         : std::isnan(wire.velocity[i]) && std::isnan(wire.velocity_variance[i]),
                       "Odometry masks every unavailable velocity axis and its variance");
        __ESBMC_assert(validity.capabilities.attitude.available
                           ? same(wire.orientation_variance[i], float(session.diagonal.values[i + 6]))
                           : std::isnan(wire.orientation_variance[i]),
                       "Odometry attitude variance comes from delayed attitude-error diagonals");
        __ESBMC_assert(same(wire.angular_velocity[i], float(imu.angular_rate_b(i) - session.nominal.b_g(i))),
                       "Odometry angular velocity subtracts the estimated gyroscope bias");
    }
}

extern "C" void verify_module_publication_startup()
{
    FormalEskf module;
    auto const previous = nondet_time();
    bool const delivered = nondet_bool();
    module.m_publication_failures = previous;
    module.record_publication(delivered);
    __ESBMC_assert(module.m_publication_failures == previous + std::uint64_t(!delivered),
                   "Publication failure accounting preserves nonzero counters and defined unsigned wrap");
    module.m_publication_failures = 0;

    module.m_attitude_pub.delivered = nondet_bool();
    module.m_local_pub.delivered = nondet_bool();
    module.m_global_pub.delivered = nondet_bool();
    module.m_odometry_pub.delivered = nondet_bool();
    module.m_status_pub.delivered = nondet_bool();
    module.m_flags_pub.delivered = nondet_bool();
    module.m_bias_pub.delivered = nondet_bool();
    bool const result = module.prepare_publications();
    bool const local = module.m_attitude_pub.delivered;
    bool const global = local && module.m_local_pub.delivered;
    bool const odometry = global && module.m_global_pub.delivered;
    bool const status = odometry && module.m_odometry_pub.delivered;
    bool const flags = status && module.m_status_pub.delivered;
    bool const bias = flags && module.m_flags_pub.delivered;
    __ESBMC_assert(module.m_attitude_pub.calls == 1 && module.m_local_pub.calls == unsigned(local) &&
                       module.m_global_pub.calls == unsigned(global) &&
                       module.m_odometry_pub.calls == unsigned(odometry) &&
                       module.m_status_pub.calls == unsigned(status) && module.m_flags_pub.calls == unsigned(flags) &&
                       module.m_bias_pub.calls == unsigned(bias) && result == (bias && module.m_bias_pub.delivered),
                   "Initial publication preparation stops exactly at the first delivery failure");
    __ESBMC_assert(module.m_attitude_pub.message.timestamp == 0 && module.m_attitude_pub.message.timestamp_sample == 0,
                   "Startup attitude has no claimed sample epoch");
    for (unsigned i = 0; i < 4; ++i)
    {
        __ESBMC_assert(std::isnan(module.m_attitude_pub.message.q[i]) &&
                           (!odometry || std::isnan(module.m_odometry_pub.message.q[i])),
                       "Startup attitude and odometry do not advertise an identity orientation");
    }
    __ESBMC_assert(!module.m_local_pub.message.xy_valid && !module.m_local_pub.message.z_valid &&
                       !module.m_local_pub.message.v_xy_valid && !module.m_local_pub.message.v_z_valid &&
                       !module.m_global_pub.message.lat_lon_valid && !module.m_global_pub.message.alt_valid &&
                       !module.m_bias_pub.message.accel_bias_valid && !module.m_bias_pub.message.gyro_bias_valid,
                   "Startup messages make no position, velocity or bias-valid claim");
}

extern "C" void verify_module_flags(Session session, std::uint64_t now)
{
    // HeightAiding owns this enum-domain invariant; arbitrary corrupted owners are outside its contract.
    __ESBMC_assume(session.height.selected == Source::none || session.height.selected == Source::barometer ||
                   session.height.selected == Source::gnss);
    FormalEskf module;
    module.m_session = session;
    auto const f = module.status_flags(now, session.validity);
    auto const & v = session.validity;
    __ESBMC_assert(f.timestamp == now && f.timestamp_sample == session.delayed_time,
                   "Status flags use delayed estimator time and an independent publication clock");
    __ESBMC_assert(f.cs_tilt_align == (v.healthy && session.tilt.ready) &&
                       f.cs_yaw_align == (v.healthy && session.heading_value) &&
                       f.cs_gravity_vector == (v.healthy && session.gravity_value.active) &&
                       f.cs_gnss_pos == (v.healthy && session.gnss.lifecycle.value.horizontal_position.active) &&
                       f.cs_gnss_vel == (v.healthy && session.gnss.lifecycle.value.velocity.active) &&
                       f.cs_mag == (v.healthy && session.magnetic.lifecycle.value.active) &&
                       f.cs_mag_hdg == v.magnetic_aiding &&
                       f.cs_mag_heading_consistent == (v.healthy && session.magnetic.heading.value.consistent) &&
                       f.cs_gps_hgt == v.gps_height && f.cs_baro_hgt == v.barometer &&
                       f.cs_gnd_effect == (v.healthy && session.ground.active),
                   "Every advertised aiding flag uses its reviewed owner and health gate");
    __ESBMC_assert(
        f.cs_in_air == (session.context.land.known && !session.context.land.landed) &&
            f.cs_vehicle_at_rest == (v.healthy && session.context.land.known && session.context.land.at_rest) &&
            f.cs_inertial_dead_reckoning == v.dead_reckoning &&
            f.fs_bad_acc_vertical == session.health.value.bad_vertical_acceleration &&
            f.fs_bad_acc_clipping == session.health.value.bad_clipping &&
            f.cs_baro_fault == session.height.barometer.fault,
        "Context and physical-fault flags retain their own producer meaning even during unavailable navigation");
    auto const & h = session.height.selected == Source::barometer ? session.height.barometer : session.height.gnss;
    __ESBMC_assert(
        f.reject_hor_pos == session.gnss.position_rejected && f.reject_hor_vel == session.gnss.velocity_rejected &&
            f.reject_ver_vel == session.gnss.velocity_rejected &&
            f.reject_ver_pos == (session.height.selected != Source::none && !h.fusion_reset &&
                                 h.fusion.decision == Decision::rejected) &&
            f.reject_yaw == (session.magnetic.lifecycle.value.last_reset_time_us < session.magnetic.sample_time_us &&
                             session.magnetic.observation.fusion.decision == Decision::rejected),
        "Rejection flags preserve source grouping and suppress reset-associated stale rejection");
}

extern "C" void verify_module_status(Session session, std::uint64_t now)
{
    // HeightAiding owns this enum-domain invariant; arbitrary corrupted owners are outside its contract.
    __ESBMC_assume(session.height.selected == Source::none || session.height.selected == Source::barometer ||
                   session.height.selected == Source::gnss);
    FormalEskf module;
    module.m_session = session;
    module.m_status_changes.control = nondet_time();
    module.m_status_changes.fault = unsigned(nondet_time());
    module.m_status_changes.innovation = std::uint16_t(nondet_time());
    module.m_status_changes.control_count = unsigned(nondet_time());
    module.m_status_changes.fault_count = unsigned(nondet_time());
    module.m_status_changes.innovation_count = unsigned(nondet_time());
    auto const before = module.m_status_changes;
    auto const f = module.status_flags(now, session.validity);
    auto const control = control_flags(f), fault = std::uint64_t(fault_flags(f)),
               innovation = std::uint64_t(innovation_flags(f));
    module.update_status_changes(now);
    __ESBMC_assert(module.m_status_changes.control == control && module.m_status_changes.fault == fault &&
                       module.m_status_changes.innovation == innovation &&
                       module.m_status_changes.control_count ==
                           before.control_count + unsigned(control != before.control) &&
                       module.m_status_changes.fault_count == before.fault_count + unsigned(fault != before.fault) &&
                       module.m_status_changes.innovation_count ==
                           before.innovation_count + unsigned(innovation != before.innovation),
                   "Status change counters increment once per changed packed state, including unsigned wrap");
    module.m_status_pub.delivered = nondet_bool();
    module.m_flags_pub.delivered = nondet_bool();
    module.m_bias_pub.delivered = nondet_bool();
    module.publish_status(now);
    auto const & status = module.m_status_pub.message;
    auto const & flags = module.m_flags_pub.message;
    auto const & quality = session.gnss.quality_result;
    auto const & failed = quality.failures;
    unsigned const gps_mask = unsigned(quality.invalid_fix) + 2U * unsigned(failed.satellites) +
                              4U * unsigned(failed.pdop) + 8U * unsigned(failed.horizontal_accuracy) +
                              16U * unsigned(failed.vertical_accuracy) + 32U * unsigned(failed.speed_accuracy) +
                              64U * unsigned(failed.horizontal_drift) + 128U * unsigned(failed.vertical_drift) +
                              256U * unsigned(failed.horizontal_speed) + 512U * unsigned(failed.vertical_speed) +
                              1024U * unsigned(failed.spoofed);
    __ESBMC_assert(module.m_status_pub.calls == 1 && module.m_flags_pub.calls == 1 &&
                       module.m_bias_pub.calls == unsigned(session.initialized_value) &&
                       module.m_publication_failures ==
                           unsigned(!module.m_status_pub.delivered) + unsigned(!module.m_flags_pub.delivered) +
                               unsigned(session.initialized_value && !module.m_bias_pub.delivered),
                   "Status and flags always publish; bias requires initialization; every failed delivery is recorded");
    __ESBMC_assert(
        status.timestamp == now && flags.timestamp == now && status.timestamp_sample == session.delayed_time &&
            flags.timestamp_sample == session.delayed_time &&
            (!session.initialized_value || (module.m_bias_pub.message.timestamp == now &&
                                            module.m_bias_pub.message.timestamp_sample == session.delayed_time)),
        "All estimator-status topics use delayed time, never current-output time");
    __ESBMC_assert(flags.control_status_changes == module.m_status_changes.control_count &&
                       flags.fault_status_changes == module.m_status_changes.fault_count &&
                       flags.innovation_fault_status_changes == module.m_status_changes.innovation_count &&
                       status.control_mode_flags == control && status.filter_fault_flags == fault &&
                       status.gps_check_fail_flags == gps_mask,
                   "Status publications preserve packed flags and change counters");
    __ESBMC_assert(status.reset_count_quat == session.report.attitude_count &&
                       status.reset_count_pos_ne == session.report.position_count &&
                       status.reset_count_vel_ne == session.report.velocity_count &&
                       status.reset_count_vel_d == session.report.vertical_velocity_count &&
                       status.reset_count_pod_d == session.report.height_count &&
                       status.accel_device_id == session.history.value.accelerometer_id &&
                       status.gyro_device_id == session.history.value.gyroscope_id &&
                       status.mag_device_id == session.magnetic.source.device_id &&
                       status.baro_device_id == session.height.barometer.device_id,
                   "Estimator status retains all reset counters and sensor identities");
    auto const & v = session.validity;
    auto const bits = status.solution_status_flags;
    __ESBMC_assert(bool(bits & 1) == v.capabilities.attitude.available &&
                       bool(bits & 2) == v.capabilities.horizontal_velocity.available &&
                       bool(bits & 4) == v.vertical_velocity &&
                       bool(bits & 8) == v.capabilities.horizontal_position.available &&
                       bool(bits & 16) == v.capabilities.global_position.available && bool(bits & 32) == v.height &&
                       bool(bits & 128) == flags.cs_vehicle_at_rest &&
                       bool(bits & 256) == (v.navigation && (flags.cs_gnss_pos || flags.cs_gnss_vel)) &&
                       bool(bits & 512) == (v.navigation && flags.cs_gnss_pos) &&
                       bool(bits & 2048) == (flags.fs_bad_acc_vertical || flags.fs_bad_acc_clipping),
                   "Solution-status bits retain independent capabilities and fault meaning");
    __ESBMC_assert(std::isnan(status.time_slip) && std::isnan(status.mag_strength_gs) &&
                       std::isnan(status.mag_strength_ref_gs) && std::isnan(status.mag_inclination_deg) &&
                       std::isnan(status.mag_inclination_ref_deg) && std::isnan(status.tas_test_ratio) &&
                       std::isnan(status.hagl_test_ratio) && std::isnan(status.beta_test_ratio),
                   "Absent diagnostic producers remain explicitly unavailable");
}

extern "C" void verify_module_bias(Session session, std::uint64_t now, bool healthy)
{
    FormalEskf module;
    module.m_session = session;
    module.publish_sensor_bias(now, healthy);
    auto const & wire = module.m_bias_pub.message;
    __ESBMC_assert(wire.timestamp == now && wire.timestamp_sample == session.delayed_time &&
                       wire.accel_device_id == session.history.value.accelerometer_id &&
                       wire.gyro_device_id == session.history.value.gyroscope_id &&
                       wire.accel_bias_stable == (healthy && session.learning.accelerometer_enabled &&
                                                  wire.accel_device_id != 0 && session.accelerometer.stable) &&
                       wire.gyro_bias_stable == (healthy && session.learning.gyroscope_enabled &&
                                                 wire.gyro_device_id != 0 && session.gyroscope.stable),
                   "Bias publication retains delayed epoch, physical identity and independent stability qualification");
    __ESBMC_assert(
        (!wire.accel_bias_valid || (healthy && session.learning.accelerometer_enabled && wire.accel_device_id != 0)) &&
            (!wire.gyro_bias_valid || (healthy && session.learning.gyroscope_enabled && wire.gyro_device_id != 0)),
        "Unhealthy, disabled or unidentified biases cannot be advertised as valid");
    for (unsigned i = 0; i < 3; ++i)
    {
        __ESBMC_assert(same(wire.accel_bias[i], float(session.nominal.b_a(i))) &&
                           same(wire.gyro_bias[i], float(session.nominal.b_g(i))) &&
                           same(wire.accel_bias_variance[i], float(session.diagonal.values[i + 9])) &&
                           same(wire.gyro_bias_variance[i], float(session.diagonal.values[i + 12])),
                       "Bias coefficients and covariance diagonals retain accelerometer/gyroscope row ownership");
    }
}

extern "C" void verify_module_flag_bits(estimator_status_flags_s flags)
{
    auto const control = control_flags(flags);
    auto const fault = fault_flags(flags);
    auto const innovation = innovation_flags(flags);
    __ESBMC_assert(
        bool(control & (1ULL << 0)) == flags.cs_tilt_align && bool(control & (1ULL << 1)) == flags.cs_yaw_align &&
            bool(control & (1ULL << 2)) == flags.cs_gnss_pos && bool(control & (1ULL << 4)) == flags.cs_mag_hdg &&
            bool(control & (1ULL << 7)) == flags.cs_in_air && bool(control & (1ULL << 9)) == flags.cs_baro_hgt &&
            bool(control & (1ULL << 11)) == flags.cs_gps_hgt &&
            bool(control & (1ULL << 16)) == flags.cs_mag_field_disturbed &&
            bool(control & (1ULL << 20)) == flags.cs_gnd_effect &&
            bool(control & (1ULL << 26)) == flags.cs_vehicle_at_rest &&
            bool(control & (1ULL << 29)) == flags.cs_inertial_dead_reckoning &&
            bool(control & (1ULL << 34)) == flags.cs_gravity_vector && bool(control & (1ULL << 35)) == flags.cs_mag &&
            bool(control & (1ULL << 37)) == flags.cs_mag_heading_consistent &&
            bool(control & (1ULL << 43)) == flags.cs_baro_fault && bool(control & (1ULL << 44)) == flags.cs_gnss_vel,
        "Control flags use the pinned consumer bit positions without truncating high bits");
    __ESBMC_assert(fault == (std::uint32_t(flags.fs_bad_acc_vertical) << 10) +
                                (std::uint32_t(flags.fs_bad_acc_clipping) << 11) &&
                       innovation == unsigned(flags.reject_hor_vel) + 2 * unsigned(flags.reject_ver_vel) +
                                         4 * unsigned(flags.reject_hor_pos) + 8 * unsigned(flags.reject_ver_pos) +
                                         128 * unsigned(flags.reject_yaw),
                   "Fault and innovation masks contain only the named consumer bits");
}
