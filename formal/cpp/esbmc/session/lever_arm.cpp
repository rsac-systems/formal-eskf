// SPDX-License-Identifier: BSD-3-Clause

#include "geographic_frame.hpp"

namespace lever_proof
{
using namespace session_proof;
using Vector = Session::vector3_type;

// The scalar oracle uses the stored scalar-first coefficients. Include
// the initial +0 accumulator of the fixed-array backend in each row.
void check(State const & state, double x, double y, double z, Vector const & measured)
{
    auto const & q = state.q_nb.coefficients();
    double const w = q(0), i = q(1), j = q(2), k = q(3);
    double const north =
        0. + (w * w + i * i - j * j - k * k) * x + (2. * (i * j - w * k)) * y + (2. * (i * k + w * j)) * z;
    double const east =
        0. + (2. * (i * j + w * k)) * x + (w * w - i * i + j * j - k * k) * y + (2. * (j * k - w * i)) * z;
    double const down =
        0. + (2. * (i * k - w * j)) * x + (2. * (j * k + w * i)) * y + (w * w - i * i - j * j + k * k) * z;
    __ESBMC_assert(geographic_frame_proof::same(measured(0), north) &&
                       geographic_frame_proof::same(measured(1), east) &&
                       geographic_frame_proof::same(measured(2), down),
                   "Rotate the antenna displacement or right-handed rotational velocity from body to working axes");
}
} // namespace lever_proof

void verify_session_position_arm(session_proof::Session session)
{
    auto const & sensors = session.m_sensor_positions;
    auto const & antenna = sensors.gnss_b;
    auto const & origin = sensors.imu_b;
    lever_proof::check(session.m_state, antenna(0) - origin(0), antenna(1) - origin(1), antenna(2) - origin(2),
                       session.gnss_position_offset());
}

void verify_session_velocity_arm(session_proof::Session session, session_proof::Session::imu_type imu)
{
    auto const & sensors = session.m_sensor_positions;
    auto const & bias = session.m_state.b_g;
    auto const & rate = imu.angular_rate_b;
    double const p = rate(0) - bias(0), q = rate(1) - bias(1), r = rate(2) - bias(2);
    double const x = sensors.gnss_b(0) - sensors.imu_b(0);
    double const y = sensors.gnss_b(1) - sensors.imu_b(1);
    double const z = sensors.gnss_b(2) - sensors.imu_b(2);
    lever_proof::check(session.m_state, q * z - r * y, r * x - p * z, p * y - q * x, session.gnss_velocity_offset(imu));
}
