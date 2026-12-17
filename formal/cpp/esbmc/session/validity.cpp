// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

namespace validity_proof
{
using namespace session_proof;
using Capabilities = formal_eskf::runtime::InsCapabilities;
using Frame = Session::FrameAdmission;

struct Responses
{
    Capabilities support;
    Frame delayed, current;
};

Session const * owner;
Responses const * replies;
std::uint64_t requested;
unsigned frames, queries;

bool same_fact(Capabilities::Capability const & a, Capabilities::Capability const & b)
{
    return a.available == b.available && a.aided == b.aided && a.aiding_time_us == b.aiding_time_us &&
           a.reasons == b.reasons;
}

bool complete(Capabilities const & a, Capabilities const & b)
{
    return a.session_epoch_us == b.session_epoch_us && a.frame_epoch == b.frame_epoch &&
           a.output_time_us == b.output_time_us && a.covariance_time_us == b.covariance_time_us &&
           a.gnss_generation == b.gnss_generation && a.magnetic_generation == b.magnetic_generation &&
           a.barometer_generation == b.barometer_generation && a.seeded == b.seeded &&
           a.tilt_aligned == b.tilt_aligned && a.history_ready == b.history_ready &&
           a.geographic_attached == b.geographic_attached && a.heading_reference == b.heading_reference &&
           same_fact(a.attitude, b.attitude) && same_fact(a.heading, b.heading) &&
           same_fact(a.horizontal_position, b.horizontal_position) &&
           same_fact(a.horizontal_velocity, b.horizontal_velocity) &&
           same_fact(a.vertical_position, b.vertical_position) && same_fact(a.vertical_velocity, b.vertical_velocity) &&
           same_fact(a.global_position, b.global_position) && same_fact(a.msl_altitude, b.msl_altitude);
}

template <typename Group> bool live(Group const & group, std::uint64_t horizon, std::uint64_t age)
{
    auto const last =
        group.last_reset_time_us > group.last_fuse_time_us ? group.last_reset_time_us : group.last_fuse_time_us;
    auto const oldest = horizon > age ? horizon - age : 0;
    return group.active && !group.recovery_required && last != 0 && last >= oldest && last <= horizon;
}
} // namespace validity_proof

namespace formal_eskf::runtime
{
template <> InsCapabilities session_proof::Session::capabilities(std::uint64_t now) const
{
    using namespace validity_proof;
    __ESBMC_assert(this == owner && now == requested && !queries && !frames,
                   "Sample capabilities once at the request epoch");
    ++queries;
    return replies->support;
}

template <>
session_proof::Session::FrameAdmission session_proof::Session::frame_admission(vector3_type const & position,
                                                                               vector3_type const & velocity,
                                                                               std::uint64_t time) const
{
    using namespace validity_proof;
    auto const & output = m_output.m_current;
    bool const delayed = frames == 0;
    __ESBMC_assert(this == owner && frames < 2 && queries == 1 && time == output.time_us &&
                       &position == (delayed ? &m_state.p_n : &output.p_n) &&
                       &velocity == (delayed ? &m_state.v_n : &output.v_n),
                   "Check delayed and current state at the same fast output epoch");
    ++frames;
    return delayed ? replies->delayed : replies->current;
}
} // namespace formal_eskf::runtime

namespace validity_proof
{
void check(Session const & session, std::uint64_t now, Responses const & response)
{
    owner = &session;
    replies = &response;
    requested = now;
    queries = frames = 0;
    auto const & output = session.m_output;
    auto const & settings = session.m_settings.output;
    auto const time = output.m_current.time_us;
    bool const fresh = time <= now && (now < settings.maximum_age_us || time > now - settings.maximum_age_us);
    bool const healthy = session.m_initialized && !session.m_fault && output.m_tracking &&
                         output.m_fault == Session::output_predictor_type::Fault::none && fresh;
    bool const navigation = healthy && response.delayed.within_domain && response.current.within_domain &&
                            response.delayed.within_frame && response.current.within_frame;
    auto const & support = response.support;
    auto const & obs = session.m_observations;
    auto const & gps = obs.m_gnss_time;
    auto const & mag = obs.m_magnetic_time;
    auto const & baro = obs.m_barometer_time;
    bool const current =
        (gps.source.device_id || gps.source.logical_stream_id) && gps.generation == session.m_gnss.generation;
    bool const position = navigation && current && support.horizontal_position.available;
    bool const velocity = healthy && current && support.horizontal_velocity.available;
    auto const & heights = session.m_height_aiding.m_sessions;
    bool const gps_height = healthy && current && heights[1].generation == gps.generation && heights[1].active;
    bool const barometer =
        healthy && baro.source.device_id && baro.generation == heights[0].generation && heights[0].active;
    auto const & compass = session.m_magnetic;
    bool const magnetic = mag.source.device_id && mag.generation == compass.generation;
    bool const aiding = magnetic && healthy && compass.lifecycle.m_state.active && session.m_heading_aligned &&
                        compass.observation.field.accepted &&
                        (!compass.horizontal_aiding || compass.heading.m_state.consistent);
    auto const & life = session.m_gnss.lifecycle.m_state;
    bool const recent = live(life.horizontal_position, session.m_time_us, settings.dead_reckoning_age_us) ||
                        live(life.velocity, session.m_time_us, settings.dead_reckoning_age_us);
    auto const actual = session.output_validity(now);
    __ESBMC_assert(queries == 1 && complete(actual.capabilities, support),
                   "Keep every capability, reason, epoch and generation");
    __ESBMC_assert(actual.healthy == healthy && actual.navigation == navigation && frames == (healthy ? 2U : 0U),
                   "Faults and the strict fast age window guard both frame checks");
    __ESBMC_assert(actual.gps_position == position && actual.gps_velocity == velocity &&
                       actual.gps == (position || velocity) &&
                       actual.dead_reckoning == (!(position || velocity) || !recent),
                   "Velocity may survive lost navigation axes; dead reckoning also needs recent real aid");
    __ESBMC_assert(actual.magnetic == (magnetic && support.heading.available) && actual.magnetic_aiding == aiding,
                   "Distinguish current heading support from active compass aiding");
    __ESBMC_assert(actual.gps_height == gps_height && actual.barometer == barometer &&
                       actual.height == support.vertical_position.available &&
                       actual.vertical_velocity == support.vertical_velocity.available,
                   "Source-specific height flags require matching generations independently of vertical capabilities");
    owner = nullptr;
    replies = nullptr;
}
} // namespace validity_proof

void verify_session_output_validity(session_proof::Session session, std::uint64_t now,
                                    validity_proof::Responses response)
{
    validity_proof::check(session, now, response);
}
