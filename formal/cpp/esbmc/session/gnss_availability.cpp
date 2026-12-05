// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "support.hpp"

namespace gnss_availability_proof
{
using session_proof::Session;
using Decision = formal_eskf::runtime::GnssQualityDecision;
using Group = Session::gnss_lifecycle_type::GroupState;

bool recent(std::uint64_t now, std::uint64_t sample, std::uint64_t age)
{
    return sample != 0 && sample <= now && now - sample <= age;
}

bool available(Group const & group, std::uint64_t now, std::uint64_t age)
{
    // Freshness of the later successful fusion/reset is equivalent to the
    // newest nonfuture event being within the inclusive age budget. A future
    // event invalidates the group, even when the other event remains recent.
    return group.active && !group.recovery_required && group.last_fuse_time_us <= now &&
           group.last_reset_time_us <= now &&
           (recent(now, group.last_fuse_time_us, age) || recent(now, group.last_reset_time_us, age));
}

void check_quality(Session const & owner)
{
    auto const & gps = owner.m_gnss.input;
    auto const & controls = owner.m_gnss_fusion;
    bool const enabled = controls.horizontal_position || controls.height || controls.velocity;
    bool const expected = enabled && owner.m_gnss.metadata_valid && gps.sample.velocity_valid &&
                          recent(owner.m_time_us, gps.time_us, owner.m_settings.gnss.maximum_sample_age_us) &&
                          owner.m_gnss.quality_result.decision == Decision::accepted;
    __ESBMC_assert(owner.gps_good() == expected,
                   "GNSS availability requires enabled aiding, current valid metadata/velocity and accepted quality");
}

void check_group(Session const & owner, std::uint64_t age, bool velocity)
{
    auto const & group =
        velocity ? owner.m_gnss.lifecycle.m_state.velocity : owner.m_gnss.lifecycle.m_state.horizontal_position;
    bool const actual = velocity ? owner.gps_velocity_valid(age) : owner.gps_position_valid(age);
#if defined(FORMAL_ESKF_PROOF_GNSS_GROUP) && FORMAL_ESKF_PROOF_GNSS_GROUP > 0
    // On this complete order partition the named event is the latest one.
    // If an earlier nonfuture event is recent, this later event is also recent;
    // a future latest event invalidates the group regardless of the earlier one.
    // Thus the two-event oracle reduces exactly to the selected event here.
    auto const latest = FORMAL_ESKF_PROOF_GNSS_ORDER == 0 ? group.last_reset_time_us : group.last_fuse_time_us;
    bool const expected = group.active && !group.recovery_required && recent(owner.m_time_us, latest, age);
#else
    bool const expected = available(group, owner.m_time_us, age);
#endif
    __ESBMC_assert(actual == expected,
                   "GNSS group availability requires its own active recovered group and recent fusion/reset epoch");
}

void check(Session const & owner, std::uint64_t age)
{
    check_quality(owner);
    check_group(owner, age, false);
    check_group(owner, age, true);
}
} // namespace gnss_availability_proof

namespace gnss_availability_proof
{
void check_partition(Session const & owner, std::uint64_t maximum_age)
{
#if defined(FORMAL_ESKF_PROOF_GNSS_GROUP) && FORMAL_ESKF_PROOF_GNSS_GROUP == 0
    static_cast<void>(maximum_age);
    gnss_availability_proof::check_quality(owner);
#elif defined(FORMAL_ESKF_PROOF_GNSS_GROUP)
    static_assert(FORMAL_ESKF_PROOF_GNSS_GROUP == 1 || FORMAL_ESKF_PROOF_GNSS_GROUP == 2);
    static_assert(FORMAL_ESKF_PROOF_GNSS_ORDER == 0 || FORMAL_ESKF_PROOF_GNSS_ORDER == 1);
    constexpr bool velocity = FORMAL_ESKF_PROOF_GNSS_GROUP == 2;
    auto const & group =
        velocity ? owner.m_gnss.lifecycle.m_state.velocity : owner.m_gnss.lifecycle.m_state.horizontal_position;
    // Disjoint exhaustive timestamp-order partitions. No bounded age/time
    // premise and no successful-availability assumption is introduced.
    __ESBMC_assume((group.last_fuse_time_us <= group.last_reset_time_us) == (FORMAL_ESKF_PROOF_GNSS_ORDER == 0));
    gnss_availability_proof::check_group(owner, maximum_age, velocity);
#else
    gnss_availability_proof::check(owner, maximum_age);
#endif
}

} // namespace gnss_availability_proof

void verify_session_gnss_availability(session_proof::Session owner, std::uint64_t maximum_age)
{
    gnss_availability_proof::check_partition(owner, maximum_age);
}
