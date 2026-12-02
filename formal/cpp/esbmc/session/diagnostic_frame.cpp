// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_SETTINGS_ARRAY
#include "configuration_array.hpp"
#endif
#include "settings_frame.hpp"
#include "history_frame.hpp"
#include "diagnostic_snapshot.cpp"

namespace reporting_frame_proof
{
using session_proof::Session;

struct DrainScope : settings_owner_proof::AllOwners
{
    // The actual drain's complete mailbox effect is checked by consume().
    static constexpr bool innovations = false;
};

template <bool Drain> void apply(Session & owner, std::uint64_t now, snapshot_proof::Capabilities const & capabilities)
{
    if constexpr (Drain)
    {
        (void)owner.take_innovations();
    }
    else
    {
        snapshot_proof::prepare(owner, now, capabilities);
        (void)owner.diagnostics(now);
    }
}

template <bool Drain, unsigned Frame>
void check(Session & owner, std::uint64_t now, snapshot_proof::Capabilities const & capabilities)
{
    auto action = [&] { apply<Drain>(owner, now, capabilities); };
    if constexpr (Frame == 0)
    {
        session_configuration_proof::Snapshot before(owner);
        action();
        before.check_retained(owner);
        auto const & a = owner.m_configuration;
        auto const & b = before.configuration;
        __ESBMC_assert(a.id == b.id && a.revision == b.revision && a.controls_revision == b.controls_revision &&
                           a.controls_after_fusion_us == b.controls_after_fusion_us && a.rejections == b.rejections &&
                           a.error == b.error && a.ready == b.ready && a.frozen == b.frozen &&
                           owner.m_configured == before.configured && owner.m_gravity_enabled == before.gravity &&
                           session_configuration_proof::same_controls(owner.gnss_controls(), before.controls) &&
                           session_configuration_proof::same_magnetic(owner.m_magnetic_settings, before.magnetic) &&
                           session_configuration_proof::same_positions(owner.m_sensor_positions, before.positions),
                       "Diagnostic reads and innovation drains retain every configuration field");
    }
    else if constexpr (Frame < 5)
    {
        using namespace settings_owner_proof;
        using Snapshot =
            std::conditional_t<Frame == 1, NavigationSnapshot,
                               std::conditional_t<Frame == 2, InertialSnapshot,
                                                  std::conditional_t<Frame == 3, AidingSnapshot, DiagnosticsSnapshot>>>;
        using Scope = std::conditional_t<Drain, DrainScope, AllOwners>;
        Snapshot before, after;
        if constexpr (Frame == 3)
        {
            capture<true, Scope>(owner, before);
            action();
            capture<true, Scope>(owner, after);
        }
        else
        {
            capture<Scope>(owner, before);
            action();
            capture<Scope>(owner, after);
        }
        __ESBMC_assert(after.same(before), "Reporting preserves complete unrelated owners and all retained evidence");
    }
    else if constexpr (Frame == 5)
    {
        history_frame_proof::check_imu(owner, action);
    }
    else if constexpr (Frame == 6)
    {
        history_frame_proof::check_output(owner, action);
    }
    else
    {
        static_assert(Frame == 7);
        history_frame_proof::check_observations(owner, action);
    }
}
} // namespace reporting_frame_proof

void verify_session_reporting_frame(session_proof::Session owner, std::uint64_t now,
                                    snapshot_proof::Capabilities capabilities)
{
    reporting_frame_proof::check<FORMAL_ESKF_PROOF_REPORT_DRAIN, FORMAL_ESKF_PROOF_REPORT_FRAME>(owner, now,
                                                                                                 capabilities);
}
