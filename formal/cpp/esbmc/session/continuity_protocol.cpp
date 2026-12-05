// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#include "frame_relation.hpp"

namespace continuity_protocol_proof
{
using namespace session_proof;
using Vector = Session::vector3_type;
using Matrix = Session::matrix3_type;
using Continuity = Session::continuity_type;
using Capabilities = formal_eskf::runtime::InsCapabilities;
using Transform = formal_eskf::geodesy::NedTransform<Backend>;

struct Results
{
    Matrix basis;
    Capabilities support;
    Transform gnss;
    Status gnss_status, translation_status, heading_status;
    Covariance translation_covariance, heading_covariance;
    Continuity translation_owner{{}}, heading_owner{{}};
    bool limited_result;
};

Session * owner;
Results const * replies;
State prior;
Covariance covariance_before;
Continuity after_begin{{}};
Vector local_velocity, bounded_velocity;
std::array<bool, 3> limited;
std::array<bool, 6> unavailable;
unsigned bases, capability_calls, frames, translations, headings, limits;

void retained_main()
{
    __ESBMC_assert(frame_relation::same_state(owner->m_state, prior),
                   "Continuity policy leaves nominal state untouched before terminal velocity limiting");
}

// The observation-direction rule is a scalar dot product. It does not invoke
// the production matrix product, transpose, lambda, or regularization owner.
bool overlaps(Matrix const & observation, unsigned first, unsigned count, unsigned axis)
{
    for (unsigned row = first; row < first + count; ++row)
    {
        double dot = 0.;
        for (unsigned component = 0; component < 3; ++component)
        {
            dot += observation(row, component) * replies->basis(axis, component);
        }
        if (std::abs(dot) > Continuity::Subspace::resolution)
        {
            return true;
        }
    }
    return false;
}
} // namespace continuity_protocol_proof

namespace formal_eskf::runtime
{
template <> session_proof::Session::matrix3_type session_proof::Session::continuity_basis() const
{
    using namespace continuity_protocol_proof;
    __ESBMC_assert(this == owner && bases++ == 0 && capability_calls == 0 && frames == 0 && translations == 0 &&
                       headings == 0 && limits == 0 && frame_relation::same_continuity(m_continuity, after_begin),
                   "Continuity policy selects its basis once after admitting the horizon");
    retained_main();
    return replies->basis;
}

template <> InsCapabilities session_proof::Session::capabilities(std::uint64_t now) const
{
    using namespace continuity_protocol_proof;
    __ESBMC_assert(this == owner && bases == 1 && capability_calls++ == 0 && frames == 0 && translations == 0 &&
                       headings == 0 && limits == 0 && now == m_output.current().time_us,
                   "Continuity policy queries capability_calls at the current output epoch after selecting the basis");
    retained_main();
    return replies->support;
}

template <> Status session_proof::Session::gnss_frame(geodesy::NedTransform<backend_type> & frame) const
{
    using namespace continuity_protocol_proof;
    __ESBMC_assert(this == owner && bases == 1 && capability_calls == 1 && frames++ == 0 && translations == 0 &&
                       headings == 0 && limits == 0 &&
                       (replies->support.horizontal_position.aided || replies->support.horizontal_velocity.aided),
                   "Continuity policy requests real GNSS geometry only when a horizontal group is aided");
    retained_main();
    frame = replies->gnss;
    return replies->gnss_status;
}

template <>
Status continuity_protocol_proof::Continuity::translation(covariance_type & covariance, matrix_type const & basis,
                                                          std::array<bool, 6> const & mask)
{
    using namespace continuity_protocol_proof;
    __ESBMC_assert(this == &owner->m_continuity && &covariance == &owner->m_covariance && bases == 1 &&
                       capability_calls == 1 && translations++ == 0 && headings == 0 && limits == 0 &&
                       frame_relation::same_continuity(*this, after_begin) &&
                       frame_relation::same_matrix(covariance, covariance_before) &&
                       frame_relation::same_matrix(basis, replies->basis),
                   "Continuity translation receives the complete unchanged owner, covariance and selected basis");
    // The six independent clauses retain the full mask contract. Keeping each
    // property separate avoids combining unrelated floating-point comparisons
    // into a single solver query; no clause or input is assumed away.
    for (unsigned axis = 0; axis < 6; ++axis)
    {
        __ESBMC_assert(mask[axis] == unavailable[axis],
                       "Continuity translation excludes every direction overlapping a current real observation");
    }
    retained_main();
    // A failed sweep may retain earlier successful axes. The parent must not
    // replace those permitted partial commits with transaction-wide rollback.
    covariance = replies->translation_covariance;
    *this = replies->translation_owner;
    return replies->translation_status;
}

template <>
Status continuity_protocol_proof::Continuity::heading(covariance_type & covariance,
                                                      so3::UnitQuaternion<session_proof::Backend> const & attitude,
                                                      bool aligned, bool available, bool aiding,
                                                      std::uint64_t real_time)
{
    using namespace continuity_protocol_proof;
    auto const & lifecycle = owner->m_magnetic.lifecycle.state();
    using Action = Session::magnetic_lifecycle_type::Action;
    bool const eligible = owner->m_pending_magnetic.usable && owner->m_pending_conditions.enabled &&
                          owner->m_magnetic.observation.field.accepted &&
                          (lifecycle.action == Action::fuse || lifecycle.action == Action::reset);
    auto const latest = lifecycle.last_fuse_time_us > lifecycle.last_reset_time_us ? lifecycle.last_fuse_time_us
                                                                                   : lifecycle.last_reset_time_us;
    __ESBMC_assert(
        this == &owner->m_continuity && &covariance == &owner->m_covariance && &attitude == &owner->m_state.q_nb &&
            translations == 1 && headings++ == 0 && limits == 0 && replies->translation_status == Status::success &&
            frame_relation::same_matrix(covariance, replies->translation_covariance) &&
            frame_relation::same_continuity(*this, replies->translation_owner) &&
            aligned == owner->m_tilt_alignment.aligned() && available == replies->support.heading.available &&
            aiding == eligible && real_time == latest,
        "Continuity heading follows translation using actual tilt, current eligibility and real progress clocks");
    retained_main();
    covariance = replies->heading_covariance;
    *this = replies->heading_owner;
    return replies->heading_status;
}

template <>
bool session_proof::Session::limit_velocity(matrix3_type const & basis, vector3_type const & velocity,
                                            std::array<bool, 3> const & axes)
{
    using namespace continuity_protocol_proof;
    Vector expected;
    for (unsigned row = 0; row < 3; ++row)
    {
        double value = 0.;
        for (unsigned column = 0; column < 3; ++column)
        {
            value += replies->basis(column, row) * bounded_velocity(column);
        }
        expected(row) = value;
    }
    __ESBMC_assert(this == owner && translations == 1 && headings == 1 && limits++ == 0 &&
                       replies->translation_status == Status::success && replies->heading_status == Status::success &&
                       frame_relation::same_matrix(m_covariance, replies->heading_covariance) &&
                       frame_relation::same_continuity(m_continuity, replies->heading_owner) &&
                       frame_relation::same_matrix(basis, replies->basis) &&
                       frame_relation::same_matrix(velocity, expected) && axes[0] == limited[0] &&
                       axes[1] == limited[1] && axes[2] == limited[2] && (limited[0] || limited[1] || limited[2]),
                   "Continuity reaches terminal velocity limiting only after both covariance stages with the exact "
                   "basis and mask");
    retained_main();
    // The claim ends at this terminal entry. Its owner/history publication is
    // proved by verify_session_limit_velocity, not by an unchanged mock state.
    return replies->limited_result;
}
} // namespace formal_eskf::runtime

void check_session_continuity(session_proof::Session & session, continuity_protocol_proof::Results results)
{
    using namespace continuity_protocol_proof;
    owner = &session;
    replies = &results;
    prior = session.m_state;
    covariance_before = session.m_covariance;
    after_begin = session.m_continuity;
    auto const before_continuity = session.m_continuity;
    auto const time = session.m_time_us;
    auto const covariance_time = session.m_covariance_time_us;
    auto const fault = session.m_fault;
    auto const faults = session.m_fault_count;
    auto const errors = session.m_statistics.errors;
    auto const failure = session.m_failure_status;
    auto const failure_operation = session.m_failure_operation;
    auto const operation = session.m_operation;
    bool const admitted = after_begin.state().epoch_us != 0 && time > after_begin.state().epoch_us;
    if (admitted)
    {
        after_begin.m_state.epoch_us = time;
    }
    double const bound = session.m_continuity.parameters().velocity_limit;
    // std::clamp requires an ordered lower/upper pair. The initialized owner
    // validates this finite positive bound; no success of later work is assumed.
    __ESBMC_assume(!admitted || (std::isfinite(bound) && bound > 0.));
    bases = capability_calls = frames = translations = headings = limits = 0;
    bool finite = true;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        double value = 0.;
        for (unsigned component = 0; component < 3; ++component)
        {
            value += results.basis(axis, component) * prior.v_n(component);
        }
        local_velocity(axis) = value;
        bounded_velocity(axis) = value < -bound ? -bound : value > bound ? bound : value;
        limited[axis] = bounded_velocity(axis) != value;
        finite &= std::isfinite(value);
    }
    auto const & support = results.support;
    bool const horizontal = support.horizontal_position.aided || support.horizontal_velocity.aided;
    bool const zupt = session.m_zero_velocity.state().fused && session.m_zero_velocity.state().sample.time_us == time;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        unavailable[axis] =
            !(axis == 2 ? support.vertical_position.available : support.horizontal_position.available) || limited[axis];
        unavailable[3 + axis] =
            !(axis == 2 ? support.vertical_velocity.available : support.horizontal_velocity.available) || limited[axis];
        if (horizontal && results.gnss_status != Status::success)
        {
            unavailable[axis] = unavailable[3 + axis] = false;
        }
        else
        {
            if (support.horizontal_position.aided && overlaps(results.gnss.rotation, 0, 2, axis))
            {
                unavailable[axis] = false;
            }
            if (support.horizontal_velocity.aided && overlaps(results.gnss.rotation, 0, 3, axis))
            {
                unavailable[3 + axis] = false;
            }
        }
        if (support.vertical_position.aided && overlaps(results.basis, 2, 1, axis))
        {
            unavailable[axis] = false;
        }
        if (zupt && overlaps(Matrix::identity(), 0, 3, axis))
        {
            unavailable[3 + axis] = false;
        }
    }
    bool const translation = admitted && finite;
    bool const heading = translation && results.translation_status == Status::success;
    bool const terminal =
        heading && results.heading_status == Status::success && (limited[0] || limited[1] || limited[2]);
    Status const status = !admitted                                       ? Status::out_of_range
                          : !finite                                       ? Status::non_finite_result
                          : results.translation_status != Status::success ? results.translation_status
                                                                          : results.heading_status;
    bool const expected = status == Status::success && (!terminal || results.limited_result);

    bool const actual = session.maintain_continuity();

    __ESBMC_assert(
        actual == expected && bases == unsigned(admitted) && capability_calls == unsigned(admitted) &&
            frames == unsigned(translation && horizontal) && translations == unsigned(translation) &&
            headings == unsigned(heading) && limits == unsigned(terminal),
        "Continuity policy preserves first-failure routing and limits velocity only as its terminal operation");
    if (!terminal)
    {
        // Select scalar truth values, not references to distinct covariance or
        // owner objects. All candidate coefficients and failure paths remain
        // quantified; avoiding conditional object identity reduces duplicated
        // pointer-safety queries in this passive post-state oracle.
        bool const same_covariance =
            heading       ? frame_relation::same_matrix(session.m_covariance, results.heading_covariance)
            : translation ? frame_relation::same_matrix(session.m_covariance, results.translation_covariance)
                          : frame_relation::same_matrix(session.m_covariance, covariance_before);
        bool const same_owner = heading ? frame_relation::same_continuity(session.m_continuity, results.heading_owner)
                                : translation
                                    ? frame_relation::same_continuity(session.m_continuity, results.translation_owner)
                                : admitted ? frame_relation::same_continuity(session.m_continuity, after_begin)
                                           : frame_relation::same_continuity(session.m_continuity, before_continuity);
        bool const failed = status != Status::success;
        __ESBMC_assert(
            frame_relation::same_state(session.m_state, prior) && same_covariance && same_owner &&
                session.m_time_us == time && session.m_covariance_time_us == covariance_time &&
                session.m_operation == operation,
            "Continuity policy retains all permitted earlier child commits without changing main estimates or clocks");
        __ESBMC_assert(session.m_fault == (fault || failed) &&
                           session.m_fault_count == faults + unsigned(!fault && failed) &&
                           session.m_statistics.errors == errors + unsigned(!fault && failed) &&
                           session.m_failure_status == (!fault && failed ? status : failure) &&
                           session.m_failure_operation == (!fault && failed ? operation : failure_operation),
                       "Continuity policy counts and records only the first new failure");
    }
}

void verify_session_continuity(session_proof::Session session, continuity_protocol_proof::Results results)
{
    check_session_continuity(session, results);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
