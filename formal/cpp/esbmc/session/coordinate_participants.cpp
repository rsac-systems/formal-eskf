// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#include "frame_relation.hpp"

#ifndef FORMAL_ESKF_PROOF_COORDINATE_PARTICIPANT
#define FORMAL_ESKF_PROOF_COORDINATE_PARTICIPANT 0
#endif

#if FORMAL_ESKF_PROOF_COORDINATE_PARTICIPANT == 0
#define FORMAL_ESKF_PROOF_SESSION_TILT 1
#include "../tilt_alignment.cpp"

void check_coordinate_tilt(tilt_proof::Alignment & owner, tilt_proof::Quaternion q, tilt_proof::Matrix P,
                           tilt_proof::Matrix rotation, tilt_proof::Matrix middle, tilt_proof::Matrix world)
{
    using namespace tilt_proof;
    auto const before = owner;
    auto const original_q = q;
    auto const original_P = P;
    Calls::q = q;
    Calls::P = P;
    Calls::rotation = rotation;
    Calls::middle = middle;
    Calls::world = world;
    Calls::rotations = Calls::products = 0;
    bool const admitted = finite_matrix(q.coefficients()) && finite_matrix(P);
    Scalar const variance = world(0, 0) + world(1, 1);
    Status const expected = !admitted                                           ? Status::non_finite_input
                            : !finite_matrix(world) || !std::isfinite(variance) ? Status::non_finite_result
                            : world(0, 0) < 0 || world(1, 1) < 0                ? Status::domain_error
                                                                                : Status::success;

    auto const actual = owner.rebase(q, P);

    __ESBMC_assert(actual == expected && Calls::rotations == unsigned(admitted) &&
                       Calls::products == 2U * unsigned(admitted),
                   "Coordinate tilt uses the complete transformed covariance and preserves first failure");
    __ESBMC_assert(owner.aligned() == before.aligned(),
                   "Coordinate tilt neither acquires nor clears the alignment latch");
    __ESBMC_assert(same(owner.variance(), expected == Status::success ? variance : before.variance()),
                   "Coordinate tilt publishes variance only after successful complete preparation");
    __ESBMC_assert(same_matrix(q.coefficients(), original_q.coefficients()) && same_matrix(P, original_P),
                   "Coordinate tilt retains both borrowed numerical inputs");
}

void verify_coordinate_tilt(tilt_proof::Alignment owner, tilt_proof::Quaternion q, tilt_proof::Matrix P,
                            tilt_proof::Matrix rotation, tilt_proof::Matrix middle, tilt_proof::Matrix world)
{
    check_coordinate_tilt(owner, q, P, rotation, middle, world);
}
#else
static_assert(FORMAL_ESKF_PROOF_COORDINATE_PARTICIPANT == 1);

namespace coordinate_heading_proof
{
using namespace session_proof;
using Heading = formal_eskf::runtime::MagneticHeading<Backend>;
using Quaternion = Session::quaternion_type;
using Vector = Session::vector3_type;
Heading const * owner;
Quaternion const * requested;
Vector original_force, transformed;
unsigned rotations;

bool all_finite(Vector const & vector)
{
    return std::isfinite(vector(0)) && std::isfinite(vector(1)) && std::isfinite(vector(2));
}

bool same_heading(Heading const & a, Heading const & b)
{
    auto const & x = a.state();
    auto const & y = b.state();
    return frame_relation::same_matrix(a.m_acceleration, b.m_acceleration) &&
           frame_relation::same(x.innovation, y.innovation) &&
           frame_relation::same(x.filtered_innovation, y.filtered_innovation) &&
           frame_relation::same(x.horizontal_acceleration, y.horizontal_acceleration) &&
           x.innovation_valid == y.innovation_valid && x.observable == y.observable && x.consistent == y.consistent &&
           a.m_heading_seed_pending == b.m_heading_seed_pending;
}
} // namespace coordinate_heading_proof

namespace formal_eskf::so3
{
template <>
coordinate_heading_proof::Vector rotate<session_proof::Backend>(UnitQuaternion<session_proof::Backend> const & q,
                                                                coordinate_heading_proof::Vector const & force)
{
    using namespace coordinate_heading_proof;
    __ESBMC_assert(rotations++ == 0 && &q == requested && &force == &owner->m_acceleration &&
                       frame_relation::same_matrix(force, original_force) && startup_proof::Math::sqrt.calls == 0,
                   "Coordinate heading rotates the retained force once before evaluating its horizontal norm");
    return transformed;
}
} // namespace formal_eskf::so3

void check_coordinate_heading(coordinate_heading_proof::Heading & value, coordinate_heading_proof::Quaternion q,
                              coordinate_heading_proof::Vector rotated, double root)
{
    using namespace coordinate_heading_proof;
    auto const before = value;
    auto const original_q = q;
    owner = &value;
    requested = &q;
    original_force = before.m_acceleration;
    transformed = rotated;
    rotations = 0;
    startup_proof::Math::sqrt = {root, 0., 0., 0., 0};
    bool admitted = true;
    for (unsigned i = 0; i < 4; ++i)
    {
        admitted &= std::isfinite(q.coefficients()(i));
    }
    double const squared = (0. + rotated(0) * rotated(0)) + rotated(1) * rotated(1);
    bool const valid_result = all_finite(rotated) && std::isfinite(squared);
    bool const root_called = admitted && valid_result && !(squared < 0.);
    Status const expected_status = !admitted              ? Status::non_finite_input
                                   : !valid_result        ? Status::non_finite_result
                                   : squared < 0.         ? Status::domain_error
                                   : !std::isfinite(root) ? Status::non_finite_result
                                                          : Status::success;
    auto expected = before;
    if (expected_status == Status::success)
    {
        expected.m_acceleration = rotated;
        expected.m_state.horizontal_acceleration = root;
        expected.m_state.observable = expected.m_state.innovation_valid = false;
        expected.m_state.innovation = expected.m_state.filtered_innovation = 0.;
        expected.m_heading_seed_pending = true;
    }

    auto const actual = value.rebase(q);

    __ESBMC_assert(actual == expected_status && rotations == unsigned(admitted) &&
                       startup_proof::Math::sqrt.calls == unsigned(root_called),
                   "Coordinate heading preserves input, transformed-force and scalar-result failure precedence");
    __ESBMC_assert(!root_called || frame_relation::same(startup_proof::Math::sqrt.argument0, squared),
                   "Coordinate heading norm uses only transformed North and East in the original IEEE order");
    __ESBMC_assert(
        same_heading(value, expected),
        "Coordinate heading stages retained force and invalidates angular history without declaring recovery");
    __ESBMC_assert(value.state().consistent == before.state().consistent,
                   "Coordinate heading never changes the retained real consistency qualification");
    __ESBMC_assert(frame_relation::same_matrix(q.coefficients(), original_q.coefficients()),
                   "Coordinate heading preserves its borrowed frame rotation");
}

void verify_coordinate_heading(coordinate_heading_proof::Heading value, coordinate_heading_proof::Quaternion q,
                               coordinate_heading_proof::Vector rotated, double root)
{
    check_coordinate_heading(value, q, rotated, root);
}
#endif

#if !FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
