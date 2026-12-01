// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "height_frame.hpp"

namespace navigation_proof
{
using namespace session_proof;
using Frame = formal_eskf::runtime::NavigationFrame<Backend>;
using Ned = Frame::frame_type;
using Position = formal_eskf::geodesy::GeodeticPosition;

Status origin_status, height_status;
Ned produced_origin;
Session::InitialNavigation navigation;
Frame previous_frame;
Session::NavigationOrigin previous_origin;
Session::height_datum_type previous_datum;
Session::OriginControl previous_control;
Height previous_height{Height::Parameters{}}, produced_height{Height::Parameters{}};
bool previous_msl;
std::uint64_t previous_velocity_epoch;
unsigned origins, heights;
constexpr unsigned frame_coefficients = 317;
bool expected_origin_call, expected_height_call;

unsigned same(Scalar a, Scalar b)
{
    // Branch-free form of the qualified IEEE frame relation. Short-circuit
    // expansion across nested frame snapshots needlessly multiplies symbolic paths.
    // Unsigned 0/1 values make the intentional bitwise conjunction explicit.
    return (__builtin_bit_cast(std::uint64_t, a) == __builtin_bit_cast(std::uint64_t, b)) |
           (static_cast<unsigned>(std::isnan(a)) & static_cast<unsigned>(std::isnan(b)));
}

unsigned same_position(Position const & a, Position const & b)
{
    return same(a.latitude_deg, b.latitude_deg) & same(a.longitude_deg, b.longitude_deg) &
           same(a.height_ellipsoid_m, b.height_ellipsoid_m);
}

unsigned same_ned(Ned const & a, Ned const & b)
{
    unsigned equal = (a.m_initialized == b.m_initialized);
    for (unsigned row = 0; row < 3; ++row)
    {
        equal &= same(a.m_origin_e(row), b.m_origin_e(row));
        for (unsigned column = 0; column < 3; ++column)
        {
            equal &= same(a.m_C_ne(row, column), b.m_C_ne(row, column));
        }
    }
    return equal;
}

template <typename Matrix> unsigned same_matrix(Matrix const & a, Matrix const & b)
{
    unsigned equal = 1;
    for (unsigned row = 0; row < Matrix::row_count; ++row)
    {
        for (unsigned column = 0; column < Matrix::column_count; ++column)
        {
            equal &= same(a(row, column), b(row, column));
        }
    }
    return equal;
}

template <typename Matrix> void append(Matrix const & matrix, Scalar *& next)
{
    covariance_oracle::flatten_cells(covariance_oracle::cells(matrix), next);
}

void append_ned(Ned const & frame, Scalar *& next)
{
    append(frame.m_origin_e, next);
    append(frame.m_C_ne, next);
}

void append_transform(Frame::transform_type const & transform, Scalar *& next)
{
    append(transform.rotation, next);
    append(transform.translation, next);
}

void frame_values(Frame const & frame, Scalar (&values)[frame_coefficients])
{
    auto * next = values;
    append_ned(frame.m_working, next);
    append_ned(frame.m_reference, next);
    append_transform(frame.m_to_reference, next);
    append_transform(frame.m_next_reference, next);
    auto const & candidate = frame.m_candidate;
    append_ned(candidate.frame, next);
    append_transform(candidate.transform, next);
    append(candidate.rotation.coefficients(), next);
    append(candidate.state.q_nb.coefficients(), next);
    append(candidate.state.p_n, next);
    append(candidate.state.v_n, next);
    append(candidate.state.b_a, next);
    append(candidate.state.b_g, next);
    append(candidate.covariance, next);
    __ESBMC_assert(next == values + frame_coefficients, "Frame projection accounts for every real-valued field");
}

unsigned same_frame(Frame const & a, Frame const & b)
{
    Scalar first[frame_coefficients], second[frame_coefficients];
    frame_values(a, first);
    frame_values(b, second);
    // Check every coefficient, including inactive rebase scratch. Concrete
    // oracle indices avoid a large symbolic array-selection expression.
    unsigned equal = 1;
    for (unsigned cell = 0; cell < frame_coefficients; ++cell)
    {
        equal &= same(first[cell], second[cell]);
    }
    return equal & (a.m_working.m_initialized == b.m_working.m_initialized) &
           (a.m_reference.m_initialized == b.m_reference.m_initialized) &
           (a.m_candidate.frame.m_initialized == b.m_candidate.frame.m_initialized) &
           (a.m_generation == b.m_generation) & (a.m_prepared == b.m_prepared);
}

void append_identity_transform(Scalar *& next)
{
    for (unsigned row = 0; row < 3; ++row)
    {
        for (unsigned column = 0; column < 3; ++column)
        {
            *next++ = row == column ? 1. : 0.;
        }
    }
    next += 3; // Translation is already zero in the expected array.
}

unsigned fresh_frame(Frame const & frame)
{
    Scalar actual[frame_coefficients], expected[frame_coefficients]{};
    frame_values(frame, actual);
    auto * next = expected;
    append_ned(produced_origin, next);
    append_ned(produced_origin, next);
    append_identity_transform(next); // Working-to-reference map.
    append_identity_transform(next); // Inactive next-reference scratch.
    next += 3 + 3 * 3;               // Inactive candidate origin/basis.
    append_identity_transform(next);
    *next = 1.;
    next += 4; // Candidate rotation is the identity quaternion.
    *next = 1.;
    next += 4 + 4 * 3; // Identity attitude and zero position/velocity/biases.
    next += 15 * 15;   // Zero candidate covariance.
    __ESBMC_assert(next == expected + frame_coefficients,
                   "Fresh-frame oracle accounts for every real-valued field independently of production defaults");

    unsigned equal = 1;
    for (unsigned cell = 0; cell < frame_coefficients; ++cell)
    {
        equal &= same(actual[cell], expected[cell]);
    }
    return equal & (frame.m_working.m_initialized == produced_origin.m_initialized) &
           (frame.m_reference.m_initialized == produced_origin.m_initialized) & !frame.m_candidate.frame.m_initialized &
           (frame.m_generation == 0) & !frame.m_prepared;
}

unsigned same_projection(Session::projection_type const & a, Session::projection_type const & b)
{
    return same(a.m_radius, b.m_radius) & same(a.m_latitude, b.m_latitude) & same(a.m_longitude, b.m_longitude) &
           same(a.m_sin_latitude, b.m_sin_latitude) & same(a.m_cos_latitude, b.m_cos_latitude) &
           (a.m_time_us == b.m_time_us) & (a.m_initialized == b.m_initialized);
}

unsigned same_origin(Session::NavigationOrigin const & a, Session::NavigationOrigin const & b)
{
    return same_projection(a.projection, b.projection) & (a.time_us == b.time_us) &
           same(a.altitude_msl_m, b.altitude_msl_m) & same(a.height_ellipsoid_m, b.height_ellipsoid_m);
}

void retained(Session const & owner)
{
    __ESBMC_assert(
        same_frame(owner.m_navigation_frame, previous_frame) & same_origin(owner.m_origin, previous_origin) &
            same(owner.m_height_datum.m_separation, previous_datum.m_separation) &
            (owner.m_height_datum.m_time_us == previous_datum.m_time_us) &
            same_ned(owner.m_origin_control.datum_frame, previous_control.datum_frame) &
            same(owner.m_origin_control.relative_height_ellipsoid_m, previous_control.relative_height_ellipsoid_m) &
            (owner.m_msl_initialized == previous_msl) & (owner.m_velocity_seed_time_us == previous_velocity_epoch),
        "Navigation prior retains every geographic publication until the common seed succeeds");
}

void begin(Session const & owner, Session::InitialNavigation const & prior)
{
    navigation = prior;
    previous_frame = owner.m_navigation_frame;
    previous_origin = owner.m_origin;
    previous_datum = owner.m_height_datum;
    previous_control = owner.m_origin_control;
    previous_height = owner.m_height_aiding;
    previous_msl = owner.m_msl_initialized;
    previous_velocity_epoch = owner.m_velocity_seed_time_us;
    origins = heights = 0;
    startup_proof::Math::sqrt.calls = startup_proof::Math::sin.calls = startup_proof::Math::cos.calls = 0;
}

bool eligible(bool rates_ready, Session const & owner, Session::InitialNavigation const & prior, Input const & input)
{
    double const speed = startup_proof::Math::sqrt.first;
    auto const & limits = owner.m_settings.origin;
    expected_origin_call = rates_ready && std::isfinite(speed) && !(speed > limits.maximum_speed_m_s) &&
                           !(std::abs(prior.position.latitude_deg) > limits.maximum_latitude_deg) &&
                           !(prior.position.height_ellipsoid_m < limits.minimum_height_m) &&
                           !(prior.position.height_ellipsoid_m > limits.maximum_height_m);
    double const separation = prior.position.height_ellipsoid_m - prior.altitude_msl_m;
    bool const datum = input.time_us != 0 && std::isfinite(prior.position.height_ellipsoid_m) &&
                       std::isfinite(prior.altitude_msl_m) && std::isfinite(separation);
    expected_height_call = expected_origin_call && origin_status == Status::success && datum;
    bool valid = expected_height_call && height_status == Status::success;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        valid &= std::isfinite(prior.position_variance_n[axis]) && prior.position_variance_n[axis] > 0 &&
                 std::isfinite(prior.velocity_variance_n[axis]) && prior.velocity_variance_n[axis] > 0;
    }
    return valid;
}

void check_prepared(State const & state, Covariance const & covariance, Height const * height)
{
    auto expected = candidate_state;
    expected.v_n = navigation.velocity_n;
    Scalar original[225], prepared[225];
    covariance_oracle::flatten(candidate_covariance, original);
    covariance_oracle::flatten(covariance, prepared);
    Scalar coefficient = original[checked_cell];
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        if (checked_cell == axis * (Covariance::column_count + 1))
        {
            coefficient = navigation.position_variance_n[axis];
        }
        if (checked_cell == (3 + axis) * (Covariance::column_count + 1))
        {
            coefficient = navigation.velocity_variance_n[axis];
        }
    }
    __ESBMC_assert(handoffs++ == 0 && tilts == 1 && tilt_status == Status::success &&
                       startup_proof::same_state(state, expected) && same(prepared[checked_cell], coefficient) &&
                       height,
                   "Navigation prior hands off its velocity and only the six supplied covariance diagonals");
    __ESBMC_assert(same_height(*height, produced_height),
                   "Navigation prior hands off the complete prepared height without changing it");
    retained(*expected_owner);
}

void finish(Session const & owner, Session::InitialNavigation const & prior, Input const & input, bool accepted)
{
    unpublished(); // The terminal seed summary publishes no main estimate in this caller query.
    bool prior_retained = same_position(prior.position, navigation.position) &&
                          same(prior.altitude_msl_m, navigation.altitude_msl_m) &&
                          same_matrix(prior.velocity_n, navigation.velocity_n) &&
                          same_matrix(prior.attitude.q_nb.coefficients(), navigation.attitude.q_nb.coefficients());
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        prior_retained &= same(prior.position_variance_n[axis], navigation.position_variance_n[axis]) &&
                          same(prior.velocity_variance_n[axis], navigation.velocity_variance_n[axis]) &&
                          same(prior.attitude.variance_n[axis], navigation.attitude.variance_n[axis]);
    }
    __ESBMC_assert(prior_retained, "Navigation startup retains every supplied prior field");
    __ESBMC_assert(origins == unsigned(expected_origin_call) && heights == unsigned(expected_height_call),
                   "Navigation prior validates speed and geographic limits before constructing a frame");
    __ESBMC_assert(same_height(owner.m_height_aiding, previous_height),
                   "Navigation preparation leaves the live height owner to the separately checked seed transaction");
    __ESBMC_assert(owner.m_origin_control.attempt_time_us == previous_control.attempt_time_us &&
                       owner.m_origin_control.success_time_us == previous_control.success_time_us &&
                       same_matrix(owner.m_origin_control.output_axes, previous_control.output_axes),
                   "Initial navigation does not fabricate a rebase attempt, success or output-axis change");
    if (!accepted)
    {
        retained(owner);
        return;
    }
    auto const & projection = owner.m_origin.projection;
    __ESBMC_assert(fresh_frame(owner.m_navigation_frame) &&
                       same_ned(owner.m_origin_control.datum_frame, produced_origin),
                   "Navigation success publishes both prepared NED frames with fresh generation and rebase scratch");
    __ESBMC_assert(same(owner.m_height_datum.m_separation, prior.position.height_ellipsoid_m - prior.altitude_msl_m) &&
                       owner.m_height_datum.m_time_us == input.time_us && owner.m_origin.time_us == input.time_us &&
                       same(owner.m_origin.altitude_msl_m, prior.altitude_msl_m) &&
                       same(owner.m_origin.height_ellipsoid_m, prior.position.height_ellipsoid_m) &&
                       same(owner.m_origin_control.relative_height_ellipsoid_m, prior.position.height_ellipsoid_m) &&
                       owner.m_msl_initialized && owner.m_velocity_seed_time_us == input.time_us,
                   "Navigation success publishes the paired datum, heights and velocity seed at one endpoint");
    double const latitude = prior.position.latitude_deg * (startup_proof::Math::pi() / 180.);
    __ESBMC_assert(
        projection.m_initialized && projection.m_time_us == input.time_us &&
            same(projection.m_radius, owner.m_settings.projection_radius_m) && same(projection.m_latitude, latitude) &&
            same(projection.m_longitude, prior.position.longitude_deg * (startup_proof::Math::pi() / 180.)) &&
            startup_proof::Math::sin.calls == 1 && startup_proof::Math::cos.calls == 1 &&
            same(startup_proof::Math::sin.argument0, latitude) && same(startup_proof::Math::cos.argument0, latitude) &&
            same(projection.m_sin_latitude, startup_proof::Math::sin.first) &&
            same(projection.m_cos_latitude, startup_proof::Math::cos.first),
        "Navigation success preserves the fixed-map origin, radius and independent trigonometric returns");
}
} // namespace navigation_proof

namespace formal_eskf::geodesy
{
// Geographic computation is a declared producer boundary. All typed origin
// states and statuses are allowed, including failure writes to the local scratch.
// Geographic numerical/domain correctness remains the F-GEO-NED/T-42 dependency.
template <> Status LocalNed<Backend>::set_origin(GeodeticPosition const & position)
{
    __ESBMC_assert(navigation_proof::origins++ == 0 && conversions == 1 && tilts == 0 && handoffs == 0 &&
                       navigation_proof::same_position(position, navigation_proof::navigation.position),
                   "Navigation frame receives the original geodetic endpoint exactly once before tilt and seed");
    unpublished();
    navigation_proof::retained(*expected_owner);
    *this = navigation_proof::produced_origin;
    return navigation_proof::origin_status;
}
} // namespace formal_eskf::geodesy

namespace formal_eskf::runtime
{
// A complete typed result abstraction. The matching actual initializer checks
// successful fresh-height effects and failure preservation separately.
template <> Status session_proof::Height::initialize(std::uint64_t epoch, altitude_type altitude)
{
    __ESBMC_assert(navigation_proof::heights++ == 0 && navigation_proof::origins == 1 && tilts == 0 && handoffs == 0 &&
                       epoch == expected_input.time_us &&
                       session_proof::same(altitude, navigation_proof::navigation.altitude_msl_m) &&
                       session_proof::same_height(*this, navigation_proof::previous_height),
                   "Navigation height preparation uses the copied live height and the supplied MSL endpoint");
    *this = navigation_proof::produced_height;
    return navigation_proof::height_status;
}
} // namespace formal_eskf::runtime
