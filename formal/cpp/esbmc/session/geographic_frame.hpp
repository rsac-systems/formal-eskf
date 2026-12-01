// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "support.hpp"

namespace geographic_frame_proof
{
using namespace session_proof;
using Frame = formal_eskf::runtime::NavigationFrame<Backend>;
using Ned = Frame::frame_type;
using Position = formal_eskf::geodesy::GeodeticPosition;
constexpr unsigned frame_coefficients = 317;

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

} // namespace geographic_frame_proof
