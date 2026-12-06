// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "geographic_frame.hpp"
#include "frame_relation.hpp"

namespace origin_participants_proof
{
using Heading = formal_eskf::runtime::MagneticHeading<session_proof::Backend>;
using Tilt = formal_eskf::runtime::TiltAlignment<session_proof::Backend>;

// Materialize the selected covariance row as values. The observer never
// controls production storage or execution; avoiding a borrowed conditional
// row also avoids repeated symbolic pointer-choice obligations at every field.
#if FORMAL_ESKF_PROOF_COVARIANCE_WITNESS
inline double covariance_cell(session_proof::Covariance const & matrix)
{
    __ESBMC_assert(frame_relation::witness_ready && frame_relation::watched_row < 15 &&
                       frame_relation::watched_column < 15,
                   "Origin covariance observation uses the complete independent witness domain");
    auto const & rows = covariance_oracle::cells(matrix);
    auto const row = frame_relation::watched_row;
    auto const selected = row == 0    ? rows.c0
                          : row == 1  ? rows.c1
                          : row == 2  ? rows.c2
                          : row == 3  ? rows.c3
                          : row == 4  ? rows.c4
                          : row == 5  ? rows.c5
                          : row == 6  ? rows.c6
                          : row == 7  ? rows.c7
                          : row == 8  ? rows.c8
                          : row == 9  ? rows.c9
                          : row == 10 ? rows.c10
                          : row == 11 ? rows.c11
                          : row == 12 ? rows.c12
                          : row == 13 ? rows.c13
                                      : rows.c14;
    return frame_relation::selected_column(selected, frame_relation::watched_column);
}
#endif

inline unsigned same_covariance(session_proof::Covariance const & a, session_proof::Covariance const & b)
{
#if FORMAL_ESKF_PROOF_COVARIANCE_WITNESS
    return frame_relation::same(covariance_cell(a), covariance_cell(b));
#else
    return frame_relation::same_matrix(a, b);
#endif
}

// Compare typed fields directly. Going through the symbolic matrix indexing
// interface for every unchanged coefficient duplicates its access machinery.
unsigned same_origin_frame(geographic_frame_proof::Ned const & a, geographic_frame_proof::Ned const & b)
{
    return (a.m_initialized == b.m_initialized) & frame_relation::same_matrix(a.m_origin_e, b.m_origin_e) &
           frame_relation::same_matrix(a.m_C_ne, b.m_C_ne);
}

bool same_heading(Heading const & a, Heading const & b)
{
    unsigned equal = frame_relation::same_matrix(a.m_acceleration, b.m_acceleration);
    equal &= (frame_relation::same(a.m_state.innovation, b.m_state.innovation));
    equal &= (frame_relation::same(a.m_state.filtered_innovation, b.m_state.filtered_innovation));
    equal &= (frame_relation::same(a.m_state.horizontal_acceleration, b.m_state.horizontal_acceleration));
    equal &= (a.m_state.innovation_valid == b.m_state.innovation_valid);
    equal &= (a.m_state.observable == b.m_state.observable);
    equal &= (a.m_state.consistent == b.m_state.consistent);
    equal &= (a.m_heading_seed_pending == b.m_heading_seed_pending);
    return equal;
}

bool same_tilt(Tilt const & a, Tilt const & b)
{
    unsigned equal = a.m_aligned == b.m_aligned;
    equal &= (frame_relation::same(a.m_variance, b.m_variance));
    return equal;
}

unsigned same_navigation(geographic_frame_proof::Frame const & a, geographic_frame_proof::Frame const & b)
{
    using frame_relation::same_matrix;
    auto const & x = a.m_candidate;
    auto const & y = b.m_candidate;
    return same_origin_frame(a.m_working, b.m_working) & same_origin_frame(a.m_reference, b.m_reference) &
           same_matrix(a.m_to_reference.rotation, b.m_to_reference.rotation) &
           same_matrix(a.m_to_reference.translation, b.m_to_reference.translation) &
           same_matrix(a.m_next_reference.rotation, b.m_next_reference.rotation) &
           same_matrix(a.m_next_reference.translation, b.m_next_reference.translation) &
           same_origin_frame(x.frame, y.frame) & same_matrix(x.transform.rotation, y.transform.rotation) &
           same_matrix(x.transform.translation, y.transform.translation) &
           same_matrix(x.rotation.coefficients(), y.rotation.coefficients()) &
           frame_relation::same_state(x.state, y.state) & same_covariance(x.covariance, y.covariance) &
           (a.m_generation == b.m_generation) & (a.m_prepared == b.m_prepared);
}
} // namespace origin_participants_proof
