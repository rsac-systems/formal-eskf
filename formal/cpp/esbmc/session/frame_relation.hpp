// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "support.hpp"

namespace frame_relation
{
// A passive observer of the binary64 proof backend. No production operation is
// replaced. Full comparison is the default. A registered witness profile quantifies
// an independent row/column over all 225 covariance coefficients. Its observer
// never controls production execution or summarized outcomes. Both relations
// preserve signed zero and NaN classification, not padding or NaN payloads.
inline unsigned same(double a, double b)
{
    return (__builtin_bit_cast(std::uint64_t, a) == __builtin_bit_cast(std::uint64_t, b)) |
           (static_cast<unsigned>(std::isnan(a)) & static_cast<unsigned>(std::isnan(b)));
}

inline unsigned same_cells(double a, double b) { return same(a, b); }

template <typename Cell>
unsigned same_cells(formal_eskf::verification::CovarianceRow<Cell> const & a,
                    formal_eskf::verification::CovarianceRow<Cell> const & b)
{
    unsigned equal = same_cells(a.c0, b.c0);
    equal &= same_cells(a.c1, b.c1);
    equal &= same_cells(a.c2, b.c2);
    equal &= same_cells(a.c3, b.c3);
    equal &= same_cells(a.c4, b.c4);
    equal &= same_cells(a.c5, b.c5);
    equal &= same_cells(a.c6, b.c6);
    equal &= same_cells(a.c7, b.c7);
    equal &= same_cells(a.c8, b.c8);
    equal &= same_cells(a.c9, b.c9);
    equal &= same_cells(a.c10, b.c10);
    equal &= same_cells(a.c11, b.c11);
    equal &= same_cells(a.c12, b.c12);
    equal &= same_cells(a.c13, b.c13);
    equal &= same_cells(a.c14, b.c14);
    return equal;
}

template <typename Cell, std::size_t Count>
unsigned same_cells(formal_eskf::verification::ScalarArray<Cell, Count> const & a,
                    formal_eskf::verification::ScalarArray<Cell, Count> const & b)
{
    unsigned equal = same_cells(a.head, b.head);
    if constexpr (Count > 1)
    {
        equal &= same_cells(a.tail, b.tail);
    }
    return equal;
}

inline double selected_column(formal_eskf::verification::CovarianceRow<double> const & row, unsigned column)
{
    return column == 0    ? row.c0
           : column == 1  ? row.c1
           : column == 2  ? row.c2
           : column == 3  ? row.c3
           : column == 4  ? row.c4
           : column == 5  ? row.c5
           : column == 6  ? row.c6
           : column == 7  ? row.c7
           : column == 8  ? row.c8
           : column == 9  ? row.c9
           : column == 10 ? row.c10
           : column == 11 ? row.c11
           : column == 12 ? row.c12
           : column == 13 ? row.c13
                          : row.c14;
}

inline double
selected_cell(formal_eskf::verification::CovarianceRow<formal_eskf::verification::CovarianceRow<double>> const & rows,
              unsigned row, unsigned column)
{
    // Select the row once before reading its column. This preserves the full
    // 15-by-15 witness domain without expanding fifteen column selectors at
    // each observation point. Conditional references require the qualified
    // reference/object-choice model, just like the production session paths.
    auto const & selected = row == 0    ? rows.c0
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
    return selected_column(selected, column);
}

#if FORMAL_ESKF_PROOF_COVARIANCE_WITNESS
inline unsigned watched_row, watched_column;
inline bool witness_ready;

inline void select_covariance(unsigned row, unsigned column)
{
    __ESBMC_assert(!witness_ready && row < 15 && column < 15,
                   "Covariance witness is selected once from the complete coefficient domain");
    watched_row = row;
    watched_column = column;
    witness_ready = true;
}
#endif

template <typename Matrix> unsigned same_matrix(Matrix const & a, Matrix const & b)
{
    static_assert(std::is_same_v<typename Matrix::value_type, double>);
#if FORMAL_ESKF_PROOF_COVARIANCE_WITNESS
    if constexpr (Matrix::row_count == 15 && Matrix::column_count == 15)
    {
        __ESBMC_assert(witness_ready && watched_row < 15 && watched_column < 15,
                       "Covariance comparison requires an initialized independent witness");
        return same(selected_cell(covariance_oracle::cells(a), watched_row, watched_column),
                    selected_cell(covariance_oracle::cells(b), watched_row, watched_column));
    }
#endif
    return same_cells(covariance_oracle::cells(a), covariance_oracle::cells(b));
}

inline unsigned same_state(session_proof::State const & a, session_proof::State const & b)
{
    return same(a.q_nb.q0(), b.q_nb.q0()) & same(a.q_nb.q1(), b.q_nb.q1()) & same(a.q_nb.q2(), b.q_nb.q2()) &
           same(a.q_nb.q3(), b.q_nb.q3()) & same_matrix(a.p_n, b.p_n) & same_matrix(a.v_n, b.v_n) &
           same_matrix(a.b_a, b.b_a) & same_matrix(a.b_g, b.b_g);
}

inline unsigned same_continuity(session_proof::Session::continuity_type const & a,
                                session_proof::Session::continuity_type const & b)
{
    auto const & x = a.m_state;
    auto const & y = b.m_state;
    auto const & p = a.m_parameters;
    auto const & q = b.m_parameters;
    return frame_relation::same_matrix(x.position.m_axes, y.position.m_axes) &
           frame_relation::same_matrix(x.velocity.m_axes, y.velocity.m_axes) &
           (x.position.m_rank == y.position.m_rank) & (x.velocity.m_rank == y.velocity.m_rank) &
           (x.heading == y.heading) & (x.epoch_us == y.epoch_us) &
           (x.translation_attempt_us == y.translation_attempt_us) & (x.heading_attempt_us == y.heading_attempt_us) &
           (x.frame_epoch == y.frame_epoch) & (x.translation_updates == y.translation_updates) &
           (x.heading_updates == y.heading_updates) & (x.velocity_limits == y.velocity_limits) &
           frame_relation::same(p.position_variance_limit, q.position_variance_limit) &
           frame_relation::same(p.velocity_variance_limit, q.velocity_variance_limit) &
           frame_relation::same(p.heading_variance_limit, q.heading_variance_limit) &
           frame_relation::same(p.heading_noise_variance, q.heading_noise_variance) &
           frame_relation::same(p.velocity_limit, q.velocity_limit) &
           frame_relation::same(p.bias_direction_cosine, q.bias_direction_cosine) &
           (p.heading_interval_us == q.heading_interval_us);
}
} // namespace frame_relation
