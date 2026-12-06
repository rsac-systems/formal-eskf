// SPDX-License-Identifier: BSD-3-Clause

#pragma once
#include "rebase_support.hpp"

namespace output_rebase_proof
{
// Group each physical record into two complete frame assertions. This retains
// all fields and inactive slots without a separate solver setup for each scalar.

void capture_rebase_frame()
{
    for (std::size_t i = 0; i < 64; ++i)
    {
        history_integers[i][0] = owner->m_history.m_samples[i].time_us;
        history_integers[i][1] = owner->m_history.m_samples[i].start_time_us;
        history_integers[i][2] = owner->m_history.m_samples[i].angular_period_us;
        history_values[i][0] = owner->m_history.m_samples[i].q_nb.q0();
        history_values[i][1] = owner->m_history.m_samples[i].q_nb.q1();
        history_values[i][2] = owner->m_history.m_samples[i].q_nb.q2();
        history_values[i][3] = owner->m_history.m_samples[i].q_nb.q3();
        history_values[i][4] = owner->m_history.m_samples[i].v_n.m_storage.values.head;
        history_values[i][5] = owner->m_history.m_samples[i].v_n.m_storage.values.tail.head;
        history_values[i][6] = owner->m_history.m_samples[i].v_n.m_storage.values.tail.tail.head;
        history_values[i][7] = owner->m_history.m_samples[i].p_n.m_storage.values.head;
        history_values[i][8] = owner->m_history.m_samples[i].p_n.m_storage.values.tail.head;
        history_values[i][9] = owner->m_history.m_samples[i].p_n.m_storage.values.tail.tail.head;
        staged_integers[i][0] = owner->m_staged[i].time_us;
        staged_integers[i][1] = owner->m_staged[i].start_time_us;
        staged_integers[i][2] = owner->m_staged[i].angular_period_us;
        staged_values[i][0] = owner->m_staged[i].q_nb.q0();
        staged_values[i][1] = owner->m_staged[i].q_nb.q1();
        staged_values[i][2] = owner->m_staged[i].q_nb.q2();
        staged_values[i][3] = owner->m_staged[i].q_nb.q3();
        staged_values[i][4] = owner->m_staged[i].v_n.m_storage.values.head;
        staged_values[i][5] = owner->m_staged[i].v_n.m_storage.values.tail.head;
        staged_values[i][6] = owner->m_staged[i].v_n.m_storage.values.tail.tail.head;
        staged_values[i][7] = owner->m_staged[i].p_n.m_storage.values.head;
        staged_values[i][8] = owner->m_staged[i].p_n.m_storage.values.tail.head;
        staged_values[i][9] = owner->m_staged[i].p_n.m_storage.values.tail.tail.head;
    }
}

void check_rebase_frame()
{
    for (std::size_t i = 0; i < 64; ++i)
    {
        unsigned history = 1;
        history &= (owner->m_history.m_samples[i].time_us == history_integers[i][0]);
        history &= (owner->m_history.m_samples[i].start_time_us == history_integers[i][1]);
        history &= (owner->m_history.m_samples[i].angular_period_us == history_integers[i][2]);
        history &= (same(owner->m_history.m_samples[i].q_nb.q0(), history_values[i][0]));
        history &= (same(owner->m_history.m_samples[i].q_nb.q1(), history_values[i][1]));
        history &= (same(owner->m_history.m_samples[i].q_nb.q2(), history_values[i][2]));
        history &= (same(owner->m_history.m_samples[i].q_nb.q3(), history_values[i][3]));
        history &= (same(owner->m_history.m_samples[i].v_n.m_storage.values.head, history_values[i][4]));
        history &= (same(owner->m_history.m_samples[i].v_n.m_storage.values.tail.head, history_values[i][5]));
        history &= (same(owner->m_history.m_samples[i].v_n.m_storage.values.tail.tail.head, history_values[i][6]));
        history &= (same(owner->m_history.m_samples[i].p_n.m_storage.values.head, history_values[i][7]));
        history &= (same(owner->m_history.m_samples[i].p_n.m_storage.values.tail.head, history_values[i][8]));
        history &= (same(owner->m_history.m_samples[i].p_n.m_storage.values.tail.tail.head, history_values[i][9]));
        __ESBMC_assert(history, "Output complete history frame");
        unsigned staged = 1;
        staged &= (owner->m_staged[i].time_us == staged_integers[i][0]);
        staged &= (owner->m_staged[i].start_time_us == staged_integers[i][1]);
        staged &= (owner->m_staged[i].angular_period_us == staged_integers[i][2]);
        staged &= (same(owner->m_staged[i].q_nb.q0(), staged_values[i][0]));
        staged &= (same(owner->m_staged[i].q_nb.q1(), staged_values[i][1]));
        staged &= (same(owner->m_staged[i].q_nb.q2(), staged_values[i][2]));
        staged &= (same(owner->m_staged[i].q_nb.q3(), staged_values[i][3]));
        staged &= (same(owner->m_staged[i].v_n.m_storage.values.head, staged_values[i][4]));
        staged &= (same(owner->m_staged[i].v_n.m_storage.values.tail.head, staged_values[i][5]));
        staged &= (same(owner->m_staged[i].v_n.m_storage.values.tail.tail.head, staged_values[i][6]));
        staged &= (same(owner->m_staged[i].p_n.m_storage.values.head, staged_values[i][7]));
        staged &= (same(owner->m_staged[i].p_n.m_storage.values.tail.head, staged_values[i][8]));
        staged &= (same(owner->m_staged[i].p_n.m_storage.values.tail.tail.head, staged_values[i][9]));
        __ESBMC_assert(staged, "Output complete staged frame");
    }
}
} // namespace output_rebase_proof
