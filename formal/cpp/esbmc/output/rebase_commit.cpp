// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_REBASE_FRAME
#include "selected_frame.hpp"
#else
#define FORMAL_ESKF_PROOF_FRAME_FIRST 0
#define FORMAL_ESKF_PROOF_FRAME_END 0
#endif
#include "rebase_support.hpp"

namespace
{
using namespace output_rebase_proof;
Sample committed;
unsigned commits;
} // namespace

namespace formal_eskf::runtime
{
template <> void OutputPredictor<output_proof::Backend, 64>::commit_history()
{
    check();
#if FORMAL_ESKF_PROOF_REBASE_FRAME
    check_selected();
#endif
    __ESBMC_assert(this == owner && commits++ == 0 && m_rebase.prepared && m_history.m_count > 0,
                   "Output rebase commits exactly one prepared nonempty history before publishing tracking state");
    __ESBMC_init_object(owner);
    restore_outer();
    m_current = committed;
    expect_current(committed);
#if FORMAL_ESKF_PROOF_REBASE_FRAME
    restore_selected_workspace();
    capture_selected_history();
#endif
}
} // namespace formal_eskf::runtime

#include <rebase_steps.hpp>

void check_output_rebase_commit(Output & object, Sample newest)
{
    bind_parameters(object);
    owner = &object;
    metadata(object);
    capture();
#if FORMAL_ESKF_PROOF_REBASE_FRAME
    capture_selected();
#endif
    bool const prepared = rebase_prepared;
    bool const empty = integers[field::count] == 0;
    auto const candidate = object.m_rebase;
    committed = newest;
    commits = 0;

    output_steps::rebase_commit(object);
    __ESBMC_assert(commits == unsigned(prepared && !empty),
                   "Output rebase publication is a no-op without preparation and never invents a history record");
    if (prepared)
    {
        if (empty)
        {
            expect_current(candidate.current);
        }
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            values[field::attitude_error_x + axis] = candidate.error.attitude_b(axis);
            values[field::velocity_error_x + axis] = candidate.error.velocity_n(axis);
            values[field::position_error_x + axis] = candidate.error.position_n(axis);
            values[field::velocity_sum_x + axis] = candidate.velocity_sum(axis);
            values[field::position_sum_x + axis] = candidate.position_sum(axis);
        }
        rebase_prepared = false;
    }
    check();
#if FORMAL_ESKF_PROOF_REBASE_FRAME
    check_selected();
#endif
    check_parameters(object);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
void verify_output_rebase_commit(Output object, Sample newest) { check_output_rebase_commit(object, newest); }

int main() { return 0; }
#endif
