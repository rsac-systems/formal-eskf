// SPDX-License-Identifier: BSD-3-Clause

#include "diagnostic_contract.hpp"

#ifndef FORMAL_ESKF_PROOF_MEASUREMENT_SIZE
#define FORMAL_ESKF_PROOF_MEASUREMENT_SIZE 3
#endif

namespace diagnostic_proof
{
constexpr unsigned size = FORMAL_ESKF_PROOF_MEASUREMENT_SIZE;
static_assert(size >= 1 && size <= 3);
using Result = formal_eskf::runtime::FusionResult<Backend, size>;
using Check = formal_eskf::runtime::MeasurementCheck<Backend, size>;
using Decision = formal_eskf::runtime::FusionDecision;

template <typename ResultType> bool same_result(ResultType const & a, ResultType const & b)
{
    bool equal = a.status == b.status && a.diagnostics_valid == b.diagnostics_valid;
    for (unsigned axis = 0; axis < size; ++axis)
    {
        equal &= contract_proof::same(a.innovation(axis), b.innovation(axis)) &&
                 contract_proof::same(a.innovation_variance(axis), b.innovation_variance(axis)) &&
                 contract_proof::same(a.test_ratio(axis), b.test_ratio(axis));
    }
    return equal;
}

template <typename ResultType> void gate(Diagnostic & expected, ResultType const & input)
{
    expected.gate_valid = input.diagnostics_valid;
    expected.dimension = size;
    for (unsigned axis = 0; axis < size; ++axis)
    {
        if (input.diagnostics_valid)
        {
            expected.innovation[axis] = expected.fusion_innovation[axis] = static_cast<double>(input.innovation(axis));
            expected.variance[axis] = static_cast<double>(input.innovation_variance(axis));
            expected.test_ratio[axis] = static_cast<double>(input.test_ratio(axis));
        }
    }
}

void evaluate(Diagnostic & owner, Epoch const & when, Outcome outcome, Status status, bool attempted)
{
    auto const expected = evaluation(owner, when, outcome, status, attempted);
    auto const input = when;
    owner.evaluate(when, outcome, status, attempted);
    __ESBMC_assert(same(when, input), "Evaluation preserves the supplied epoch");
    check_same(owner, expected,
               "Evaluation replaces complete evidence without refreshing unrelated success/reset clocks");
}

void record(Diagnostic & owner, Epoch const & when, Result const & result, bool committed)
{
    Outcome action = Outcome::failed;
    switch (result.decision)
    {
    case Decision::fused:
        action = committed ? Outcome::corrected : Outcome::rolled_back;
        break;
    case Decision::rejected:
        action = Outcome::rejected;
        break;
    default:
        break;
    }
    auto expected = evaluation(owner, when, action, result.status, true);
    gate(expected, result);
    auto const input = result;
    auto const epoch = when;
    owner.record(when, result, committed);
    check_same(owner, expected, "Fusion reporting distinguishes committed, rejected, failed and rolled-back events");
    __ESBMC_assert(same_result(result, input) && result.decision == input.decision && same(when, epoch),
                   "Fusion reporting preserves every producer result and epoch input");
}

void check(Diagnostic & owner, Epoch const & when, Check const & result)
{
    auto expected = evaluation(owner, when, formal_eskf::succeeded(result.status) ? Outcome::checked : Outcome::failed,
                               result.status, false);
    gate(expected, result);
    auto const input = result;
    auto const epoch = when;
    owner.record_check(when, result);
    check_same(owner, expected, "A diagnostic-only check does not count as an attempted correction");
    __ESBMC_assert(same_result(result, input) && result.rejected == input.rejected && same(when, epoch),
                   "Check reporting preserves every producer result and epoch input");
}

void reset(Diagnostic & owner, Epoch const & when, Status status, bool committed)
{
    auto expected = owner;
    expected.reset = {when, status, true, committed};
    expected.counts.resets += committed;
    expected.counts.reset_failures += !committed;
    expected.last_reset_us = committed ? when.evaluation_time_us : expected.last_reset_us;
    auto const epoch = when;
    owner.record_reset(when, status, committed);
    __ESBMC_assert(same(epoch, when), "Reset preserves the supplied epoch");
    check_same(owner, expected,
               "Reset reporting retains ordinary evaluation evidence and refreshes only a committed reset");
}

void source(Diagnostic & owner)
{
    Diagnostic expected;
    expected.counts = owner.counts;
    owner.change_source();
    check_same(owner, expected, "Source replacement clears old evidence and retains all lifetime counters");
}
} // namespace diagnostic_proof

void verify_diagnostic_evaluate(diagnostic_proof::Diagnostic owner, diagnostic_proof::Epoch epoch,
                                diagnostic_proof::Outcome outcome, diagnostic_proof::Status status, bool attempted)
{
    diagnostic_proof::evaluate(owner, epoch, outcome, status, attempted);
}

void verify_diagnostic_record(diagnostic_proof::Diagnostic owner, diagnostic_proof::Epoch epoch,
                              diagnostic_proof::Result result, bool committed)
{
    diagnostic_proof::record(owner, epoch, result, committed);
}

void verify_diagnostic_check(diagnostic_proof::Diagnostic owner, diagnostic_proof::Epoch epoch,
                             diagnostic_proof::Check result)
{
    diagnostic_proof::check(owner, epoch, result);
}

void verify_diagnostic_reset(diagnostic_proof::Diagnostic owner, diagnostic_proof::Epoch epoch,
                             diagnostic_proof::Status status, bool committed)
{
    diagnostic_proof::reset(owner, epoch, status, committed);
}

void verify_diagnostic_source(diagnostic_proof::Diagnostic owner) { diagnostic_proof::source(owner); }
