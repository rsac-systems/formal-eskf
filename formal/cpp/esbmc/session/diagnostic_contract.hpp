// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "../contracts.hpp"
#include <formal_eskf/runtime/session/ins_diagnostics.hpp>

namespace diagnostic_proof
{
using Diagnostic = formal_eskf::runtime::FusionDiagnostic;
using Epoch = formal_eskf::runtime::EvaluationEpoch;
using Outcome = Diagnostic::Outcome;
using Status = formal_eskf::Status;
using Scalar = contract_proof::Scalar;
using Backend = formal_eskf::verification::FixedArrayLinalg<Scalar>;

// Unsigned 0/1 comparisons avoid branch expansion in symbolic observers.
// They preserve signed zero and NaN classification, not NaN payloads or padding.
inline unsigned same(double a, double b)
{
    return ((a == b) & ((a != 0.) | (std::signbit(a) == std::signbit(b)))) |
           (static_cast<unsigned>(std::isnan(a)) & static_cast<unsigned>(std::isnan(b)));
}

inline unsigned same(Epoch const & a, Epoch const & b)
{
    unsigned equal = (a.session_id == b.session_id) & (a.raw_time_us == b.raw_time_us) &
                     (a.arrival_time_us == b.arrival_time_us) & (a.selection_time_us == b.selection_time_us) &
                     (a.evaluation_time_us == b.evaluation_time_us) & (a.source_generation == b.source_generation) &
                     (a.frame_epoch == b.frame_epoch) & (a.order == b.order) & (a.interval_us == b.interval_us) &
                     (a.device_id == b.device_id) & (a.reference_id == b.reference_id) &
                     (a.calibration_count == b.calibration_count);

    return equal;
}

inline unsigned same(Diagnostic::Counts const & a, Diagnostic::Counts const & b)
{
    unsigned equal = (a.evaluations == b.evaluations) & (a.attempts == b.attempts) & (a.corrected == b.corrected) &
                     (a.rejected == b.rejected) & (a.failed == b.failed) & (a.resets == b.resets) &
                     (a.reset_failures == b.reset_failures);

    return equal;
}

inline unsigned same(Diagnostic::Reset const & a, Diagnostic::Reset const & b)
{
    unsigned equal =
        (a.status == b.status) & (a.attempted == b.attempted) & (a.committed == b.committed) & same(a.epoch, b.epoch);

    return equal;
}

inline unsigned same_metadata(Diagnostic const & a, Diagnostic const & b)
{
    unsigned equal = (a.outcome == b.outcome) & (a.status == b.status) &
                     (a.transaction_status == b.transaction_status) & (a.gate_valid == b.gate_valid) &
                     (a.innovation_limited == b.innovation_limited) & (a.dimension == b.dimension) &
                     (a.last_correction_us == b.last_correction_us) & (a.last_reset_us == b.last_reset_us) &
                     same(a.epoch, b.epoch) & same(a.counts, b.counts) & same(a.reset, b.reset);

    return equal;
}

inline unsigned same(Diagnostic const & a, Diagnostic const & b)
{
    unsigned equal = same_metadata(a, b);
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        equal &= same(a.innovation[axis], b.innovation[axis]);
        equal &= same(a.variance[axis], b.variance[axis]);
        equal &= same(a.test_ratio[axis], b.test_ratio[axis]);
        equal &= same(a.fusion_innovation[axis], b.fusion_innovation[axis]);
    }

    return equal;
}

inline void check_same(Diagnostic const & a, Diagnostic const & b, char const * description)
{
    __ESBMC_assert(same_metadata(a, b), description);
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(same(a.innovation[axis], b.innovation[axis]), description);
        __ESBMC_assert(same(a.variance[axis], b.variance[axis]), description);
        __ESBMC_assert(same(a.test_ratio[axis], b.test_ratio[axis]), description);
        __ESBMC_assert(same(a.fusion_innovation[axis], b.fusion_innovation[axis]), description);
    }
}

// Event-accounting oracle: retained reset evidence and lifetime totals are
// independent of replacement of the last evaluation. All additions are modulo.
inline Diagnostic evaluation(Diagnostic const & before, Epoch const & when, Outcome outcome, Status status,
                             bool attempted)
{
    Diagnostic expected;
    expected.epoch = when;
    expected.outcome = outcome;
    expected.status = status;
    expected.reset = before.reset;
    expected.last_reset_us = before.last_reset_us;
    expected.last_correction_us = outcome == Outcome::corrected ? when.evaluation_time_us : before.last_correction_us;
    expected.counts = before.counts;
    expected.counts.evaluations += 1;
    expected.counts.attempts += attempted;
    expected.counts.corrected += outcome == Outcome::corrected;
    expected.counts.rejected += attempted && outcome == Outcome::rejected;
    expected.counts.failed += attempted && (outcome == Outcome::failed || outcome == Outcome::rolled_back);
    return expected;
}
} // namespace diagnostic_proof
