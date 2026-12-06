// SPDX-License-Identifier: BSD-3-Clause
#include "contracts.hpp"
#if FORMAL_ESKF_PROOF_SESSION_GEOGRAPHY
#include "initialization/support.hpp"
#endif
#include <formal_eskf/runtime/frames/precision.hpp>
#include <formal_eskf/runtime/fusion/frame_observations.hpp>

#ifndef FORMAL_ESKF_PROOF_ROWS
#define FORMAL_ESKF_PROOF_ROWS 3
#endif
#ifndef FORMAL_ESKF_PROOF_COLUMNS
#define FORMAL_ESKF_PROOF_COLUMNS 1
#endif
#ifndef FORMAL_ESKF_PROOF_VELOCITY
#define FORMAL_ESKF_PROOF_VELOCITY 0
#endif

namespace frame_proof
{
using contract_proof::Scalar;
using formal_eskf::Status;
namespace runtime = formal_eskf::runtime;
#if FORMAL_ESKF_PROOF_SESSION_GEOGRAPHY
using Local = startup_proof::Backend;
using Geographic = startup_proof::Backend;
static_assert(FORMAL_ESKF_PROOF_BINARY64 == 1);
#else
using Local = formal_eskf::verification::FixedArrayLinalg<Scalar>;
using Geographic = formal_eskf::verification::FixedArrayLinalg<double>;
#endif
constexpr unsigned rows = FORMAL_ESKF_PROOF_ROWS;
constexpr unsigned columns = FORMAL_ESKF_PROOF_COLUMNS;
constexpr unsigned alias = FORMAL_ESKF_PROOF_ALIAS;
using Source = formal_eskf::linalg::Matrix<Geographic, rows, columns>;
using Destination = formal_eskf::linalg::Matrix<Local, rows, columns>;
using Vector = formal_eskf::linalg::Vector<Local, 3>;
using Measurement = formal_eskf::linalg::Vector<Local, rows>;
using Projection = formal_eskf::linalg::Matrix<Local, rows, 3>;
using Observation = runtime::FrameObservation<Local, rows>;

template <typename Value> bool same(Value a, Value b)
{
    return (a == b && (a != 0 || std::signbit(a) == std::signbit(b))) || (std::isnan(a) && std::isnan(b));
}

template <typename Matrix> bool same_matrix(Matrix const & a, Matrix const & b)
{
    for (unsigned i = 0; i < Matrix::row_count; ++i)
    {
        for (unsigned j = 0; j < Matrix::column_count; ++j)
        {
            if (!same(a(i, j), b(i, j)))
            {
                return false;
            }
        }
    }
    return true;
}

Status conversion_status(double value, double allowance)
{
    if (!std::isfinite(value) || !std::isfinite(allowance))
    {
        return Status::non_finite_input;
    }
    if (allowance < 0)
    {
        return Status::domain_error;
    }
    double const limit = std::numeric_limits<Scalar>::max();
    if (value < -limit || value > limit)
    {
        return Status::out_of_range;
    }
    double const error = static_cast<double>(static_cast<Scalar>(value)) - value;
    return error < -allowance || error > allowance ? Status::out_of_range : Status::success;
}
} // namespace frame_proof

void verify_precision_scalar(double input, double allowance, frame_proof::Scalar output)
{
    using namespace frame_proof;
    static_assert(alias <= FORMAL_ESKF_PROOF_BINARY64);
    double const source = input;
    Scalar * destination = &output;
#if FORMAL_ESKF_PROOF_BINARY64 && FORMAL_ESKF_PROOF_ALIAS
    destination = &input;
#endif
    Scalar const previous = *destination;
    auto const expected = conversion_status(source, allowance);
    auto const status = runtime::convert_scalar(input, allowance, *destination);
    __ESBMC_assert(status == expected, "precision: finite, domain, representability and inclusive error budget");
    if (status == Status::success)
    {
        __ESBMC_assert(same(*destination, static_cast<Scalar>(source)), "precision: exact selected-format cast");
    }
    else
    {
        __ESBMC_assert(same(*destination, previous), "precision: rejected cast preserves prior output");
    }
    __ESBMC_assert(alias != 0 || same(input, source), "precision: disjoint scalar input is unchanged");
}

void verify_precision_matrix(frame_proof::Source input, double allowance, frame_proof::Destination output)
{
    using namespace frame_proof;
    static_assert(alias <= FORMAL_ESKF_PROOF_BINARY64);
    auto const source = input;
    Destination * destination = &output;
#if FORMAL_ESKF_PROOF_BINARY64 && FORMAL_ESKF_PROOF_ALIAS
    destination = &input;
#endif
    auto const previous = *destination;
    Status expected = Status::success;
    for (unsigned i = 0; i < rows; ++i)
    {
        for (unsigned j = 0; j < columns; ++j)
        {
            auto const cell_status = conversion_status(source(i, j), allowance);
            if (expected == Status::success && cell_status != Status::success)
            {
                expected = cell_status;
            }
        }
    }
    auto const status = runtime::convert_matrix(input, allowance, *destination);
    __ESBMC_assert(status == expected, "precision: row-major first failing coefficient status");
    for (unsigned i = 0; i < rows; ++i)
    {
        for (unsigned j = 0; j < columns; ++j)
        {
            if (status == Status::success)
            {
                __ESBMC_assert(same((*destination)(i, j), static_cast<Scalar>(source(i, j))),
                               "precision: complete converted matrix publication");
            }
            else
            {
                __ESBMC_assert(same((*destination)(i, j), previous(i, j)), "precision: complete failed matrix frame");
            }
        }
    }
    __ESBMC_assert(alias != 0 || same_matrix(input, source), "precision: disjoint source matrix frame");
}

void verify_precision_widening(frame_proof::Destination input)
{
    using namespace frame_proof;
    auto const before = input;
    auto const result = runtime::geographic_matrix<Geographic>(input);
    for (unsigned i = 0; i < rows; ++i)
    {
        for (unsigned j = 0; j < columns; ++j)
        {
            __ESBMC_assert(same(result(i, j), static_cast<double>(before(i, j))),
                           "precision: widening preserves each IEEE value, signed zero or NaN class");
        }
    }
    __ESBMC_assert(same_matrix(input, before), "precision: widening is read-only");
}

void verify_frame_observation(frame_proof::Vector input, frame_proof::Measurement measurement,
                              frame_proof::Projection projection, frame_proof::Measurement offset,
                              frame_proof::Observation output)
{
    using namespace frame_proof;
    static_assert(rows >= 1 && rows <= 3);
    auto const old_input = input;
    auto const old_measurement = measurement;
    auto const old_projection = projection;
    auto const old_offset = offset;
    auto const before = output;
    bool input_finite = true;
    for (unsigned j = 0; j < 3; ++j)
    {
        input_finite = input_finite && std::isfinite(input(j));
    }
    Measurement residual;
    bool result_finite = true;
    for (unsigned i = 0; i < rows; ++i)
    {
        input_finite = input_finite && std::isfinite(measurement(i));
        Scalar predicted{0};
        for (unsigned j = 0; j < 3; ++j)
        {
            input_finite = input_finite && std::isfinite(projection(i, j));
            predicted += projection(i, j) * input(j);
        }
        if constexpr (!FORMAL_ESKF_PROOF_VELOCITY)
        {
            input_finite = input_finite && std::isfinite(offset(i));
            predicted += offset(i);
        }
        residual(i) = measurement(i) - predicted;
        result_finite = result_finite && std::isfinite(residual(i));
    }
    auto const expected = !input_finite    ? Status::non_finite_input
                          : !result_finite ? Status::non_finite_result
                                           : Status::success;
    auto const status = FORMAL_ESKF_PROOF_VELOCITY
                            ? runtime::velocity_observation(input, measurement, projection, output)
                            : runtime::position_observation(input, measurement, projection, offset, output);
    __ESBMC_assert(status == expected, "frame observation: full input and computed-residual admission");
    for (unsigned i = 0; i < rows; ++i)
    {
        __ESBMC_assert(same(output.innovation(i), status == Status::success ? residual(i) : before.innovation(i)),
                       "frame observation: measurement minus prediction or unchanged residual");
        for (unsigned j = 0; j < 15; ++j)
        {
            constexpr unsigned block = FORMAL_ESKF_PROOF_VELOCITY ? 3 : 0;
            Scalar const coefficient = j >= block && j < block + 3 ? projection(i, j - block) : Scalar{0};
            __ESBMC_assert(same(output.H(i, j), status == Status::success ? coefficient : before.H(i, j)),
                           "frame observation: only the measured state block contains projection rows");
        }
    }
    __ESBMC_assert(same_matrix(input, old_input) && same_matrix(measurement, old_measurement) &&
                       same_matrix(projection, old_projection) && same_matrix(offset, old_offset),
                   "frame observation: complete borrowed-input frames");
}

int main() { return 0; }
