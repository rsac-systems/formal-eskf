// SPDX-License-Identifier: BSD-3-Clause

#include "construction_support.hpp"
#include "parameter_frame.hpp"

#ifndef FORMAL_ESKF_PROOF_ROWS
#define FORMAL_ESKF_PROOF_ROWS 1
#endif
#ifndef FORMAL_ESKF_PROOF_COLUMNS
#define FORMAL_ESKF_PROOF_COLUMNS 1
#endif

using namespace session_proof;
constexpr unsigned rows = FORMAL_ESKF_PROOF_ROWS;
constexpr unsigned columns = FORMAL_ESKF_PROOF_COLUMNS;
static_assert((rows == 1 && columns == 1) || (rows == 3 && (columns == 1 || columns == 3)) ||
              (rows == 15 && columns == 15));
using Storage = Backend::storage_type<rows, columns>;

void check_session_construction_zero(Storage & storage, unsigned cell)
{
    __ESBMC_assume(cell < rows * columns);
    Backend::set_zero<rows, columns>(storage);
    Scalar values[rows * columns];
    auto * next = values;
#if FORMAL_ESKF_PROOF_ROWS == 15
    covariance_oracle::flatten_cells(storage.values.rows, next);
#else
    covariance_oracle::flatten_cells(storage.values, next);
#endif
    __ESBMC_assert(same(values[cell], Scalar{0}),
                   "Construction zero boundary writes positive zero to every coefficient");
}

void verify_session_construction_zero(Storage storage, unsigned cell)
{
    check_session_construction_zero(storage, cell);
}

void check_session_construction_parameters(Session & owner, Session::Parameters parameters)
{
    std::uint64_t before[cold_field_count], after[cold_field_count];
    cold_fields(owner, before);
    Session::Parameters const input = parameters;
    // Actual static validator and unrestricted separate profile/owner values.
    // Acceptance and first-diagnostic precedence are separate obligations.
    (void)Session::parameter_error(parameters);
    __ESBMC_assert(construction_proof::same_profile(parameters, input),
                   "Actual static validation preserves the complete caller profile");
    cold_fields(owner, after);
    for (unsigned field = 0; field < cold_field_count; ++field)
    {
        __ESBMC_assert(after[field] == before[field],
                       "Actual parameter validation preserves the complete declared cold-field frame");
    }
}

void verify_session_construction_parameters(Session owner, Session::Parameters parameters)
{
    check_session_construction_parameters(owner, parameters);
}

void check_session_construction_power(double base0, double exponent0, double base1, double exponent1, double first,
                                      double second)
{
    auto & p = construction_proof::power;
    p = {first, second};
    auto const result0 = startup_proof::Math::formal_eskf_construction_pow(base0, exponent0);
    auto const result1 = startup_proof::Math::formal_eskf_construction_pow(base1, exponent1);
    __ESBMC_assert(p.calls == 2 && same(p.base0, base0) && same(p.exponent0, exponent0) && same(p.base1, base1) &&
                       same(p.exponent1, exponent1) && same(result0, first) && same(result1, second),
                   "Construction power forwarding preserves both argument pairs and independent IEEE returns");
}

void verify_session_construction_power(double base0, double exponent0, double base1, double exponent1, double first,
                                       double second)
{
    check_session_construction_power(base0, exponent0, base1, exponent1, first, second);
}
