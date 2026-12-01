// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

namespace parameter_dependencies
{
struct Inputs
{
    double deviations[7];
    std::uint64_t durations[19];
};
} // namespace parameter_dependencies

void check_session_parameter_algorithms(parameter_dependencies::Inputs const & inputs)
{
    auto const before = inputs;
    auto squared = [](double value)
    {
        double const square = value * value;
        return std::isfinite(square) && square > 0.;
    };
    auto nonzero = [](std::uint64_t value) { return value != 0; };
    // Select the real traversal even in a native translation unit containing
    // the caller's one-template-argument overloads.
    bool const actual_squares = std::formal_eskf_proof_all_of<double const *, decltype(squared)>(
        inputs.deviations, inputs.deviations + 7, squared);
    bool const actual_durations = std::formal_eskf_proof_all_of<std::uint64_t const *, decltype(nonzero)>(
        inputs.durations, inputs.durations + 19, nonzero);

    // Universal conjunction is independent of the producer's early-return
    // traversal. Every coefficient, including NaN and infinities, is admitted.
    bool expected_squares = true;
    for (double value : before.deviations)
    {
        double const square = value * value;
        expected_squares &= std::isfinite(square) && square > 0.;
    }
    bool expected_durations = true;
    for (auto value : before.durations)
    {
        expected_durations &= value != 0;
    }
    __ESBMC_assert(actual_squares == expected_squares && actual_durations == expected_durations,
                   "Standard all_of accepts exactly the full squared-deviation and nonzero-duration domains");
    for (unsigned index = 0; index < 7; ++index)
    {
        __ESBMC_assert(session_proof::same(inputs.deviations[index], before.deviations[index]),
                       "Parameter traversal preserves every supplied scalar coefficient");
    }
    for (unsigned index = 0; index < 19; ++index)
    {
        __ESBMC_assert(inputs.durations[index] == before.durations[index],
                       "Parameter traversal preserves every supplied duration");
    }
}

void verify_session_parameter_algorithms(parameter_dependencies::Inputs inputs)
{
    check_session_parameter_algorithms(inputs);
}
