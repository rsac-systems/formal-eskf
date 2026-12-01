// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

using namespace session_proof;

struct SessionDurations
{
    std::uint64_t values[19];
};

void verify_session_array_models(Scalar a, Scalar b, Scalar c, Scalar d, Scalar e, Scalar f, Scalar g,
                                 SessionDurations epochs)
{
    std::array const deviations{a, b, c, d, e, f, g};
    static_assert(std::is_same_v<decltype(deviations), std::array<Scalar, 7> const>);
    Scalar const expected[]{a, b, c, d, e, f, g};
    for (unsigned i = 0; i < 7; ++i)
    {
        __ESBMC_assert(same(deviations[i], expected[i]),
                       "Homogeneous scalar array deduction/construction retains every IEEE value");
    }
    std::array const ages{epochs.values[0],  epochs.values[1],  epochs.values[2],  epochs.values[3],  epochs.values[4],
                          epochs.values[5],  epochs.values[6],  epochs.values[7],  epochs.values[8],  epochs.values[9],
                          epochs.values[10], epochs.values[11], epochs.values[12], epochs.values[13], epochs.values[14],
                          epochs.values[15], epochs.values[16], epochs.values[17], epochs.values[18]};
    static_assert(std::is_same_v<decltype(ages), std::array<std::uint64_t, 19> const>);
    for (unsigned i = 0; i < 19; ++i)
    {
        __ESBMC_assert(ages[i] == epochs.values[i],
                       "Duration array deduction/construction retains all nineteen independent values in order");
    }
}

void verify_session_all_of(unsigned first_failure, unsigned length)
{
    __ESBMC_assume(length <= 19 && first_failure <= 19);
    std::array<unsigned, 19> values{};
    for (unsigned i = 0; i < 19; ++i)
    {
        values[i] = i;
    }
    unsigned calls = 0;
    auto predicate = [&](unsigned value)
    {
        __ESBMC_assert(value == calls++, "all_of visits the exact next element once in range order");
        return value != first_failure;
    };
    bool const accepted = std::formal_eskf_proof_all_of(values.begin(), values.begin() + length, predicate);
    __ESBMC_assert(accepted == (first_failure >= length) &&
                       calls == (first_failure < length ? first_failure + 1 : length),
                   "all_of accepts empty/all-true ranges and stops at the first failing predicate");
    for (unsigned i = 0; i < 19; ++i)
    {
        __ESBMC_assert(values[i] == i, "all_of retains every input element");
    }
}
