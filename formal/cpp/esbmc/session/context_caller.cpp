// SPDX-License-Identifier: BSD-3-Clause

#include "selection_contract.hpp"

namespace selection_proof
{
Observations const * owner;
Context supplied;
std::uint64_t query, maximum_age;
unsigned calls;
} // namespace selection_proof

namespace formal_eskf::runtime
{
template <>
selection_proof::Context selection_proof::Observations::lookup_context(std::uint64_t time, std::uint64_t age) const
{
    using namespace selection_proof;
    __ESBMC_assert(this == owner && time == query && age == maximum_age && calls++ == 0,
                   "Context wrapper forwards the exact owner, query epoch and maximum age once");
    return supplied;
}
} // namespace formal_eskf::runtime

namespace selection_proof
{
void check_context_caller(Observations & history, std::uint64_t time, std::uint64_t age, Context const & result,
                          unsigned watched)
{
    __ESBMC_assume(watched < Layout::context_capacity);
    owner = &history;
    query = time;
    maximum_age = age;
    supplied = result;
    calls = 0;
    ObservationFrame const before(history, watched);
    bool const ready =
        history.m_seed_time_us != 0 && time >= history.m_seed_time_us && time <= history.m_fusion_time_us;

    auto const actual = history.context(time, age);

    __ESBMC_assert(calls == unsigned(ready) && session_proof::same_context(actual, ready ? result : Context{}),
                   "Context wrapper gates lookup by seed/fusion epochs and preserves its complete returned context");
    before.check(history);
}
} // namespace selection_proof

void verify_session_context_caller(session_proof::Observations owner, std::uint64_t time, std::uint64_t age,
                                   session_proof::Context supplied, unsigned watched)
{
    selection_proof::check_context_caller(owner, time, age, supplied, watched);
}
