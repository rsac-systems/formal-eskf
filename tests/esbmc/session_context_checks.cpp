// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/context.cpp"

void verify_session_context_witness()
{
    Ring ring{Layout::context_capacity};
    for (unsigned index = 0; index < Layout::context_capacity; ++index)
    {
        auto & cell = ring[index];
        cell.time_us = 10 + index;
        cell.land_time_us = 100 + index;
        cell.vehicle_time_us = 1000 + index;
        cell.land_known = (index & 1) != 0;
        cell.landed = (index & 2) != 0;
        cell.at_rest = (index & 4) != 0;
        cell.in_ground_effect = (index & 8) != 0;
        cell.vehicle_known = (index & 16) != 0;
        cell.armed = (index & 32) != 0;
        cell.fixed_wing = (index & 64) != 0;
    }
    Context const context{500, {499, true, false, true, false}, {501, false, true, false}};
    Record const record{context};
    verify_session_context_record(context, record);
    Context const all_flags{900, {800, true, true, true, true}, {700, true, true, true}};
    verify_session_context_record(all_flags, Record{all_flags});
    verify_session_context_record({}, {});
    check_session_context_seed_push(ring, record);

    Context const previous{998, {998, false, true, false, true}, {997, true, false, true}};
    Context incoming{1000, {1000, true, false, true, false}, {1001, false, true, false}};
    verify_session_context_snapshot(previous, incoming, 1000);
    incoming.land.time_us = 998;
    incoming.vehicle.time_us = 1000;
    verify_session_context_snapshot(previous, incoming, 1000);
    verify_session_context_snapshot({}, incoming, 0);
}

#if FORMAL_ESKF_TEST_NATIVE
#include <cstdio>
#include <cstdlib>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible context witness"); }

float nondet_float() { std::abort(); }

int main() { verify_session_context_witness(); }
#else
int main() { return 0; }
#endif
