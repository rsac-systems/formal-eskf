// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/coordinate_participants.cpp"
#include <bit>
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible coordinate heading witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace coordinate_heading_proof;
    Quaternion const q = std::bit_cast<Quaternion>(std::array<double, 4>{.5, -.5, .5, .5});
    Vector const force = Vector::from_row_major({2., -3., 5.});
    Vector const rotated = Vector::from_row_major({7., 11., -13.});
    auto run = [&](Quaternion attitude, Vector next, double root)
    {
        for (unsigned flags = 0; flags < 16; ++flags)
        {
            for (double retained : {-0., 17., std::numeric_limits<double>::quiet_NaN()})
            {
                Heading value;
                value.m_acceleration = force;
                value.m_state = {retained, -retained, 19., bool(flags & 1), bool(flags & 2), bool(flags & 4)};
                value.m_heading_seed_pending = bool(flags & 8);
                check_coordinate_heading(value, attitude, next, root);
            }
        }
    };
    for (double root :
         {-0., 2., -3., std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
    {
        run(q, rotated, root);
    }
    for (double value : {-0., std::numeric_limits<double>::max(), std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::quiet_NaN()})
    {
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            Vector next = rotated;
            next(axis) = value;
            run(q, next, 2.);
        }
        for (unsigned axis = 0; axis < 4; ++axis)
        {
            auto coefficients = std::bit_cast<std::array<double, 4>>(q);
            coefficients[axis] = value;
            run(std::bit_cast<Quaternion>(coefficients), rotated, 2.);
        }
    }
    std::puts("Coordinate heading native witnesses: pass");
}
