// SPDX-License-Identifier: BSD-3-Clause
#include "../../formal/cpp/esbmc/session/prior_origin_frame.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible geographic producer witness"); }

float nondet_float() { std::abort(); }

int main()
{
    Unary root{}, sine{}, cosine{};
    root.first = 0.997;
    sine.first = 0.31;
    sine.second = -0.42;
    sine.third = 0.53;
    sine.fourth = -0.64;
    cosine.first = 0.75;
    cosine.second = -0.86;
    cosine.third = 0.97;
    cosine.fourth = -0.18;
    verify_session_geographic_model(sine, 1, -2, 3, -4);
    for (double latitude : {0., -0., 23., 90., -90., 91., double(NAN), double(INFINITY)})
    {
        for (double longitude : {0., 121., -180., 180., 181., double(NAN)})
        {
            for (double height : {-12001., -12000., 456., 100000., 100001., double(NAN)})
            {
                Ned origin;
                check_session_prior_origin_frame(origin, {latitude, longitude, height}, root, sine, cosine);
            }
        }
    }
    for (double value : {0., -0., -1., double(NAN), double(INFINITY)})
    {
        root.first = value;
        Ned origin;
        check_session_prior_origin_frame(origin, {23, 121, 456}, root, sine, cosine);
        for (unsigned call = 0; call < 4; ++call)
        {
            auto altered = sine;
            if (call == 0)
                altered.first = value;
            if (call == 1)
                altered.second = value;
            if (call == 2)
                altered.third = value;
            if (call == 3)
                altered.fourth = value;
            check_session_prior_origin_frame(origin, {23, 121, 456}, cosine, altered, cosine);
        }
    }
    std::puts("Session geographic producer/model native witnesses: pass");
}
