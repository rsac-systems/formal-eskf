// SPDX-License-Identifier: BSD-3-Clause

#define main session_height_unused_main
#if defined(TEST_HEIGHT_DISPATCH)
#include "../../formal/cpp/esbmc/session/height_dispatch.cpp"
#elif defined(TEST_HEIGHT_GEOMETRY)
#include "../../formal/cpp/esbmc/session/height_geometry.cpp"
#else
#include "../../formal/cpp/esbmc/session/height_geographic_reset.cpp"
#endif
#undef main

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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible height witness"); }

float nondet_float() { std::abort(); }

int main()
{
#if defined(TEST_HEIGHT_DISPATCH)
    using namespace height_dispatch_proof;
    Manager manager{height_proof::parameters()};
    manager.m_origin_altitude = 200;
    manager.m_precision.position_m = 0.125;
    manager.m_precision.rotation = 0.25;
    State state;
    state.p_n = Vector::from_row_major({1, 2, 3});
    Frame frame;
    Prediction output, supplied;
    output.altitude = 40;
    supplied.altitude = 60;
    for (unsigned column = 0; column < 15; ++column)
    {
        output.H(0, column) = 2 + column;
        supplied.H(0, column) = 30 + column;
    }
    for (unsigned flags = 0; flags < 8; ++flags)
    {
        Datum datum;
        if (flags & 1)
        {
            __ESBMC_assert(datum.update(1, 50, 40) == Status::success, "Height witness: paired datum initializes");
        }
        Scalar reference = flags & 2 ? std::numeric_limits<Scalar>::quiet_NaN() : Scalar{100};
        for (unsigned code = 0; code < 9; ++code)
        {
            verify_session_height_dispatch(manager, state, frame, datum, reference, (flags & 4) != 0, output, supplied,
                                           static_cast<Status>(code));
        }
    }
#elif defined(TEST_HEIGHT_GEOMETRY)
    using namespace height_geometry_proof;
    Manager manager{height_proof::parameters()};
    manager.m_precision.position_m = 0.125;
    manager.m_precision.rotation = 0.25;
    State state;
    state.p_n = Vector::from_row_major({1, 2, 3});
    Frame frame;
    Datum datum;
    Replies outcomes;
    outcomes.ecef = Vector::from_row_major({4, 5, 6});
    outcomes.geographic = {7, 8, 9};
    outcomes.transform.translation = Vector::from_row_major({10, 11, 12});
    outcomes.converted.translation = Vector::from_row_major({13, 14, 15});
    Transform output;
    for (unsigned failed = 0; failed < 5; ++failed)
    {
        for (unsigned code = 0; code < 9; ++code)
        {
            for (unsigned index = 0; index < 5; ++index)
            {
                outcomes.statuses[index] = index == failed ? static_cast<Status>(code) : Status::success;
            }
            verify_session_height_geometry(manager, state, frame, datum, 100, output, outcomes);
        }
    }
#else
    using namespace height_geographic_reset_proof;
    Manager manager{height_proof::parameters()};
    manager.m_sessions[0].bias.value = 4;
    manager.m_sessions[1].bias.value = 7;
    manager.m_sessions[0].sample_time = 10;
    manager.m_sessions[1].sample_time = 20;
    State state;
    state.p_n = Vector::from_row_major({1, 2, 3});
    auto P = Covariance::identity();
    Frame frame;
    Datum datum;
    Replies outcomes;
    outcomes.altitude = 100;
    outcomes.state.p_n = Vector::from_row_major({11, 12, 13});
    outcomes.ignored_delta = Vector::from_row_major({50, 51, 52});
    for (unsigned row = 0; row < 15; ++row)
    {
        for (unsigned column = 0; column < 15; ++column)
        {
            outcomes.covariance(row, column) = 2 + row * 15 + column;
        }
    }
    for (unsigned failed = 0; failed < 3; ++failed)
    {
        for (unsigned code = 0; code < 9; ++code)
        {
            outcomes.prediction = failed == 0 ? static_cast<Status>(code) : Status::success;
            outcomes.frame = failed == 1 ? static_cast<Status>(code) : Status::success;
            outcomes.reset = failed == 2 ? static_cast<Status>(code) : Status::success;
            unsigned const stage = outcomes.prediction != Status::success ? 0U
                                   : outcomes.frame != Status::success    ? 1U
                                   : outcomes.reset != Status::success    ? 2U
                                                                          : 3U;
            if (stage != FORMAL_ESKF_PROOF_HEIGHT_STAGE)
            {
                continue;
            }
            for (unsigned accumulated = 0; accumulated < 2; ++accumulated)
            {
                Result result;
                result.height_resets = accumulated;
                result.height_delta = 60;
                result.position_delta_n = Vector::from_row_major({3, 5, 7});
                verify_session_geographic_height_reset(manager, state, P, 30, 98, 0.25, result, frame, datum, 80,
                                                       outcomes);
            }
        }
    }
#endif
}
