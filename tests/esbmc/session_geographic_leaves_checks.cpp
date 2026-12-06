// SPDX-License-Identifier: BSD-3-Clause

// Execute the same source contracts with the session's concrete proof backend.
#ifdef __clang__
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wkeyword-macro"
#endif
#define main geographic_leaf_unused_main
#if FORMAL_ESKF_PROOF_GEOGRAPHY_LEAF == 0
#include "../../formal/cpp/esbmc/frame_helpers.cpp"
#elif FORMAL_ESKF_PROOF_GEOGRAPHY_LEAF == 1
#include "../../formal/cpp/esbmc/height_datum.cpp"
#elif FORMAL_ESKF_PROOF_GEOGRAPHY_LEAF == 2
#include "../../formal/cpp/esbmc/geodesy.cpp"
#else
#include "../../formal/cpp/esbmc/frame_geography.cpp"
#endif
#undef main
#ifdef __clang__
#pragma clang diagnostic pop
#endif
#include <cstdio>
#include <cstdlib>
#include <limits>

void __ESBMC_assert(bool condition, char const * message)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", message);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Geographic leaf witness satisfies its domain"); }

float nondet_float() { std::abort(); }

double nondet_double() { std::abort(); }

namespace
{
constexpr double values[] = {0., -0., 1., -2., std::numeric_limits<double>::max(), INFINITY, NAN};

template <typename Matrix> Matrix matrix(double base)
{
    Matrix value;
    for (unsigned row = 0; row < Matrix::row_count; ++row)
    {
        for (unsigned column = 0; column < Matrix::column_count; ++column)
        {
            value(row, column) = base + .1 * row - .2 * column;
        }
    }
    return value;
}

#if FORMAL_ESKF_PROOF_GEOGRAPHY_LEAF >= 2
geodesy_proof::Frame frame(bool initialized, double base)
{
    geodesy_proof::Frame result;
    result.m_initialized = initialized;
    result.m_origin_e = matrix<geodesy_proof::Vector>(base);
    result.m_C_ne = matrix<geodesy_proof::Matrix>(base - 2.);
    return result;
}
#endif
} // namespace

int main()
{
#if FORMAL_ESKF_PROOF_GEOGRAPHY_LEAF == 0
    using namespace frame_proof;
    for (double value : values)
    {
        for (double allowance : values)
        {
            verify_precision_scalar(value, allowance, -0.);
            auto source = matrix<Source>(1.);
            source(0, 0) = value;
            verify_precision_matrix(source, allowance, matrix<Destination>(2.));
        }
        auto widened = matrix<Destination>(3.);
        widened(0, 0) = value;
        verify_precision_widening(widened);
        for (unsigned field = 0; field < 4; ++field)
        {
            auto input = matrix<Vector>(1.);
            auto measurement = matrix<Measurement>(2.);
            auto projection = matrix<Projection>(3.);
            auto offset = matrix<Measurement>(4.);
            if (field == 0)
            {
                input(0) = value;
            }
            if (field == 1)
            {
                measurement(0) = value;
            }
            if (field == 2)
            {
                projection(0, 0) = value;
            }
            if (field == 3)
            {
                offset(0) = value;
            }
            verify_frame_observation(input, measurement, projection, offset, {});
        }
    }
#elif FORMAL_ESKF_PROOF_GEOGRAPHY_LEAF == 1
    using namespace datum_proof;
    for (bool initialized : {false, true})
    {
        Datum datum;
        if (initialized)
        {
            __ESBMC_assert(datum.update(1000000, 230., 200.) == Status::success, "Native datum seed");
        }

        verify_datum_reset(datum);
        for (double value : values)
        {
            for (auto time : std::array<std::uint64_t, 6>{0, 999999, 1000000, 1000001, 11000000, UINT64_MAX})
            {
                verify_datum_update(datum, time, value, 100.);
                verify_datum_update(datum, time, 100., value);
            }
            verify_datum_conversion(datum, value, -0.);
        }
    }
#elif FORMAL_ESKF_PROOF_GEOGRAPHY_LEAF == 2
    using namespace geodesy_proof;
    verify_ned_initialization(matrix<Matrix>(2.));
    for (bool initialized : {false, true})
    {
        for (double value : values)
        {
            auto source = frame(initialized, 1.);
            verify_ned_rotation(source, matrix<Matrix>(value));
            for (unsigned field = 0; field < 3; ++field)
            {
                auto input = matrix<Vector>(3.);
                if (field == 0)
                {
                    input(0) = value;
                }
                if (field == 1)
                {
                    source.m_origin_e(1) = value;
                }
                if (field == 2)
                {
                    source.m_C_ne(2, 1) = value;
                }
                verify_ned_position(source, input, matrix<Vector>(4.));
            }
        }
    }
#else
    using namespace geography_frame_proof;
#if FORMAL_ESKF_PROOF_MSL_CONTRACT
    for (bool initialized : {false, true})
    {
        for (unsigned stop = 0; stop <= 4; ++stop)
        {
            for (double value : values)
            {
                Datum datum;
                if (initialized)
                {
                    __ESBMC_assert(datum.update(1, 230., 200.) == Status::success, "Native MSL datum seed");
                }
                auto status = [stop](unsigned stage)
                { return stop == stage ? Status::non_finite_result : Status::success; };
                verify_msl_observation(matrix<Vector>(1.), frame(true, 2.), datum, value, {}, matrix<Vector>(3.),
                                       {25., 121., 230.}, frame(true, 4.), {}, status(0), status(1), status(2),
                                       status(3));
            }
        }
    }
#else
    for (bool source_ready : {false, true})
    {
        for (bool target_ready : {false, true})
        {
            for (double value : values)
            {
                auto source = frame(source_ready, 1.);
                auto target = frame(target_ready, 2.);
                target.m_C_ne(2, 0) = value;
                verify_ned_transform(source, target, {});
            }
        }
    }
#endif
#endif
    std::puts("Session geographic leaf native controls: pass");
}
