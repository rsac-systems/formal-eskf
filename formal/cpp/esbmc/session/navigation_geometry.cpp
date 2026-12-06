// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "geographic_frame.hpp"
#include "frame_relation.hpp"

namespace navigation_geometry_proof
{
using namespace geographic_frame_proof;
using Vector = Frame::vector_type;
using Matrix = Ned::matrix_type;

struct Results
{
    Vector ecef;
    Position position;
    Matrix from, to, converted;
    Status first, second, third;
};

Frame const * owner;
Ned const * destination;
Vector const * local;
Results const * replies;
double allowance;
unsigned first_calls, second_calls, conversion_calls;

Matrix product()
{
    Matrix output;
    for (unsigned i = 0; i < 3; ++i)
    {
        for (unsigned j = 0; j < 3; ++j)
        {
            double value = 0.;
            for (unsigned k = 0; k < 3; ++k)
            {
                value += replies->to(i, k) * replies->from(j, k);
            }
            output(i, j) = value;
        }
    }
    return output;
}
} // namespace navigation_geometry_proof

namespace formal_eskf::geodesy
{
template <> Status LocalNed<session_proof::Backend>::ned_to_ecef(vector_type const & input, vector_type & output) const
{
    using namespace navigation_geometry_proof;
    __ESBMC_assert(first_calls++ == 0 && second_calls == 0 && this == &owner->m_working && same_matrix(input, *local),
                   "Navigation geographic lookup widens the complete local position in the working frame");
    if (replies->first == Status::success)
    {
        output = replies->ecef;
    }
    return replies->first;
}

template <>
Status ecef_to_geodetic<session_proof::Backend>(navigation_geometry_proof::Vector const & input,
                                                GeodeticPosition & output)
{
    using namespace navigation_geometry_proof;
    __ESBMC_assert(second_calls++ == 0 && first_calls == 1 && replies->first == Status::success &&
                       same_matrix(input, replies->ecef),
                   "Navigation geographic lookup inverts only the preceding successful ECEF point");
    if (replies->second == Status::success)
    {
        output = replies->position;
    }
    return replies->second;
}

template <> Status LocalNed<session_proof::Backend>::rotation_from_ecef(matrix_type & output) const
{
    using namespace navigation_geometry_proof;
    bool const first = first_calls == 0;
    if (first)
    {
        ++first_calls;
        __ESBMC_assert(this == (owner->m_working.m_initialized ? &owner->m_working : &owner->m_reference),
                       "Navigation directions use the working frame when initialized and known axes otherwise");
    }
    else
    {
        __ESBMC_assert(second_calls++ == 0 && this == destination && replies->first == Status::success,
                       "Navigation directions read the destination only after source axes succeed");
    }
    auto const status = first ? replies->first : replies->second;
    if (status == Status::success)
    {
        output = first ? replies->from : replies->to;
    }
    return status;
}
} // namespace formal_eskf::geodesy

namespace formal_eskf::runtime
{
template <>
Status convert_matrix<session_proof::Backend, session_proof::Backend, 3, 3>(
    navigation_geometry_proof::Matrix const & input, double error, navigation_geometry_proof::Matrix & output)
{
    using namespace navigation_geometry_proof;
    __ESBMC_assert(conversion_calls++ == 0 && first_calls == 1 && second_calls == 1 &&
                       replies->second == Status::success && geographic_frame_proof::same(error, allowance) &&
                       same_matrix(input, product()),
                   "Navigation directions convert destination axes times source transpose with the rotation allowance");
    if (replies->third == Status::success)
    {
        output = replies->converted;
    }
    return replies->third;
}
} // namespace formal_eskf::runtime

void verify_navigation_geographic(geographic_frame_proof::Frame object, navigation_geometry_proof::Vector input,
                                  geographic_frame_proof::Position output, navigation_geometry_proof::Results results)
{
    using namespace navigation_geometry_proof;
    auto const old_owner = object;
    auto const old_input = input;
    auto const old_output = output;
    owner = &object;
    local = &input;
    replies = &results;
    first_calls = second_calls = conversion_calls = 0;
    auto const expected = results.first == Status::success ? results.second : results.first;
    auto const actual = object.geographic(input, output);
    __ESBMC_assert(actual == expected && first_calls == 1 &&
                       second_calls == unsigned(results.first == Status::success) && conversion_calls == 0,
                   "Navigation geographic lookup propagates the first failure without later calls");
    __ESBMC_assert(same_position(output, expected == Status::success ? results.position : old_output) &&
                       same_frame(object, old_owner) && same_matrix(input, old_input),
                   "Navigation geographic lookup publishes only a successful point and retains borrowed owners");
}

void verify_navigation_directions(geographic_frame_proof::Frame object, geographic_frame_proof::Ned target,
                                  navigation_geometry_proof::Matrix output,
                                  formal_eskf::runtime::GeographicPrecision precision,
                                  navigation_geometry_proof::Results results)
{
    using namespace navigation_geometry_proof;
    auto const old_owner = object;
    auto const old_target = target;
    auto const old_output = output;
    owner = &object;
    destination = &target;
    replies = &results;
    allowance = precision.rotation;
    first_calls = second_calls = conversion_calls = 0;
    auto const expected = results.first != Status::success    ? results.first
                          : results.second != Status::success ? results.second
                                                              : results.third;
    auto const actual = object.directions_to(target, output, precision);
    __ESBMC_assert(
        actual == expected && first_calls == 1 && second_calls == unsigned(results.first == Status::success) &&
            conversion_calls == unsigned(results.first == Status::success && results.second == Status::success),
        "Navigation directions stop at the first failure before conversion");
    __ESBMC_assert(same_matrix(output, expected == Status::success ? results.converted : old_output) &&
                       same_frame(object, old_owner) && same_ned(target, old_target),
                   "Navigation directions preserve both frames and publish only a successful converted rotation");
}

#if !FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
