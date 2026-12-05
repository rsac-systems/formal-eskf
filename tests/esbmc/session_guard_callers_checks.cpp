// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/guard_callers.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Feasible guard caller fixture"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace guard_caller_proof;
    Covariance covariance, previous;
    Replies base{};
    base.admission = base.correction = Status::success;
    base.rotation = Rotation::from_row_major({0.3, -0.2, 1., 0.4, 0.5, -2., 0.1, -0.7, 3.});
    base.variance = 2.;
    for (unsigned row = 0; row < 15; ++row)
    {
        base.cross(row) = 1. + row;
        base.delta(row) = -7. - row;
        for (unsigned column = 0; column < 15; ++column)
        {
            covariance(row, column) = row * 15. + column;
            previous(row, column) = -100. - row * 15. - column;
            base.covariance(row, column) = 1000. + row * 15. + column;
        }
    }
    for (unsigned block = 0; block < 2; ++block)
    {
        base.projected[block] = Vector::from_row_major({1. + block, -2., 0.});
        base.working[block] = Vector::from_row_major({-3., 2. + block, -0.});
    }
    Quaternion attitude;
    auto const rotation = base.rotation;
    unsigned count = 0;
    for (unsigned mask = 0; mask < 64; ++mask)
    {
        std::array<bool, 6> selected{};
        for (unsigned axis = 0; axis < 6; ++axis)
        {
            selected[axis] = (mask & (1U << axis)) != 0;
        }
        for (unsigned axis = 0; axis < 8; ++axis)
        {
            verify_continuity_guard_caller(covariance, previous, rotation, attitude, selected, axis, 1., 0.2, base);
            ++count;
        }
    }
    double const values[]{0.,
                          -0.,
                          -1.,
                          1.,
                          std::nextafter(1., 0.),
                          std::nextafter(1., INFINITY),
                          2.,
                          std::numeric_limits<double>::denorm_min(),
                          std::numeric_limits<double>::max(),
                          INFINITY,
                          -INFINITY,
                          NAN};
    std::array<bool, 6> const selected{true, true, true, true, true, true};
    for (double value : values)
    {
        for (Status status : {Status::success, Status::domain_error, Status::non_finite_result})
        {
            auto reply = base;
            reply.correction = status;
            reply.variance = value;
            verify_continuity_guard_caller(covariance, previous, rotation, attitude, selected, 5, 1., 0.2, reply);
            reply.variance = base.variance;
            verify_continuity_guard_caller(covariance, previous, rotation, attitude, selected, 5, value, 0.2, reply);
            verify_continuity_guard_caller(covariance, previous, rotation, attitude, selected, 5, 1., value, reply);
            reply.projected[0](2) = value;
            reply.working[1](0) = value;
            reply.rotation(2, 1) = value;
            verify_continuity_guard_caller(covariance, previous, rotation, attitude, selected, 5, 1., 0.2, reply);
            reply.admission = status;
            auto basis_value = rotation;
            basis_value(2, 1) = value;
            auto q = std::bit_cast<Quaternion>(std::array<double, 4>{1., value, 0., 0.});
            static_assert(sizeof(Quaternion) == sizeof(std::array<double, 4>));
            verify_continuity_guard_caller(covariance, previous, basis_value, q, selected, 0, 1., 0.2, reply);
            count += 5;
        }
    }
    std::printf("Guard caller witnesses: %u\n", count);
}
