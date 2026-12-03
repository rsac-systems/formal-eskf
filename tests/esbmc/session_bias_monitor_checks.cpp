// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/bias_stability.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible bias stability witness"); }

float nondet_float() { std::abort(); }

namespace
{
using namespace stability_proof;
using Vector = stability_proof::Vector3;

Monitor seeded(std::uint64_t duration = 0, bool learning = true)
{
    Monitor result;
    auto & s = result.m_state;
    s.anchor(0) = Scalar{1};
    s.eligible_us = duration;
    s.last_eligible_us = learning ? 20'000'000 : 0;
    s.estimate_us = 19'000'000;
    s.evaluation_us = 20'000'000;
    s.device_id = 17;
    s.calibration = 3;
    s.stable = duration > stable_time;
    s.learning = learning;
    return result;
}

Conditions eligible()
{
    Conditions c;
    c.enabled = c.tilt_aligned = c.health_available = true;
    c.learning = {true, true, true};
    return c;
}

Vector variance()
{
    Vector v;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        v(axis) = static_cast<Scalar>(1e-5);
    }
    return v;
}

void exercise(Monitor monitor, std::uint64_t estimate, std::uint64_t evaluation, Vector const & bias, Vector const & v,
              Scalar limit, Conditions const & c, Scalar distance)
{
    check_update(monitor, estimate, evaluation, bias, v, limit, c, distance);
}
} // namespace

int main()
{
    Scalar const library_values[]{Scalar{0},
                                  -Scalar{0},
                                  Scalar{1},
                                  Scalar{-1},
                                  std::numeric_limits<Scalar>::max(),
                                  std::numeric_limits<Scalar>::lowest(),
                                  std::numeric_limits<Scalar>::min(),
                                  std::numeric_limits<Scalar>::denorm_min()};
    for (auto a : library_values)
    {
        for (auto b : library_values)
        {
            for (auto c : library_values)
            {
                for (unsigned mask = 0; mask < 8; ++mask)
                {
                    for (unsigned length = 0; length <= 3; ++length)
                    {
                        verify_bias_stability_library(a, b, c, (mask & 1) != 0, (mask & 2) != 0, (mask & 4) != 0,
                                                      length);
                    }
                }
            }
        }
    }

#if !FORMAL_ESKF_PROOF_BIAS_NORM_CONTRACT
    // Full IEEE classes, including overflow and exceptional root returns.
    for (Scalar value : {Scalar{0}, -Scalar{0}, Scalar{1}, std::numeric_limits<Scalar>::max(),
                         std::numeric_limits<Scalar>::denorm_min(), std::numeric_limits<Scalar>::infinity(),
                         std::numeric_limits<Scalar>::quiet_NaN()})
    {
        Vector input;
        input(0) = value;
        input(1) = -value;
        input(2) = Scalar{2};
        verify_bias_stability_norm(input, value);
    }
#endif

    auto bias = seeded().state().anchor;
    auto const base_variance = variance();
    Scalar const limit = static_cast<Scalar>(0.4);
    Scalar const band = static_cast<Scalar>(0.1) * limit;
    for (unsigned mask = 0; mask < 512; ++mask)
    {
        auto c = eligible();
        c.enabled = mask & 1;
        c.tilt_aligned = mask & 2;
        c.health_available = mask & 4;
        c.filter_fault = mask & 8;
        c.held = mask & 16;
        c.takeoff = mask & 32;
        c.learning[0] = mask & 64;
        c.learning[1] = mask & 128;
        c.learning[2] = mask & 256;
        for (auto duration : {std::uint64_t{0}, stable_time, stable_time + 1})
        {
            for (bool learning : {false, true})
            {
                for (Scalar distance : {Scalar{0}, band, std::nextafter(band, Scalar{1})})
                {
                    exercise(seeded(duration, learning), 20'000'001, 20'000'002, bias, base_variance, limit, c,
                             distance);
                }
            }
        }
    }
    for (auto duration : {std::uint64_t{0}, stable_time, stable_time + 1})
    {
        auto object = seeded(duration);
        verify_bias_stability_read(object);
        verify_bias_stability_pause(object);
        verify_bias_stability_reset(object, 23, 5);
        for (auto estimate :
             {std::uint64_t{0}, std::uint64_t{18'000'000}, std::uint64_t{19'000'000}, std::uint64_t{20'000'001}})
        {
            for (auto evaluation : {std::uint64_t{19'000'999}, std::uint64_t{20'000'000}, std::uint64_t{20'000'002}})
            {
                exercise(object, estimate, evaluation, bias, base_variance, limit, eligible(), Scalar{0});
            }
        }
    }
    Scalar const nan = std::numeric_limits<Scalar>::quiet_NaN();
    Scalar const infinity = std::numeric_limits<Scalar>::infinity();
    for (Scalar value : {-Scalar{0}, Scalar{-1}, nan, infinity, static_cast<Scalar>(0.001),
                         std::nextafter(static_cast<Scalar>(0.001), Scalar{0})})
    {
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            auto v = base_variance;
            v(axis) = value;
            exercise(seeded(1), 20'000'001, 20'000'002, bias, v, limit, eligible(), Scalar{0});
            auto b = bias;
            b(axis) = value;
            exercise(seeded(1), 20'000'001, 20'000'002, b, base_variance, limit, eligible(), Scalar{0});
        }
        exercise(seeded(1), 20'000'001, 20'000'002, bias, base_variance, value, eligible(), Scalar{0});
        exercise(seeded(1), 20'000'001, 20'000'002, bias, base_variance, limit, eligible(), value);
    }
    // Construct ratio boundaries in the selected scalar, below the separate
    // maximum-variance ceiling. Equality must invalidate qualification.
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        Vector v;
        for (unsigned i = 0; i < 3; ++i)
        {
            v(i) = static_cast<Scalar>(1e-6);
        }
        Scalar const ratio_limit = Scalar{100} * v(0);
        for (Scalar maximum :
             {std::nextafter(ratio_limit, Scalar{0}), ratio_limit, std::nextafter(ratio_limit, Scalar{1})})
        {
            v(axis) = maximum;
            exercise(seeded(1), 20'000'001, 20'000'002, bias, v, limit, eligible(), Scalar{0});
        }
    }
    // Invalidation clears qualification but retains the consumed epoch. A
    // second evaluation of that estimate must reject without another update.
    auto invalidated = seeded(stable_time + 1);
    auto unavailable = eligible();
    unavailable.health_available = false;
    check_update(invalidated, 20'000'001, 20'000'002, bias, base_variance, limit, unavailable, Scalar{0});
    check_update(invalidated, 20'000'001, 30'000'000, bias, base_variance, limit, eligible(), Scalar{0});

    auto saturated = seeded(std::numeric_limits<std::uint64_t>::max() - 1);
    exercise(saturated, 20'000'001, 20'000'010, bias, base_variance, limit, eligible(), Scalar{0});
    // A pause must remove the predecessor. Resuming never earns skipped time.
    auto sequence = seeded(stable_time);
    check_update(sequence, 20'000'001, 20'000'002, bias, base_variance, limit, eligible(), Scalar{0});
    sequence.pause();
    auto const retained_duration = sequence.state().eligible_us;
    check_update(sequence, 30'000'000, 30'000'001, bias, base_variance, limit, eligible(), Scalar{0});
    __ESBMC_assert(sequence.state().eligible_us == retained_duration,
                   "Resumed bias monitoring earns no paused duration");
}
