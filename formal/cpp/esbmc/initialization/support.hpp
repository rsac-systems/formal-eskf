// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <cstdint>
#include <type_traits>
#include "../covariance_oracle.hpp"
#include <formal_eskf/linalg/backend/cholesky.hpp>
#define private public
#include <formal_eskf/runtime/session/ins_startup.hpp>
#undef private

namespace startup_proof
{
using Scalar = contract_proof::Scalar;

// Full-domain scalar returns for the two-angle seed calculation. These call
// records prove routing and publication, not transcendental-library accuracy.
struct Math : formal_eskf::scalar::StandardMath<Scalar>
{
    struct Unary
    {
        Scalar first, second, argument0, argument1;
        unsigned calls;
#if FORMAL_ESKF_PROOF_GEOGRAPHIC_FRAME
        Scalar third, fourth, argument2, argument3;
#endif

        Scalar operator()(Scalar value)
        {
#if FORMAL_ESKF_PROOF_GEOGRAPHIC_FRAME
            __ESBMC_assert(calls < 4, "Geographic origin uses at most four calls per scalar primitive");
            if (calls == 2)
            {
                ++calls;
                argument2 = value;
                return third;
            }
            if (calls == 3)
            {
                ++calls;
                argument3 = value;
                return fourth;
            }
#else
            __ESBMC_assert(calls < 2, "Startup scalar primitive is called at most twice");
#endif
            if (calls++ == 0)
            {
                argument0 = value;
                return first;
            }
            argument1 = value;
            return second;
        }
    };

    struct Binary
    {
        Scalar first, second, y0, x0, y1, x1;
        unsigned calls;

        Scalar operator()(Scalar y, Scalar x)
        {
            __ESBMC_assert(calls < 2, "Startup binary scalar primitive is called at most twice");
            if (calls++ == 0)
            {
                y0 = y;
                x0 = x;
                return first;
            }
            y1 = y;
            x1 = x;
            return second;
        }
    };

    inline static Unary sin{}, cos{};
#if FORMAL_ESKF_PROOF_SESSION_SOLVE
    // The solver consumes up to three roots. Keep the startup instrumentation
    // unchanged in other profiles; neither return sequence assumes accuracy.
#if FORMAL_ESKF_PROOF_ARITHMETIC_CONTRACT
    static bool is_finite(Scalar value);
    static void record_root(Scalar input, Scalar result, unsigned index);
#endif
    struct Roots
    {
        formal_eskf::verification::ScalarArray<Scalar, 3> results;
        unsigned calls;
        Scalar argument;

        Scalar operator()(Scalar value)
        {
            __ESBMC_assert(calls < FORMAL_ESKF_PROOF_SIZE, "scalar root: bounded return sequence");
            __ESBMC_assert(std::isfinite(value) && value > Scalar{0},
                           "F-SOLVE factor: scalar root receives a finite positive pivot");
            Scalar const result = results[calls];
            argument = value;
#if FORMAL_ESKF_PROOF_ARITHMETIC_CONTRACT
            Math::record_root(value, result, calls);
#endif
            ++calls;
            return result;
        }
    };

    inline static Roots sqrt{};
#else
    inline static Unary sqrt{};
#endif
    inline static Binary hypot{}, atan2{};
};

} // namespace startup_proof

namespace formal_eskf::verification
{
template <>
template <>
struct FixedArrayLinalg<startup_proof::Scalar, NoNormObserver<startup_proof::Scalar>,
                        startup_proof::Math>::storage_type<15, 15>
{
    CovarianceCells<startup_proof::Scalar> values;
};
} // namespace formal_eskf::verification

namespace startup_proof
{

struct Backend
    : formal_eskf::verification::FixedArrayLinalg<Scalar, formal_eskf::verification::NoNormObserver<Scalar>, Math>
{
    template <std::size_t Size, std::size_t Columns>
    static formal_eskf::Status solve_spd(storage_type<Size, Size> const & system,
                                         storage_type<Size, Columns> const & rhs, storage_type<Size, Columns> & output)
    {
        return formal_eskf::linalg::Cholesky<Backend>::template solve<Size, Columns>(system, rhs, output);
    }

    template <typename Number>
    using rebind = std::conditional_t<std::is_same_v<Number, Scalar>, Backend,
                                      formal_eskf::verification::FixedArrayLinalg<Number>>;
};

using Startup = formal_eskf::runtime::InsStartup<Backend>;
using Parameters = Startup::Parameters;
using Imu = Startup::imu_type;
using State = Startup::state_type;
using Covariance = Startup::covariance_type;
using Quaternion = State::quaternion_type;
using Vector = Startup::vector_type;
using Status = formal_eskf::Status;

inline bool same(Scalar a, Scalar b)
{
    using Bits = std::conditional_t<sizeof(Scalar) == 4, std::uint32_t, std::uint64_t>;
    // Preserve signed zero and NaN classification, without a NaN-payload claim.
    return __builtin_bit_cast(Bits, a) == __builtin_bit_cast(Bits, b) || (std::isnan(a) && std::isnan(b));
}

inline bool same_imu(Imu const & a, Imu const & b)
{
    bool equal = true;
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        equal = same(a.specific_force_b(axis), b.specific_force_b(axis)) &&
                same(a.angular_rate_b(axis), b.angular_rate_b(axis)) && equal;
    }
    return equal;
}

inline bool same_parameters(Parameters const & a, Parameters const & b)
{
    bool equal = same(a.gravity, b.gravity) && same(a.minimum_force_ratio, b.minimum_force_ratio) &&
                 same(a.maximum_force_ratio, b.maximum_force_ratio) &&
                 same(a.maximum_angular_rate, b.maximum_angular_rate) &&
                 same(a.filter_time_constant, b.filter_time_constant) && same(a.minimum_interval, b.minimum_interval) &&
                 same(a.minimum_quaternion_norm, b.minimum_quaternion_norm) && same(a.tilt_variance, b.tilt_variance) &&
                 same(a.accelerometer_bias_variance, b.accelerometer_bias_variance) &&
                 same(a.gyroscope_bias_variance, b.gyroscope_bias_variance);
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        equal = same(a.position_variance[axis], b.position_variance[axis]) &&
                same(a.velocity_variance[axis], b.velocity_variance[axis]) && equal;
    }
    return equal;
}

inline bool same_state(State const & a, State const & b)
{
    bool equal = same(a.q_nb.q0(), b.q_nb.q0()) && same(a.q_nb.q1(), b.q_nb.q1()) && same(a.q_nb.q2(), b.q_nb.q2()) &&
                 same(a.q_nb.q3(), b.q_nb.q3());
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        equal = same(a.p_n(axis), b.p_n(axis)) && same(a.v_n(axis), b.v_n(axis)) && same(a.b_a(axis), b.b_a(axis)) &&
                same(a.b_g(axis), b.b_g(axis)) && equal;
    }
    return equal;
}

inline bool same_covariance_cell(Covariance const & a, Covariance const & b, unsigned coefficient)
{
    // Select the witness after traversing the named storage, avoiding two
    // symbolic reference selections through the row and column switches.
    Scalar left[225], right[225];
    covariance_oracle::flatten(a, left);
    covariance_oracle::flatten(b, right);
    return same(left[coefficient], right[coefficient]);
}

// Capture fields without an implicit std::array copy in the oracle. Production
// types and copies are unchanged; the snapshot must not exercise that tool model.
struct Snapshot
{
    Parameters m_parameters;
    Imu m_filtered;
    bool m_collected, m_ready;

    Parameters const & parameters() const { return m_parameters; }
};

inline void capture(Startup const & owner, Snapshot & snapshot)
{
    auto const & a = owner.m_parameters;
    auto & b = snapshot.m_parameters;
    b.gravity = a.gravity;
    b.minimum_force_ratio = a.minimum_force_ratio;
    b.maximum_force_ratio = a.maximum_force_ratio;
    b.maximum_angular_rate = a.maximum_angular_rate;
    b.filter_time_constant = a.filter_time_constant;
    b.minimum_interval = a.minimum_interval;
    b.minimum_quaternion_norm = a.minimum_quaternion_norm;
    b.tilt_variance = a.tilt_variance;
    b.accelerometer_bias_variance = a.accelerometer_bias_variance;
    b.gyroscope_bias_variance = a.gyroscope_bias_variance;
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        b.position_variance[axis] = a.position_variance[axis];
        b.velocity_variance[axis] = a.velocity_variance[axis];
    }
    snapshot.m_filtered = owner.m_filtered;
    snapshot.m_collected = owner.m_collected;
    snapshot.m_ready = owner.m_ready;
}

inline void same_owner(Startup const & a, Snapshot const & b)
{
    __ESBMC_assert(same_parameters(a.m_parameters, b.m_parameters) && same_imu(a.m_filtered, b.m_filtered) &&
                       a.m_collected == b.m_collected && a.m_ready == b.m_ready,
                   "Startup read-only operation preserves parameters, filter and readiness");
}
} // namespace startup_proof
