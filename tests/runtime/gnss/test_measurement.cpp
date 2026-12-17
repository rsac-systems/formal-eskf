/*
 * formal-eskf is freely redistributable under the BSD 3-Clause License.
 * See the file "LICENSE" for information on usage and redistribution of this
 * file.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <array>
#include <bit>
#include <cmath>
#include <limits>

#include <formal_eskf/runtime/fusion/navigation.hpp>
#include "test_backend.hpp"
#include "test_cases.hpp"
#include "correction_reference.hpp"
#include "test_support.hpp"

namespace
{
using formal_eskf::Status;
using formal_eskf::runtime::FusionDecision;
using Ins = formal_eskf::configuration::Ins;
using Context = formal_eskf::test::Context;

template <typename Matrix> bool same_bits(Matrix const & a, Matrix const & b)
{
    using bytes_type = std::array<std::byte, sizeof(typename Matrix::value_type)>;
    for (std::size_t row = 0U; row < Matrix::row_count; ++row)
    {
        for (std::size_t column = 0U; column < Matrix::column_count; ++column)
        {
            if (std::bit_cast<bytes_type>(a(row, column)) != std::bit_cast<bytes_type>(b(row, column)))
            {
                return false;
            }
        }
    }

    return true;
}

template <typename State> bool same_state(State const & a, State const & b)
{
    return same_bits(a.p_n, b.p_n) && same_bits(a.v_n, b.v_n) && same_bits(a.b_a, b.b_a) && same_bits(a.b_g, b.b_g) &&
           same_bits(a.q_nb.coefficients(), b.q_nb.coefficients());
}

template <typename Linalg> struct GnssMeasurementFixture
{
    using value_type = typename Linalg::value_type;
    using state_type = Ins::NominalState<Linalg>;
    using covariance_type = formal_eskf::linalg::Matrix<Linalg, 15U, 15U>;
    using noise_type = formal_eskf::linalg::Matrix<Linalg, 3U, 3U>;
    using vector_type = formal_eskf::linalg::Vector<Linalg, 3U>;
    state_type state{};
    covariance_type P = covariance_type::identity() * value_type{3};
    noise_type V = noise_type::identity();
    vector_type velocity;
    value_type gate = value_type{1}; // S=4, limit=2, exactly representable boundaries.
    value_type minimum_norm = static_cast<value_type>(1e-6);
    formal_eskf::runtime::GnssVelocityConditions<value_type> conditions{true, value_type{0.25}, value_type{0.5}};

    GnssMeasurementFixture()
    {
        velocity(0U) = value_type{0.5};
        velocity(1U) = value_type{-0.5};
        velocity(2U) = value_type{-10};
    }

    template <bool Height = false>
    auto fuse(state_type & output, covariance_type & output_P, Ins::BiasUpdate const & permissions = {},
              value_type deadzone = 0) const
    {
        if constexpr (Height)
        {
            return formal_eskf::runtime::fuse_height(state, P, velocity(2), V(0, 0), minimum_norm, gate,
                                                     conditions.bad_vertical_acceleration, output, output_P,
                                                     permissions, deadzone);
        }
        else
        {
            return formal_eskf::runtime::fuse_gnss_velocity(state, P, velocity, V, minimum_norm, gate, conditions,
                                                            output, output_P, permissions);
        }
    }
};

enum class LimitFault
{
    root,
    product
};

template <typename Base, LimitFault Fault> struct LimitMath : Base
{
    using value_type = typename Base::value_type;

    static value_type sqrt(value_type)
    {
        using limits = std::numeric_limits<value_type>;
        return Fault == LimitFault::root ? limits::infinity() : limits::max();
    }
};

template <typename Linalg, LimitFault Fault> struct LimitBackend : Linalg
{
    using scalar_math_type = LimitMath<typename Linalg::scalar_math_type, Fault>;
};

template <typename Linalg, std::size_t M> struct ReferenceFixture
{
    using value_type = typename Linalg::value_type;
    using state_type = typename GnssMeasurementFixture<Linalg>::state_type;
    using covariance_type = typename GnssMeasurementFixture<Linalg>::covariance_type;
    static constexpr std::size_t size = 15U;
    // Used through dependent fixture types in the test/oracle templates.
    // cppcheck-suppress unusedStructMember
    static constexpr std::size_t measurement_size = M;
    // Used through dependent fixture types in the test/oracle templates.
    // cppcheck-suppress unusedStructMember
    static constexpr std::size_t attitude_offset = 6U;
    // Used through dependent fixture types in the test/oracle templates.
    // cppcheck-suppress unusedStructMember
    static constexpr bool is_ins = true;
    state_type state;
    covariance_type P;
    formal_eskf::linalg::Matrix<Linalg, M, 15U> H;
    formal_eskf::linalg::Matrix<Linalg, M, M> V;
    formal_eskf::linalg::Vector<Linalg, M> r;
};

template <typename Linalg, bool Height>
auto reference_fixture(GnssMeasurementFixture<Linalg> const & f, typename Linalg::value_type selected_down)
{
    constexpr std::size_t m = Height ? 1U : 3U;
    ReferenceFixture<Linalg, m> result;
    result.state = f.state;
    result.P = f.P;
    for (std::size_t row = 0; row < m; ++row)
    {
        result.H(row, Height ? 2U : 3U + row) = typename Linalg::value_type{1};
        result.r(row) = Height || row == 2U ? selected_down : f.velocity(row) - f.state.v_n(row);
        for (std::size_t column = 0; column < m; ++column)
        {
            result.V(row, column) = Height ? typename Linalg::value_type{1} : f.V(row, column);
        }
    }

    return result;
}

template <typename Linalg> void velocity_exception(Context & test, std::string_view profile)
{
    using F = GnssMeasurementFixture<Linalg>;
    using T = typename F::value_type;
    auto const below = std::nextafter(T{2}, T{0});
    auto const above = std::nextafter(T{2}, std::numeric_limits<T>::infinity());
    for (bool fault : {false, true})
    {
        for (T accuracy : {T{0}, std::nextafter(T{0.5}, T{0}), T{0.5}, std::nextafter(T{0.5}, T{1})})
        {
            for (T north : {T{0}, below, T{2}, above})
            {
                for (T east : {T{0}, below, T{2}, above})
                {
                    for (T down : {T{-10}, -above, T{-2}, -below, T{0}, below, T{2}, above, T{10}})
                    {
                        F f;
                        f.conditions = {fault, accuracy, T{0.5}};
                        f.velocity = F::vector_type::from_row_major({north, east, down});
                        auto state = f.state;
                        auto P = f.P;
                        auto const result = f.fuse(state, P);
                        bool const rejected = north > T{2} || east > T{2} || std::abs(down) > T{2};
                        bool const limited =
                            fault && accuracy < T{0.5} && north < T{2} && east < T{2} && std::abs(down) > T{2};
                        T const selected = limited ? std::copysign(T{2}, down) : down;
                        test.expect(result.fusion.status == Status::success && result.fusion.diagnostics_valid &&
                                        result.innovation_limited == limited &&
                                        result.fusion.decision ==
                                            (rejected && !limited ? FusionDecision::rejected : FusionDecision::fused) &&
                                        result.fusion_innovation(2) == selected &&
                                        result.fusion.innovation(2) == down &&
                                        result.fusion.test_ratio(2) == down * down / T{4} &&
                                        result.fusion_innovation(0) == north && result.fusion_innovation(1) == east,
                                    profile,
                                    "independent strict conjunction covers both horizontal neighbours, Down signs and "
                                    "receiver accuracy");

                        if (rejected && !limited)
                        {
                            test.expect(same_state(state, f.state) && same_bits(P, f.P), profile,
                                        "raw group rejection preserves all outputs");
                        }
                        else
                        {
                            test.expect(state.v_n(2) == T{0.75} * selected, profile,
                                        "exact dyadic gain applies only selected residual");
                        }
                    }
                }
            }
        }
    }

    for (bool fault : {false, true})
    {
        for (bool maximum : {false, true})
        {
            for (T value : {T{-1}, T{0}, std::numeric_limits<T>::quiet_NaN(), std::numeric_limits<T>::infinity(),
                            -std::numeric_limits<T>::infinity()})
            {
                if (!maximum && value == T{0})
                {
                    continue;
                }

                F f;
                f.conditions.bad_vertical_acceleration = fault;
                (maximum ? f.conditions.maximum_speed_accuracy : f.conditions.speed_accuracy) = value;
                auto state = f.state;
                auto P = f.P;
                auto const result = f.fuse(state, P);
                test.expect(result.fusion.status ==
                                    (std::isfinite(value) ? Status::domain_error : Status::non_finite_input) &&
                                result.fusion.decision == FusionDecision::failed && !result.fusion.diagnostics_valid &&
                                same_state(state, f.state) && same_bits(P, f.P),
                            profile, "accuracy domain checked independently of held fault");
            }
        }
    }
}

template <typename Linalg, bool Height>
void publication_fixture(Context & test, std::string_view profile, bool limited);

template <typename Linalg> void signed_diagnostics(Context & test, std::string_view profile)
{
    publication_fixture<Linalg, false>(test, profile, true);
    publication_fixture<Linalg, true>(test, profile, true);
    using F = GnssMeasurementFixture<Linalg>;
    using T = typename F::value_type;
    for (T down : {T{-10}, T{10}})
    {
        F f;
        f.velocity(2) = down;
        f.P(9, 5) = f.P(5, 9) = T{0.25};
        // S upper 2x2 = [[4,1],[1,4.25]] with exact dyadic Cholesky [2,0; .5,2].
        f.V(0, 1) = f.V(1, 0) = T{1};
        f.V(1, 1) = T{1.25};
        test.expect(F::state_type::quaternion_type::from_coefficients(T{0.5}, T{0.5}, T{0.5}, T{0.5}, T{0.125},
                                                                      f.state.q_nb) == Status::success,
                    profile, "exact nonidentity unit attitude fixture");

        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            f.state.b_a(axis) = static_cast<T>(axis + 1U) / T{8};
            f.state.b_g(axis) = -static_cast<T>(axis + 1U) / T{16};
        }

        f.state.p_n(0) = T{2};
        f.state.p_n(1) = T{-3};
        auto const prior = f;
        auto const check = formal_eskf::runtime::check_gnss_velocity(f.state, f.P, f.velocity, f.V, f.minimum_norm,
                                                                     f.gate, f.conditions);
        auto output = f.state;
        auto output_P = f.P;
        auto const result = f.fuse(output, output_P);
        T const selected = down < T{0} ? T{-2} : T{2};
        auto const independent = reference_fixture<Linalg, false>(f, selected);
        auto const oracle = formal_eskf::test::reference::reference_correction(independent, ESKF_RESET_APPROX != 0);
        test.expect(check.gate.status == Status::success && check.gate.diagnostics_valid && check.innovation_limited &&
                        check.gate.passed() && same_state(f.state, prior.state) && same_bits(f.P, prior.P) &&
                        same_bits(check.gate.innovation, result.fusion.innovation) &&
                        same_bits(check.fusion_innovation, result.fusion_innovation) &&
                        result.fusion.decision == FusionDecision::fused && result.fusion.innovation(2) == down &&
                        result.fusion_innovation(2) == selected &&
                        formal_eskf::test::reference::matches_reference(independent, oracle, output, output_P, T{0}),
                    profile, "check-only is pure; independent dyadic correlated solve/Joseph verifies bounded result");
    }

    for (bool fault : {false, true})
    {
        for (T down : {T{-10}, T{-2}, T{0}, T{2}, T{10}})
        {
            F fixture;
            auto output = fixture.state;
            auto output_P = fixture.P;
            auto const result = formal_eskf::runtime::fuse_height(fixture.state, fixture.P, down, T{1},
                                                                  fixture.minimum_norm, T{1}, fault, output, output_P);
            bool const rejected = std::abs(down) > T{2};
            bool const limited = fault && rejected;
            T const expected = limited ? (down < T{0} ? T{-2} : T{2}) : down;
            test.expect(result.fusion.status == Status::success && result.innovation_limited == limited &&
                            result.fusion.decision ==
                                (rejected && !fault ? FusionDecision::rejected : FusionDecision::fused) &&
                            result.fusion_innovation(0U) == expected && result.fusion.innovation(0U) == down,
                        profile, "height exception requires fault and rejection, with symmetric sign handling");
            test.expect(output.p_n(2U) == (rejected && !fault ? T{0} : T{0.75} * expected), profile,
                        "height correction actually applies bounded innovation");
        }
    }

    bool exercised = false;
    for (unsigned variance = 4U; variance < 64U && !exercised; ++variance)
    {
        F fixture;
        T const S = static_cast<T>(variance);
        T const limit = std::sqrt(S);
        // Seek an IEEE-754 sqrt whose square rounds just outside the gate.
        if (limit * limit / S <= T{1})
        {
            continue;
        }

        fixture.V = F::noise_type::identity() * (S - T{3});
        fixture.velocity(2U) = T{-100};
        auto output = fixture.state;
        auto output_P = fixture.P;
        auto const result = fixture.fuse(output, output_P);
        test.expect(result.fusion.decision == FusionDecision::fused && result.innovation_limited &&
                        result.fusion_innovation(2U) == -limit,
                    profile, "rounded boundary is not incorrectly rejected by a second gate");

        exercised = true;
    }

    test.expect(exercised, profile, "floating-point boundary fixture is exercised");
}

template <typename Linalg> void height_deadzone(Context & test, std::string_view profile)
{
    using F = GnssMeasurementFixture<Linalg>;
    using T = typename F::value_type;
    // P_DD=3, R=1: S=4, K_D=3/4; a 5-sigma gate ends at +/-10 m.
    for (bool fault : {false, true})
    {
        for (T residual : {T{-12}, T{-4}, T{0}, T{2}, T{4}, T{6}, T{10}, T{12}})
        {
            F fixture;
            auto output = fixture.state;
            auto output_P = fixture.P;
            auto const result =
                formal_eskf::runtime::fuse_height(fixture.state, fixture.P, residual, T{1}, fixture.minimum_norm, T{5},
                                                  fault, output, output_P, {}, T{4});
            bool const rejected = std::abs(residual) > T{10};
            bool const limited = rejected && fault;
            T const bounded = limited ? (residual < 0 ? T{-10} : T{10}) : residual;
            T const selected = bounded > 0 ? std::max(T{0}, bounded - T{4}) : bounded;
            bool const fused = !rejected || fault;
            test.expect(result.fusion.status == Status::success && result.fusion.diagnostics_valid &&
                            result.fusion.innovation(0U) == residual &&
                            result.fusion.test_ratio(0U) == residual * residual / T{100} &&
                            result.fusion_innovation(0U) == selected && result.innovation_limited == limited &&
                            result.fusion.decision == (fused ? FusionDecision::fused : FusionDecision::rejected),
                        profile, "positive-only deadzone follows raw gating and the acceleration-fault limit");
            test.expect(output.p_n(2U) == (fused ? T{0.75} * selected : T{0}) &&
                            output_P(2U, 2U) == (fused ? T{0.75} : T{3}),
                        profile, "zero residual still performs covariance correction; raw rejection preserves state/P");

            for (std::size_t row = 0; row < 15; ++row)
            {
                for (std::size_t column = 0; column < 15; ++column)
                {
                    T const expected = row != column ? T{0} : row == 2U && fused ? T{0.75} : T{3};
                    test.expect(output_P(row, column) == expected, profile,
                                "independent exact scalar Joseph leaves every unobserved block unchanged");
                }
            }
        }
    }

    for (T deadzone : {T{0}, std::nextafter(T{2}, T{0}), T{2}, std::nextafter(T{2}, T{3}), T{4}})
    {
        F f;
        auto state = f.state;
        auto P = f.P;
        auto const result = formal_eskf::runtime::fuse_height(f.state, f.P, T{2}, T{1}, f.minimum_norm, T{1}, false,
                                                              state, P, {}, deadzone);
        T const selected = deadzone < T{2} ? T{2} - deadzone : T{0};
        test.expect(result.fusion.decision == FusionDecision::fused && !result.innovation_limited &&
                        result.fusion_innovation(0) == selected && state.p_n(2) == T{0.75} * selected &&
                        P(2, 2) == T{0.75},
                    profile, "positive deadzone threshold neighbours change residual but still update covariance");
    }
}

Ins::BiasUpdate bias_permissions(unsigned mask)
{
    Ins::BiasUpdate permission;
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        permission.accelerometer[axis] = (mask & (1U << axis)) != 0U;
        permission.gyroscope[axis] = (mask & (1U << (axis + 3U))) != 0U;
    }

    return permission;
}

enum class RecoveryStop
{
    rejection,
    limit,
    correction
};

template <bool Height, typename Linalg, typename Check>
void check_rollback(Context & test, std::string_view profile, GnssMeasurementFixture<Linalg> const & prior,
                    typename Linalg::value_type deadzone, Check check)
{
    using T = typename Linalg::value_type;
    for (unsigned mask = 0; mask < 64U; ++mask)
    {
        auto const permission = bias_permissions(mask);
        for (unsigned aliases = 0; aliases < 4U; ++aliases)
        {
            auto f = prior;
            auto state = prior.state;
            state.p_n(0) = T{99};
            auto P = prior.P * T{2};
            auto & target = (aliases & 1U) ? f.state : state;
            auto & target_P = (aliases & 2U) ? f.P : P;
            auto const before = target;
            auto const before_P = target_P;

            auto const result = f.template fuse<Height>(target, target_P, permission, deadzone);
            check(result);
            test.expect(same_state(target, before) && same_bits(target_P, before_P) &&
                            same_state(f.state, prior.state) && same_bits(f.P, prior.P) &&
                            same_bits(f.velocity, prior.velocity) && same_bits(f.V, prior.V),
                        profile, "unapplied recovery preserves both outputs and the complete prior");
        }
    }
}

template <typename Linalg, bool Height>
void check_unapplied_recovery(Context & test, std::string_view profile, RecoveryStop stop)
{
    using F = GnssMeasurementFixture<Linalg>;
    using T = typename F::value_type;
    constexpr std::size_t down = Height ? 0U : 2U;
    bool const rejected = stop == RecoveryStop::rejection;
    bool const limited = stop == RecoveryStop::correction;

    T const residual = stop == RecoveryStop::limit ? T{-10} : T{20};
    T const deadzone = Height && limited ? T{8} : T{0};

    F prior;
    prior.gate = stop == RecoveryStop::limit ? T{2} : T{8};
    prior.velocity(2) = residual;
    prior.conditions.bad_vertical_acceleration = !rejected;
    if (limited)
    {
        // For E = max_exponent, the Down/attitude block has determinant
        // 3 * 2^(E-3) - 2^(E-2) > 0. S = 4, so K_theta = 2^(E/2-3).
        // Even the smaller selected residual (8) overflows ||delta_theta||^2.
        constexpr int exponent = std::numeric_limits<T>::max_exponent;
        constexpr std::size_t observed = Height ? 2U : 5U;
        prior.P(6, 6) = std::ldexp(T{1}, exponent - 3);
        prior.P(6, observed) = prior.P(observed, 6) = std::ldexp(T{1}, exponent / 2 - 1);
    }

    // The limit selects 16. The height deadzone removes 8 before correction.
    T const selected = limited ? (Height ? T{8} : T{16}) : residual;
    T const ratio = stop == RecoveryStop::limit ? T{6.25} : T{1.5625};
    check_rollback<Height>(
        test, profile, prior, deadzone,
        [&](auto const & result)
        {
            auto const & raw = result.fusion;
            test.expect(raw.status == (rejected ? Status::success : Status::non_finite_result) &&
                            raw.decision == (rejected ? FusionDecision::rejected : FusionDecision::failed) &&
                            raw.diagnostics_valid && raw.innovation(down) == residual &&
                            raw.innovation_variance(down) == T{4} && raw.test_ratio(down) == ratio &&
                            result.innovation_limited == limited && result.fusion_innovation(down) == selected,
                        profile, "unapplied recovery distinguishes raw, limited and selected innovations");
            if constexpr (!Height)
            {
                for (std::size_t axis = 0; axis < 2; ++axis)
                {
                    T const horizontal_ratio = stop == RecoveryStop::limit ? T{1} / T{64} : T{1} / T{1024};
                    test.expect(raw.innovation(axis) == prior.velocity(axis) && raw.innovation_variance(axis) == T{4} &&
                                    raw.test_ratio(axis) == horizontal_ratio &&
                                    result.fusion_innovation(axis) == prior.velocity(axis),
                                profile, "vertical recovery preserves horizontal diagnostics on every exit");
                }
            }
        });
}

template <typename Linalg, bool Height> void invalid_recovery_inputs(Context & test, std::string_view profile)
{
    using F = GnssMeasurementFixture<Linalg>;
    using T = typename F::value_type;
    auto const inf = std::numeric_limits<T>::infinity();
    auto const nan = std::numeric_limits<T>::quiet_NaN();
    auto check = [&](F const & prior, Status expected, T deadzone = T{0})
    {
        check_rollback<Height>(
            test, profile, prior, deadzone,
            [&](auto const & result)
            {
                auto const & raw = result.fusion;
                test.expect(raw.decision == FusionDecision::failed && raw.status == expected &&
                                !raw.diagnostics_valid && !result.innovation_limited,
                            profile, "invalid input or gate arithmetic fails before publishing any gate evidence");
            });
    };

    F measurement;
    measurement.velocity(2) = nan;
    check(measurement, Status::non_finite_input);
    measurement.velocity(2) = std::numeric_limits<T>::max();
    check(measurement, Status::non_finite_result);

    F gate;
    gate.gate = T{0};
    check(gate, Status::domain_error);
    gate.gate = inf;
    check(gate, Status::non_finite_input);

    F covariance;
    covariance.P(0, 0) = nan;
    check(covariance, Status::non_finite_input);

    F variance;
    variance.V(0, 0) = T{-1};
    check(variance, Status::domain_error);

    F norm;
    norm.minimum_norm = T{2};
    check(norm, Status::domain_error);
    if constexpr (Height)
    {
        norm.P(2, 2) = T{0};
        check(norm, Status::domain_error);
        check(F{}, Status::domain_error, T{-1});
        check(F{}, Status::non_finite_input, inf);
        check(F{}, Status::non_finite_input, nan);
    }
    else
    {
        F speed;
        speed.conditions.speed_accuracy = T{-1};
        check(speed, Status::domain_error);
        speed.conditions.speed_accuracy = nan;
        check(speed, Status::non_finite_input);

        F limit;
        limit.conditions.maximum_speed_accuracy = T{0};
        check(limit, Status::domain_error);
        limit.conditions.maximum_speed_accuracy = inf;
        check(limit, Status::non_finite_input);

        // Positive diagonal but indefinite S. Limiting Down cannot bypass Cholesky.
        F indefinite;
        indefinite.P(3, 3) = T{0};
        indefinite.V(0, 1) = indefinite.V(1, 0) = T{8};
        check_rollback<false>(
            test, profile, indefinite, T{0},
            [&](auto const & result)
            {
                auto const & raw = result.fusion;
                test.expect(raw.decision == FusionDecision::failed && raw.status == Status::not_positive_definite &&
                                raw.diagnostics_valid && result.innovation_limited && raw.innovation(2) == T{-10} &&
                                result.fusion_innovation(2) == T{-2},
                            profile, "failed solve retains both the rejected raw residual and the selected limit");
            });
    }
}

template <typename Linalg> void failures(Context & test, std::string_view profile)
{
    for (auto const stop : {RecoveryStop::rejection, RecoveryStop::correction})
    {
        check_unapplied_recovery<Linalg, false>(test, profile, stop);
        check_unapplied_recovery<Linalg, true>(test, profile, stop);
    }

    // Fault injection checks propagation, without assuming standard sqrt can fail here.
    using BadRoot = LimitBackend<Linalg, LimitFault::root>;
    using BadProduct = LimitBackend<Linalg, LimitFault::product>;
    check_unapplied_recovery<BadRoot, false>(test, profile, RecoveryStop::limit);
    check_unapplied_recovery<BadRoot, true>(test, profile, RecoveryStop::limit);
    check_unapplied_recovery<BadProduct, false>(test, profile, RecoveryStop::limit);
    check_unapplied_recovery<BadProduct, true>(test, profile, RecoveryStop::limit);

    invalid_recovery_inputs<Linalg, false>(test, profile);
    invalid_recovery_inputs<Linalg, true>(test, profile);
}

template <typename Linalg, bool Height> void publication_fixture(Context & test, std::string_view profile, bool limited)
{
    using F = GnssMeasurementFixture<Linalg>;
    using T = typename F::value_type;
    for (bool fault : {false, true})
    {
        if (limited && !fault)
        {
            continue;
        }

        for (unsigned mask = 0; mask < 64U; ++mask)
        {
            for (unsigned aliases = 0; aliases < 4U; ++aliases)
            {
                F f;
                f.velocity(2) = limited ? T{-10} : T{1};
                f.conditions.bad_vertical_acceleration = fault;
                for (std::size_t axis = 0; axis < 6U; ++axis)
                {
                    auto const coefficient = static_cast<T>(axis + 1U) / T{16};
                    f.P(9U + axis, Height ? 2U : 5U) = coefficient;
                    f.P(Height ? 2U : 5U, 9U + axis) = coefficient;
                }

                f.V(0, 1) = f.V(1, 0) = T{1};
                f.V(1, 1) = T{1.25};
                auto const permission = bias_permissions(mask);

                test.expect(F::state_type::quaternion_type::from_coefficients(T{0.5}, T{0.5}, T{0.5}, T{0.5}, T{0.125},
                                                                              f.state.q_nb) == Status::success,
                            profile, "exact nonidentity unit attitude fixture");

                for (std::size_t axis = 0; axis < 3; ++axis)
                {
                    f.state.b_a(axis) = static_cast<T>(axis + 1U) / T{8};
                    f.state.b_g(axis) = -static_cast<T>(axis + 1U) / T{16};
                }

                f.state.p_n(0) = T{2};
                f.state.p_n(1) = T{-3};
                auto const independent = reference_fixture<Linalg, Height>(f, limited ? T{-2} : T{1});
                auto const expected =
                    formal_eskf::test::reference::reference_correction(independent, ESKF_RESET_APPROX != 0, permission);
                auto generic_state = f.state;
                auto generic_P = f.P;
                auto const generic =
                    formal_eskf::runtime::fuse_measurement(f.state, f.P, independent.r, independent.H, independent.V,
                                                           f.minimum_norm, T{1}, generic_state, generic_P, permission);
                auto state = f.state;
                auto P = f.P;
                auto const before = f;
                auto & target = (aliases & 1U) ? f.state : state;
                auto & target_P = (aliases & 2U) ? f.P : P;
                auto const result = f.template fuse<Height>(target, target_P, permission);
                test.expect(
                    generic.decision == FusionDecision::fused && result.fusion.decision == FusionDecision::fused &&
                        result.innovation_limited == limited &&
                        formal_eskf::test::reference::matches_reference(independent, expected, target, target_P,
                                                                        T{0}) &&
                        formal_eskf::test::reference::matches_reference(independent, expected, generic_state, generic_P,
                                                                        T{0}) &&
                        same_state(target, generic_state) && same_bits(target_P, generic_P),
                    profile,
                    "independent dyadic correlated oracle verifies selected-residual generic/navigation agreement and "
                    "all six bias permissions");
                test.expect(((aliases & 1U) || same_state(f.state, before.state)) &&
                                ((aliases & 2U) || same_bits(f.P, before.P)) &&
                                same_bits(f.velocity, before.velocity) && same_bits(f.V, before.V),
                            profile, "all alias arrangements preserve borrowed storage");
            }
        }
    }
}

template <typename Linalg> void ordinary(Context & test, std::string_view profile)
{
    publication_fixture<Linalg, false>(test, profile, false);
    publication_fixture<Linalg, true>(test, profile, false);
}

} // namespace

int main(int argc, char ** argv)
{
    formal_eskf::test::configure_backend_test();
    using F = formal_eskf::test::Backend<float>;
    using D = formal_eskf::test::Backend<double>;
    using formal_eskf::test::Case;
    Case const cases[]{
        {"TC-R-GNSS-VERTICAL-RECOVERY-01", "binary32", velocity_exception<F>},
        {"TC-R-GNSS-VERTICAL-RECOVERY-01", "binary64", velocity_exception<D>},
        {"TC-R-GNSS-VERTICAL-RECOVERY-02", "binary32", signed_diagnostics<F>},
        {"TC-R-GNSS-VERTICAL-RECOVERY-02", "binary64", signed_diagnostics<D>},
        {"TC-R-GNSS-VERTICAL-RECOVERY-03", "binary32", height_deadzone<F>},
        {"TC-R-GNSS-VERTICAL-RECOVERY-03", "binary64", height_deadzone<D>},
        {"TC-R-GNSS-VERTICAL-RECOVERY-04", "binary32", failures<F>},
        {"TC-R-GNSS-VERTICAL-RECOVERY-04", "binary64", failures<D>},
        {"TC-R-GNSS-VERTICAL-RECOVERY-05", "binary32", ordinary<F>},
        {"TC-R-GNSS-VERTICAL-RECOVERY-05", "binary64", ordinary<D>},
    };
    return formal_eskf::test::run_cases(cases, argc, argv);
}
