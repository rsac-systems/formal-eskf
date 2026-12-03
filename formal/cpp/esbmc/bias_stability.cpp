// SPDX-License-Identifier: BSD-3-Clause

#include "initialization/support.hpp"
#include <algorithm>
#include <array>
#include <initializer_list>
#include <limits>

namespace stability_models
{
// The verifier library lacks initializer-list extrema and all_of. These are
// finite-input sequential models, qualified separately from the owner. The
// finite precondition is asserted at each call, never assumed for monitor inputs.
template <typename T> T bias_min(std::initializer_list<T> values)
{
    __ESBMC_assert(values.size() > 0, "Bias extrema require a nonempty list");
    auto next = values.begin();
    T result = *next++;
    __ESBMC_assert(std::isfinite(result), "Bias extrema require finite inputs before ordering");
    for (; next != values.end(); ++next)
    {
        __ESBMC_assert(std::isfinite(*next), "Bias extrema require finite inputs before ordering");
        if (*next < result)
        {
            result = *next;
        }
    }
    return result;
}

template <typename T> T bias_max(std::initializer_list<T> values)
{
    __ESBMC_assert(values.size() > 0, "Bias extrema require a nonempty list");
    auto next = values.begin();
    T result = *next++;
    __ESBMC_assert(std::isfinite(result), "Bias extrema require finite inputs before ordering");
    for (; next != values.end(); ++next)
    {
        __ESBMC_assert(std::isfinite(*next), "Bias extrema require finite inputs before ordering");
        if (result < *next)
        {
            result = *next;
        }
    }
    return result;
}

template <typename Iterator, typename Predicate> bool bias_all(Iterator first, Iterator last, Predicate predicate)
{
    for (; first != last; ++first)
    {
        if (!predicate(*first))
        {
            return false;
        }
    }
    return true;
}
} // namespace stability_models

#if !FORMAL_ESKF_TEST_NATIVE
namespace std
{
// Supply only overloads missing from the verifier library. Native witnesses use
// their actual standard library; the named models have separate controls.
template <typename T> T min(std::initializer_list<T> values) { return stability_models::bias_min(values); }

template <typename T> T max(std::initializer_list<T> values) { return stability_models::bias_max(values); }

template <typename Iterator, typename Predicate> bool all_of(Iterator first, Iterator last, Predicate predicate)
{
    return stability_models::bias_all(first, last, predicate);
}
} // namespace std
#endif

#ifndef FORMAL_ESKF_PROOF_BIAS_NORM_CONTRACT
#define FORMAL_ESKF_PROOF_BIAS_NORM_CONTRACT 0
#endif

namespace stability_norm
{
struct Contract
{
    inline static startup_proof::Vector input{};
    inline static startup_proof::Scalar result{};
    inline static unsigned calls{};
};
} // namespace stability_norm

#if FORMAL_ESKF_PROOF_BIAS_NORM_CONTRACT
namespace formal_eskf::linalg
{
template <> inline startup_proof::Scalar norm(startup_proof::Vector const & input)
{
    using stability_norm::Contract;
    __ESBMC_assert(Contract::calls++ == 0, "Bias distance is requested at most once");
    Contract::input = input;
    return Contract::result;
}
} // namespace formal_eskf::linalg
#endif

#define private public
#include <formal_eskf/runtime/sensors/imu/bias_stability.hpp>
#undef private

namespace stability_proof
{
using namespace contract_proof;
using Backend = startup_proof::Backend;
using Vector3 = startup_proof::Vector;
using Monitor = formal_eskf::runtime::BiasStability<Backend>;
using Record = Monitor::State;
using Conditions = Monitor::Conditions;
constexpr std::uint64_t stable_time = 10'000'000;

bool same_record(Record const & a, Record const & b)
{
    return same_vector(a.anchor, b.anchor) && a.eligible_us == b.eligible_us &&
           a.last_eligible_us == b.last_eligible_us && a.estimate_us == b.estimate_us &&
           a.evaluation_us == b.evaluation_us && a.device_id == b.device_id && a.calibration == b.calibration &&
           a.stable == b.stable && a.learning == b.learning;
}

bool same_conditions(Conditions const & a, Conditions const & b)
{
    return a.enabled == b.enabled && a.tilt_aligned == b.tilt_aligned && a.health_available == b.health_available &&
           a.filter_fault == b.filter_fault && a.held == b.held && a.takeoff == b.takeoff &&
           a.learning[0] == b.learning[0] && a.learning[1] == b.learning[1] && a.learning[2] == b.learning[2];
}

bool invariant(Record const & state)
{
    return state.estimate_us <= state.evaluation_us && state.last_eligible_us <= state.evaluation_us &&
           state.stable == (state.eligible_us > stable_time) && state.learning == (state.last_eligible_us != 0) &&
           (!state.learning || state.last_eligible_us == state.evaluation_us);
}

bool zero(Record const & state, std::uint32_t device, std::uint8_t calibration)
{
    bool zeros = true;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        zeros = zeros && same(state.anchor(axis), Scalar{0});
    }
    return zeros && state.eligible_us == 0 && state.last_eligible_us == 0 && state.estimate_us == 0 &&
           state.evaluation_us == 0 && state.device_id == device && state.calibration == calibration && !state.stable &&
           !state.learning;
}

void check_update(Monitor & monitor, std::uint64_t estimate, std::uint64_t evaluation, Vector3 const & bias,
                  Vector3 const & variance, Scalar limit, Conditions const & conditions, Scalar distance)
{
    auto const before = monitor.state();
    auto const old_bias = bias, old_variance = variance;
    auto const old_conditions = conditions;
    __ESBMC_assume(invariant(before));
    startup_proof::Math::sqrt = {};
    startup_proof::Math::sqrt.first = distance;
    stability_norm::Contract::calls = 0;
    stability_norm::Contract::result = distance;
    bool const epoch =
        estimate != 0 && estimate > before.estimate_us && evaluation >= estimate && evaluation > before.evaluation_us;
    bool const result = monitor.update(estimate, evaluation, bias, variance, limit, conditions);
    auto const & actual = monitor.state();
#if FORMAL_ESKF_PROOF_BIAS_NORM_CONTRACT
    auto const calls = stability_norm::Contract::calls;
#else
    auto const calls = startup_proof::Math::sqrt.calls;
#endif
    __ESBMC_assert(result == epoch && calls == unsigned(epoch),
                   "Bias qualification rejects stale epochs before numerical evaluation");
    if (!epoch)
    {
        __ESBMC_assert(same_record(actual, before), "Rejected bias epochs preserve the complete monitor");
    }
    else
    {
        Vector3 difference;
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            difference(axis) = bias(axis) - (conditions.takeoff ? Scalar{0} : before.anchor(axis));
        }
#if FORMAL_ESKF_PROOF_BIAS_NORM_CONTRACT
        __ESBMC_assert(same_vector(stability_norm::Contract::input, difference),
                       "Bias distance uses the post-takeoff anchor and the actual subtraction");
#else
        __ESBMC_assert(same(startup_proof::Math::sqrt.argument0, ordered_squared_norm(difference)),
                       "Bias distance uses the post-takeoff anchor and the actual ordered squared norm");
#endif
        Scalar smallest = variance(0), largest = variance(0);
        for (unsigned axis = 1; axis < 3; ++axis)
        {
            smallest = variance(axis) < smallest ? variance(axis) : smallest;
            largest = largest < variance(axis) ? variance(axis) : largest;
        }
        Scalar const band = static_cast<Scalar>(0.1) * limit;
        bool const candidate = conditions.enabled && conditions.tilt_aligned && conditions.health_available &&
                               !conditions.filter_fault && finite_vector(bias) && finite_vector(variance) &&
                               smallest > 0 && largest < static_cast<Scalar>(0.001) &&
                               largest < Scalar{100} * smallest && std::isfinite(limit) && limit > 0 &&
                               std::isfinite(distance) && std::isfinite(band);
        bool const learning =
            candidate && !conditions.held && conditions.learning[0] && conditions.learning[1] && conditions.learning[2];
        auto const duration = conditions.takeoff ? std::uint64_t{0} : before.eligible_us;
        auto const predecessor = conditions.takeoff ? std::uint64_t{0} : before.last_eligible_us;
        bool const reanchor = learning && distance > band;
        bool const clear_anchor = conditions.takeoff || (!candidate && duration != 0);
        std::uint64_t earned = 0;
        if (learning && !reanchor && predecessor != 0)
        {
            earned = evaluation - predecessor;
        }
        auto const maximum = std::numeric_limits<std::uint64_t>::max();
        auto const accumulated = earned > maximum - duration ? maximum : duration + earned;
        auto const expected_duration = !candidate || reanchor ? std::uint64_t{0} : accumulated;
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            Scalar const expected = reanchor ? bias(axis) : clear_anchor ? Scalar{0} : before.anchor(axis);
            __ESBMC_assert(same(actual.anchor(axis), expected),
                           "Bias anchor changes only on takeoff, invalid qualification or eligible out-of-band motion");
        }
        __ESBMC_assert(
            actual.eligible_us == expected_duration && actual.stable == (expected_duration > stable_time) &&
                actual.learning == learning && actual.last_eligible_us == (learning ? evaluation : 0),
            "Bias qualification counts only uninterrupted eligible time, saturates and uses a strict threshold");
        __ESBMC_assert(actual.estimate_us == estimate && actual.evaluation_us == evaluation &&
                           actual.device_id == before.device_id && actual.calibration == before.calibration,
                       "Bias evaluation retains identity and separates estimate from evaluation time");
    }
    __ESBMC_assert(invariant(actual),
                   "Every admitted bias update preserves the reachable clock and qualification invariant");
    __ESBMC_assert(same_vector(bias, old_bias) && same_vector(variance, old_variance) &&
                       same_conditions(conditions, old_conditions),
                   "Bias qualification preserves independent estimator inputs and all eligibility conditions");
}
} // namespace stability_proof

void verify_bias_stability_reset(stability_proof::Monitor monitor, std::uint32_t device, std::uint8_t calibration)
{
    using namespace stability_proof;
    Monitor initialized;
    __ESBMC_assert(zero(initialized.state(), 0, 0) && invariant(initialized.state()),
                   "Bias qualification constructor establishes the inductive base");
    monitor.reset(device, calibration);
    __ESBMC_assert(zero(monitor.state(), device, calibration) && invariant(monitor.state()),
                   "Bias reset clears the complete monitor and binds the new identity");
}

void verify_bias_stability_pause(stability_proof::Monitor monitor)
{
    using namespace stability_proof;
    auto expected = monitor.state();
    bool const valid_before = invariant(expected);
    expected.last_eligible_us = 0;
    expected.learning = false;
    monitor.pause();
    __ESBMC_assert(
        same_record(monitor.state(), expected) && (!valid_before || invariant(monitor.state())),
        "Bias pause removes only the eligible predecessor and preserves qualified duration, anchor and identity");
}

void verify_bias_stability_update(stability_proof::Monitor monitor, std::uint64_t estimate, std::uint64_t evaluation,
                                  stability_proof::Vector3 bias, stability_proof::Vector3 variance,
                                  contract_proof::Scalar limit, stability_proof::Conditions conditions,
                                  contract_proof::Scalar distance)
{
    stability_proof::check_update(monitor, estimate, evaluation, bias, variance, limit, conditions, distance);
}

void verify_bias_stability_read(stability_proof::Monitor monitor)
{
    static_assert(std::is_same_v<decltype(monitor.state()), stability_proof::Record const &>);
    auto const before = monitor.m_state;
    auto const & value = monitor.state();
    __ESBMC_assert(&value == &monitor.m_state && stability_proof::same_record(value, before),
                   "Bias readout exposes the current complete record by const reference without mutation");
}

void verify_bias_stability_library(contract_proof::Scalar a, contract_proof::Scalar b, contract_proof::Scalar c,
                                   bool first, bool second, bool third, unsigned length)
{
    using namespace stability_proof;
    __ESBMC_assume(length <= 3);
    __ESBMC_assume(std::isfinite(a) && std::isfinite(b) && std::isfinite(c));
    Scalar const min_ab = b < a ? b : a;
    Scalar const max_ab = a < b ? b : a;
    Scalar const minimum = c < min_ab ? c : min_ab;
    Scalar const maximum = max_ab < c ? c : max_ab;
    Scalar const actual_min = stability_models::bias_min({a, b, c});
    Scalar const actual_max = stability_models::bias_max({a, b, c});
    __ESBMC_assert(same(actual_min, minimum) && same(actual_max, maximum),
                   "Bias extrema retain first ties and apply the ordered three-value comparisons");
#if FORMAL_ESKF_TEST_NATIVE
    __ESBMC_assert(same(actual_min, std::min({a, b, c})) && same(actual_max, std::max({a, b, c})),
                   "Bias extrema models agree with the native standard library");
#endif

    bool values[3]{first, second, third};
    unsigned const first_failure = !first ? 0 : !second ? 1 : !third ? 2 : 3;
    unsigned calls = 0;
    auto predicate = [&](bool value)
    {
        __ESBMC_assert(calls < length && value == values[calls],
                       "Bias permission traversal visits each original element once in order");
        ++calls;
        return value;
    };
    bool const accepted = stability_models::bias_all(values, values + length, predicate);
    __ESBMC_assert(accepted == (first_failure >= length) &&
                       calls == (first_failure < length ? first_failure + 1 : length),
                   "Bias permission traversal accepts empty/all-true ranges and stops at the first false");
    __ESBMC_assert(values[0] == first && values[1] == second && values[2] == third,
                   "Bias permission traversal preserves every input element");
#if FORMAL_ESKF_TEST_NATIVE
    auto const identity = [](bool value) { return value; };
    __ESBMC_assert(accepted == std::all_of(values, values + length, identity),
                   "Bias permission traversal agrees with the native standard library");
#endif
}

// Independent producer closes the norm summary on every IEEE input. No finite
// premise or successful square-root result is needed by the monitor caller.
void verify_bias_stability_norm(stability_proof::Vector3 input, contract_proof::Scalar root)
{
    using namespace stability_proof;
    __ESBMC_assert(!FORMAL_ESKF_PROOF_BIAS_NORM_CONTRACT, "Bias norm producer must execute the actual operation");
    auto const before = input;
    startup_proof::Math::sqrt = {};
    startup_proof::Math::sqrt.first = root;
    auto const actual = formal_eskf::linalg::norm(input);
    __ESBMC_assert(startup_proof::Math::sqrt.calls == 1 && startup_proof::same(actual, root) &&
                       startup_proof::same(startup_proof::Math::sqrt.argument0, ordered_squared_norm(before)),
                   "Bias norm producer forwards the exact ordered squared norm and returns the supplied root");
    __ESBMC_assert(same_vector(input, before), "Bias norm producer preserves its complete input");
}
