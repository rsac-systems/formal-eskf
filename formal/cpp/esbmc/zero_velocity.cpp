// SPDX-License-Identifier: BSD-3-Clause

#include "observations_support.hpp"
#include "bias_support.hpp"
#define private public
#include <formal_eskf/runtime/fusion/zero_velocity.hpp>
#undef private

namespace stationary_proof
{
using namespace observation_proof;
using Update = formal_eskf::runtime::ZeroVelocityUpdate<backend_type>;
using Permissions = formal_eskf::configuration::Ins::BiasUpdate;
static_assert(model == 3 && state_size == 15 && measurement_size == 3);

struct Result
{
    Status status;
    state_type state;
    covariance_type covariance;
};

struct Call
{
    state_type const * prior;
    covariance_type const * prior_covariance;
    Permissions const * permissions;
    value_type minimum;
    value_type variance;
    Result const * result;
    unsigned count;
};

Call call;

bool same_source(formal_eskf::runtime::ImuSource const & a, formal_eskf::runtime::ImuSource const & b)
{
    return a.accelerometer_id == b.accelerometer_id && a.accelerometer_calibration == b.accelerometer_calibration &&
           a.gyroscope_id == b.gyroscope_id && a.gyroscope_calibration == b.gyroscope_calibration;
}

bool same_sample(Update::Sample const & a, Update::Sample const & b)
{
    return a.time_us == b.time_us && a.context_time_us == b.context_time_us && a.known_at_us == b.known_at_us &&
           same_source(a.source, b.source) && a.at_rest == b.at_rest && a.tilt_aligned == b.tilt_aligned &&
           a.vertical_velocity_aiding == b.vertical_velocity_aiding;
}
} // namespace stationary_proof

namespace formal_eskf
{
// The matching velocity observer checks in-place publication. Permit every
// successful posterior and every error status at that boundary.
template <>
Status correct_velocity<stationary_proof::backend_type>(
    stationary_proof::state_type const & state, stationary_proof::covariance_type const & prior,
    stationary_proof::vector_type const & measurement, stationary_proof::noise_type const & noise,
    stationary_proof::value_type minimum, stationary_proof::state_type & output,
    stationary_proof::covariance_type & covariance, configuration::Ins::BiasUpdate const & permissions)
{
    using namespace stationary_proof;
    __ESBMC_assert(call.count++ == 0 && &state == &output && &prior == &covariance && same_state(state, *call.prior) &&
                       same_matrix(prior, *call.prior_covariance) && same(minimum, call.minimum) &&
                       bias_proof::same_permissions(permissions, *call.permissions),
                   "ZUPT delegates once with the original in-place estimate, norm threshold and bias permissions");
    for (unsigned i = 0; i < 3; ++i)
    {
        __ESBMC_assert(same(measurement(i), value_type{0}), "ZUPT observes zero in every velocity axis");
        for (unsigned j = 0; j < 3; ++j)
        {
            __ESBMC_assert(same(noise(i, j), i == j ? call.variance : value_type{0}),
                           "ZUPT uses the selected diagonal variance and zero cross terms");
        }
    }
    if (call.result->status == Status::success)
    {
        output = call.result->state;
        covariance = call.result->covariance;
    }
    return call.result->status;
}
} // namespace formal_eskf

using namespace stationary_proof;

void verify_zero_velocity(Update update, Update::Sample input, bool interrupted, state_type state,
                          covariance_type covariance, value_type minimum, Permissions permissions, Result result)
{
    auto const before = update.state();
    auto const previous_rest = update.m_previous_rest;
    auto const nominal = state;
    auto const prior = covariance;
    auto const mask = permissions;
    auto const sample = input;
    // Every published success is at or before the most recently admitted sample.
    __ESBMC_assume(before.last_success_us <= before.sample.time_us);
    bool const ordered = input.time_us > before.sample.time_us;
    bool const due = ordered && input.time_us - before.last_success_us > 200000;
    bool const eligible = due && !interrupted && previous_rest && input.at_rest &&
                          same_source(input.source, before.sample.source) &&
                          (!input.tilt_aligned || !input.vertical_velocity_aiding);
    bool const fused = eligible && result.status == Status::success;
    value_type const variance = input.tilt_aligned ? static_cast<value_type>(0.04) : static_cast<value_type>(1e-6);

    call = {&nominal, &prior, &mask, minimum, variance, &result, 0};
    if (interrupted)
    {
        update.break_rest();
    }
    auto const status = update.update(input, state, covariance, minimum, permissions);
    auto const & after = update.state();
    __ESBMC_assert(same_sample(input, sample) && bias_proof::same_permissions(mask, permissions),
                   "ZUPT preserves input and permissions");
    __ESBMC_assert(call.count == unsigned(eligible) && after.attempts == before.attempts + eligible &&
                       after.successes == before.successes + fused &&
                       after.last_success_us == (fused ? sample.time_us : before.last_success_us),
                   "ZUPT attempts only when due and eligible and advances its clock only on success");
    if (ordered)
    {
        __ESBMC_assert(same_sample(sample, after.sample) && update.m_previous_rest == sample.at_rest &&
                           status == (eligible ? result.status : Status::success) && after.status == status &&
                           after.attempted == eligible && after.fused == fused &&
                           same(after.variance, eligible ? variance : value_type{0}),
                       "ZUPT records the complete current sample, skip, success or error");
    }
    else
    {
        __ESBMC_assert(status == Status::out_of_range && same_sample(after.sample, before.sample) &&
                           update.m_previous_rest == (previous_rest && !interrupted) && after.status == before.status &&
                           after.attempted == before.attempted && after.fused == before.fused &&
                           same(after.variance, before.variance),
                       "Zero or unordered timestamps retain the prior record and respect any rest interruption");
    }
    if (fused)
    {
        __ESBMC_assert(same_state(state, result.state) && same_matrix(covariance, result.covariance),
                       "ZUPT publishes the complete successful posterior");
    }
    else
    {
        __ESBMC_assert(same_state(state, nominal) && same_matrix(covariance, prior),
                       "Skipped, invalid and failed updates preserve the supplied estimate");
    }
    __ESBMC_assert(after.last_success_us <= after.sample.time_us, "ZUPT preserves success clock order");
}
