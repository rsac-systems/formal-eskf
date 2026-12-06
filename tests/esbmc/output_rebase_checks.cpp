// SPDX-License-Identifier: BSD-3-Clause

void __ESBMC_init_object(void *);
#if FORMAL_ESKF_PROOF_REBASE_CHECK == 0
#include "../../formal/cpp/esbmc/output/rebase_plan.cpp"
#elif FORMAL_ESKF_PROOF_REBASE_CHECK == 1
#include "../../formal/cpp/esbmc/output/rebase_transform.cpp"
#elif FORMAL_ESKF_PROOF_REBASE_CHECK == 3
#include "../../formal/cpp/esbmc/output/rebase_sample.cpp"
#else
#include "../../formal/cpp/esbmc/output/rebase_commit.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Rebase witness satisfies its declared domain"); }

// A no-write native outcome is one member of the arbitrary storage-summary domain.
void __ESBMC_init_object(void *) {}

float nondet_float() { std::abort(); }

namespace
{
unsigned length, count, oldest, metadata_call;
constexpr double scalars[] = {0., -0., 1., -2., std::numeric_limits<double>::max(), INFINITY, NAN};

template <typename M> M matrix(double base)
{
    M result;
    for (unsigned row = 0; row < M::row_count; ++row)
    {
        for (unsigned column = 0; column < M::column_count; ++column)
        {
            result(row, column) = base + 0.5 * row - 0.25 * column;
        }
    }
    return result;
}

void fixture(Output & output)
{
    output.m_history.m_length = length;
    output.m_history.m_count = count;
    output.m_history.m_oldest = oldest;
    output.m_history.m_write = (oldest + count) % length;
    output.m_current.time_us = 1000;
    output.m_rebase.prepared = true;
    for (unsigned slot = 0; slot < 64; ++slot)
    {
        auto & sample = output.m_history.m_samples[slot];
        sample.time_us = 100 + slot;
        sample.start_time_us = 50 + slot;
        sample.angular_period_us = 23 + slot;
        sample.q_nb.m_q1 = -0.;
        sample.v_n = matrix<Vector>(1. + slot);
        sample.p_n = matrix<Vector>(-1. - slot);
        output.m_staged[slot] = sample;
        output.m_staged[slot].time_us += 47;
        output.m_staged[slot].q_nb.m_q2 = NAN;
    }
    output.m_error.attitude_b = matrix<Vector>(-1.);
    output.m_error.velocity_n = matrix<Vector>(2.);
    output.m_error.position_n = matrix<Vector>(3.);
    output.m_velocity_error_sum = matrix<Vector>(4.);
    output.m_position_error_sum = matrix<Vector>(5.);
    output.m_rebase.current = output.m_history.m_samples[63];
    output.m_rebase.error = output.m_error;
    output.m_rebase.error.attitude_b(0) = NAN;
    output.m_rebase.velocity_sum = matrix<Vector>(7.);
    output.m_rebase.position_sum = matrix<Vector>(8.);
    metadata_call = 0;
}
} // namespace

namespace imu_proof
{
unsigned char nondet_index()
{
    unsigned const value = metadata_call == 0 ? length : metadata_call == 1 ? count : oldest;
    __ESBMC_assert(metadata_call++ < 3, "Rebase witness consumes exactly the three ring metadata choices");
    return static_cast<unsigned char>(value);
}
} // namespace imu_proof

int main()
{
    length = 64;
    unsigned cases = 0;
    for (unsigned entries : {0U, 1U, 63U, 64U})
    {
        count = entries;
        oldest = 63;
        for (unsigned status = 0; status < 5; ++status)
        {
            for (auto value : scalars)
            {
                for (unsigned mode = 0; mode < 5; ++mode)
                {
                    Output output(profile::output_parameters);
                    fixture(output);
                    [[maybe_unused]] Quaternion q;
                    [[maybe_unused]] Vector translation = matrix<Vector>(1.);
                    [[maybe_unused]] Matrix rotation = matrix<Matrix>(2.);
                    if (mode == 0)
                    {
                        q.m_q1 = value;
                    }
                    else if (mode == 1)
                    {
                        translation(2) = value;
                    }
                    else if (mode == 2)
                    {
                        rotation(1, 0) = value;
                    }
                    else if (mode == 3)
                    {
                        output.m_current.time_us = 0;
                    }
                    else
                    {
                        output.m_fault = Output::Fault::invalid_state;
                    }
#if FORMAL_ESKF_PROOF_REBASE_CHECK == 0
                    check_output_rebase_plan(output, q, translation, rotation, matrix<Matrix>(-3.), 17);
#elif FORMAL_ESKF_PROOF_REBASE_CHECK == 1
                    auto reply = output.m_history.m_samples[31];
                    reply.q_nb.m_q2 = value;
                    reply.p_n(1) = value;
                    check_output_rebase_transform(output, q, translation, rotation, reply, status == 0);
#elif FORMAL_ESKF_PROOF_REBASE_CHECK == 3
                    Quaternion normalized;
                    normalized.m_q2 = value;
                    check_output_rebase_sample(output.m_history.m_samples[31], q, translation, rotation, normalized,
                                               static_cast<formal_eskf::Status>(status));
#else
                    output.m_rebase.prepared = mode % 2 == 0;
                    output.m_rebase.velocity_sum(1) = value;
                    check_output_rebase_commit(output, output.m_history.m_samples[31]);
#endif
                    ++cases;
                }
            }
        }
    }
    std::printf("Output rebase controls: %u\n", cases);
}
