// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/origin_observers.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Invalid origin observer fixture"); }

float nondet_float() { std::abort(); }

int main()
{
    using geographic_frame_proof::Frame;
    using origin_participants_proof::Heading;
    using origin_participants_proof::Tilt;
    using session_proof::Height;
    double const values[] = {0., -0., 1., -2., INFINITY, -INFINITY, NAN};
    enum class Changed
    {
        none,
        ned_origin,
        ned_axes,
        rotation,
        translation,
        quaternion,
        covariance,
        parameters,
        bias,
        source,
        owner,
        heading,
        tilt,
        count
    };
    unsigned cases = 0;
    for (auto value : values)
    {
        for (unsigned changed = 0; changed < unsigned(Changed::count); ++changed)
        {
            Frame a{};
            Height h({});
            Heading p{};
            Tilt t{};
            a.m_working.m_origin_e(2) = value;
            a.m_working.m_C_ne(2, 1) = value;
            a.m_to_reference.rotation(1, 2) = value;
            a.m_to_reference.translation(2) = value;
            a.m_candidate.covariance(14, 14) = value;
            h.m_parameters.maximum_altitude_m = value;
            h.m_sessions[0].bias.negative_time = value;
            h.m_sessions[0].generation = 17;
            h.m_barometer_lpf = value;
            p.m_state.innovation = value;
            t.m_variance = value;
            auto b = a;
            auto k = h;
            auto q = p;
            auto u = t;

            // Each fixture changes just one observation, with fresh owners.
            switch (static_cast<Changed>(changed))
            {
            case Changed::ned_origin:
                b.m_working.m_origin_e(2) = 9.;
                break;
            case Changed::ned_axes:
                b.m_working.m_C_ne(2, 1) = 9.;
                break;
            case Changed::rotation:
                b.m_to_reference.rotation(1, 2) = 9.;
                break;
            case Changed::translation:
                b.m_to_reference.translation(2) = 9.;
                break;
            case Changed::quaternion:
                b.m_candidate.rotation = -a.m_candidate.rotation;
                break;
            case Changed::covariance:
                b.m_candidate.covariance(14, 14) = 9.;
                break;
            case Changed::parameters:
                k.m_parameters.maximum_altitude_m = 9.;
                break;
            case Changed::bias:
                k.m_sessions[0].bias.negative_time = 9.;
                break;
            case Changed::source:
                ++k.m_sessions[0].generation;
                break;
            case Changed::owner:
                k.m_barometer_lpf = 9.;
                break;
            case Changed::heading:
                q.m_heading_seed_pending = !p.m_heading_seed_pending;
                break;
            case Changed::tilt:
                u.m_aligned = !t.m_aligned;
                break;
            default:
                break;
            }
#if FORMAL_ESKF_PROOF_COVARIANCE_WITNESS
            for (unsigned row = 0; row < 15; ++row)
            {
                for (unsigned column = 0; column < 15; ++column)
                {
                    frame_relation::witness_ready = false;
                    verify_origin_witness(a, b, row, column);
                }
            }
            (void)k;
            (void)q;
            (void)u;
#else
            verify_origin_observers(a, b, h, k, p, q, t, u);
#endif
            ++cases;
        }
    }
    std::printf("Origin observer witnesses: %u\n", cases);
}
