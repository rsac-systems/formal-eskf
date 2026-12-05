// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/magnetic_reference.cpp"
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible magnetic reference witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace reference_proof;
    Scalar const values[]{Scalar{0},
                          -Scalar{0},
                          Scalar{-1},
                          Scalar{0.25},
                          std::numeric_limits<Scalar>::denorm_min(),
                          std::numeric_limits<Scalar>::max(),
                          Scalar{INFINITY},
                          Scalar{-INFINITY},
                          Scalar{NAN}};
    unsigned cases = 0;
    for (std::uint32_t revision : {0U, 1U, UINT32_MAX})
    {
        Reference reference;
        reference.m_state.reference_id = revision;
        reference.m_state.model = {Scalar{0.1}, Scalar{-0.2}, Scalar{40}};
        reference.m_state.field_n = Vector::from_row_major({Scalar{1}, -Scalar{0}, Scalar{2}});
        reference.m_state.last_check_time_us = 100;
        reference.m_update_time_us = 101;
        verify_reference_initialization(reference);

        for (auto value : values)
        {
            Sample const sample{value, Scalar{0.5}, Scalar{40}};
            verify_reference_validation(sample);
#if FORMAL_ESKF_PROOF_MAG_REFERENCE_CONTRACT == 0
            for (auto sine : values)
            {
                for (auto cosine : values)
                {
                    verify_reference_trig(value, {Scalar{3}, Scalar{-4}}, {sine, cosine});
                    ++cases;
                }
            }
#elif FORMAL_ESKF_PROOF_MAG_REFERENCE_CONTRACT == 1
            for (auto first : values)
            {
                for (auto second : values)
                {
                    verify_reference_adoption_frame(reference, sample, {first, Scalar{0.5}}, {Scalar{-0.25}, second});
                    ++cases;
                }
            }
#elif FORMAL_ESKF_PROOF_MAG_REFERENCE_CONTRACT == 3
            // This query is the successful checked-trig branch. The other
            // profile supplies nonfinite-angle/result and failure coverage.
            for (auto strength : values)
            {
                verify_reference_coefficients(reference, {Scalar{0.1}, Scalar{-0.2}, strength},
                                              {std::isfinite(value) ? value : Scalar{0.5}, Scalar{0.75}},
                                              {Scalar{-0.5}, Scalar{0.25}});
                ++cases;
            }
#elif FORMAL_ESKF_PROOF_MAG_REFERENCE_CONTRACT == 2
            for (std::uint64_t now : {0ULL, 101ULL, 102ULL, 10000100ULL, 10000101ULL})
            {
                for (bool position : {false, true})
                {
                    for (bool origin : {false, true})
                    {
                        for (auto status : {Status::success, Status::non_finite_result})
                        {
                            verify_reference_update(reference, now, sample, position, origin, status,
                                                    Vector::from_row_major({Scalar{3}, Scalar{-4}, Scalar{5}}));
                            ++cases;
                        }
                    }
                }
            }
#endif
        }
    }
    std::printf("Magnetic reference producer witnesses: %u\n", cases);
}
