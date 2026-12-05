// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_TEST_MAGNETIC_PART == 0
#include "../../formal/cpp/esbmc/magnetic_field.cpp"
namespace selected = geometry_proof;
#elif FORMAL_ESKF_TEST_MAGNETIC_PART == 1
#include "../../formal/cpp/esbmc/magnetic_heading.cpp"
namespace selected = heading_proof;
#else
#include "../../formal/cpp/esbmc/magnetic_check.cpp"
namespace selected = field_proof;
#endif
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible magnetic producer witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace selected;
    Scalar const values[]{0,
                          -Scalar{0},
                          Scalar{0.2},
                          Scalar{0.5},
                          Scalar{-0.5},
                          Scalar{-2},
                          std::numeric_limits<Scalar>::denorm_min(),
                          std::numeric_limits<Scalar>::max(),
                          INFINITY,
                          -INFINITY,
                          NAN};
    unsigned cases = 0;
#if FORMAL_ESKF_TEST_MAGNETIC_PART == 0
    for (Scalar value : values)
    {
        for (Scalar reply : values)
        {
            [[maybe_unused]] Vector const field = Vector::from_row_major({value, Scalar{2}, reply});
            [[maybe_unused]] Vector const reference = Vector::from_row_major({Scalar{3}, value, Scalar{4}});
#if FORMAL_ESKF_PROOF_MAG_GEOMETRY_MODE == 0
            verify_magnetic_root(value, NAN, reply);
            verify_magnetic_angle(value, Scalar{1}, -Scalar{0}, reply);
            Parameters parameters{value, reply, Scalar{0.5}, Scalar{0.01}};
            verify_magnetic_validation({}, field, reference, parameters);
#elif FORMAL_ESKF_PROOF_MAG_GEOMETRY_MODE == 1
            verify_magnetic_geometry(field, {NAN, -Scalar{0}, Scalar{7}}, reply, value, reply);
#elif FORMAL_ESKF_PROOF_MAG_GEOMETRY_MODE == 2
            verify_magnetic_heading_error(field, reference, NAN, value, reply);
#else
            if (std::isfinite(value) && std::isfinite(reply))
            {
                if constexpr (FORMAL_ESKF_PROOF_MAG_GEOMETRY_MODE == 3)
                {
                    verify_magnetic_heading_value(Vector::from_row_major({1, 2, value}),
                                                  Vector::from_row_major({2, 1, reply}), value, reply);
                }
                else if (std::abs(value) <= std::numbers::pi_v<Scalar> && std::abs(reply) <= std::numbers::pi_v<Scalar>)
                {
                    verify_magnetic_heading_value(Vector::from_row_major({1, 2, NAN}),
                                                  Vector::from_row_major({2, 1, -Scalar{0}}), value, reply);
                }
            }
#endif
            ++cases;
        }
    }
#elif FORMAL_ESKF_TEST_MAGNETIC_PART == 1
    for (unsigned flags = 0; flags < 16; ++flags)
    {
        Heading initial;
        initial.m_acceleration = Vector::from_row_major({Scalar{0.4}, Scalar{-0.7}, Scalar{9}});
        initial.m_heading_seed_pending = (flags & 1) != 0;
        initial.m_state.innovation = Scalar{0.3};
        initial.m_state.filtered_innovation = Scalar{-0.4};
        initial.m_state.horizontal_acceleration = Scalar{2};
        initial.m_state.innovation_valid = (flags & 1) != 0;
        initial.m_state.observable = (flags & 2) != 0;
        initial.m_state.consistent = (flags & 4) != 0;
        for (Scalar value : values)
        {
            for (Scalar reply : values)
            {
#if FORMAL_ESKF_PROOF_HEADING_CALLER
                Parameters const parameters{Scalar{0.5}, Scalar{2}, Scalar{0.01}};
                Vector const body = Vector::from_row_major({1, 2, 3});
                Vector const reference = Vector::from_row_major({3, 4, 5});
                if constexpr (FORMAL_ESKF_PROOF_HEADING_MODE == 0)
                {
                    verify_heading_update(initial, {}, body, reference, parameters, (flags & 8) != 0, (flags & 2) != 0,
                                          body, value, reply, Status::success, value);
                }
                else if (std::isfinite(value) &&
                         (FORMAL_ESKF_PROOF_HEADING_MODE != 2 || std::abs(value) <= std::numbers::pi_v<Scalar>))
                {
                    verify_heading_update(initial, {}, body, reference, parameters, (flags & 8) != 0, (flags & 2) != 0,
                                          body, Scalar{2}, Scalar{3}, Status::success, value);
                }
#else
                verify_heading_initialization(initial, flags % 3);
                verify_heading_norm(Horizontal::from_row_major({value, reply}), reply);
                verify_heading_validation({}, Vector::from_row_major({value, 2, 3}), Vector::from_row_major({4, 5, 6}),
                                          {reply, Scalar{2}, Scalar{0.01}});
                verify_heading_acceleration(initial, Vector::from_row_major({value, -value, reply}), reply, value);
#endif
                ++cases;
            }
        }
    }
#else
    for (unsigned flags = 0; flags < 16; ++flags)
    {
        for (Scalar value : values)
        {
#if FORMAL_ESKF_PROOF_MAG_CHECK_CONTRACT
            Parameters const parameters{Scalar{0.5}, Scalar{0.5}, Scalar{0.5}, Scalar{0.01}};
            Checks const checks{(flags & 1) != 0, (flags & 2) != 0, (flags & 4) != 0};
            Vector const body = Vector::from_row_major({1, 2, 3});
            GeometryResult first{{Scalar{45}, Scalar{2}, Scalar{0.2}}, Status::success};
            GeometryResult second{{Scalar{45.5}, Scalar{2}, Scalar{0.7}}, Status::success};
            GeometryResult third{{Scalar{45}, Scalar{2}, Scalar{0.2}}, Status::success};
#if !FORMAL_ESKF_PROOF_MAG_CHECK_VALUES
            first.status = std::isfinite(value) ? Status::success : Status::non_finite_result;
#endif
            if (std::isfinite(value))
            {
                first.value.strength = value;
                first.value.horizontal = value;
            }
            verify_magnetic_check({}, body, Vector::from_row_major({3, 4, 5}), Vector::from_row_major({5, 6, 7}),
                                  parameters, checks, (flags & 8) != 0, body, first, second, third, Status::success,
                                  Scalar{0.5});
#else
            verify_magnetic_forward_frame({}, Vector::from_row_major({value, -value, Scalar{2}}));
#endif
            ++cases;
        }
    }
#endif
    __ESBMC_assert(cases != 0, "Magnetic producer controls exercise registered cases");
    std::printf("Magnetic producer witnesses: %u\n", cases);
}
