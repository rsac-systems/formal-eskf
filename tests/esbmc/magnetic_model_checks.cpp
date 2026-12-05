// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/magnetic_model.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible magnetic model witness"); }

float nondet_float() { std::abort(); }

model_proof::Model model_for(bool initialized, bool available, bool saturated)
{
    using namespace model_proof;
    Model model{1000};
    if (initialized)
    {
        model.m_reference_id = saturated ? UINT32_MAX : 2;
        model.m_lookup_count = 2;
        model.m_last_lookup_time = 100;
        model.m_observation = Vector::from_row_major({Scalar{1}, -Scalar{0}, Scalar{3}});
    }
    if (available)
    {
        model.m_model.m_state.reference_id = 1;
        model.m_model.m_state.model = {Scalar{0.1}, Scalar{-0.2}, Scalar{40}};
        model.m_model.m_state.field_n = Vector::from_row_major({Scalar{4}, Scalar{5}, Scalar{6}});
    }
    return model;
}

int main()
{
    using namespace model_proof;
    Scalar const values[]{Scalar{0},
                          -Scalar{0},
                          Scalar{-1},
                          Scalar{0.25},
                          std::numeric_limits<Scalar>::denorm_min(),
                          std::numeric_limits<Scalar>::max(),
                          Scalar{INFINITY},
                          Scalar{-INFINITY},
                          Scalar{NAN}};
    Sample const sample{Scalar{0.2}, Scalar{-0.3}, Scalar{45}};
    Vector const field = Vector::from_row_major({Scalar{7}, Scalar{-8}, Scalar{9}});
    Vector const level = Vector::from_row_major({Scalar{2}, Scalar{3}, Scalar{-4}});
    unsigned cases = 0;
    for (std::uint64_t interval : std::array<std::uint64_t, 3>{0, 1, UINT64_MAX})
    {
        verify_model_initialization(interval);
    }

    for (bool initialized : {false, true})
    {
        for (bool available : {false, true})
        {
            for (bool saturated : {false, true})
            {
                auto const model = model_for(initialized, available, saturated);
                for (bool geographic : {false, true})
                {
                    for (bool saved : {false, true})
                    {
                        Settings settings;
                        settings.geographic_heading = geographic;
                        settings.saved_heading = saved;
                        settings.saved_declination = Scalar{0.4};
                        for (bool has_model : {false, true})
                        {
                            for (Result reply :
                                 {Result{Status::success, false, false}, Result{Status::success, true, true},
                                  Result{Status::non_finite_result, true, false}})
                            {
                                for (std::uint64_t now : {0ULL, 100ULL, 101ULL, 1100ULL, 1101ULL})
                                {
                                    for (bool position : {false, true})
                                    {
                                        for (bool origin : {false, true})
                                        {
                                            auto current = model;
                                            current.m_settings = settings;
                                            verify_model_update(current, now, has_model, sample, position, origin,
                                                                reply, field);
                                            ++cases;
                                        }
                                    }
                                }
                                for (auto horizontal : values)
                                {
                                    for (auto sine : values)
                                    {
                                        verify_model_initialize(model, 101, settings, level, has_model, sample, reply,
                                                                field, horizontal, sine, Scalar{0.75});
                                        ++cases;
                                    }
                                }
                                verify_model_initialize(model, 0, settings, level, has_model, sample, reply, field,
                                                        Scalar{1}, Scalar{0}, Scalar{1});
                                auto invalid = settings;
                                invalid.saved_declination = NAN;
                                verify_model_initialize(model, 101, invalid, level, has_model, sample, reply, field,
                                                        Scalar{1}, Scalar{0}, Scalar{1});
                            }
                        }
                    }
                }
            }
        }
    }
    std::printf("Magnetic model producer witnesses: %u\n", cases);
}
