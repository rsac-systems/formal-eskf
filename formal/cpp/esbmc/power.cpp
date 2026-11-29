// SPDX-License-Identifier: BSD-3-Clause
#include "scalar_support.hpp"

void verify_power_backend(scalar_proof::Scalar base, scalar_proof::Scalar exponent, scalar_proof::Scalar result)
{
    using namespace scalar_proof;
    static_assert(modeled_libm);
    Libm::prepare(Scalar{0}, Scalar{0}, Scalar{0}, Scalar{0});
    Libm::power.result = result;
    auto const actual = Math::pow(base, exponent);
    __ESBMC_assert(same(actual, result) && Libm::power.calls == 1 && Libm::count == 1 && same(Libm::power.y, base) &&
                       same(Libm::power.x, exponent),
                   "power backend: matching overload, original operands and unchanged library result");
}

void verify_positive_power(scalar_proof::Scalar base, scalar_proof::Scalar exponent, scalar_proof::Scalar previous,
                           scalar_proof::Scalar library_result)
{
    using namespace scalar_proof;
    static_assert(modeled_libm && alias <= 2);
    Scalar output = previous;
    Scalar * destination = &output;
    if constexpr (alias == 1)
    {
        destination = &base;
    }
    if constexpr (alias == 2)
    {
        destination = &exponent;
    }
    Scalar const old_output = *destination, old_base = base, old_exponent = exponent;
    Libm::prepare(Scalar{0}, Scalar{0}, Scalar{0}, Scalar{0});
    Libm::power.result = library_result;

    auto const status = formal_eskf::scalar::positive_pow<Math>(base, exponent, *destination);
    bool const admitted = scalar_proof::finite(old_base) && scalar_proof::finite(old_exponent) && old_base > Scalar{0};
    auto const expected = !scalar_proof::finite(old_base) || !scalar_proof::finite(old_exponent)
                              ? Status::non_finite_input
                          : old_base <= Scalar{0}                ? Status::domain_error
                          : scalar_proof::finite(library_result) ? Status::success
                                                                 : Status::non_finite_result;
    __ESBMC_assert(status == expected, "positive power: finite/domain/result failure precedence");
    __ESBMC_assert(same(*destination, expected == Status::success ? library_result : old_output),
                   "positive power: exact publication or failure preservation, including output aliases");
    __ESBMC_assert(Libm::power.calls == unsigned(admitted) && Libm::count == unsigned(admitted),
                   "positive power: library is called exactly for admitted inputs");
    if (admitted)
    {
        __ESBMC_assert(same(Libm::power.y, old_base) && same(Libm::power.x, old_exponent),
                       "positive power: base and exponent are forwarded in order");
    }
    __ESBMC_assert(alias == 0 || same(output, previous), "positive power: unused output is preserved");
    __ESBMC_assert(alias == 1 || same(base, old_base), "positive power: disjoint base is preserved");
    __ESBMC_assert(alias == 2 || same(exponent, old_exponent), "positive power: disjoint exponent is preserved");
}

int main() { return 0; }
