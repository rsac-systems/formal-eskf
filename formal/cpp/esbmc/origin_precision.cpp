// SPDX-License-Identifier: BSD-3-Clause
#include "contracts.hpp"
#include <formal_eskf/runtime/frames/origin_rebase.hpp>

namespace transform_precision_proof
{
using contract_proof::Scalar;
using formal_eskf::Status;
using Local = formal_eskf::verification::FixedArrayLinalg<Scalar>;
using Geographic = formal_eskf::verification::FixedArrayLinalg<double>;
using Source = formal_eskf::geodesy::NedTransform<Geographic>;
using Destination = formal_eskf::geodesy::NedTransform<Local>;

template <typename Value> bool same(Value a, Value b)
{
    return (a == b && (a != 0 || std::signbit(a) == std::signbit(b))) || (std::isnan(a) && std::isnan(b));
}

template <typename Matrix> bool same_matrix(Matrix const & a, Matrix const & b)
{
    bool equal = true;
    for (unsigned i = 0; i < Matrix::row_count; ++i)
    {
        for (unsigned j = 0; j < Matrix::column_count; ++j)
        {
            equal = equal && same(a(i, j), b(i, j));
        }
    }
    return equal;
}

template <unsigned Columns> struct Conversion
{
    inline static formal_eskf::linalg::Matrix<Geographic, 3, Columns> received{};
    inline static formal_eskf::linalg::Matrix<Local, 3, Columns> result{};
    inline static Status status{};
    inline static double allowance{};
    inline static unsigned calls{};
};
} // namespace transform_precision_proof

namespace formal_eskf::runtime
{
// Same-type boundaries are closed by frame_helpers.cpp's actual 3x1/3x3
// conversion profiles, for both formats and complete same-format aliases.
template <>
inline Status convert_matrix<transform_precision_proof::Geographic, transform_precision_proof::Local, 3, 3>(
    linalg::Matrix<transform_precision_proof::Geographic, 3, 3> const & input, double allowance,
    linalg::Matrix<transform_precision_proof::Local, 3, 3> & output)
{
    using Call = transform_precision_proof::Conversion<3>;
    __ESBMC_assert(Call::calls++ == 0, "transform precision: one rotation conversion");
    Call::received = input;
    Call::allowance = allowance;
    if (Call::status == Status::success)
    {
        output = Call::result;
    }
    return Call::status;
}

template <>
inline Status convert_matrix<transform_precision_proof::Geographic, transform_precision_proof::Local, 3, 1>(
    linalg::Matrix<transform_precision_proof::Geographic, 3, 1> const & input, double allowance,
    linalg::Matrix<transform_precision_proof::Local, 3, 1> & output)
{
    using Call = transform_precision_proof::Conversion<1>;
    __ESBMC_assert(Call::calls++ == 0, "transform precision: one translation conversion");
    Call::received = input;
    Call::allowance = allowance;
    if (Call::status == Status::success)
    {
        output = Call::result;
    }
    return Call::status;
}
} // namespace formal_eskf::runtime

void verify_transform_precision(transform_precision_proof::Source input,
                                formal_eskf::runtime::GeographicPrecision precision,
                                transform_precision_proof::Destination output,
                                transform_precision_proof::Destination converted, formal_eskf::Status rotation_status,
                                formal_eskf::Status translation_status)
{
    using namespace transform_precision_proof;
    constexpr unsigned alias = FORMAL_ESKF_PROOF_ALIAS;
    static_assert(alias <= FORMAL_ESKF_PROOF_BINARY64);
    auto const before_input = input;
    Destination * destination = &output;
#if FORMAL_ESKF_PROOF_BINARY64 && FORMAL_ESKF_PROOF_ALIAS
    destination = &input;
#endif
    auto const previous = *destination;
    Conversion<3>::calls = 0;
    Conversion<1>::calls = 0;
    Conversion<3>::result = converted.rotation;
    Conversion<3>::status = rotation_status;
    Conversion<1>::result = converted.translation;
    Conversion<1>::status = translation_status;
    auto const expected = rotation_status != Status::success ? rotation_status : translation_status;
    auto const status = formal_eskf::runtime::convert_transform(input, precision, *destination);
    __ESBMC_assert(status == expected && Conversion<3>::calls == 1 &&
                       Conversion<1>::calls == unsigned(rotation_status == Status::success),
                   "transform precision: rotation precedes translation with first failure propagation");
    __ESBMC_assert(same_matrix(Conversion<3>::received, before_input.rotation) &&
                       same(Conversion<3>::allowance, precision.rotation),
                   "transform precision: rotation allowance forwarding");
    if (rotation_status == Status::success)
    {
        __ESBMC_assert(same_matrix(Conversion<1>::received, before_input.translation) &&
                           same(Conversion<1>::allowance, precision.position_m),
                       "transform precision: metre allowance forwarding");
    }
    if (status == Status::success)
    {
        __ESBMC_assert(same_matrix(destination->rotation, converted.rotation) &&
                           same_matrix(destination->translation, converted.translation),
                       "transform precision: complete commit");
    }
    else
    {
        __ESBMC_assert(same_matrix(destination->rotation, previous.rotation) &&
                           same_matrix(destination->translation, previous.translation),
                       "transform precision: complete failure frame");
    }
    if constexpr (alias == 0)
    {
        __ESBMC_assert(same_matrix(input.rotation, before_input.rotation) &&
                           same_matrix(input.translation, before_input.translation),
                       "transform precision: disjoint source frame");
    }
}

int main() { return 0; }
