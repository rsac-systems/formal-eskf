// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "support.hpp"

namespace storage_zero_proof
{
inline unsigned scalar_zeros, vector_zeros, rotation_zeros, covariance_zeros;
}

namespace formal_eskf::verification
{
// Complete storage effects, not skipped initialization. Both actual and summary
// versions are checked for every coefficient of each of these four exact types.
template <>
template <>
inline void
FixedArrayLinalg<double, NoNormObserver<double>, startup_proof::Math>::set_zero<1, 1>(storage_type<1, 1> & matrix)
{
    matrix.values = {};
    ++storage_zero_proof::scalar_zeros;
}

template <>
template <>
inline void
FixedArrayLinalg<double, NoNormObserver<double>, startup_proof::Math>::set_zero<3, 1>(storage_type<3, 1> & matrix)
{
    matrix.values = {};
    ++storage_zero_proof::vector_zeros;
}

template <>
template <>
inline void
FixedArrayLinalg<double, NoNormObserver<double>, startup_proof::Math>::set_zero<3, 3>(storage_type<3, 3> & matrix)
{
    matrix.values = {};
    ++storage_zero_proof::rotation_zeros;
}

template <>
template <>
inline void
FixedArrayLinalg<double, NoNormObserver<double>, startup_proof::Math>::set_zero<15, 15>(storage_type<15, 15> & matrix)
{
    matrix.values = {};
    ++storage_zero_proof::covariance_zeros;
}
} // namespace formal_eskf::verification
