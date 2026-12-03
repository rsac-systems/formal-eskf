// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "../initialization/support.hpp"

// Payload-independent caller abstraction. A borrowed IMU record is represented
// by an arbitrary typed witness. Every array operation by the checked caller
// rejects; real selection/storage producers establish the borrowed reference.
// No layout, byte access, container implementation or automatic refinement claim.
namespace prediction_array_proof
{
inline unsigned forbidden_operations;
}

namespace std
{
template <typename Value, size_t Size> class FormalEskfPredictionArray
{
public:
    Value witness{};

    FormalEskfPredictionArray() = default;
    FormalEskfPredictionArray(FormalEskfPredictionArray const &) = delete;
    FormalEskfPredictionArray & operator=(FormalEskfPredictionArray const &) = delete;

    void fill(Value const &)
    {
        ++prediction_array_proof::forbidden_operations;
        __ESBMC_assert(false, "Prediction caller cannot fill abstracted ring storage");
    }

    Value & operator[](size_t)
    {
        ++prediction_array_proof::forbidden_operations;
        __ESBMC_assert(false, "Prediction caller cannot index abstracted ring storage");
        return witness;
    }

    Value const & operator[](size_t) const
    {
        ++prediction_array_proof::forbidden_operations;
        __ESBMC_assert(false, "Prediction caller cannot index abstracted ring storage");
        return witness;
    }
};
} // namespace std

// Only the ring backing arrays are substituted. All owners, actual methods,
// metadata, numerical state/P and other fixed arrays remain unchanged.
#define private public
#define array FormalEskfPredictionArray
#include <formal_eskf/runtime/history/ring_buffer.hpp>
#undef array
#undef private
