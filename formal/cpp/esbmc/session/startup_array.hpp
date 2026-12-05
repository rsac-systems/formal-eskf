// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "../initialization/support.hpp"
#include <formal_eskf/eskf/aggregate_prediction.hpp>
#include <formal_eskf/runtime/history/imu_input.hpp>

// An operation boundary, not storage. Startup coordinators never access payloads
// outside their seed participants. Actual participant proofs own every permitted
// cell write. No array value, layout, constructor or general refinement is assumed.
#if FORMAL_ESKF_TEST_NATIVE
namespace formal_eskf::verification
{
// Native fixtures construct an object before entering the caller boundary.
// Construction is checked separately with physical storage; only fill is
// permitted during that explicit fixture phase. Payload reads always fail.
inline bool startup_array_fixture_construction = false;
} // namespace formal_eskf::verification
#endif

namespace std
{
template <typename Value, size_t Size> class FormalEskfStartupArray
{
public:
    FormalEskfStartupArray() = default;
    FormalEskfStartupArray(FormalEskfStartupArray const &) = delete;
    FormalEskfStartupArray & operator=(FormalEskfStartupArray const &) = delete;

    void fill(Value const &)
    {
#if FORMAL_ESKF_TEST_NATIVE
        if (formal_eskf::verification::startup_array_fixture_construction)
        {
            return;
        }
#endif
        __ESBMC_assert(false, "Startup caller must not access history payload storage");
    }

    Value & operator[](size_t)
    {
        __ESBMC_assert(false, "Startup caller must not access history payload storage");
        return m_unsupported;
    }

    Value const & operator[](size_t) const
    {
        __ESBMC_assert(false, "Startup caller must not access history payload storage");
        return m_unsupported;
    }

private:
    Value m_unsupported{}; // Unreachable return reference; never a stored sample.
};
} // namespace std

// Dependencies are loaded before the macro. The two affected declarations are
// ring backing storage and the output predictor's staging workspace.
#define private public
#define array FormalEskfStartupArray
#include <formal_eskf/runtime/history/ring_buffer.hpp>
#include <formal_eskf/runtime/session/output_predictor.hpp>
#undef array
#undef private
