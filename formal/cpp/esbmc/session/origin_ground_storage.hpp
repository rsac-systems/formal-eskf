// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "startup_array.hpp"

namespace formal_eskf::runtime
{
struct GroundEffectEvent;
}

namespace std
{
// The disabled ground-effect owner retains one physical event. Its passive
// observer reads that event, so the no-payload model is inappropriate here.
// Every other history type still uses the rejecting operation boundary.
template <size_t Size>
class FormalEskfStartupArray<formal_eskf::runtime::GroundEffectEvent, Size>
    : public array<formal_eskf::runtime::GroundEffectEvent, Size>
{
    static_assert(Size == 1, "Origin aiding retention uses the disabled ground-effect profile");
};
} // namespace std
