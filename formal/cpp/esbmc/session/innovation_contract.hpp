// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "support.hpp"

// Exact deterministic summary of clear_innovations for the two actual shapes.
// innovation_reset.cpp executes the unchanged production body for both shapes.
// The indexed summary avoids repeatedly expanding its range iterator in callers.
namespace innovation_contract
{
template <std::size_t Size> void clear(std::array<session_proof::Session::InnovationEvent, Size> & events)
{
    static_assert(Size == 2 || Size == 3);
    for (std::size_t index = 0; index < Size; ++index)
    {
        events[index].clear = true;
        events[index].measurement = false;
        events[index].reset = false;
        events[index].time_us = 0;
        events[index].innovation = 0.;
        events[index].test_ratio = 0.;
    }
}
} // namespace innovation_contract

namespace formal_eskf::runtime
{
template <> template <> void session_proof::Session::clear_innovations<2>(std::array<InnovationEvent, 2> & events)
{
    innovation_contract::clear(events);
}

template <> template <> void session_proof::Session::clear_innovations<3>(std::array<InnovationEvent, 3> & events)
{
    innovation_contract::clear(events);
}
} // namespace formal_eskf::runtime
