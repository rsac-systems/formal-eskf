// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "support.hpp"

namespace context_seed_storage
{
using Ring = formal_eskf::runtime::RingBuffer<session_proof::Record, session_proof::Layout::context_capacity>;
inline Ring * expected_ring;
inline session_proof::Record expected_record;
inline unsigned pushes;
} // namespace context_seed_storage

namespace formal_eskf::runtime
{
template <> inline void context_seed_storage::Ring::push(session_proof::Record const & input)
{
    using namespace session_proof;
    __ESBMC_assert(this == context_seed_storage::expected_ring && context_seed_storage::pushes++ == 0 &&
                       same_record(input, context_seed_storage::expected_record) &&
                       m_length == Layout::context_capacity && m_oldest == 0 && m_count == 0 && m_write == 0,
                   "Seed context storage receives the complete record once in its fresh typed history");
    // Qualified by verify_session_context_seed_push, including all other slots.
    // Field writes avoid aggregate-pointer expansion in the enclosing owner.
    auto & cell = m_samples[0];
    cell.time_us = input.time_us;
    cell.land_time_us = input.land_time_us;
    cell.vehicle_time_us = input.vehicle_time_us;
    cell.land_known = input.land_known;
    cell.landed = input.landed;
    cell.at_rest = input.at_rest;
    cell.in_ground_effect = input.in_ground_effect;
    cell.vehicle_known = input.vehicle_known;
    cell.armed = input.armed;
    cell.fixed_wing = input.fixed_wing;
    m_write = 1;
    m_count = 1;
}
} // namespace formal_eskf::runtime
