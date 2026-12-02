// SPDX-License-Identifier: BSD-3-Clause

#include <array>
#include <bit>
#include <cstdint>
#include <string.h>
#include <utility>

#ifdef FORMAL_ESKF_NATIVE
#include <cassert>
#include <cstdlib>

static void __ESBMC_assert(bool condition, char const *) { assert(condition); }

static void __ESBMC_assume(bool condition) { assert(condition); }
#else
extern void __ESBMC_assert(bool, char const *);
extern void __ESBMC_assume(bool);
#endif

#ifndef FORMAL_ESKF_PROOF_BINARY64
#define FORMAL_ESKF_PROOF_BINARY64 1
#endif
#if FORMAL_ESKF_PROOF_BINARY64
using Scalar = double;
using Bits = std::uint64_t;
#else
using Scalar = float;
using Bits = std::uint32_t;
#endif

struct Event
{
    Scalar value{};
    std::uint64_t time{};
    bool available{};

    void record(Scalar v) { value = v; }
};

struct Packet
{
    std::array<Event, 2> position{};
    std::array<Event, 3> velocity{};
    bool pending{};
};

struct Owner
{
    Packet events{};

    Packet take()
    {
        auto result = events;
        events = {};
        return result;
    }
};

unsigned same(Event const & a, Event const & b)
{
    return (std::bit_cast<Bits>(a.value) == std::bit_cast<Bits>(b.value)) & (a.time == b.time) &
           (a.available == b.available);
}

unsigned same(Packet const & a, Packet const & b)
{
    unsigned equal = a.pending == b.pending;
    for (unsigned i = 0; i < 3; ++i)
    {
        equal &= same(a.velocity[i], b.velocity[i]);
        if (i < 2)
        {
            equal &= same(a.position[i], b.position[i]);
        }
    }
    return equal;
}

void verify_array_copy_value(Packet input)
{
    Packet copy = input;
    __ESBMC_assert(same(copy, input), "Trivial record array copy retains every typed field and scalar representation");
    copy.velocity[2].time ^= 1;
    __ESBMC_assert(copy.velocity[2].time != input.velocity[2].time, "Copied record arrays own independent storage");
}

void verify_array_copy_move(Packet input)
{
    auto const before = input;
    Packet copy = std::move(input);
    __ESBMC_assert(same(copy, before) && same(input, before),
                   "Trivial record array move preserves its source and copies every element");
}

void verify_array_copy_drain(Packet input)
{
    Owner owner;
    owner.events = input;
    auto const first = owner.take();
    __ESBMC_assert(same(first, input) && same(owner.events, Packet{}),
                   "Nested record array return retains payload and clears its owner");
    auto const second = owner.take();
    __ESBMC_assert(same(second, Packet{}) && same(first, input),
                   "Repeated drain has no event and cannot alter the prior returned copy");
}

void verify_array_copy_scalar(std::array<unsigned, 3> input)
{
    auto const copy = input;
    for (unsigned i = 0; i < 3; ++i)
    {
        __ESBMC_assert(copy[i] == input[i], "Scalar array initialization retains each independent index");
    }
}

void verify_negative_array_copy_first(Packet input)
{
    Packet copy = input;
    copy.position[0].time ^= 1;
    __ESBMC_assert(same(copy, input), "negative array copy first");
}

void verify_negative_array_copy_last(Packet input)
{
    Packet copy = input;
    copy.velocity[2].available = !copy.velocity[2].available;
    __ESBMC_assert(same(copy, input), "negative array copy last");
}

void verify_negative_array_copy_alias(Packet input)
{
    Packet copy = input;
    copy.velocity[1].time ^= 1;
    __ESBMC_assert(copy.velocity[1].time == input.velocity[1].time, "negative array copy alias");
}

void verify_negative_array_copy_zero()
{
    Packet input;
    input.velocity[2].value = -Scalar{0};
    Packet copy = input;
    copy.velocity[2].value = Scalar{0};
    __ESBMC_assert(same(copy, input), "negative array copy zero");
}

// Mixed record/scalar members and nested arrays exercise complete subobject
// copies at nonzero offsets. Neighboring storage must not be overwritten.
struct Envelope
{
    std::array<unsigned, 7> prefix{};
    Packet first{}, second{};
    std::array<unsigned, 5> suffix{};
};

unsigned same_guards(Envelope const & a, Envelope const & b)
{
    unsigned equal = 1;
    for (unsigned i = 0; i < 7; ++i)
    {
        equal &= a.prefix[i] == b.prefix[i];
    }
    for (unsigned i = 0; i < 5; ++i)
    {
        equal &= a.suffix[i] == b.suffix[i];
    }
    return equal;
}

unsigned same(Envelope const & a, Envelope const & b)
{
    return same_guards(a, b) & same(a.first, b.first) & same(a.second, b.second);
}

void verify_array_copy_members(Envelope owner, Packet input)
{
    auto const before = owner;
    owner.first = input;
    owner.second = {};
    __ESBMC_assert(same(owner.first, input) && same(owner.second, Packet{}) && same_guards(owner, before),
                   "Member copies preserve complete payloads, defaults and every neighboring field");
}

struct Nested
{
    Event prefix{};
    std::array<Envelope, 2> values{};
    Event suffix{};
};

void verify_array_copy_nested(Nested owner)
{
    auto const before = owner;
    owner.values[1].first = owner.values[0].second;
    __ESBMC_assert(same(owner.values[1].first, before.values[0].second) &&
                       same(owner.values[1].second, before.values[1].second) &&
                       same_guards(owner.values[1], before.values[1]) && same(owner.values[0], before.values[0]) &&
                       same(owner.prefix, before.prefix) && same(owner.suffix, before.suffix),
                   "Nested same-owner copies bind the correct subobjects and retain all other storage");
}

// Symbolic record indices exercise the fallback used by queue selection.
// Compare against direct field reads, not a second indexed record copy.
void verify_array_copy_indexed_read(std::array<Packet, 3> input, unsigned index)
{
    __ESBMC_assume(index < 3);
    auto copy = input[index];
    __ESBMC_assert(same(copy, input[index]), "Indexed record copy retains the selected complete payload");
    copy.velocity[2].time ^= 1;
    __ESBMC_assert(copy.velocity[2].time != input[index].velocity[2].time,
                   "Indexed record copy owns independent storage");
}

void verify_negative_array_copy_indexed_read(std::array<Packet, 3> input, unsigned index)
{
    __ESBMC_assume(index < 3);
    auto copy = input[index];
    copy.velocity[2].time ^= 1;
    __ESBMC_assert(same(copy, input[index]), "negative array copy indexed_read");
}

void verify_array_copy_overlap(std::array<unsigned char, 16> bytes)
{
    auto const before = bytes;
    ::memmove(bytes.data() + 2, bytes.data(), 5);
    for (unsigned i = 0; i < 16; ++i)
    {
        auto const expected = i >= 2 && i < 7 ? before[i - 2] : before[i];
        __ESBMC_assert(bytes[i] == expected, "Cross-element overlapping ranges retain the byte-copy fallback");
    }
}

void verify_array_copy_representation(Event event, Bits bits)
{
    auto const before = event;
    ::memcpy(&event.value, &bits, sizeof(bits));
    __ESBMC_assert(std::bit_cast<Bits>(event.value) == bits && event.time == before.time &&
                       event.available == before.available,
                   "Differing scalar types preserve exact copied bytes and neighboring metadata");
}

void verify_negative_array_copy_member_frame(Envelope owner, Packet input)
{
    auto const before = owner;
    owner.first = input;
    owner.suffix[4] ^= 1;
    __ESBMC_assert(same_guards(owner, before), "negative array copy member_frame");
}

void verify_negative_array_copy_member_copy(Envelope owner, Packet input)
{
    owner.first = input;
    owner.first.velocity[2].time ^= 1;
    __ESBMC_assert(same(owner.first, input), "negative array copy member_copy");
}

void verify_negative_array_copy_nested_copy(Nested owner)
{
    auto const source = owner.values[0].second;
    owner.values[1].first = source;
    owner.values[1].first.position[0].available = !source.position[0].available;
    __ESBMC_assert(same(owner.values[1].first, source), "negative array copy nested_copy");
}

void verify_negative_array_copy_byte_range(std::array<unsigned char, 16> bytes)
{
    auto const before = bytes;
    ::memmove(bytes.data() + 2, bytes.data(), 5);
    bytes[15] ^= 1;
    __ESBMC_assert(bytes[15] == before[15], "negative array copy byte_range");
}

#ifndef FORMAL_ESKF_NATIVE
void verify_invalid_copy_source(unsigned count)
{
    std::array<unsigned char, 4> source{};
    std::array<unsigned char, 8> destination{};
    __ESBMC_assume(count == 5);
    ::memcpy(destination.data(), source.data(), count);
}

void verify_invalid_copy_destination(unsigned count)
{
    std::array<unsigned char, 8> source{};
    std::array<unsigned char, 4> destination{};
    __ESBMC_assume(count == 5);
    ::memcpy(destination.data(), source.data(), count);
}
#endif

#ifdef FORMAL_ESKF_NATIVE
enum class NegativeControl
{
    first = 1,
    last,
    alias,
    zero,
    member_frame,
    member_copy,
    nested_copy,
    byte_range,
    indexed_read
};

int main(int count, char ** arguments)
{
    Packet input;
    for (unsigned i = 0; i < 3; ++i)
    {
        input.velocity[i] = {Scalar(11 + i), 101 + i, true};
        if (i < 2)
        {
            input.position[i] = {Scalar(23 + i), 211 + i, true};
        }
    }
    input.pending = true;
    input.position[1].value = -Scalar{0};
    Envelope owner;
    owner.first = owner.second = input;
    for (unsigned i = 0; i < 7; ++i)
    {
        owner.prefix[i] = 43 + i;
    }
    for (unsigned i = 0; i < 5; ++i)
    {
        owner.suffix[i] = 71 + i;
    }
    Nested nested;
    nested.values = {owner, owner};
    std::array<unsigned char, 16> bytes{};
    for (unsigned i = 0; i < 16; ++i)
    {
        bytes[i] = static_cast<unsigned char>(i + 1);
    }
    if (count > 1)
    {
        switch (static_cast<NegativeControl>(std::atoi(arguments[1])))
        {
        case NegativeControl::first:
            verify_negative_array_copy_first(input);
            break;
        case NegativeControl::last:
            verify_negative_array_copy_last(input);
            break;
        case NegativeControl::alias:
            verify_negative_array_copy_alias(input);
            break;
        case NegativeControl::zero:
            verify_negative_array_copy_zero();
            break;
        case NegativeControl::member_frame:
            verify_negative_array_copy_member_frame(owner, input);
            break;
        case NegativeControl::member_copy:
            verify_negative_array_copy_member_copy(owner, input);
            break;
        case NegativeControl::nested_copy:
            verify_negative_array_copy_nested_copy(nested);
            break;
        case NegativeControl::byte_range:
            verify_negative_array_copy_byte_range(bytes);
            break;
        case NegativeControl::indexed_read:
            verify_negative_array_copy_indexed_read({input, input, input}, 2);
            break;
        default:
            return 2;
        }
        return 0;
    }
    verify_array_copy_value(input);
    verify_array_copy_move(input);
    verify_array_copy_drain(input);
    verify_array_copy_scalar({31, 37, 41});
    verify_array_copy_members(owner, input);
    verify_array_copy_nested(nested);
    std::array<Packet, 3> indexed{input, input, input};
    for (unsigned source = 0; source < 3; ++source)
    {
        indexed[source].velocity[2].time += source;
        indexed[source].position[1].available = source % 2;
    }
    for (unsigned source = 0; source < 3; ++source)
    {
        verify_array_copy_indexed_read(indexed, source);
    }
    verify_array_copy_overlap(bytes);
    verify_array_copy_representation(input.position[0], std::bit_cast<Bits>(-Scalar{0}));
}
#endif
