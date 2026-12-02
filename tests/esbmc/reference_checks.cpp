// SPDX-License-Identifier: BSD-3-Clause

// Tool qualification, not an ESKF requirement proof. Exercise address-of
// reference-returning calls, including argument side effects and writes.
#include <cstddef>
extern void __ESBMC_assume(bool);
extern void __ESBMC_assert(bool, char const *);

struct Object
{
    int data[64];
    unsigned index;
    unsigned calls;
    int * pointer;

    int & get()
    {
        ++calls;
        return data[index];
    }

    int const & get_const() const { return data[index]; }

    int * view(bool visible) { return visible ? &get() : nullptr; }

    int * view_const(bool visible) { return visible ? const_cast<int *>(&get_const()) : nullptr; }

    int *& pointer_ref() { return pointer; }

    int (&array_ref())[64] { return data; }
};

void verify_reference_identity(Object value, bool visible)
{
    __ESBMC_assume(value.index < 64);
    value.calls = 0;
    auto * p = value.view(visible);
    __ESBMC_assert(p == (visible ? &value.data[value.index] : nullptr), "identity");
    __ESBMC_assert(value.calls == (visible ? 1U : 0U), "single evaluation");
    __ESBMC_assert(value.view_const(visible) == p, "const identity");
}

void verify_reference_write(Object value, int replacement)
{
    __ESBMC_assume(value.index < 64);
    value.calls = 0;
    int * p = &value.get();
    *p = replacement;
    __ESBMC_assert(value.data[value.index] == replacement && value.calls == 1, "write through reference");
    int & named = value.get();
    __ESBMC_assert(&named == &value.data[value.index] && value.calls == 2, "named reference");
}

void verify_reference_pointer(Object value)
{
    value.pointer = &value.data[0];
    int ** p = &value.pointer_ref();
    __ESBMC_assert(p == &value.pointer, "pointer reference address");
    *p = &value.data[63];
    __ESBMC_assert(value.pointer == &value.data[63], "pointer reference write");
}

void verify_reference_array(Object value)
{
    auto * p = &value.array_ref();
    __ESBMC_assert(p == &value.data, "array reference address");
    (*p)[63] = 42;
    __ESBMC_assert(value.data[63] == 42, "array reference write");
}

int function(int x) { return x; }

using Function = int(int);

Function & function_ref() { return function; }

void verify_reference_function()
{
    auto * p = &function_ref();
    __ESBMC_assert(p == &function && p(42) == 42, "function reference address");
}

void verify_negative_identity(Object value)
{
    __ESBMC_assume(value.index < 64);
    value.calls = 0;
    __ESBMC_assert(&value.get() == &value.data[(value.index + 1U) % 64U], "negative identity");
}

void verify_negative_write(Object value)
{
    value.index = 0;
    value.calls = 0;
    value.data[1] = 0;
    *(&value.get()) = 42;
    __ESBMC_assert(value.data[1] == 42, "negative write");
}

void verify_negative_calls(Object value)
{
    __ESBMC_assume(value.index < 64);
    value.calls = 0;
    auto * p = &value.get();
    (void)p;
    __ESBMC_assert(value.calls == 0, "negative calls");
}

// Class lvalues must select the original object, including in repeated loops.
struct Pair
{
    int first{}, second{};

    Pair() = default;
    Pair(Pair const &) = default;

    Pair & operator=(Pair const & other)
    {
        first = other.first;
        second = other.second;
        return *this;
    }
};

void verify_reference_conditional(Pair a, Pair b, bool choose_a, int replacement)
{
    auto const old_a = a, old_b = b;
    auto & selected = choose_a ? a : b;
    __ESBMC_assert(&selected == (choose_a ? &a : &b), "conditional class identity");
    selected.first = replacement;
    __ESBMC_assert(a.first == (choose_a ? replacement : old_a.first) &&
                       b.first == (choose_a ? old_b.first : replacement) && a.second == old_a.second &&
                       b.second == old_b.second,
                   "conditional class write and complementary frame");
    auto const & observed = choose_a ? a : b;
    __ESBMC_assert(observed.first == replacement, "conditional const class read");
}

void verify_reference_loop(Pair a, Pair b)
{
    for (unsigned group = 0; group < 2; ++group)
    {
        auto & selected = group == 0 ? a : b;
        selected = {};
    }
    __ESBMC_assert(a.first == 0 && a.second == 0 && b.first == 0 && b.second == 0,
                   "conditional class loop clears both objects");
}

Pair & select_pair(Pair & value, unsigned & count)
{
    ++count;
    return value;
}

void verify_reference_branch(Pair a, Pair b, bool choice)
{
    unsigned left_calls = 0, right_calls = 0;
    auto & selected = choice ? select_pair(a, left_calls) : select_pair(b, right_calls);
    __ESBMC_assert(&selected == (choice ? &a : &b) && left_calls == unsigned(choice) &&
                       right_calls == unsigned(!choice),
                   "conditional branch has exactly one selected evaluation");
}

void verify_negative_conditional(Pair a, Pair b, bool choice)
{
    auto & selected = choice ? a : b;
    __ESBMC_assert(&selected == (choice ? &b : &a), "negative conditional");
}

Pair const * observe_pair(Pair const & value) { return &value; }

Pair * replace_pair(Pair & value, int replacement)
{
    value.first = replacement;
    return &value;
}

Pair const & return_pair(bool choice, Pair const & a, Pair const & b) { return choice ? a : b; }

struct PairOwner
{
    Pair value;
    Pair const * source;

    explicit PairOwner(Pair const & input) : value(input), source(&input) {}
};

void verify_reference_argument(Pair a, Pair b, bool choice, int replacement)
{
    auto const old_a = a, old_b = b;
    __ESBMC_assert(observe_pair(choice ? a : b) == (choice ? &a : &b), "conditional argument identity");
    __ESBMC_assert(replace_pair(choice ? a : b, replacement) == (choice ? &a : &b),
                   "conditional mutable argument identity");
    __ESBMC_assert(a.first == (choice ? replacement : old_a.first) && b.first == (choice ? old_b.first : replacement) &&
                       a.second == old_a.second && b.second == old_b.second,
                   "conditional argument write and complementary frame");
}

void verify_reference_constructor(Pair a, Pair b, bool choice)
{
    PairOwner const owner(choice ? a : b);
    __ESBMC_assert(owner.source == (choice ? &a : &b) && owner.value.first == (choice ? a.first : b.first) &&
                       owner.value.second == (choice ? a.second : b.second),
                   "conditional constructor argument preserves source and fields");
    PairOwner const fixed(false ? a : b);
    __ESBMC_assert(fixed.source == &b && fixed.value.first == b.first && fixed.value.second == b.second,
                   "constant conditional constructor argument selects the original object");
}

void verify_reference_return(Pair a, Pair b, bool choice)
{
    auto const & selected = return_pair(choice, a, b);
    __ESBMC_assert(&selected == (choice ? &a : &b) && selected.first == (choice ? a.first : b.first) &&
                       selected.second == (choice ? a.second : b.second),
                   "conditional return reference preserves identity and fields");
}

void verify_reference_nested_argument(Pair a, Pair b, Pair const c, bool outer, bool inner)
{
    unsigned first_calls = 0, second_calls = 0;
    auto const * selected =
        observe_pair(outer ? (inner ? select_pair(a, first_calls) : select_pair(b, second_calls)) : c);
    __ESBMC_assert(selected == (outer ? (inner ? &a : &b) : &c) && first_calls == unsigned(outer && inner) &&
                       second_calls == unsigned(outer && !inner),
                   "nested conditional argument selects one object and evaluates only its branch");
}

void verify_negative_argument(Pair a, Pair b, bool choice)
{
    __ESBMC_assert(observe_pair(choice ? a : b) == (choice ? &b : &a), "negative argument");
}

void verify_negative_constructor(Pair a, Pair b, bool choice)
{
    PairOwner const owner(choice ? a : b);
    __ESBMC_assert(owner.source == (choice ? &b : &a), "negative constructor");
}

void verify_negative_return(Pair a, Pair b, bool choice)
{
    __ESBMC_assert(&return_pair(choice, a, b) == (choice ? &b : &a), "negative return");
}

#ifdef FORMAL_ESKF_NATIVE
#include <cstdio>
#include <initializer_list>
#include <cstdlib>

void __ESBMC_assert(bool condition, char const * property)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", property);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "native reference premise"); }

int main()
{
    Pair a, b, c;
    a.first = -31;
    a.second = 12;
    b.first = 47;
    b.second = -53;
    c.first = 61;
    c.second = 79;
    for (bool choice : {false, true})
    {
        verify_reference_conditional(a, b, choice, 101);
        verify_reference_branch(a, b, choice);
        verify_reference_argument(a, b, choice, -103);
        verify_reference_constructor(a, b, choice);
        verify_reference_return(a, b, choice);
        for (bool inner : {false, true})
        {
            verify_reference_nested_argument(a, b, c, choice, inner);
        }
    }
    verify_reference_loop(a, b);
    verify_reference_function();
    Object object{};
    for (unsigned index : {0U, 17U, 63U})
    {
        object.index = index;
        verify_reference_identity(object, false);
        verify_reference_identity(object, true);
        verify_reference_write(object, -107);
        verify_reference_pointer(object);
        verify_reference_array(object);
    }
}
#endif
