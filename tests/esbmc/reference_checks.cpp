// SPDX-License-Identifier: BSD-3-Clause

// Tool qualification, not an ESKF requirement proof. Exercise address-of
// reference-returning calls, including argument side effects and writes.
#include <cstddef>
#include <cstdint>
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

    int & set_first(int value)
    {
        first = value;
        return first;
    }

    int first_value() const { return first; }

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

// Scalar conditional lvalues need the same identity lowering as class lvalues.
// A byte store through bool& must not corrupt its neighbor or lose its selector.
template <typename T> struct ScalarPair
{
    std::uint64_t before;
    T left, right;
    std::uint64_t after;
};

template <typename T> bool scalar_equal(T a, T b) { return a == b; }

template <> bool scalar_equal(double a, double b)
{
    return __builtin_bit_cast(std::uint64_t, a) == __builtin_bit_cast(std::uint64_t, b) ||
           (__builtin_isnan(a) && __builtin_isnan(b));
}

template <typename T> void check_scalar_reference(ScalarPair<T> value, bool choice, T replacement)
{
    auto const old = value;
    auto & selected = choice ? value.left : value.right;
    __ESBMC_assert(&selected == (choice ? &value.left : &value.right), "scalar conditional identity");
    selected = replacement;
    __ESBMC_assert(scalar_equal(value.left, choice ? replacement : old.left) &&
                       scalar_equal(value.right, choice ? old.right : replacement) && value.before == old.before &&
                       value.after == old.after,
                   "scalar conditional write and complementary frame");
}

void verify_reference_scalar(ScalarPair<bool> flags, ScalarPair<int> integers, ScalarPair<double> reals, bool choice,
                             bool flag, int integer, double real)
{
    check_scalar_reference(flags, choice, flag);
    check_scalar_reference(integers, choice, integer);
    check_scalar_reference(reals, choice, real);
}

template <typename T> T * replace_scalar(T & value, T replacement)
{
    value = replacement;
    return &value;
}

template <typename T> T const & return_scalar(bool choice, T const & left, T const & right)
{
    return choice ? left : right;
}

void verify_reference_scalar_argument(ScalarPair<bool> flags, bool choice, bool replacement)
{
    auto const old = flags;
    auto * selected = replace_scalar(choice ? flags.left : flags.right, replacement);
    __ESBMC_assert(
        selected == (choice ? &flags.left : &flags.right) && flags.left == (choice ? replacement : old.left) &&
            flags.right == (choice ? old.right : replacement) && flags.before == old.before && flags.after == old.after,
        "scalar argument retains its selected object and other fields");
}

int & counted_scalar(int & value, unsigned & calls)
{
    ++calls;
    return value;
}

void verify_reference_scalar_return(int a, int b, int c, bool outer, bool inner)
{
    unsigned left_calls = 0, right_calls = 0;
    auto const & selected =
        return_scalar(outer, inner ? counted_scalar(a, left_calls) : counted_scalar(b, right_calls), c);
    __ESBMC_assert(&selected == (outer ? (inner ? &a : &b) : &c) && left_calls == unsigned(inner) &&
                       right_calls == unsigned(!inner),
                   "scalar returned reference preserves nested argument identity and evaluation");
}

void verify_reference_scalar_temporary(bool choice, int integer, double real)
{
    // A mixed-type conditional is a value, not an alias of either operand.
    auto const & value = choice ? integer : real;
    double const expected = choice ? double(integer) : real;
    __ESBMC_assert(scalar_equal(value, expected), "scalar conditional temporary retains its converted value");
    integer = 0;
    real = -17.;
    __ESBMC_assert(scalar_equal(value, expected), "scalar conditional temporary is independent of its operands");
}

void verify_negative_scalar(ScalarPair<bool> value, bool choice)
{
    auto & selected = choice ? value.left : value.right;
    __ESBMC_assert(&selected == (choice ? &value.right : &value.left), "negative scalar");
}

void verify_negative_scalar_argument(ScalarPair<bool> value, bool choice)
{
    auto * selected = replace_scalar(choice ? value.left : value.right, true);
    __ESBMC_assert(selected == (choice ? &value.right : &value.left), "negative scalar_argument");
}

void verify_negative_scalar_return(int a, int b, bool choice)
{
    __ESBMC_assert(&return_scalar(choice, a, b) == (choice ? &b : &a), "negative scalar_return");
}

struct ChoicePair
{
    bool a, b;
    unsigned preserved;
};

void verify_reference_choice_epoch(ChoicePair owner, bool select_a, bool replacement)
{
    auto const old = owner;
    bool const selected_a = select_a;
    bool & selected = select_a ? owner.a : owner.b;

    select_a = !select_a;
    selected = replacement;

    __ESBMC_assert(owner.a == (selected_a ? replacement : old.a) && owner.b == (selected_a ? old.b : replacement) &&
                       owner.preserved == old.preserved,
                   "Choice preserves binding epoch and complementary fields");
}

void verify_reference_choice_reassignment(ChoicePair owner, bool selection, bool replacement)
{
    bool * p = selection ? &owner.a : &owner.b;
    *p = replacement;
    p = selection ? &owner.b : &owner.a;
    *p = !replacement;

    __ESBMC_assert(owner.a == (selection ? replacement : !replacement) &&
                       owner.b == (selection ? !replacement : replacement),
                   "Reassigned pointer uses its new choice");
}

void verify_reference_choice_guard(bool selection, unsigned replacement)
{
    unsigned values[2] = {11, 22};
    unsigned * p = selection ? values : values + 2;
    if (selection)
    {
        *p = replacement;
    }

    __ESBMC_assert(values[0] == (selection ? replacement : 11) && values[1] == 22,
                   "Unselected one-past pointer is not dereferenced");
}

void verify_reference_choice_nested(ChoicePair owner, bool first, bool second, bool value)
{
    bool outside = !value;
    auto const old = owner;
    bool * p = first ? (second ? &owner.a : &owner.b) : &outside;
    *p = value;

    __ESBMC_assert(owner.a == (first && second ? value : old.a) && owner.b == (first && !second ? value : old.b) &&
                       outside == (first ? !value : value) && owner.preserved == old.preserved,
                   "Nested conditional pointers retain all guarded alternatives");
}

void verify_negative_choice_epoch(ChoicePair owner, bool selection)
{
    bool & selected = selection ? owner.a : owner.b;
    selection = !selection;
    selected = true;
    bool const other = selection ? owner.a : owner.b;
    __ESBMC_assert(other, "negative choice_epoch");
}

void verify_invalid_choice_bounds(bool selection)
{
    unsigned values[2] = {11, 22};
    unsigned * p = selection ? values : values + 2;
    *p = 9;
}

// Implicit object pointers must select the actual subobject for a direct
// conditional member call or overloaded assignment, including constant arms.
struct ImplicitOwner
{
    unsigned before{}, after{};
    Pair left, right;
};

bool same_pair(Pair const & a, Pair const & b) { return a.first == b.first && a.second == b.second; }

bool choose_object(bool choice, unsigned & calls)
{
    ++calls;
    return choice;
}

void verify_reference_implicit_member(ImplicitOwner owner, bool choice, int replacement)
{
    auto const old = owner;
    auto & selected = (choice ? owner.left : owner.right).set_first(replacement);
    __ESBMC_assert(&selected == (choice ? &owner.left.first : &owner.right.first), "implicit member return identity");
    __ESBMC_assert(owner.left.first == (choice ? replacement : old.left.first) &&
                       owner.right.first == (choice ? old.right.first : replacement) &&
                       owner.left.second == old.left.second && owner.right.second == old.right.second &&
                       owner.before == old.before && owner.after == old.after,
                   "implicit member writes only selected subobject");
}

void verify_reference_implicit_const(ImplicitOwner owner, bool choice)
{
    auto const before = owner;
    ImplicitOwner const & observed = owner;
    auto const value = (choice ? observed.left : observed.right).first_value();
    __ESBMC_assert(value == (choice ? owner.left.first : owner.right.first) && same_pair(owner.left, before.left) &&
                       same_pair(owner.right, before.right) && owner.before == before.before &&
                       owner.after == before.after,
                   "implicit const member reads selected subobject without mutation");
}

void verify_reference_implicit_assignment(ImplicitOwner owner, bool choice, Pair replacement)
{
    auto const old = owner;
    Pair & assigned = ((choice ? owner.left : owner.right) = replacement);
    __ESBMC_assert(&assigned == (choice ? &owner.left : &owner.right) &&
                       same_pair(owner.left, choice ? replacement : old.left) &&
                       same_pair(owner.right, choice ? old.right : replacement) && owner.before == old.before &&
                       owner.after == old.after,
                   "implicit assignment preserves selected identity and every complementary field");
}

void verify_reference_implicit_constant(ImplicitOwner owner, Pair replacement)
{
    auto const old = owner;
    (true ? owner.left : owner.right).set_first(replacement.first);
    (false ? owner.left : owner.right) = replacement;
    __ESBMC_assert(owner.left.first == replacement.first && owner.left.second == old.left.second &&
                       same_pair(owner.right, replacement) && owner.before == old.before && owner.after == old.after,
                   "constant implicit-object conditions select different original subobjects");
}

void verify_reference_implicit_nested(ImplicitOwner owner, Pair outside, bool outer, bool inner, int replacement)
{
    auto const old = owner;
    auto const prior = outside;
    unsigned calls = 0;
    auto & selected =
        (choose_object(outer, calls) ? (inner ? owner.left : owner.right) : outside).set_first(replacement);
    __ESBMC_assert(calls == 1 &&
                       &selected == (outer ? (inner ? &owner.left.first : &owner.right.first) : &outside.first),
                   "nested implicit object evaluates selector once and retains reference identity");
    __ESBMC_assert(owner.left.first == (outer && inner ? replacement : old.left.first) &&
                       owner.right.first == (outer && !inner ? replacement : old.right.first) &&
                       outside.first == (outer ? prior.first : replacement) && owner.left.second == old.left.second &&
                       owner.right.second == old.right.second && outside.second == prior.second &&
                       owner.before == old.before && owner.after == old.after,
                   "nested implicit object retains all unselected fields");
}

void verify_reference_implicit_epoch(ImplicitOwner owner, bool choice, int first, int replacement)
{
    auto const old = owner;
    bool const original = choice;
    auto & selected = (choice ? owner.left : owner.right).set_first(first);
    choice = !choice;
    selected = replacement;
    __ESBMC_assert(choice != original && owner.left.first == (original ? replacement : old.left.first) &&
                       owner.right.first == (original ? old.right.first : replacement) &&
                       owner.left.second == old.left.second && owner.right.second == old.right.second &&
                       owner.before == old.before && owner.after == old.after,
                   "implicit member reference retains its binding after the selector changes");
}

void verify_negative_implicit_member(ImplicitOwner owner, bool choice, int replacement)
{
    auto const old = owner;
    (choice ? owner.left : owner.right).set_first(replacement);
    __ESBMC_assert(same_pair(owner.left, old.left) && same_pair(owner.right, old.right), "negative implicit_member");
}

void verify_negative_implicit_assignment(ImplicitOwner owner, bool choice, Pair replacement)
{
    Pair & assigned = ((choice ? owner.left : owner.right) = replacement);
    __ESBMC_assert(&assigned == (choice ? &owner.right : &owner.left), "negative implicit_assignment");
}

void verify_negative_implicit_nested(ImplicitOwner owner, bool choice, int replacement)
{
    unsigned calls = 0;
    (choose_object(choice, calls) ? owner.left : owner.right).set_first(replacement);
    __ESBMC_assert(calls == 0, "negative implicit_nested");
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
    ChoicePair fixture{false, true, 73};
    for (bool first : {false, true})
    {
        for (bool second : {false, true})
        {
            verify_reference_choice_epoch(fixture, first, second);
            verify_reference_choice_reassignment(fixture, first, second);
            verify_reference_choice_guard(first, second ? 0U : UINT32_MAX);
            verify_reference_choice_nested(fixture, first, second, false);
            verify_reference_choice_nested(fixture, first, second, true);
        }
    }

    Pair a, b, c;
    a.first = -31;
    a.second = 12;
    b.first = 47;
    b.second = -53;
    c.first = 61;
    c.second = 79;
    for (bool choice : {false, true})
    {
        for (bool flag : {false, true})
        {
            verify_reference_scalar({31, true, false, 47}, {53, -7, 11, 59}, {61, -0., 1.25, 67}, choice, flag, -13,
                                    -0.);
            verify_reference_scalar_argument({71, false, true, 73}, choice, flag);
        }
        verify_reference_scalar_temporary(choice, -19, __builtin_nan(""));
        verify_reference_scalar_temporary(choice, 23, -0.);
        verify_reference_conditional(a, b, choice, 101);
        verify_reference_branch(a, b, choice);
        verify_reference_argument(a, b, choice, -103);
        verify_reference_constructor(a, b, choice);
        verify_reference_return(a, b, choice);
        for (bool inner : {false, true})
        {
            verify_reference_scalar_return(-29, 31, -37, choice, inner);
            verify_reference_nested_argument(a, b, c, choice, inner);
        }
    }
    ImplicitOwner owner;
    owner.before = 31;
    owner.after = 47;
    owner.left = a;
    owner.right = b;
    for (bool outer : {false, true})
    {
        verify_reference_implicit_member(owner, outer, -101);
        verify_reference_implicit_const(owner, outer);
        verify_reference_implicit_assignment(owner, outer, c);
        verify_reference_implicit_constant(owner, c);
        verify_reference_implicit_epoch(owner, outer, 103, -107);
        for (bool inner : {false, true})
        {
            verify_reference_implicit_nested(owner, c, outer, inner, 109);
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
