// SPDX-License-Identifier: BSD-3-Clause

// Tool qualification: synthesized member equality must bind its unnamed RHS.
#ifdef FORMAL_ESKF_NATIVE
#include <cassert>

static void __ESBMC_assert(bool condition, char const *) { assert(condition); }
#else
extern void __ESBMC_assert(bool, char const *);
#endif

struct Flags
{
    bool first, second;
    bool operator==(Flags const &) const = default;
};

struct Selections
{
    Flags left, right;
    bool operator==(Selections const &) const = default;
};

template <typename T> struct Value
{
    T data;
    bool flag;
    bool operator==(Value const &) const = default;
};

struct Named
{
    int data;
    bool operator==(Named const & other) const = default;
};

bool equal_flags(Flags const & a, Flags const & b) { return a.first == b.first && a.second == b.second; }

bool equal_selections(Selections const & a, Selections const & b)
{
    return equal_flags(a.left, b.left) && equal_flags(a.right, b.right);
}

Selections counted_copy(Selections const & value, unsigned & calls)
{
    ++calls;
    return value;
}

void verify_comparison_flags(Flags a, Flags b)
{
    __ESBMC_assert((a == b) == equal_flags(a, b), "unnamed comparison parameter binds the supplied object");
}

void verify_comparison_nested(Selections a, Selections b)
{
    __ESBMC_assert((a == b) == equal_selections(a, b),
                   "nested comparison parameters retain distinct object identities");
    __ESBMC_assert((a != b) == !equal_selections(a, b), "rewritten inequality negates the same member comparison");
}

void verify_comparison_temporary(Selections a, Selections b)
{
    unsigned calls = 0;
    __ESBMC_assert((a == counted_copy(b, calls)) == equal_selections(a, b) && calls == 1,
                   "temporary comparison binds the complete returned object exactly once");
}

void verify_comparison_instances(Value<int> a, Value<int> b, Value<unsigned> x, Value<unsigned> y)
{
    __ESBMC_assert((a == b) == (a.data == b.data && a.flag == b.flag),
                   "signed comparison instance retains both fields");
    __ESBMC_assert((x == y) == (x.data == y.data && x.flag == y.flag),
                   "unsigned comparison instance retains both fields");
}

void verify_comparison_named(Named a, Named b)
{
    __ESBMC_assert((a == b) == (a.data == b.data), "named comparison parameters retain their existing binding");
}

void verify_negative_comparison_flags()
{
    Flags a{true, false}, b{true, true};
    __ESBMC_assert(a == b, "negative comparison flags");
}

void verify_negative_comparison_nested()
{
    Selections a{{false, false}, {true, false}}, b{{false, false}, {false, false}};
    __ESBMC_assert(a == b, "negative comparison nested");
}

void verify_negative_comparison_temporary()
{
    Selections a{{false, true}, {true, false}}, b = a;
    unsigned calls = 0;
    (void)(a == counted_copy(b, calls));
    __ESBMC_assert(calls == 0, "negative comparison temporary");
}

#ifdef FORMAL_ESKF_NATIVE
int main()
{
    for (unsigned a = 0; a < 16; ++a)
    {
        for (unsigned b = 0; b < 16; ++b)
        {
            Selections left{{bool(a & 1), bool(a & 2)}, {bool(a & 4), bool(a & 8)}};
            Selections right{{bool(b & 1), bool(b & 2)}, {bool(b & 4), bool(b & 8)}};
            verify_comparison_flags(left.left, right.left);
            verify_comparison_nested(left, right);
            verify_comparison_temporary(left, right);
            verify_comparison_instances({-int(a), left.left.first}, {-int(b), right.left.second}, {a, left.right.first},
                                        {b, right.right.second});
            verify_comparison_named({int(a)}, {int(b)});
        }
    }
}
#endif
