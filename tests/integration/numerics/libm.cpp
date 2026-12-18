// SPDX-License-Identifier: BSD-3-Clause

#include <algorithm>
#include <cfenv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <mpfr.h>
#include <xmmintrin.h>

#include <formal_eskf/scalar/backend/standard.hpp>
#include <formal_eskf/runtime/sensors/height/barometric_altitude.hpp>

namespace
{
using Math = formal_eskf::scalar::StandardMath<double>;

struct Check
{
    char const * name;
    int count{};
    double peak{};
};

// Enclose the real result by rounding the independent reference both ways.
// Measuring against both ends gives an upper bound, even near an ULP boundary.
class Reference
{
public:
    Reference() { mpfr_inits2(256, m_x, m_y, m_lower, m_upper, m_error, nullptr); }

    ~Reference() { mpfr_clears(m_x, m_y, m_lower, m_upper, m_error, nullptr); }

    Reference(Reference const &) = delete;
    Reference & operator=(Reference const &) = delete;

    void unary(Check & check, double x, double actual, int (*operation)(mpfr_ptr, mpfr_srcptr, mpfr_rnd_t))
    {
        mpfr_set_d(m_x, x, MPFR_RNDN);
        mpfr_set_zero(m_y, 1);
        operation(m_lower, m_x, MPFR_RNDD);
        operation(m_upper, m_x, MPFR_RNDU);
        compare(check, actual, operation == mpfr_sqrt);
    }

    void binary(Check & check, double x, double y, double actual,
                int (*operation)(mpfr_ptr, mpfr_srcptr, mpfr_srcptr, mpfr_rnd_t))
    {
        mpfr_set_d(m_x, x, MPFR_RNDN);
        mpfr_set_d(m_y, y, MPFR_RNDN);
        operation(m_lower, m_x, m_y, MPFR_RNDD);
        operation(m_upper, m_x, m_y, MPFR_RNDU);
        compare(check, actual, false);
    }

private:
    void compare(Check & check, double value, bool root)
    {
        double const lower = mpfr_get_d(m_lower, MPFR_RNDN);
        double const upper = mpfr_get_d(m_upper, MPFR_RNDN);
        if (!std::isfinite(value) || !std::isfinite(lower) || lower != upper ||
            std::signbit(lower) != std::signbit(upper))
        {
            std::fputs("Nonfinite result or inconclusive MPFR enclosure\n", stderr);
            std::exit(EXIT_FAILURE);
        }

        int const exponent = lower == 0 ? -1074 : std::max(-1074, std::ilogb(lower) - 52);
        double error = 0.;
        for (auto const end : {m_lower, m_upper})
        {
            mpfr_sub_d(m_error, end, value, MPFR_RNDA);
            mpfr_abs(m_error, m_error, MPFR_RNDU);
            mpfr_mul_2si(m_error, m_error, -exponent, MPFR_RNDU);
            error = std::max(error, mpfr_get_d(m_error, MPFR_RNDU));
        }

        bool const exact_zero = mpfr_zero_p(m_lower) && mpfr_zero_p(m_upper);
        if (error > 2. || (root && value != lower) ||
            (exact_zero && (value != 0. || std::signbit(value) != std::signbit(lower))))
        {
            mpfr_fprintf(stderr, "%s at (%Ra, %Ra) gave %a, error %.17g ULP\n", check.name, m_x, m_y, value, error);
            std::exit(EXIT_FAILURE);
        }
        check.peak = std::max(check.peak, error);
        ++check.count;
    }

    mpfr_t m_x, m_y, m_lower, m_upper, m_error;
};
} // namespace

int main()
{
    if (std::fegetround() != FE_TONEAREST || (_mm_getcsr() & ((1U << 15U) | (1U << 6U))) != 0)
    {
        return EXIT_FAILURE;
    }

    Reference ref;
    Check sine{"sin"}, cosine{"cos"}, arc{"acos"}, root{"sqrt"}, radius{"hypot"}, angle{"atan2"}, power{"pow"};
    auto trig = [&](double x)
    {
        double const s = Math::sin(x);
        double const c = Math::cos(x);
        ref.unary(sine, x, s, mpfr_sin);
        ref.unary(cosine, x, c, mpfr_cos);
    };

    constexpr double tiny = std::numeric_limits<double>::denorm_min();
    constexpr double normal = std::numeric_limits<double>::min();
    constexpr double pi = Math::pi();

    for (double x : {0., -0., tiny, -tiny, normal, -normal, 0x1p-27, 0x1p-5, pi / 2, -pi / 2, pi, -pi, 2 * pi, -2 * pi})
    {
        for (double v : {std::nextafter(x, -INFINITY), x, std::nextafter(x, INFINITY)})
        {
            trig(v);
            if (v >= 0.)
            {
                ref.unary(root, v, Math::sqrt(v), mpfr_sqrt);
            }
            for (double u : {0., -0., tiny, 1., -1., 6356752.314, -6356752.314})
            {
                if (u != 0. || v != 0.)
                {
                    ref.binary(angle, v, u, Math::atan2(v, u), mpfr_atan2);
                }
                ref.binary(radius, v, u, Math::hypot(v, u), mpfr_hypot);
            }
        }
    }

    constexpr formal_eskf::runtime::BarometricParameters<double> atmosphere;
    constexpr double exponent = atmosphere.gas_constant * atmosphere.lapse_rate_k_per_m / atmosphere.gravity_m_s2;
    for (int i = 0; i <= 32768; ++i)
    {
        double const z = static_cast<double>(i) / 32768.;
        trig((2 * z - 1) * pi);
        ref.unary(arc, 2 * z - 1, Math::acos(2 * z - 1), mpfr_acos);
        ref.unary(root, 1 - 0.007 * z, Math::sqrt(1 - 0.007 * z), mpfr_sqrt);
        double const y = (z - 0.5) * 13e6;
        double const x = 6.5e6 * (1 - z);
        ref.binary(angle, y, x, Math::atan2(y, x), mpfr_atan2);
        ref.binary(radius, z * 6.5e6, x, Math::hypot(z * 6.5e6, x), mpfr_hypot);
        ref.binary(power, 0.2 + 1.6 * z, exponent, Math::pow(0.2 + 1.6 * z, exponent), mpfr_pow);
        ref.binary(power, 0.75 + 0.37 * z, 1 / exponent, Math::pow(0.75 + 0.37 * z, 1 / exponent), mpfr_pow);
    }

    for (int j = -1074; j <= 1023; ++j)
    {
        double const v = std::ldexp(1., j);
        ref.unary(root, v, Math::sqrt(v), mpfr_sqrt);
        ref.binary(radius, v, v / 2, Math::hypot(v, v / 2), mpfr_hypot);
        ref.binary(angle, -v, v / 4, Math::atan2(-v, v / 4), mpfr_atan2);
    }

    std::printf("MPFR %s\n", mpfr_get_version());
    for (auto const & check : {sine, cosine, arc, root, radius, angle, power})
    {
        std::printf("%s %d %.17g\n", check.name, check.count, check.peak);
    }
}
