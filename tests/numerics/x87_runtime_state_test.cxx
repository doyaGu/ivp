#include <ivu_x87.hxx>
#include <x87_softfloat.hxx>
#include <cstdio>
#include <cstring>

#if IVP_X87_ARITHMETIC == IVP_X87_HARD || IVP_X87_ARITHMETIC_TRANSCENDENTAL == IVP_X87_HARD
static unsigned short host_control()
{
    unsigned short word;
#if defined(_MSC_VER)
    __asm fnstcw word
#else
    __asm__ __volatile__("fnstcw %0" : "=m"(word));
#endif
    return word;
}

static void host_control(unsigned short word)
{
#if defined(_MSC_VER)
    __asm fldcw word
#else
    __asm__ __volatile__("fldcw %0" : : "m"(word) : "memory");
#endif
}
#endif

static void clear_flags(IVP_X87_Arithmetic &fp)
{
    fp.clear_exception_flags();
#if IVP_X87_ARITHMETIC == IVP_X87_HARD || IVP_X87_ARITHMETIC_TRANSCENDENTAL == IVP_X87_HARD
#if defined(_MSC_VER)
    __asm fnclex
#else
    __asm__ __volatile__("fnclex" : : : "memory");
#endif
#endif
}

static unsigned flags(const IVP_X87_Arithmetic &fp)
{
    unsigned result = fp.get_exception_flags();
#if IVP_X87_ARITHMETIC == IVP_X87_HARD || IVP_X87_ARITHMETIC_TRANSCENDENTAL == IVP_X87_HARD
    unsigned short status;
#if defined(_MSC_VER)
    __asm fnstsw status
#else
    __asm__ __volatile__("fnstsw %0" : "=m"(status) : : "memory");
#endif
    result |= status & 0x3f;
#endif
    return result;
}

static int check(bool condition, const char *message)
{
    if(condition) return 0;
    std::printf("FAIL: %s\n", message);
    return 1;
}

static extFloat80_t raw(const IVP_U_Float80 &value)
{
    extFloat80_t result;
    result.signExp = value.get_sign_exponent();
    result.signif = value.get_significand();
    return result;
}

static softfloat_status_t reference_status()
{
    softfloat_status_t status;
    std::memset(&status, 0, sizeof(status));
    status.softfloat_exceptionMasks = softfloat_all_exceptions_mask;
    status.extF80_roundingPrecision = 80;
    status.softfloat_roundingMode = softfloat_round_near_even;
    return status;
}

static bool same(const IVP_U_Float80 &value, const extFloat80_t &expected)
{
    return value.get_sign_exponent() == expected.signExp && value.get_significand() == expected.signif;
}

// sqrt, frndint and fscale are absent from the random fast-path test.
// Keep operands in integer form so neither a literal nor the scalar ABI
// quiets an sNaN or rounds an extended input before the operation under test.
static int check_arithmetic_boundaries()
{
    enum Operation { ROOT, ROUND, SCALE };
    struct Case { const char *name; Operation operation; uint16_t ae; uint64_t as; uint16_t be; uint64_t bs; };
    const Case cases[] = {
        {"sqrt(-0)", ROOT, 0x8000, 0, 0, 0},
        {"sqrt(2)", ROOT, 0x4000, UINT64_C(0x8000000000000000), 0, 0},
        {"sqrt(-1)", ROOT, 0xbfff, UINT64_C(0x8000000000000000), 0, 0},
        {"sqrt(min subnormal)", ROOT, 0, 1, 0, 0},
        {"sqrt(sNaN)", ROOT, 0x7fff, UINT64_C(0x8000000000000001), 0, 0},
        {"sqrt(qNaN)", ROOT, 0x7fff, UINT64_C(0xc000000000000001), 0, 0},
        {"round(+0.5)", ROUND, 0x3ffe, UINT64_C(0x8000000000000000), 0, 0},
        {"round(-0.5)", ROUND, 0xbffe, UINT64_C(0x8000000000000000), 0, 0},
        {"round(2.5)", ROUND, 0x4000, UINT64_C(0xa000000000000000), 0, 0},
        {"round(above 2.5)", ROUND, 0x4000, UINT64_C(0xa000000000000001), 0, 0},
        {"scale(+1,+1.5) truncates", SCALE, 0x3fff, UINT64_C(0x8000000000000000), 0x3fff, UINT64_C(0xc000000000000000)},
        {"scale(+1,-1.5) truncates", SCALE, 0x3fff, UINT64_C(0x8000000000000000), 0xbfff, UINT64_C(0xc000000000000000)},
        {"scale overflow", SCALE, 0x7ffe, UINT64_C(0xffffffffffffffff), 0x3fff, UINT64_C(0x8000000000000000)},
        {"scale exact subnormal", SCALE, 1, UINT64_C(0x8000000000000000), 0xbfff, UINT64_C(0x8000000000000000)},
        {"scale underflow tie", SCALE, 0, 1, 0xbfff, UINT64_C(0x8000000000000000)},
        {"scale(-0,+3)", SCALE, 0x8000, 0, 0x4000, UINT64_C(0xc000000000000000)}
    };
    int failures = 0;
    IVP_X87_Arithmetic fp;
    const IVP_X87_Arithmetic::Precision precisions[] = {
        IVP_X87_Arithmetic::PRECISION_24, IVP_X87_Arithmetic::PRECISION_53, IVP_X87_Arithmetic::PRECISION_64};
    for(unsigned p = 0; p < sizeof(precisions) / sizeof(precisions[0]); ++p)
    {
        for(int r = IVP_X87_Arithmetic::ROUND_NEAREST; r <= IVP_X87_Arithmetic::ROUND_TO_ZERO; ++r)
        {
            fp.set_precision(precisions[p]);
            fp.set_rounding(static_cast<IVP_X87_Arithmetic::Rounding>(r));
            for(unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
            {
                const Case &c = cases[i];
                const IVP_U_Float80 a = IVP_U_Float80::from_bits(c.ae, c.as);
                const IVP_U_Float80 b = IVP_U_Float80::from_bits(c.be, c.bs);
                softfloat_status_t status = reference_status();
                status.extF80_roundingPrecision = p == 0 ? 32 : p == 1 ? 64 : 80;
                status.softfloat_roundingMode = static_cast<uint8_t>(r);
                clear_flags(fp);
                const IVP_U_Float80 actual = c.operation == ROOT ? fp.square_root(a)
                    : c.operation == ROUND ? fp.round_integer(a) : fp.scale(a, b);
                const unsigned actual_flags = flags(fp);
                const extFloat80_t expected = c.operation == ROOT ? extF80_sqrt(raw(a), &status)
                    : c.operation == ROUND ? extF80_roundToInt(raw(a), &status) : extF80_scale(raw(a), raw(b), &status);
                const int failed = check(same(actual, expected) && actual_flags == (status.softfloat_exceptionFlags & 0x3f), c.name);
                if(failed) std::printf("  precision=%d rounding=%d flags=%02x expected=%02x\n",
                    static_cast<int>(precisions[p]), r, actual_flags, static_cast<unsigned>(status.softfloat_exceptionFlags & 0x3f));
                failures += failed;
            }
        }
    }
    return failures;
}

static int check_trig_boundaries()
{
    const IVP_U_Float80 inputs[] = {
        IVP_U_Float80::from_bits(0x403d, UINT64_C(0xffffffffffffffff)), // just below 2^63
        IVP_U_Float80::from_bits(0x403e, UINT64_C(0x8000000000000000)), // +2^63
        IVP_U_Float80::from_bits(0xc03e, UINT64_C(0x8000000000000000)), // -2^63
        IVP_U_Float80::from_bits(0x7fff, UINT64_C(0x8000000000000000)), // infinity
        IVP_U_Float80::from_bits(0x7fff, UINT64_C(0xc000000000000001)), // qNaN
        IVP_U_Float80::from_bits(0x7fff, UINT64_C(0x8000000000000001)), // sNaN
        IVP_U_Float80::from_bits(0x403e, 1),                          // unsupported unnormal
        IVP_U_Float80::from_bits(0xffff, UINT64_C(0x8000000000000000)), // -infinity
        IVP_U_Float80::from_bits(0x8000, 0)                           // -0
    };
    int failures = 0;
    IVP_X87_Arithmetic fp;
    for(unsigned i = 0; i < sizeof(inputs) / sizeof(inputs[0]); ++i)
    {
        for(int cosine = 0; cosine != 2; ++cosine)
        {
            softfloat_status_t status = reference_status();
            extFloat80_t expected = raw(inputs[i]);
            const bool expected_outside = (cosine ? fcos(expected, status) : fsin(expected, status)) != 0;
            clear_flags(fp);
            bool outside = !expected_outside;
            const IVP_U_Float80 actual = cosine ? fp.cosine(inputs[i], &outside) : fp.sine(inputs[i], &outside);
            const unsigned actual_flags = flags(fp);
            failures += check(outside == expected_outside, cosine ? "fcos range classification" : "fsin range classification");
            failures += check(actual_flags == (status.softfloat_exceptionFlags & 0x3f), "trig boundary flags");
            // In-range finite approximations may differ by processor. Here
            // require a finite result in [-1,1], not equality to Intel's bits.
            failures += check(i == 0 && IVP_X87_ARITHMETIC_TRANSCENDENTAL == IVP_X87_HARD
                ? (actual.get_sign_exponent() & 0x7fff) <= 0x3fff
                && ((actual.get_sign_exponent() & 0x7fff) != 0x3fff
                    || actual.get_significand() == UINT64_C(0x8000000000000000))
                : same(actual, expected), "trig boundary result");
        }
    }
    return failures;
}

static int check_transcendental_samples()
{
    // A small tolerance for these ordinary, well-conditioned inputs only;
    // it is not an error bound for all hardware transcendental arguments.
    const char *names[] = {"sin(0.5)", "cos(0.5)", "atan2(0.5,1.5)", "2^0.5-1", "0.5*log2(1.5)"};
    const IVP_U_Float80 half = IVP_U_Float80::from_bits(0x3ffe, UINT64_C(0x8000000000000000));
    const IVP_U_Float80 three_halves = IVP_U_Float80::from_bits(0x3fff, UINT64_C(0xc000000000000000));
    IVP_X87_Arithmetic fp;
    int failures = 0;
    const uint64_t tolerance = IVP_X87_ARITHMETIC_TRANSCENDENTAL == IVP_X87_HARD ? 2 : 0;
    for(unsigned i = 0; i < sizeof(names) / sizeof(names[0]); ++i)
    {
        softfloat_status_t status = reference_status();
        extFloat80_t expected = raw(half);
        switch(i)
        {
        case 0: fsin(expected, status); break;
        case 1: fcos(expected, status); break;
        case 2: expected = fpatan(raw(three_halves), raw(half), status); break;
        case 3: expected = f2xm1(raw(half), status); break;
        default: expected = fyl2x(raw(three_halves), raw(half), status); break;
        }
        clear_flags(fp);
        const IVP_U_Float80 actual = i == 0 ? fp.sine(half) : i == 1 ? fp.cosine(half)
            : i == 2 ? fp.arctangent(half, three_halves) : i == 3 ? fp.power2_minus1(half)
            : fp.log2_multiply(three_halves, half);
        const unsigned actual_flags = flags(fp);
        const uint64_t sig = actual.get_significand();
        const uint64_t distance = sig >= expected.signif ? sig - expected.signif : expected.signif - sig;
        failures += check(actual.get_sign_exponent() == expected.signExp && distance <= tolerance
            && actual_flags == (status.softfloat_exceptionFlags & 0x3f), names[i]);
        if(distance != 0) std::printf("%s: significand distance %llu ulp\n", names[i],
            static_cast<unsigned long long>(distance));
    }
    return failures;
}

int main()
{
#if IVP_X87_ARITHMETIC == IVP_X87_HARD || IVP_X87_ARITHMETIC_TRANSCENDENTAL == IVP_X87_HARD
    const unsigned short original_control = host_control();
    // Boundary checks deliberately raise every masked exception class.
    host_control(static_cast<unsigned short>((original_control & ~0x0f00) | 0x033f));
#endif
    int failures = check_arithmetic_boundaries() + check_trig_boundaries() + check_transcendental_samples();
    const IVP_U_Float80 zero = IVP_U_Float80::from_bits(0, 0);
    const IVP_U_Float80 one = IVP_U_Float80::from_bits(0x3fff, UINT64_C(0x8000000000000000));
    const IVP_U_Float80 half = IVP_U_Float80::from_bits(0x3ffe, UINT64_C(0x8000000000000000));
    const IVP_U_Float80 below_one = IVP_U_Float80::from_bits(0x3ffe, UINT64_C(0xffffffffffffffff));
    const IVP_U_Float80 two = IVP_U_Float80::from_bits(0x4000, UINT64_C(0x8000000000000000));
    const IVP_U_Float80 snan = IVP_U_Float80::from_bits(0x7fff, UINT64_C(0x8000000000000001));
    const IVP_U_Float80 qnan = IVP_U_Float80::from_bits(0x7fff, UINT64_C(0xc000000000000001));
    const IVP_X87_Arithmetic::Precision precisions[] = {
        IVP_X87_Arithmetic::PRECISION_24, IVP_X87_Arithmetic::PRECISION_53, IVP_X87_Arithmetic::PRECISION_64};
    for(unsigned p = 0; p < sizeof(precisions) / sizeof(precisions[0]); ++p)
    {
        for(int r = IVP_X87_Arithmetic::ROUND_NEAREST; r <= IVP_X87_Arithmetic::ROUND_TO_ZERO; ++r)
        {
            IVP_X87_Arithmetic fp(precisions[p], static_cast<IVP_X87_Arithmetic::Rounding>(r));
            for(int cosine = 0; cosine != 2; ++cosine)
            {
                clear_flags(fp);
                if(cosine) fp.arccosine(half); else fp.arcsine(half);
                failures += check((flags(fp) & IVP_X87_Arithmetic::EXCEPTION_INEXACT_RESULT) != 0,
                    "asin/acos must preserve inexact");

                clear_flags(fp);
                if(cosine) fp.arccosine(below_one); else fp.arcsine(below_one);
                failures += check((flags(fp) & IVP_X87_Arithmetic::EXCEPTION_INEXACT_RESULT) != 0,
                    "asin/acos endpoint shortcuts must preserve argument-conversion flags");

                clear_flags(fp);
                if(cosine) fp.arccosine(two); else fp.arcsine(two);
                failures += check((flags(fp) & IVP_X87_Arithmetic::EXCEPTION_INVALID_OPERATION) != 0,
                    "asin/acos outside the domain must raise invalid");

                clear_flags(fp);
                if(cosine) fp.arccosine(snan); else fp.arcsine(snan);
                failures += check((flags(fp) & IVP_X87_Arithmetic::EXCEPTION_INVALID_OPERATION) != 0,
                    "asin/acos of a signaling NaN must preserve invalid");

                clear_flags(fp);
                if(cosine) fp.arccosine(qnan); else fp.arcsine(qnan);
                failures += check(flags(fp) == 0, "asin/acos of a quiet NaN must not raise exceptions");

                clear_flags(fp);
                fp.compare(snan, one);
                if(cosine) fp.arccosine(one); else fp.arcsine(zero);
                failures += check((flags(fp) & IVP_X87_Arithmetic::EXCEPTION_INVALID_OPERATION) != 0,
                    "asin/acos must preserve existing exceptions");
                clear_flags(fp);
                failures += check(flags(fp) == 0, "clearing exceptions must clear merged runtime flags");
            }
        }
    }

#if IVP_X87_ARITHMETIC == IVP_X87_HARD || IVP_X87_ARITHMETIC_TRANSCENDENTAL == IVP_X87_HARD
    const unsigned short saved = host_control();
    const unsigned short nearest64 = static_cast<unsigned short>((saved & ~0x0f00) | 0x0300);
    host_control(nearest64);
    IVP_X87_Arithmetic fp;
    const IVP_U_Float80 increment = IVP_U_Float80::from_bits(0x3fc3, UINT64_C(0x8000000000000000));
    const unsigned short alternatives[] = {0x0200, 0x0000, 0x0700, 0x0b00, 0x0f00};
    for(unsigned i = 0; i < sizeof(alternatives) / sizeof(alternatives[0]); ++i)
    {
        host_control(static_cast<unsigned short>((saved & ~0x0f00) | alternatives[i]));
        clear_flags(fp);
#if IVP_X87_ARITHMETIC == IVP_X87_HARD
        const IVP_U_Float80 sum = fp.add(one, increment);
        failures += check(sum.get_sign_exponent() == 0x3fff
            && sum.get_significand() == UINT64_C(0x8000000000000008),
            "HARD must retain the object's precision after the host control changes");
#endif
#if IVP_X87_ARITHMETIC_TRANSCENDENTAL == IVP_X87_HARD
        fp.sine(half);
        failures += check((fp.get_exception_flags() & IVP_X87_Arithmetic::EXCEPTION_INEXACT_RESULT) != 0,
            "HARD transcendentals must use software status when the host control differs");
#endif
        failures += check(host_control() == static_cast<unsigned short>((saved & ~0x0f00) | alternatives[i]),
            "falling back must preserve the host control word");
    }
#if IVP_X87_ARITHMETIC_TRANSCENDENTAL == IVP_X87_HARD
    host_control(nearest64);
    clear_flags(fp);
    const IVP_U_Float80 sine = fp.sine(half);
    failures += check(sine.get_sign_exponent() == 0x3ffd
        && flags(fp) == IVP_X87_Arithmetic::EXCEPTION_INEXACT_RESULT
        && fp.get_exception_flags() == 0, "restored control must re-enable native transcendentals");
#endif
#if IVP_X87_ARITHMETIC == IVP_X87_HARD
    // The existing loop checks fallback. Now return to native dispatch on
    // the same object, then combine flags raised on both sides of the switch.
    host_control(nearest64);
    clear_flags(fp);
    const IVP_U_Float80 quotient = fp.divide(one, zero);
    failures += check(quotient.get_sign_exponent() == 0x7fff
        && (flags(fp) & IVP_X87_Arithmetic::EXCEPTION_DIVISION_BY_ZERO) != 0
        && fp.get_exception_flags() == 0, "restored control must re-enable native arithmetic");
    host_control(static_cast<unsigned short>((nearest64 & ~0x0f00) | 0x0200));
    const IVP_U_Float80 invalid = fp.square_root(fp.negate(one));
    failures += check((invalid.get_sign_exponent() & 0x7fff) == 0x7fff
        && (fp.get_exception_flags() & IVP_X87_Arithmetic::EXCEPTION_INVALID_OPERATION) != 0
        && flags(fp) == (IVP_X87_Arithmetic::EXCEPTION_INVALID_OPERATION | IVP_X87_Arithmetic::EXCEPTION_DIVISION_BY_ZERO),
        "native and fallback exceptions must stay sticky across dispatch changes");
    fp.clear_exception_flags();
    failures += check(flags(fp) == IVP_X87_Arithmetic::EXCEPTION_DIVISION_BY_ZERO,
        "clearing object flags must leave host exceptions intact");
    clear_flags(fp);
    failures += check(flags(fp) == 0, "clearing both flag stores");
#endif
    host_control(saved);
    clear_flags(fp);
    host_control(original_control);
#endif
    std::printf("runtime-state failures: %d\n", failures);
    return failures ? 1 : 0;
}
