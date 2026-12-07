/*
 * Correctly-rounded IEEE-754 libm override built on INRIA CORE-MATH.
 *
 * Exports standard C math symbols forwarding to CORE-MATH cr_* routines so
 * x86_64 and aarch64 binaries produce bit-identical transcendental results
 * (0.5 ULP round-to-nearest-even) across architectures at native speed.
 */

#include <stddef.h>

extern double cr_sin(double);
extern double cr_cos(double);
extern void cr_sincos(double, double *, double *);
extern double cr_tan(double);
extern double cr_asin(double);
extern double cr_acos(double);
extern double cr_atan(double);
extern double cr_atan2(double, double);
extern double cr_exp(double);
extern double cr_exp2(double);
extern double cr_expm1(double);
extern double cr_log(double);
extern double cr_log2(double);
extern double cr_log10(double);
extern double cr_log1p(double);
extern double cr_pow(double, double);
extern double cr_hypot(double, double);
extern double cr_cbrt(double);
extern double cr_sinh(double);
extern double cr_cosh(double);
extern double cr_tanh(double);
extern double cr_asinh(double);
extern double cr_acosh(double);
extern double cr_atanh(double);

extern float cr_sinf(float);
extern float cr_cosf(float);
extern void cr_sincosf(float, float *, float *);
extern float cr_tanf(float);
extern float cr_asinf(float);
extern float cr_acosf(float);
extern float cr_atanf(float);
extern float cr_atan2f(float, float);
extern float cr_expf(float);
extern float cr_exp2f(float);
extern float cr_expm1f(float);
extern float cr_logf(float);
extern float cr_log2f(float);
extern float cr_log10f(float);
extern float cr_log1pf(float);
extern float cr_powf(float, float);
extern float cr_hypotf(float, float);
extern float cr_cbrtf(float);
extern float cr_sinhf(float);
extern float cr_coshf(float);
extern float cr_tanhf(float);
extern float cr_asinhf(float);
extern float cr_acoshf(float);
extern float cr_atanhf(float);

#define EXPORT __attribute__((visibility("default")))

EXPORT int lx4_coremath_override_active(void) { return 1; }

/* binary64 overrides */
EXPORT double sin(double x) { return cr_sin(x); }
EXPORT double cos(double x) { return cr_cos(x); }
EXPORT void sincos(double x, double *s, double *c) { cr_sincos(x, s, c); }
EXPORT double tan(double x) { return cr_tan(x); }
EXPORT double asin(double x) { return cr_asin(x); }
EXPORT double acos(double x) { return cr_acos(x); }
EXPORT double atan(double x) { return cr_atan(x); }
EXPORT double atan2(double y, double x) { return cr_atan2(y, x); }
EXPORT double exp(double x) { return cr_exp(x); }
EXPORT double exp2(double x) { return cr_exp2(x); }
EXPORT double expm1(double x) { return cr_expm1(x); }
EXPORT double log(double x) { return cr_log(x); }
EXPORT double log2(double x) { return cr_log2(x); }
EXPORT double log10(double x) { return cr_log10(x); }
EXPORT double log1p(double x) { return cr_log1p(x); }
EXPORT double pow(double x, double y) { return cr_pow(x, y); }
EXPORT double hypot(double x, double y) { return cr_hypot(x, y); }
EXPORT double cbrt(double x) { return cr_cbrt(x); }
EXPORT double sinh(double x) { return cr_sinh(x); }
EXPORT double cosh(double x) { return cr_cosh(x); }
EXPORT double tanh(double x) { return cr_tanh(x); }
EXPORT double asinh(double x) { return cr_asinh(x); }
EXPORT double acosh(double x) { return cr_acosh(x); }
EXPORT double atanh(double x) { return cr_atanh(x); }

/* binary32 overrides */
EXPORT float sinf(float x) { return cr_sinf(x); }
EXPORT float cosf(float x) { return cr_cosf(x); }
EXPORT void sincosf(float x, float *s, float *c) { cr_sincosf(x, s, c); }
EXPORT float tanf(float x) { return cr_tanf(x); }
EXPORT float asinf(float x) { return cr_asinf(x); }
EXPORT float acosf(float x) { return cr_acosf(x); }
EXPORT float atanf(float x) { return cr_atanf(x); }
EXPORT float atan2f(float y, float x) { return cr_atan2f(y, x); }
EXPORT float expf(float x) { return cr_expf(x); }
EXPORT float exp2f(float x) { return cr_exp2f(x); }
EXPORT float expm1f(float x) { return cr_expm1f(x); }
EXPORT float logf(float x) { return cr_logf(x); }
EXPORT float log2f(float x) { return cr_log2f(x); }
EXPORT float log10f(float x) { return cr_log10f(x); }
EXPORT float log1pf(float x) { return cr_log1pf(x); }
EXPORT float powf(float x, float y) { return cr_powf(x, y); }
EXPORT float hypotf(float x, float y) { return cr_hypotf(x, y); }
EXPORT float cbrtf(float x) { return cr_cbrtf(x); }
EXPORT float sinhf(float x) { return cr_sinhf(x); }
EXPORT float coshf(float x) { return cr_coshf(x); }
EXPORT float tanhf(float x) { return cr_tanhf(x); }
EXPORT float asinhf(float x) { return cr_asinhf(x); }
EXPORT float acoshf(float x) { return cr_acoshf(x); }
EXPORT float atanhf(float x) { return cr_atanhf(x); }
