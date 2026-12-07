#!/usr/bin/env bash
set -euo pipefail

# Build and install /usr/local/lib/libcoremath_override.so from pinned INRIA CORE-MATH.
# Guarantees bit-identical 0.5-ULP rounded libm transcendentals across x86_64 and arm64.

COREMATH_COMMIT="${1:-e2e6db2d8dcbef1d586b0c7f10935822d0958d3e}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORK_DIR="/tmp/coremath_build"

rm -rf "${WORK_DIR}"
mkdir -p "${WORK_DIR}/obj"

git clone --filter=blob:none --no-checkout https://gitlab.inria.fr/core-math/core-math.git "${WORK_DIR}/src"
git -C "${WORK_DIR}/src" checkout "${COREMATH_COMMIT}"

FUNCS=(
	sin cos sincos tan asin acos atan atan2
	exp exp2 expm1 log log2 log10 log1p
	pow hypot cbrt
	sinh cosh tanh asinh acosh atanh
)

# CORE-MATH files are mathematically proven correctly rounded with -fno-fast-math.
# Keep -ffp-contract=off so hardware FMA contraction never changes internal rounding unexpectedly;
# CORE-MATH uses explicit fma() where required by its proofs (software-emulated if no HW FMA).
CFLAGS=(
	-O2
	-fPIC
	-fno-fast-math
	-ffp-contract=off
	-fno-reciprocal-math
	-fno-builtin
	-fvisibility=hidden
	-Wno-unused-function
	-Wno-unused-variable
)

OBJS=()
for fn in "${FUNCS[@]}"; do
	c64="${WORK_DIR}/src/src/binary64/${fn}/${fn}.c"
	o64="${WORK_DIR}/obj/b64_${fn}.o"
	gcc "${CFLAGS[@]}" -c "${c64}" -o "${o64}"
	OBJS+=("${o64}")

	c32="${WORK_DIR}/src/src/binary32/${fn}/${fn}f.c"
	o32="${WORK_DIR}/obj/b32_${fn}f.o"
	gcc "${CFLAGS[@]}" -c "${c32}" -o "${o32}"
	OBJS+=("${o32}")
done

# Compile the symbol-exporting wrapper
gcc -O2 -fPIC -fno-fast-math -ffp-contract=off -fno-reciprocal-math -fno-builtin \
	-c "${SCRIPT_DIR}/coremath_override.c" -o "${WORK_DIR}/obj/coremath_override.o"
OBJS+=("${WORK_DIR}/obj/coremath_override.o")

# Version script exports ONLY our libm overrides + health marker (zero internal symbol leaks)
cat > "${WORK_DIR}/coremath.map" <<'EOF'
{
  global:
    lx4_coremath_override_active;
    sin; cos; sincos; tan; asin; acos; atan; atan2;
    exp; exp2; expm1; log; log2; log10; log1p;
    pow; hypot; cbrt;
    sinh; cosh; tanh; asinh; acosh; atanh;
    sinf; cosf; sincosf; tanf; asinf; acosf; atanf; atan2f;
    expf; exp2f; expm1f; logf; log2f; log10f; log1pf;
    powf; hypotf; cbrtf;
    sinhf; coshf; tanhf; asinhf; acoshf; atanhf;
  local:
    *;
};
EOF

gcc -shared -o /usr/local/lib/libcoremath_override.so \
	"${OBJS[@]}" \
	-Wl,--version-script="${WORK_DIR}/coremath.map" \
	-Wl,-soname,libcoremath_override.so \
	-lm

ldconfig
echo "[coremath] Built /usr/local/lib/libcoremath_override.so ($(nm -D --defined-only /usr/local/lib/libcoremath_override.so | wc -l) exported symbols)"
rm -rf "${WORK_DIR}"
