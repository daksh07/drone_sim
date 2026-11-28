#include <stdio.h>
#include <math.h>
#include "quat.h"

#define TOL 1e-12                                // tolerance for double comparisons

static int fails = 0;
static void check(const char *name, int ok) {
    printf("%s  %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) fails++;
}
static int near(double a, double b) { return fabs(a - b) < TOL; }

int main(void) {
    quat_t q = { 0.5, 0.5, -0.5, 0.5 };          // already unit length, handy for tests

    // 1. identity: i*q == q and q*i == q
    // TODO

    // 2. q * conj(q) == identity
    // TODO

    // 3. norm preserved: |a*b| == |a|*|b| (use two different non-unit quats)
    // TODO

    // 4. non-commutative: a*b != b*a for two rotations about different axes
    // TODO

    // 5. normalize returns norm 1, and doesn't blow up on a zero quaternion
    // TODO

    printf("%d failure(s)\n", fails);
    return fails;
}
