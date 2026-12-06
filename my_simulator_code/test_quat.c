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

// Component-wise comparison, so each test reads as one line.
static int quat_eq(quat_t a, quat_t b) {
    return near(a.w, b.w) && near(a.x, b.x) && near(a.y, b.y) && near(a.z, b.z);
}

int main(void) {
    quat_t q  = { 0.5, 0.5, -0.5, 0.5 };         // already unit length, handy for tests
    quat_t n1 = { 1.0, 2.0, 3.0, 4.0 };          // deliberately non-unit, asymmetric
    quat_t n2 = { -2.0, 0.5, 1.0, 3.0 };
    double c = sqrt(0.5);                        // cos(45 deg) = sin(45 deg)
    quat_t rx = { c, c, 0, 0 };                  // 90 deg about x
    quat_t ry = { c, 0, c, 0 };                  // 90 deg about y
    quat_t id = quat_identity();

    // 0. identity constructor and norm basics
    check("identity is (1,0,0,0)", id.w == 1.0 && id.x == 0.0 && id.y == 0.0 && id.z == 0.0);
    check("norm of identity is 1", near(quat_norm(id), 1.0));
    check("norm of (1,2,3,4) is sqrt(30)", near(quat_norm(n1), sqrt(30.0)));

    // 1. identity: i*q == q and q*i == q (checks both sides, since order matters)
    check("identity * q == q", quat_eq(quat_mul(id, q), q));
    check("q * identity == q", quat_eq(quat_mul(q, id), q));
    check("identity * n1 == n1 (non-unit)", quat_eq(quat_mul(id, n1), n1));

    // 2. q * conj(q) == identity for a unit q, and (|q|^2,0,0,0) for a non-unit q
    check("unit q * conj(q) == identity", quat_eq(quat_mul(q, quat_conj(q)), id));
    check("conj(q) * q == identity", quat_eq(quat_mul(quat_conj(q), q), id));
    quat_t sq = quat_mul(n1, quat_conj(n1));
    quat_t sq_expect = { 30.0, 0, 0, 0 };        // |n1|^2 = 1+4+9+16
    check("non-unit q * conj(q) == (|q|^2,0,0,0)", quat_eq(sq, sq_expect));
    check("conj(conj(q)) == q", quat_eq(quat_conj(quat_conj(n1)), n1));

    // 3. norm preserved: |a*b| == |a|*|b|
    check("|n1*n2| == |n1|*|n2|", near(quat_norm(quat_mul(n1, n2)), quat_norm(n1) * quat_norm(n2)));
    check("|rx*ry| == 1 (unit times unit)", near(quat_norm(quat_mul(rx, ry)), 1.0));

    // 4. non-commutative, with the product worked out by hand (Hamilton):
    //    rx*ry = (0.5, 0.5, 0.5,  0.5)
    //    ry*rx = (0.5, 0.5, 0.5, -0.5)   only the z sign differs
    quat_t xy = quat_mul(rx, ry), yx = quat_mul(ry, rx);
    quat_t xy_expect = { 0.5, 0.5, 0.5,  0.5 };
    quat_t yx_expect = { 0.5, 0.5, 0.5, -0.5 };
    check("rx*ry != ry*rx", !quat_eq(xy, yx));
    check("rx*ry == (0.5,0.5,0.5,0.5)", quat_eq(xy, xy_expect));
    check("ry*rx == (0.5,0.5,0.5,-0.5)", quat_eq(yx, yx_expect));
    check("(a*b)* == b* * a* (conjugate reverses order)",
          quat_eq(quat_conj(quat_mul(n1, n2)), quat_mul(quat_conj(n2), quat_conj(n1))));

    // 5. normalize: unit result, direction kept, and no NaN/inf on a zero quaternion
    quat_t nn = quat_normalize(n1);
    check("normalize(n1) has norm 1", near(quat_norm(nn), 1.0));
    check("normalize keeps direction (n1 == |n1| * normalize(n1))",
          near(nn.w * quat_norm(n1), n1.w) && near(nn.x * quat_norm(n1), n1.x) &&
          near(nn.y * quat_norm(n1), n1.y) && near(nn.z * quat_norm(n1), n1.z));
    quat_t two = { 2.0, 0, 0, 0 };
    check("normalize((2,0,0,0)) == identity", quat_eq(quat_normalize(two), id));
    quat_t zero = { 0, 0, 0, 0 };
    quat_t nz = quat_normalize(zero);
    check("normalize(zero) is finite (no NaN/inf)",
          isfinite(nz.w) && isfinite(nz.x) && isfinite(nz.y) && isfinite(nz.z));

    printf("%d failure(s)\n", fails);
    return fails;
}
