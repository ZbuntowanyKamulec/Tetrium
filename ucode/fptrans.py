#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ZbuntowanyKamulec
"""TetriumDX x87 FPU, phase 4 study: transcendental algorithms on the FPU datapath.

High-precision references (decimal), minimax polynomials (Remez, decimal), and a bit-accurate model of
the datapath arithmetic the microcode would use:
  * a value is (s, E, m): m 68 bits, value = m * 2^(E - 66) (m[66] the integer bit of a normalized value)
  * MUL keeps p >> 66 with the bits below ORed into bit 0 (jam); ALIGN jams the shifted-out bits
  * fixed-point Horner (MULR): R.m = jam(R.m * z.m >> 66), then X.m +- R.m, each coefficient at its own
    scale (E_k = E_k+1 + E_z), all positions consistent
  * temps / constants: 67 bits (m[66:0]: the register RAM with 3 more significand bits)
  * DIVL: quotient bits down to m[1], sticky at m[0]
Results are compared with the correctly rounded value (86Box's float128 polynomials are correct to far
below 1 ulp of extended precision).

  python3 ucode/fptrans.py [fn ...] [-n N] [-s seed]     fn: sin cos tan atan log lnp1 exp
"""
import sys
import random
from decimal import Decimal as D, getcontext

getcontext().prec = 45
M68 = (1 << 68) - 1


# ---------------------------------------------------------------- high precision reference (decimal)
def d_sin_cos(x):
    """sin, cos of a Decimal |x| <= ~2"""
    x2 = x * x
    s, c, t, k = D(0), D(0), D(1), 0
    term_c, term_s = D(1), x
    while True:
        c += term_c
        s += term_s
        k += 1
        term_c = -term_c * x2 / ((2 * k - 1) * (2 * k))
        term_s = -term_s * x2 / ((2 * k) * (2 * k + 1))
        if abs(term_c) < D(10) ** -43 and abs(term_s) < D(10) ** -43:
            return s, c


def d_atan(x):
    neg = x < 0
    x = abs(x)
    inv = x > 1
    if inv:
        x = 1 / x
    h = 0
    while x > D('0.05'):              # atan(x) = 2 atan(x / (1 + sqrt(1 + x^2)))
        x = x / (1 + (1 + x * x).sqrt())
        h += 1
    x2, t, s, k = x * x, x, D(0), 0
    while abs(t) > D(10) ** -44:
        s += t / (2 * k + 1)
        t = -t * x2
        k += 1
    s *= 2 ** h
    if inv:
        s = D_PI / 2 - s
    return -s if neg else s


D_PI = 4 * (4 * D(1)) * 0           # (set below)


def _pi():
    # Machin: pi = 16 atan(1/5) - 4 atan(1/239)
    def at(inv):
        x = D(1) / inv
        x2, t, s, k = x * x, x, D(0), 0
        while abs(t) > D(10) ** -44:
            s += t / (2 * k + 1)
            t = -t * x2
            k += 1
        return s
    return 16 * at(5) - 4 * at(239)


D_PI = _pi()
D_LN2 = D(2).ln()


# ---------------------------------------------------------------- binary helpers
def frac_to_dec(num, den):
    return D(num) / D(den)


def dec_to_fix(v, frac_bits):
    """round a Decimal to an integer multiple of 2^-frac_bits (nearest)"""
    return int((v * (D(2) ** frac_bits)).to_integral_value())


def ulp_err(approx_num_exp, exact):
    pass


class F:
    """datapath value: sign, unbiased exponent E, 68-bit m (value = m * 2^(E - 66))"""
    __slots__ = ('s', 'E', 'm')

    def __init__(self, s, E, m):
        self.s, self.E, self.m = s, E, m

    def dec(self):
        v = D(self.m) * D(2) ** (self.E - 66)
        return -v if self.s else v

    def __repr__(self):
        return 'F(%d, %d, %x)' % (self.s, self.E, self.m)


def jam(m, d):
    if d <= 0:
        return m << -d
    if d >= 68:
        return 1 if m else 0
    return (m >> d) | (1 if m & ((1 << d) - 1) else 0)


def f_norm(a):
    if a.m == 0:
        return a
    lz = 66 - (a.m.bit_length() - 1)
    if lz >= 0:
        return F(a.s, a.E - lz, a.m << lz)
    return F(a.s, a.E + 1, (a.m >> 1) | (a.m & 1))     # (carry: as RND renormalizes)


def f_mul(a, b):
    p = a.m * b.m
    return F(a.s ^ b.s, a.E + b.E, jam(p, 66) & M68)


def f_add(a, b, sub=False):
    """ALIGN + ADD (+ NEGR) + NORM: exact sum of the jammed operands"""
    bs = b.s ^ int(sub)
    if a.E < b.E:
        a, b = F(bs, b.E, b.m), a
        bs = b.s
    else:
        a, b = a, F(bs, b.E, b.m)
    bm = jam(b.m, a.E - b.E)
    if a.s == b.s:
        t = a.m + bm
        s = a.s
    else:
        t = a.m - bm
        s = a.s
        if t < 0:
            t, s = -t, s ^ 1
    return f_norm(F(s, a.E, t))


def f_div(a, b):
    """DIVL to m[1], sticky at m[0] (a, b normalized): quotient's first bit at m[67] or m[66]"""
    q, r = divmod(a.m << 66, b.m)
    m = (q << 1) | (1 if r else 0)
    return f_norm(F(a.s ^ b.s, a.E - b.E - 1, m))   # (m = a / b * 2^67)


def f_from_dec(v, bits=67):
    """a normalized constant with 'bits' significant bits (67: the extended register RAM)"""
    s = int(v < 0)
    v = abs(v)
    E = 0
    if v == 0:
        return F(0, 0, 0)
    while v >= 2:
        v /= 2
        E += 1
    while v < 1:
        v *= 2
        E -= 1
    m = dec_to_fix(v, bits - 1) << (67 - bits)
    if m >> 67:
        m >>= 1
        E += 1
    return F(s, E, m)


def f_fix(a, Ez):
    """a value moved to a fixed scale Ez (ALIGN against a register with that exponent: a right shift)"""
    assert a.E <= Ez or a.m == 0, (a, Ez)
    return F(a.s, Ez, jam(a.m, Ez - a.E))


def rnd64(a, rc=0):
    """round to 64 bits (RC 0 nearest, 1 down, 2 up, 3 chop); returns (s, E, sig64)"""
    a = f_norm(a)
    m = a.m
    lo = m & 7
    sig = m >> 3
    up = False
    if lo:
        if rc == 0:
            up = lo > 4 or (lo == 4 and sig & 1)
        elif rc == 1:
            up = bool(a.s)
        elif rc == 2:
            up = not a.s
    sig += int(up)
    E = a.E
    if sig >> 64:
        sig >>= 1
        E += 1
    return a.s, E, sig


def cr64(v, rc=0):
    """correctly rounded 64-bit significand of a Decimal (s, E, sig)"""
    s = int(v < 0)
    v = abs(v)
    E = 0
    if v == 0:
        return s, 0, 0
    # exponent by bit length of a big scaled integer
    sc = 1 << 400
    iv = int(v * sc)
    E = iv.bit_length() - 1 - 400
    num = v * (D(2) ** (63 - E))
    fl = int(num)                    # floor (positive)
    exact = D(fl) == num
    sig = fl
    if not exact:
        if rc == 0:
            fr = num - fl
            up = fr > D('0.5') or (fr == D('0.5') and fl & 1)
        elif rc == 1:
            up = bool(s)
        elif rc == 2:
            up = not s
        else:
            up = False
        sig += int(up)
    if sig >> 64:
        sig >>= 1
        E += 1
    return s, E, sig


def ulps_between(a, b):
    """signed distance in units of the last place between two (s, E, sig64) results"""
    def lin(x):
        s, E, sig = x
        v = (E + 20000) * (1 << 63) + (sig - (1 << 63))     # monotone index (normalized)
        return -v if s else v
    return lin(a) - lin(b)


def err_ulps(a, exact):
    """error of the unrounded datapath value a (F) against a Decimal, in ulps of the exact value's binade"""
    v = abs(exact)
    if v == 0:
        return D(0)
    iv = int(v * (1 << 400))
    E = iv.bit_length() - 1 - 400
    return (a.dec() - exact) / (D(2) ** (E - 63))


# ---------------------------------------------------------------- Remez (decimal)
def solve(A, b):
    n = len(A)
    M = [row[:] + [bb] for row, bb in zip(A, b)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(M[r][c]))
        M[c], M[p] = M[p], M[c]
        for r in range(n):
            if r != c and M[r][c] != 0:
                f = M[r][c] / M[c][c]
                for k in range(c, n + 1):
                    M[r][k] -= f * M[c][k]
    return [M[i][n] / M[i][i] for i in range(n)]


def peval(c, z):
    acc = D(0)
    for a in reversed(c):
        acc = acc * z + a
    return acc


def remez(g, a, b, n, w=lambda z: D(1), iters=12, grid=1200):
    """minimax polynomial of degree n for g on [a, b] with weight w (error w * (p - g)); returns (coefs, E)"""
    a, b = D(a), D(b)
    pi = D_PI
    ref = []
    for i in range(n + 2):
        t = (1 - d_sin_cos(pi * i / (n + 1))[1]) / 2     # Chebyshev extrema 0..1
        ref.append(a + (b - a) * t)
    pts = [a + (b - a) * (1 - d_sin_cos(pi * i / grid)[1]) / 2 for i in range(grid + 1)]
    gv = {}

    def G(z):
        if z not in gv:
            gv[z] = g(z)
        return gv[z]
    E = D(0)
    for it in range(iters):
        A = [[(z ** j if j else D(1)) for j in range(n + 1)] + [D((-1) ** i) / w(z)] for i, z in enumerate(ref)]
        sol = solve(A, [G(z) for z in ref])
        c, E = sol[:-1], sol[-1]
        err = [w(z) * (peval(c, z) - G(z)) for z in pts]
        # local extrema (with the ends), alternating
        ext = []
        for i in range(len(pts)):
            l = err[i - 1] if i > 0 else None
            r = err[i + 1] if i < len(pts) - 1 else None
            e = err[i]
            if (l is None or abs(e) >= abs(l)) and (r is None or abs(e) >= abs(r)):
                if ext and (ext[-1][1] > 0) == (e > 0):
                    if abs(e) > abs(ext[-1][1]):
                        ext[-1] = (pts[i], e)
                else:
                    ext.append((pts[i], e))
        while len(ext) > n + 2:      # drop the smaller end
            if abs(ext[0][1]) < abs(ext[-1][1]):
                ext.pop(0)
            else:
                ext.pop()
        mx = max(abs(e) for e in err)
        if len(ext) == n + 2:
            ref = [p for p, _ in ext]
        if abs(E) > 0 and (mx - abs(E)) / abs(E) < D('0.002'):
            break
    return c, max(abs(e) for e in err)


# ---------------------------------------------------------------- fixed-point Horner on the datapath
class Poly:
    """coefficients c_0..c_n of p(z), fixed-point evaluation with z at scale Ez and coefficient k at scale
    E0 - k * Ez (the products line up with the coefficients); 67-bit coefficient storage"""

    def __init__(self, c, E0, Ez, name=''):
        self.c, self.E0, self.Ez, self.name = c, E0, Ez, name
        self.cm, self.split = [], False
        for k, ck in enumerate(c):
            Ek = E0 - k * Ez
            v = dec_to_fix(abs(ck), 66 - Ek)
            if k == 0 and v >> 67:      # (c0 >= 2^(E0+1): added as two halves, one more LD + ADD)
                assert v < (1 << 68)
                self.split = True
            else:
                assert v < (1 << 67), '%s c%d does not fit scale %d' % (name, k, Ek)
            self.cm.append((int(ck < 0), v))

    def eval(self, zm, zs=0):
        """zm: z.m at scale Ez (sign zs); returns (sign, m) of p(z) at scale E0, as the hardware: the
        accumulator holds magnitudes, each step adds or subtracts by the coefficient's sign against
        the sign of z * T (checked: no borrow)"""
        n = len(self.cm) - 1
        ts, tm = self.cm[n]
        for k in range(n - 1, -1, -1):
            pm = jam(tm * zm, 66) & M68
            ps = ts ^ zs
            cs, cm = self.cm[k]
            if cs == ps:
                tm = cm + pm
            else:
                tm = cm - pm
                assert tm >= 0, '%s: borrow at c%d' % (self.name, k)
            ts = cs
            assert tm < (1 << 68)
        return ts, tm


# ---------------------------------------------------------------- functions
P66 = (0xC90FDAA22168C234 << 2) | 3     # pi/2, 66 bits (86Box FLOAT_PI_HI and the top 2 bits of FLOAT_PI_LO)
P66_E = 0                          # (value P66 * 2^-65)


def trig_reduce(s, E, sig):
    """86Box reduce_trig_arg on |x| = sig * 2^(E - 63): (r as (num, den_exp), q, sign flip); r exact"""
    # x as an integer over 2^K
    K = max(65, 63 - E)
    xi = sig << (K - (63 - E)) if K >= 63 - E else None
    p = P66 << (K - 65)
    if E < -1:
        return xi, K, 0, 0
    q, r = divmod(xi, p)
    flip = 0
    h = p >> 1 if not p & 1 else None
    # r > P/2 (or == and q odd): q + 1, r = P - r, sign flip
    if 2 * r > p or (2 * r == p and q & 1):
        q += 1
        r = p - r
        flip = 1
    return r, K, q & 3, flip


def rand_ext(rng, emin, emax):
    E = rng.randint(emin, emax)
    sig = (1 << 63) | rng.getrandbits(63)
    return rng.getrandbits(1), E, sig


def to_F(num, K):
    """exact rational num / 2^K (num < 2^67 after normalization or exact) to a normalized F"""
    if num == 0:
        return F(0, 0, 0)
    bl = num.bit_length()
    E = bl - 1 - K
    sh = 66 - (bl - 1)
    m = num << sh if sh >= 0 else num >> -sh
    assert sh >= 0 or num & ((1 << -sh) - 1) == 0, 'reduced argument wider than 67 bits'
    return F(0, E, m)


def stats_add(st, name, eu, ok, diff):
    s = st.setdefault(name, [0, D(0), 0, 0])
    s[0] += 1
    s[1] = max(s[1], abs(eu))
    s[2] += int(not ok)
    s[3] = max(s[3], abs(diff))


def show(st):
    for k, (n, mx, bad, md) in st.items():
        print('  %-14s n=%6d  max pre-round error %.3f ulp  not correctly rounded %5d  max diff %d' %
              (k, n, float(mx), bad, md))


# sin / cos ------------------------------------------------------------------
def sincos_polys(ns, nc):
    zmax = (D_PI / 4) ** 2 * D('1.0001')
    # sin(r) = r * S(z), S = 1 - z T1(z): T1 by Remez (absolute; the error reaches sin as r z dT1)
    t1 = lambda z: sum(((-1) ** k) * (z ** k if k else D(1)) / fact(2 * k + 3) for k in range(30))
    u1 = lambda z: sum(((-1) ** k) * (z ** k if k else D(1)) / fact(2 * k + 2) for k in range(30))
    cs, es = remez(t1, 0, zmax, ns, w=lambda z: z + zmax / 64)
    cc, ec = remez(u1, 0, zmax, nc, w=lambda z: z + zmax / 64)
    return cs, es, cc, ec


_fact = [1]


def fact(n):
    while len(_fact) <= n:
        _fact.append(_fact[-1] * len(_fact))
    return D(_fact[n])


def study_sincos(n, seed, ns=7, nc=7, verbose=False):
    cs, es, cc, ec = sincos_polys(ns, nc)
    print('sin T1 degree %d: weighted minimax error %.3g (2^%.1f)' % (ns, float(es), float(es.ln() / D_LN2)))
    print('cos U1 degree %d: weighted minimax error %.3g (2^%.1f)' % (nc, float(ec), float(ec.ln() / D_LN2)))
    # scales: z at scale 0 (z <= 0.617); T1 chain at scale -3 (T1 < 1/4), U1 chain at scale -1 (U1 <= 1/2)
    PS = Poly(cs, -3, 0, 'sinT1')
    PC = Poly(cc, -1, 0, 'cosU1')
    rng = random.Random(seed)
    st = {}
    for i in range(n):
        # operands: mostly |x| in [2^-8, 2^4], some huge, some tiny
        u = rng.random()
        if u < 0.6:
            s, E, sig = rand_ext(rng, -8, 4)
        elif u < 0.85:
            s, E, sig = rand_ext(rng, 5, 62)
        else:
            s, E, sig = rand_ext(rng, -40, -9)
        rc = rng.choice((0, 2, 3))         # (magnitudes: down = chop)
        rnum, K, q, flip = trig_reduce(s, E, sig)
        r = to_F(rnum, K)
        rd = frac_to_dec(rnum, 1 << K)
        sr, cr = d_sin_cos(rd)
        zf = f_fix(f_mul(r, r), 0)             # z = r^2 at scale 0
        for want in ('sin', 'cos'):
            odd = (q & 1) ^ (want == 'cos')
            # 86Box: sin(x): q odd -> cos poly; the sign: x's sign ^ flip, q & 2
            if not odd:
                ts, tm = PS.eval(zf.m)
                Dv = F(0, -3, tm)                       # T1 at scale -3 (value tm * 2^(-3-66))
                dzt = f_norm(F(0, -3, jam(tm * zf.m, 66)))  # z T1 (MULR: scale -3)
                rD = f_mul(r, dzt)
                res = f_add(r, rD, sub=True)
                exact = sr
            else:
                ts, tm = PC.eval(zf.m)
                d = jam(tm * zf.m, 66)                 # z U1 at scale -1
                m = (1 << 66) - d + (1 << 66)          # 0.5 - D + 0.5 at scale -1
                res = f_norm(F(0, -1, m))
                exact = cr
            eu = err_ulps(res, exact)
            if res.m == 0:
                continue
            got = rnd64(res, rc)
            ref = cr64(exact, rc)
            diff = ulps_between(got, ref)
            stats_add(st, '%s(%s)' % (want, 'cos' if odd else 'sin'), eu, diff == 0, diff)
    show(st)


# 2^x - 1 --------------------------------------------------------------------
def study_exp(n, seed, ne=15, verbose=False):
    # E(x) = (2^x - 1) / x on [-1, 1]; relative error matters (2^x - 1 = x E)
    def Ef(x):      # (series: no cancellation near 0)
        t, acc, k = D_LN2, D(0), 1
        while abs(t) > D(10) ** -44:
            acc += t
            k += 1
            t = t * x * D_LN2 / k
        return acc
    ce, ee = remez(Ef, -1, 1, ne, w=lambda x: 1 / Ef(x))
    print('2^x-1 E degree %d: relative minimax error %.3g (2^%.1f)' % (ne, float(ee), float(ee.ln() / D_LN2)))
    # x at scale 1 (|x| < 1 -> x.m < 2^65), coefficient k at scale -1 - k
    PE = Poly(ce, -1, 1, 'exp')
    rng = random.Random(seed)
    st = {}
    for i in range(n):
        u = rng.random()
        if u < 0.8:
            s, E, sig = rand_ext(rng, -8, -1)
        else:
            s, E, sig = rand_ext(rng, -66, -9)
        rc = rng.randint(0, 3)
        x = F(s, E, sig << 3)
        xf = f_fix(x, 1)
        ts, tm = PE.eval(xf.m, s)
        Ev = F(0, -1, tm)
        res = f_mul(x, f_norm(Ev))
        xd = x.dec()
        exact = (xd * D_LN2).exp() - 1
        eu = err_ulps(res, exact)
        got = rnd64(res, rc)
        ref = cr64(exact, rc)
        diff = ulps_between(got, ref)
        stats_add(st, '2^x-1', eu, diff == 0, diff)
    show(st)


# log2 -----------------------------------------------------------------------
def study_log(n, seed, nl=8, p1=False):
    zmax = ((D(2).sqrt() - 1) / (D(2).sqrt() + 1)) ** 2 * D('1.0001')
    if p1:      # FYL2XP1: |x| < 1 - sqrt(2)/2: u = x / (x + 2)
        a = 1 - D(2).sqrt() / 2
        zmax = max((a / (2 + a)) ** 2, (a / (2 - a)) ** 2) * D('1.0001')
    k2 = 2 / D_LN2

    def Wf(z):      # (2/ln2) atanh(u)/u, z = u^2
        return k2 * sum((z ** k if k else D(1)) / (2 * k + 1) for k in range(60))
    cl, el = remez(Wf, 0, zmax, nl, w=lambda z: 1 / Wf(z))
    print('log W degree %d on z <= %.4f: relative minimax error %.3g (2^%.1f)' %
          (nl, float(zmax), float(el), float(el.ln() / D_LN2)))
    PL = Poly(cl, 1, 0, 'log')          # W ~ 2.885: scale 1; z at scale 0 (z < 0.03)
    rng = random.Random(seed)
    st = {}
    one = F(0, 0, 1 << 66)
    for i in range(n):
        rc = rng.randint(0, 3)
        if not p1:
            s, E, sig = rand_ext(rng, -20, 20)
            s = 0
            e = E
            m = F(0, 0, sig << 3)
            if sig >= 0xB504F333F9DE6484:
                m = F(0, -1, sig << 3)
                e += 1
            N = f_add(m, one, sub=True)
            Dn = f_add(m, one)
            xd = D(sig) * D(2) ** (E - 63)
            exact = xd.ln() / D_LN2
        else:
            s, E, sig = rand_ext(rng, -40, -2)
            x = F(s, E, sig << 3)
            if E == -2 and sig > 0x95F619980C4336F7:     # (|x| < 1 - sqrt2/2)
                continue
            N = x
            Dn = f_add(x, F(0, 1, 1 << 66))
            e = 0
            xd = x.dec()
            exact = (1 + xd).ln() / D_LN2
        if N.m == 0:
            continue
        u = f_div(N, Dn)
        zf = f_fix(f_mul(u, u), 0)
        ts, tm = PL.eval(zf.m)
        W = f_norm(F(0, 1, tm))
        lg = f_mul(u, W)
        if e:
            ef = f_norm(F(int(e < 0), 66, abs(e)))
            lg = f_add(lg, ef)
        eu = err_ulps(lg, exact)
        got = rnd64(lg, rc)
        ref = cr64(exact, rc)
        diff = ulps_between(got, ref)
        stats_add(st, 'log2(1+x)' if p1 else 'log2(x)', eu, diff == 0, diff)
    show(st)


# atan -----------------------------------------------------------------------
def study_atan(n, seed, na=7):
    zmax = (D(1) / 8) ** 2 * D('1.0001')

    def Af(z):      # atan(d)/d = 1 - z/3 + z^2/5 ...
        return sum(((-1) ** k) * (z ** k if k else D(1)) / (2 * k + 1) for k in range(60))
    ca, ea = remez(Af, 0, zmax, na, w=lambda z: 1 / Af(z))
    print('atan A degree %d on d <= 1/8: relative minimax error %.3g (2^%.1f)' %
          (na, float(ea), float(ea.ln() / D_LN2)))
    PA = Poly(ca, 0, 0, 'atan')
    tab = [f_from_dec(d_atan(D(c) / 8)) for c in range(9)]
    pi2, pi = f_from_dec(D_PI / 2), f_from_dec(D_PI)
    rng = random.Random(seed)
    st = {}
    for i in range(n):
        rc = rng.randint(0, 3)
        sa, Ea, siga = rand_ext(rng, -6, 6)       # a = ST(0) (x), b = ST(1) (y): atan(b / a)
        sb, Eb, sigb = rand_ext(rng, -6, 6)
        if rng.random() < 0.2:
            Eb = Ea + rng.randint(-2, 0)
        A_, B_ = F(0, Ea, siga << 3), F(0, Eb, sigb << 3)
        swap = (Eb, sigb) > (Ea, siga)
        lo, hi = (A_, B_) if swap else (B_, A_)
        if (lo.E, lo.m) == (hi.E, hi.m):
            continue
        # c = floor(8 lo / hi), N = lo - c hi / 8 (exact, the remainder loop), Dn = hi + c lo / 8
        lod, hid = lo.dec(), hi.dec()
        c = int(8 * lod / hid)
        if lo.E < hi.E - 3:
            c = 0
        c8 = f_norm(F(0, -1, c << 64))
        if c:       # (exact: the remainder loop)
            K = 200
            ni = (lo.m << (K + lo.E - 66)) - ((c * hi.m) << (K + hi.E - 66 - 3))
            N = to_F(ni, K)
            assert abs(N.dec() - (lod - c * hid / 8)) <= abs(N.dec()) * D(10) ** -40
        else:
            N = lo
        Dn = f_add(hi, f_mul(lo, c8)) if c else hi
        dq = f_div(N, Dn)
        zf = f_fix(f_mul(dq, dq), 0)
        ts, tm = PA.eval(zf.m)
        Av = f_norm(F(0, 0, tm))
        r = f_mul(dq, Av)
        if c:
            r = f_add(r, tab[c])
        if swap:
            r = f_add(pi2, r, sub=True)
        if sa:
            r = f_add(pi, r, sub=True)
        bd = (-1 if sb else 1) * B_.dec()
        ad = (-1 if sa else 1) * A_.dec()
        exact = d_atan(bd / ad)
        if ad < 0:
            exact += D_PI if bd >= 0 else -D_PI
        if sb:
            r = F(1, r.E, r.m)
        eu = err_ulps(r, exact)
        got = rnd64(r, rc)
        ref = cr64(exact, rc)
        diff = ulps_between(got, ref)
        stats_add(st, 'atan(%s%s)' % ('swap' if swap else 'dir', ',x<0' if sa else ''), eu, diff == 0, diff)
    show(st)


# tan ------------------------------------------------------------------------
def tan_series(N):
    S = [D((-1) ** k) / fact(2 * k + 1) for k in range(N)]
    C = [D((-1) ** k) / fact(2 * k) for k in range(N)]
    T = []
    for k in range(N):          # T = S / C
        v = S[k] - sum(T[j] * C[k - j] for j in range(k))
        T.append(v / C[0])
    return T


def pade(T, p, q):
    """P (deg p), Q (deg q, Q0 = 1) with T Q - P = O(z^(p+q+1))"""
    # Q: sum_{j=0..q} Q_j T_{k-j} = 0 for k = p+1 .. p+q
    A = [[(T[k - j] if k - j >= 0 else D(0)) for j in range(1, q + 1)] for k in range(p + 1, p + q + 1)]
    b = [-T[k] for k in range(p + 1, p + q + 1)]
    Qc = [D(1)] + (solve(A, b) if q else [])
    Pc = [sum(Qc[j] * T[k - j] for j in range(0, min(k, q) + 1)) for k in range(p + 1)]
    return Pc, Qc


def study_tan(n, seed, pq=(4, 4), EP=0, EQ=0):
    T = tan_series(40)
    Pc, Qc = pade(T, *pq)
    zmax = (D_PI / 4) ** 2 * D('1.0001')
    mx = D(0)
    for i in range(401):
        z = zmax * i / 400
        r = z.sqrt()
        if r == 0:
            continue
        sr, cr = d_sin_cos(r)
        e = abs(r * peval(Pc, z) / peval(Qc, z) / (sr / cr) - 1)
        mx = max(mx, e)
    print('tan Pade [%d/%d]: relative error %.3g (2^%.1f); P(zmax) %.4f Q(zmax) %.4f' %
          (pq[0], pq[1], float(mx), float(mx.ln() / D_LN2), float(peval(Pc, zmax)), float(peval(Qc, zmax))))
    print('  P', ['%.6g' % float(c) for c in Pc])
    print('  Q', ['%.6g' % float(c) for c in Qc])
    PP = Poly(Pc, EP, 0, 'tanP')
    PQ = Poly(Qc, EQ, 0, 'tanQ')
    rng = random.Random(seed)
    st = {}
    for i in range(n):
        u = rng.random()
        if u < 0.6:
            s, E, sig = rand_ext(rng, -8, 4)
        elif u < 0.85:
            s, E, sig = rand_ext(rng, 5, 62)
        else:
            s, E, sig = rand_ext(rng, -40, -9)
        rc = rng.choice((0, 2, 3))
        rnum, K, q, flip = trig_reduce(s, E, sig)
        r = to_F(rnum, K)
        if r.m == 0:
            continue
        rd = frac_to_dec(rnum, 1 << K)
        sr, cr = d_sin_cos(rd)
        zf = f_fix(f_mul(r, r), 0)
        ps, pm = PP.eval(zf.m)
        qs, qm = PQ.eval(zf.m)
        Pv, Qv = f_norm(F(0, EP, pm)), f_norm(F(0, EQ, qm))
        N = f_mul(r, Pv)
        if q & 1:
            res, exact = f_div(Qv, f_norm(N)), cr / sr
        else:
            res, exact = f_div(f_norm(N), Qv), sr / cr
        eu = err_ulps(res, exact)
        got = rnd64(res, rc)
        ref = cr64(exact, rc)
        diff = ulps_between(got, ref)
        stats_add(st, 'cot' if q & 1 else 'tan', eu, diff == 0, diff)
    show(st)


def main():
    args = sys.argv[1:]
    n, seed, fns = 2000, 1, []
    deg = {}
    while args:
        a = args.pop(0)
        if a == '-n':
            n = int(args.pop(0))
        elif a == '-s':
            seed = int(args.pop(0))
        elif a == '-d':
            k, v = args.pop(0).split('=')
            deg[k] = int(v)
        else:
            fns.append(a)
    fns = fns or ['sin', 'exp', 'log', 'lnp1', 'atan']
    for f in fns:
        print('==', f)
        if f == 'sin':
            study_sincos(n, seed, deg.get('ns', 7), deg.get('nc', 7))
        elif f == 'exp':
            study_exp(n, seed, deg.get('ne', 15))
        elif f == 'log':
            study_log(n, seed, deg.get('nl', 8))
        elif f == 'lnp1':
            study_log(n, seed, deg.get('nl', 8), p1=True)
        elif f == 'atan':
            study_atan(n, seed, deg.get('na', 7))
        elif f == 'trig2':
            study2_trig(n, seed)
        elif f == 'tan':
            study_tan(n, seed, (deg.get('tp', 4), deg.get('tq', 4)), deg.get('ep', 0), deg.get('eq', 0))




# ================================================================ phase 4 kernels as built (v2)
# Differences from the first study: the divide runs to m[0] with the remainder jammed in (DIV67), sin = r S(z)
# and cos = C(z) with S, C at scale -1 (the constant 1 as two halves), tan = r P / Q (N = P r renormalized by
# RND FIX), atan(c/8) folded into per-case constants, log2 x = e + u W as a float add.
def f_div67(a, b):
    """DIVI DIV67 + DIVL to m[0], the remainder ORed into m[0] (a, b normalized)"""
    q, r = divmod(a.m << 67, b.m)
    return F(a.s ^ b.s, a.E - b.E - 1, q | (1 if r else 0))


def f_renorm(a):
    """RND with a FIX format: m[67] shifted out with jam, no rounding"""
    if a.m >> 67:
        return F(a.s, a.E + 1, (a.m >> 1) | (a.m & 1))
    return a


def f_mulr(a, b):
    """MULR: R = R * Y (68 x 68, >> 66 jammed), exponents added"""
    return F(a.s ^ b.s, a.E + b.E, jam(a.m * b.m, 66) & M68)


def f_hfix(a, Ez):
    """DENR RY with a FIX format: a (R) shifted right to scale Ez into Y"""
    return f_fix(a, Ez)


def poly_S(ns=6):
    cs, es, cc, ec = sincos_polys(ns, 7)
    return [D(1)] + [-c for c in cs]


def poly_C(nc=7):
    cs, es, cc, ec = sincos_polys(6, nc)
    return [D(1)] + [-c for c in cc]


def k2_sincos(r, q, PS, PC):
    """r: F exact, normalized, > 0; returns (sin-poly result, cos-poly result) as F before rounding"""
    z = f_hfix(f_mulr(r, r), 0)
    ss, sm = PS.eval(z.m)
    sres = f_mulr(F(0, -1, sm), r)              # S at scale -1, times r
    cs_, cm = PC.eval(z.m)
    cres = F(0, -1, cm)
    return sres, cres


def study2_trig(n, seed):
    PS = Poly(poly_S(), -1, 0, 'S')
    PC = Poly(poly_C(), -1, 0, 'C')
    T = tan_series(40)
    Pc, Qc = pade(T, 4, 5)
    PP, PQ = Poly(Pc, -1, 0, 'P'), Poly(Qc, -1, 0, 'Q')
    rng = random.Random(seed)
    st = {}
    for i in range(n):
        u = rng.random()
        if u < 0.5:
            s, E, sig = rand_ext(rng, -8, 4)
        elif u < 0.8:
            s, E, sig = rand_ext(rng, 5, 62)
        else:
            s, E, sig = rand_ext(rng, -66, -9)
        rc = rng.choice((0, 1, 2, 3))
        rnum, K, q, flip = trig_reduce(s, E, sig)
        r = to_F(rnum, K)
        if r.m == 0:
            continue
        rd = frac_to_dec(rnum, 1 << K)
        sr, cr = d_sin_cos(rd)
        sres, cres = k2_sincos(r, q, PS, PC)
        for nm, res, ex in (('sin', sres, sr), ('cos', cres, cr)):
            eu = err_ulps(res, ex)
            diff = ulps_between(rnd64(res, rc), cr64(ex, rc))
            stats_add(st, nm, eu, diff == 0, diff)
        z = f_hfix(f_mulr(r, r), 0)
        ps, pm = PP.eval(z.m)
        qs, qm = PQ.eval(z.m)
        N = f_renorm(f_mulr(F(0, -1, pm), r))
        Qv = F(0, -1, qm)
        assert Qv.m >> 66 and not Qv.m >> 67 and N.m >> 66 and not N.m >> 67
        if q & 1:
            res, ex = f_div67(Qv, N), cr / sr
        else:
            res, ex = f_div67(N, Qv), sr / cr
        res = f_renorm(res)
        eu = err_ulps(res, ex)
        diff = ulps_between(rnd64(res, rc), cr64(ex, rc))
        stats_add(st, 'cot' if q & 1 else 'tan', eu, diff == 0, diff)
    show(st)


if __name__ == '__main__':
    main()
