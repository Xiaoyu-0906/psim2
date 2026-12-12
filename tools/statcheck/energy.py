"""Seed-level Welch/TOST, BH and two-sample permutation tests. Requires NumPy."""

from functools import lru_cache
import math
import random
import numpy as np


def _inputs(X, Y, names=None):
    x, y = np.asarray(X, dtype=float), np.asarray(Y, dtype=float)
    if x.ndim != 2 or y.ndim != 2 or min(len(x), len(y)) < 2 or not x.shape[1] or x.shape[1] != y.shape[1]:
        raise ValueError("two matrices of at least two independent runs and the same nonzero width required")
    if not np.isfinite(x).all() or not np.isfinite(y).all():
        raise ValueError("nonfinite data")
    if names is not None and (len(names) != x.shape[1] or len(set(names)) != len(names)):
        raise ValueError("coordinate labels must be unique and match the matrix width")
    return x, y


def _fraction(a, b, x):
    """Continued fraction for the incomplete beta, modified Lentz recurrence."""

    def safe(v):
        return v if abs(v) > 1e-290 else math.copysign(1e-290, v)

    c = 1.0
    d = 1 / safe(1 - (a + b) * x / (a + 1))
    value = d
    for i in range(1, 501):
        k = a + 2 * i
        for term in (i * (b - i) * x / ((k - 1) * k), -(a + i) * (a + b + i) * x / (k * (k + 1))):
            c = safe(1 + term / c)
            d = 1 / safe(1 + term * d)
            delta = c * d
            value *= delta
        if abs(delta - 1.0) < 3e-14:
            return value
    raise ArithmeticError("incomplete beta failed to converge")


def student_p(t, df):
    """Two-sided Student tail, including fractional Welch degrees of freedom."""
    if not df > 0:
        raise ValueError("invalid degrees of freedom")
    if t == 0:
        return 1.0
    a, b = df / 2, 0.5
    x = df / (df + t * t)
    if x == 0 or x == 1:
        return x
    scale = math.exp(
        math.lgamma(a + b) - math.lgamma(a) - math.lgamma(b) + a * math.log(x) + b * math.log1p(-x)
    )
    if x < (a + 1) / (a + b + 2):
        return scale * _fraction(a, b, x) / a
    return 1.0 - scale * _fraction(b, a, 1.0 - x) / b


@lru_cache(maxsize=4096)
def _critical(df, alpha):
    """Invert the two-sided tail by safeguarded Newton iteration."""
    z = {0.1: 1.6448536269514722, 0.05: 1.959963984540054}[alpha]
    q = z + (z**3 + z) / (4 * df) + (5 * z**5 + 16 * z**3 + 3 * z) / (96 * df * df)
    lo, hi = 0.0, 14.0  # Welch df >= 1 for samples with at least two observations
    const = math.lgamma((df + 1) / 2) - math.lgamma(df / 2) - 0.5 * math.log(math.pi * df)
    for _ in range(60):
        gap = student_p(q, df) - alpha
        if abs(gap) <= 2e-13:
            return q
        if gap > 0:
            lo = q
        else:
            hi = q
        trial = q + gap / (2 * math.exp(const - (df + 1) / 2 * math.log1p(q * q / df)))
        q = trial if lo < trial < hi else (lo + hi) / 2
    raise ArithmeticError("Student critical value failed to converge")


def bh(pvalues):
    p = np.asarray(pvalues, dtype=float)
    if not np.isfinite(p).all() or np.any((p < 0) | (p > 1)):
        raise ValueError("invalid p-values")
    order = np.argsort(p, kind="stable")
    q = np.empty_like(p)
    q[order] = np.minimum(
        1, np.minimum.accumulate((p[order] * len(p) / np.arange(1, len(p) + 1))[::-1])[::-1]
    )
    return q


def mean_differences(X, Y, names=None, margin_sd=1.0, margin_rel=0.01, fdr=0.05):
    """psim2 minus SUMO. Intervals and equivalence are marginal, BH within this view."""
    x, y = _inputs(X, Y, names)
    if not 0 < fdr < 1 or min(margin_sd, margin_rel) < 0:
        raise ValueError("invalid threshold")
    n, m = len(x), len(y)

    def moments(a):
        fixed = np.ptp(a, axis=0) == 0
        return np.where(fixed, a[0], a.mean(0)), np.where(fixed, 0.0, a.var(0, ddof=1))

    mx, vx = moments(x)
    my, vy = moments(y)
    rows = []
    for k, (a, b, u, v) in enumerate(zip(mx.tolist(), my.tolist(), vx.tolist(), vy.tolist())):
        se2 = u / n + v / m
        change = b - a
        sd = math.sqrt(u)
        margin = max(margin_sd * sd, margin_rel * abs(a))
        equal = se2 == 0 and change == 0
        h90 = h95 = 0.0
        df = None
        if se2:
            df = se2**2 / ((u / n) ** 2 / (n - 1) + (v / m) ** 2 / (m - 1))
            se = math.sqrt(se2)
            p = student_p(change / se, df)
            h90 = _critical(df, 0.1) * se
            h95 = _critical(df, 0.05) * se
        else:
            # No inferential t statistic. A deterministic offset is directly observable.
            p = float(equal)
        rows.append(
            dict(
                name=names[k] if names is not None else k,
                mean1=a,
                mean2=b,
                diff=change,
                absolute=abs(change),
                se=math.sqrt(se2),
                df=df,
                lo90=change - h90,
                hi90=change + h90,
                lo95=change - h95,
                hi95=change + h95,
                sd1=sd,
                sd2=math.sqrt(v),
                diff_sd=change / sd if sd else None,
                diff_rel=change / a if a else None,
                margin=margin,
                p=p,
                identical=equal,
                fixed=se2 == 0,
                equivalent=equal or abs(change) + h90 < margin,
            )
        )
    for row, q in zip(rows, bh([r["p"] for r in rows]).tolist()):
        row["q"] = q
        row["different"] = q <= fdr
        row["verdict"] = (
            "identical"
            if row["identical"]
            else "different" if row["different"] else "equivalent" if row["equivalent"] else "inconclusive"
        )
    return rows


def distances(X, Y, scale=True):
    """Pooled scaling is label invariant. Keep fixed between-engine differences."""
    x, y = _inputs(X, Y)
    n = len(x) + len(y)
    d2 = np.zeros((n, n))
    dims = 0
    for k in range(0, x.shape[1], 1024):
        z = np.vstack((x[:, k : k + 1024], y[:, k : k + 1024]))
        z = z[:, np.ptp(z, axis=0) > 0]
        dims += z.shape[1]
        z -= z.mean(0)
        if scale:
            z /= z.std(0, ddof=1)
        # Explicit differences keep identical trajectories at exactly zero.
        for i in range(n - 1):
            delta = z[i + 1 :] - z[i]
            d2[i, i + 1 :] += np.einsum("ij,ij->i", delta, delta)
    return np.sqrt(d2 + d2.T), dims


def compare(X, Y, permutations=4999, seed=1, scale=True):
    """Unbiased energy statistic; A/B is descriptive, not the test statistic."""
    if permutations < 1:
        raise ValueError("at least one permutation required")
    d, dims = distances(X, Y, scale)
    n, m = len(X), len(Y)

    def components(ia, ib):
        a = float(d[np.ix_(ia, ib)].mean())
        b = float(d[np.ix_(ia, ia)].sum()) / (len(ia) * (len(ia) - 1))
        c = float(d[np.ix_(ib, ib)].sum()) / (len(ib) * (len(ib) - 1))
        return a, b, c

    left, right = list(range(n)), list(range(n, n + m))
    A, B, C = components(left, right)
    observed = 2 * A - B - C
    rho = 2 * A / (B + C) if B + C else None
    idx = left + right
    hits = 0
    rng = random.Random(seed)
    eps = 2e-13 * max(1.0, A, B, C)
    if dims:
        for _ in range(permutations):
            rng.shuffle(idx)
            a, b, c = components(idx[:n], idx[n:])
            hits += 2 * a - b - c >= observed - eps
    else:
        hits = permutations
    lo = hi = None
    if min(n, m) > 2 and rho:
        samples = []
        for group in (left, right):
            logs = []
            for i in group:
                a, b, c = components([j for j in left if j != i], [j for j in right if j != i])
                if a and b + c:
                    logs.append(math.log(2 * a / (b + c)))
            if len(logs) == len(group):
                samples.append((len(group) - 1) * np.var(logs))
        if len(samples) == 2:
            h = 1.95996398454 * math.sqrt(sum(samples))
            lo, hi = rho * math.exp(-h), rho * math.exp(h)
    return dict(
        n=n,
        m=m,
        dims=dims,
        total=np.shape(X)[1],
        A=A,
        B=B,
        C=C,
        energy=observed,
        rho_ref=A / B if B else None,
        rho=rho,
        rho_lo=lo,
        rho_hi=hi,
        permutations=permutations,
        seed=seed,
        p=(hits + 1) / (1 + permutations),
        identical=dims == 0,
    )
