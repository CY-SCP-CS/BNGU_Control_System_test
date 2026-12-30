"""Fit two M3508 drives on one VOFA capture and evaluate on a separate run."""
import argparse
from pathlib import Path

import numpy as np


def windows(path, ticks):
    # Optional leading column: time in seconds relative to the first motion.
    data = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    if data.shape[1] not in (10, 11) or len(data) < ticks:
        raise ValueError(f"{path}: expected 10 VOFA channels and optional t_s")
    a = data[:, -10:]
    ms = a[:, 0]
    if not np.isfinite(ms).all() or np.any(np.diff(ms) <= 0):
        raise ValueError(f"{path}: timestamps must increase within one run")
    t = data[:, 0] if data.shape[1] == 11 else (ms - ms[0]) / 1000
    valid = np.isfinite(a).all(axis=1) & (a[:, 9] >= 0) & (a[:, 9] <= 10)
    valid &= np.r_[False, (np.diff(ms) == 10) & (np.diff(a[:, 1]) > 0)]
    # Filter whole windows, never concatenate samples across a gap.
    end = len(a) // ticks * ticks
    keep = valid[:end].reshape(-1, ticks).all(axis=1)
    avg = a[:end, 2:6].reshape(-1, ticks, 4).mean(axis=1)[keep]
    x = np.column_stack((avg[:, 1:], np.ones(len(avg))))
    return t[:end:ticks][keep], x, avg[:, 0]


def fit(x, y):
    if len(x) < 4 or np.linalg.matrix_rank(x) < 4:
        raise ValueError("Not enough independent training windows")
    # Four nonnegative coefficients give only 15 nonempty active sets.
    best = np.zeros(4)
    loss = y @ y
    for mask in range(1, 16):
        active = [i for i in range(4) if mask & (1 << i)]
        c = np.zeros(4)
        c[active] = np.linalg.lstsq(x[:, active], y, rcond=None)[0]
        error = x @ c - y
        if min(c) >= 0 and error @ error < loss:
            best, loss = c, error @ error
    return best


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("train", type=Path)
    parser.add_argument("test", type=Path)
    parser.add_argument("--window-ms", type=int, choices=(10, 100), default=100)
    parser.add_argument("--train-before", type=float, help="exclusive cutoff in seconds")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.train.samefile(args.test):
        parser.error("use separate captures for training and validation")
    ticks = args.window_ms // 10
    t, x, y = windows(args.train, ticks)
    if args.train_before is not None:
        select = t < args.train_before
        x, y = x[select], y[select]
    coeff = fit(x, y)
    t, x, y = windows(args.test, ticks)
    moving = x[:, 2] >= 20
    t, x, y = t[moving], x[moving], y[moving]
    if not len(y) or np.sum(np.abs(y)) == 0:
        parser.error("no usable movement with nonzero measured power")
    prediction = x @ coeff
    error = np.abs(prediction - y)
    print("a, b, c, idle_W:", *coeff)
    print(f"N={len(y)}, MAE={error.mean():.3f} W, WAPE={error.sum()/np.abs(y).sum():.2%}")
    if args.output:
        with args.output.open("x", encoding="utf-8") as out:
            np.savetxt(out, np.c_[t, y, prediction, error], delimiter=",", fmt="%.9g",
                       header="start_s,measured_W,fit_W,absolute_error_W", comments="")


if __name__ == "__main__":
    main()
