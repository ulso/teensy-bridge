#!/usr/bin/env python3
"""Split a capture_enum log into attaches and compare failures with successes.

The link failure shows on the wire as the host selecting alternate setting 1
and then reverting to 0 within milliseconds, so an attach can be classified
without reference to anything else. Descriptors are static, so whatever the
host objects to has to be visible as a difference in which requests it makes,
in what order, or in how they were answered.

Usage: diff_attaches.py <capture file>
"""
import re, sys
from collections import Counter

lines = open(sys.argv[1]).read().splitlines()

attaches, current = [], None
for ln in lines:
    m = re.match(r"\s*([\d.]+)\s+(.*)", ln)
    if not m:
        continue
    t, what = float(m.group(1)), m.group(2).strip()
    # A reset with a gap before it starts a new attach; long resets repeat.
    if "RESET" in what and (current is None or t - current["last_reset"] > 300):
        current = {"start": t, "last_reset": t, "events": []}
        attaches.append(current)
        continue
    if current is None:
        continue
    if "RESET" in what:
        current["last_reset"] = t
        continue
    current["events"].append((t, what))

def classify(a):
    alt1 = alt0 = None
    for t, w in a["events"]:
        if "SET_INTERFACE" in w and "alt=1" in w:
            alt1 = t
        elif "SET_INTERFACE" in w and "alt=0" in w and alt1 is not None:
            alt0 = t
    if alt1 is None:
        return "no-activation", None
    if alt0 is not None:
        return "FAIL", alt0 - alt1
    return "ok", None

def steps(a):
    """The request sequence, with results, ignoring timing."""
    out = []
    for _, w in a["events"]:
        w = re.sub(r"\s+", " ", w)
        if w.startswith("[") or "->" not in w:
            continue
        out.append(w)
    return out

good, bad = [], []
for a in attaches:
    kind, delta = classify(a)
    if kind == "FAIL":
        bad.append((a, delta))
    elif kind == "ok":
        good.append(a)

print("attaches: %d  succeeded: %d  reverted: %d\n" % (len(attaches), len(good), len(bad)))
if bad:
    print("revert delay after alt=1: " + ", ".join("%.1fms" % d for _, d in bad) + "\n")

if not good or not bad:
    print("need at least one of each to compare")
    raise SystemExit

gs, bs = steps(good[0]), steps(bad[0][0])
print("--- request sequences (first success vs first failure)")
for i in range(max(len(gs), len(bs))):
    g = gs[i] if i < len(gs) else ""
    b = bs[i] if i < len(bs) else ""
    mark = "  " if g == b else ">>"
    print("%s %-52s | %s" % (mark, g[:52], b[:52]))

print("\n--- request multiset differences across ALL attaches")
gc, bc = Counter(), Counter()
for a in good:
    gc.update(s.split(" ->")[0] for s in steps(a))
for a, _ in bad:
    bc.update(s.split(" ->")[0] for s in steps(a))
for key in sorted(set(gc) | set(bc)):
    g, b = gc[key] / max(1, len(good)), bc[key] / max(1, len(bad))
    if abs(g - b) > 0.15:
        print("  %-46s success %.2f/attach  fail %.2f/attach" % (key[:46], g, b))
