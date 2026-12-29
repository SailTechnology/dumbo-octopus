"""Offline: python -B -X utf8 test_r66_pilot9.py pilot9.json --cc CLANG --out TEMP [--node NODE]."""
import argparse
import hashlib
from itertools import product
import json
import math
import os
from pathlib import Path
import subprocess

from export_r66_pilot9 import check, ENGINE_SHA, INCLUDE, SHA

# Use the original JS, not a Python reimplementation. Match the C input precision;
# leave the reference computation, including inverse -> forward/angles, in double.
REFERENCE = """
import {readFileSync} from 'node:fs';
import {pathToFileURL} from 'node:url';
const {inverse9, forward9, angles9} = await import(pathToFileURL(process.argv[1]));
const model = JSON.parse(readFileSync(process.argv[2], 'utf8'));
const rows = JSON.parse(readFileSync(0, 'utf8')).map(row => {
    const [s, phase, ...v] = row.map(Math.fround);
    const w = s === 1 ? 'OPEN' : 'FOLDED_D120';
    const g = v.length === 3 ? inverse9(model, v, w) : v;
    return [...g, ...forward9(model, g, w), ...angles9(g, phase)];
});
process.stdout.write(JSON.stringify(rows));
"""


def cases(model):
    # The signed grid in verify9.mjs, including the origin and all pure axes.
    def signed(*values):
        return [0, *(s * x for x in values for s in (1, -1))]

    grid = product((1, -1),
                   signed(1, 5, 10, 20, 30, 45, 60, 80, 100, 120, 140, 160, 180, 200),
                   signed(1, 5, 10, 15, 20, 35, 50, 60, 70, 80, 100, 120, 145, 150,
                          160, 180, 205, 250, 275, 300, 320),
                   signed(0.1, 0.5, 1, 2, 3, 4.5, 6, 10, 12, 14))
    for i, (w, x, z, m) in enumerate(grid):
        yield [w, math.tau * (i % 127) / 127, x, z, m]
    phases = (-0.75, 0, math.pi / 6, math.pi / 2, math.pi, 1.5 * math.pi, math.tau)
    for w, x, z, m in product((1, -1), signed(280), signed(345), signed(34)):
        for phase in phases:
            yield [w, phase, x, z, m]
    for sample in model["probes"] + model["holdout"]:
        w = {"OPEN": 1, "FOLDED_D120": -1}[sample["wrist"]]
        goal = sample["goal"] if "goal" in sample else sample["measured"]
        yield [w, 0.37, *goal]
        # Test the static estimator and angle law independently of C inference.
        for phase in phases:
            yield [w, phase, *sample["gait"]]


def compare(rows, reference, actual):
    # Absolute tolerances in Hz, degrees, phase-rate factors, mN and mN m.
    groups = (("Hz", 0, 1, 2e-6), ("ABCD", 1, 5, 1e-4), ("rates", 5, 9, 1e-5),
              ("Fx/Fz", 9, 11, 3e-4), ("Mz", 11, 12, 3e-5), ("angles", 12, 16, 1e-4))
    worst = {name: (0.0, None) for name, *_ in groups}
    for row, expected, text in zip(rows, reference, actual, strict=True):
        result = list(map(float, text.split()))
        if len(result) != 16 or len(expected) != 16 or not all(map(math.isfinite, result + expected)):
            raise ValueError(f"invalid result for {row}")
        for name, start, stop, _ in groups:
            error = max(abs(result[j] - expected[j]) for j in range(start, stop))
            if error > worst[name][0]:
                worst[name] = error, row
    failures = []
    for name, _, _, tol in groups:
        error, row = worst[name]
        print(f"{name}: max abs {error:.8g}, tolerance {tol:g}")
        if error > tol:
            failures.append(f"{name} at {row}")
    if failures:
        raise AssertionError(", ".join(failures))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    parser.add_argument("--cc", default="clang")
    parser.add_argument("--node", default="node")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    model = args.model.resolve()
    engine = model.with_name("pilot9.mjs")
    check(model)
    if hashlib.sha256(engine.read_bytes()).hexdigest() != ENGINE_SHA:
        raise ValueError("unexpected pilot9.mjs SHA-256")

    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, TEMP=str(out), TMP=str(out), TMPDIR=str(out))
    if Path(args.cc).is_file():
        env["PATH"] = str(Path(args.cc).resolve().parent) + os.pathsep + env["PATH"]
    exe = out / "test_r66_pilot9.exe"
    subprocess.run([args.cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                    "-Wdouble-promotion", "-pedantic-errors", "-ffp-contract=off",
                    "-I", INCLUDE, Path(__file__).resolve().with_suffix(".c"), "-lm", "-o", exe],
                   cwd=out, env=env, check=True)
    rows = list(cases(json.loads(model.read_bytes())))
    data = "".join(f"{len(row)-2} " + " ".join(map(str, row)) + "\n" for row in rows)
    result = subprocess.check_output([exe], input=data.encode("ascii"), cwd=out, env=env)
    sha, *actual = result.decode("ascii").splitlines()
    if sha != SHA:
        raise ValueError("compiled PILOT9_SHA mismatch")
    reference = subprocess.check_output(
        [args.node, "--input-type=module", "-e", REFERENCE, engine, model],
        input=json.dumps(rows).encode("ascii"), cwd=out, env=env)
    compare(rows, json.loads(reference), actual)
    print(f"PASS: {len(rows)} cases ({sum(len(r) == 5 for r in rows)} inverse), "
          "invalid inputs and transition checks")


if __name__ == "__main__":
    main()
