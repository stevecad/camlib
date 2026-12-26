"""Every Python test, one file at a time on each core: python python/tests/run_all.py [pattern].

The same files and the same tests as `python -m unittest discover -s python/tests`, for a
machine with several cores: each worker is a fresh interpreter that takes the next file, the
largest first. A failure, an error, a file without tests or a worker that dies fails the run.
"""

from __future__ import annotations

import io
import multiprocessing
import os
import sys
import time
import unittest
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

TESTS = Path(__file__).resolve().parent


def run(name: str) -> tuple[str, int, int, bool, float, str]:
    """One file's tests: its name, how many ran and were skipped, whether they passed, the
    seconds they took and unittest's own report."""
    if str(TESTS) not in sys.path:
        sys.path.insert(0, str(TESTS))
    report = io.StringIO()
    started = time.monotonic()
    suite = unittest.defaultTestLoader.loadTestsFromName(name)
    result = unittest.TextTestRunner(stream=report, buffer=True).run(suite)
    passed = result.wasSuccessful() and (result.testsRun > 0 or bool(result.skipped))
    seconds = time.monotonic() - started
    return name, result.testsRun, len(result.skipped), passed, seconds, report.getvalue()


def main(pattern: str = "test_*.py") -> int:
    files = sorted(TESTS.glob(pattern), key=lambda path: (-path.stat().st_size, path.name))
    if not files:
        print(f"no test file matches {pattern}")
        return 1
    started = time.monotonic()
    ran = skipped = 0
    failed = []
    workers = min(len(files), os.cpu_count() or 1)
    context = multiprocessing.get_context("spawn")
    with ProcessPoolExecutor(workers, mp_context=context) as pool:
        runs = {pool.submit(run, path.stem): path.stem for path in files}
        for done in as_completed(runs):
            try:
                name, tests, left_out, passed, seconds, report = done.result()
            except Exception as error:  # a worker that died takes the rest of the pool with it
                failed.append(runs[done])
                print(f"FAILED {runs[done]}: {type(error).__name__}: {error}", flush=True)
                continue
            ran += tests
            skipped += left_out
            print(f"{'ok' if passed else 'FAILED'} {name}: {tests} tests, {seconds:.1f} s", flush=True)
            if not passed:
                failed.append(name)
                print(report or "no tests in this file", flush=True)
    seconds = time.monotonic() - started
    print(f"\n{len(files)} files, {ran} tests ({skipped} skipped), {workers} at a time, {seconds:.0f} s")
    if failed:
        print("FAILED: " + ", ".join(sorted(failed)))
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main(*sys.argv[1:]))
