#!/usr/bin/env python3
"""repeat.py COSTAR SCENARIO [--images DIR]... [--runs N]: run a scenario once
alone, then the other times at once beside as many busy processes as there are
CPUs.  Its expectations must hold each time, and every trace be the same.
"""
import argparse
import hashlib
import multiprocessing
import os
import pathlib
import subprocess
import sys
import tempfile
import time


def spin():
    while True:
        pass


def start(arguments, trace):
    images = [word for directory in arguments.images for word in ("--images", directory)]
    return subprocess.Popen([arguments.costar, "run", arguments.scenario, *images, "--trace", trace],
                            stdout=subprocess.DEVNULL)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("costar")
    parser.add_argument("scenario")
    parser.add_argument("--images", action="append", default=[])
    parser.add_argument("--runs", type=int, default=5)
    arguments = parser.parse_args()

    with tempfile.TemporaryDirectory(dir=os.getcwd()) as directory:
        traces = [pathlib.Path(directory, f"{i}.trace") for i in range(arguments.runs)]
        began = time.monotonic()
        failed = start(arguments, traces[0]).wait() != 0
        print(f"alone: {time.monotonic() - began:.1f} s")
        if failed:
            sys.exit("the scenario fails")

        load = [multiprocessing.Process(target=spin, daemon=True) for _ in os.sched_getaffinity(0)]
        for process in load:
            process.start()
        began = time.monotonic()
        runs = [start(arguments, trace) for trace in traces[1:]]
        failures = sum(run.wait() != 0 for run in runs)
        print(f"{len(runs)} at once, on busy CPUs: {time.monotonic() - began:.1f} s")
        for process in load:
            process.kill()

        hashes = [hashlib.sha256(trace.read_bytes()).hexdigest()[:16] for trace in traces]
        print("traces:", *hashes)
        if failures or len(set(hashes)) != 1:
            sys.exit(f"{failures} runs failed, and there are {len(set(hashes))} different traces")


if __name__ == "__main__":
    main()
