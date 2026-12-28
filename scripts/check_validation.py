#!/usr/bin/env python3
import argparse, glob, os, re, sys

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+")
    args = ap.parse_args()
    pat = re.compile(r"VUID-|Validation Error|UNASSIGNED|ERROR", re.I)
    total = 0
    for path in args.logs:
        c = 0
        try:
            with open(path) as f:
                for line in f:
                    if pat.search(line):
                        c += 1
        except Exception as e:
            print(f"{path}: ERROR reading {e}")
            total += 1
            continue
        print(f"{path}: {c}")
        total += c
    if total > 0:
        sys.exit(1)
    sys.exit(0)

if __name__ == "__main__":
    main()
