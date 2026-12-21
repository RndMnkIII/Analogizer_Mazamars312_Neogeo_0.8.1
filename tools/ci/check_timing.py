#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Read a Quartus <revision>.sta.summary and decide whether timing is met.

Every 'Slack' of every corner and clock (setup, hold, recovery, removal, minimum
pulse width) must be >= 0, the rule that Blood_Warrior/BUILD.md and the other cores
apply before assembly. Always exits 0 when the file could be read; the verdict goes to
the timing_ok output and to the JSON file, so the workflow can still upload reports.
Exit status 2: the summary is missing or has no slack entries.
"""
import argparse
import json
import os
import re
import sys

TYPE_RE = re.compile(r"^\s*Type\s*:\s*(.+?)\s*$")
SLACK_RE = re.compile(r"^\s*Slack\s*:\s*(-?[0-9]+(?:\.[0-9]+)?)\s*$")
TNS_RE = re.compile(r"^\s*TNS\s*:\s*(-?[0-9]+(?:\.[0-9]+)?)\s*$")


def parse(path):
    rows, cur = [], None
    with open(path, encoding="utf-8", errors="replace") as fh:
        for line in fh:
            m = TYPE_RE.match(line)
            if m:
                cur = {"type": m.group(1), "slack": None, "tns": None}
                rows.append(cur)
                continue
            if cur is None:
                continue
            m = SLACK_RE.match(line)
            if m:
                cur["slack"] = float(m.group(1))
                continue
            m = TNS_RE.match(line)
            if m:
                cur["tns"] = float(m.group(1))
    return [r for r in rows if r["slack"] is not None]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("summary")
    ap.add_argument("--out", default="timing.json")
    args = ap.parse_args()
    if not os.path.isfile(args.summary):
        print("::error::missing %s" % args.summary)
        return 2
    rows = parse(args.summary)
    if not rows:
        print("::error::no slack entries in %s" % args.summary)
        return 2
    worst = min(r["slack"] for r in rows)
    failing = [r for r in rows if r["slack"] < 0]
    ok = not failing
    with open(args.out, "w") as fh:
        json.dump({"timing_ok": ok, "worst_slack_ns": worst, "entries": rows}, fh, indent=2)
        fh.write("\n")
    print("worst slack %.3f ns; %d of %d checks failing" % (worst, len(failing), len(rows)))
    for r in sorted(failing, key=lambda r: r["slack"])[:12]:
        print("  FAIL %-60s slack %8.3f  TNS %s" % (r["type"], r["slack"], r["tns"]))
    dest = os.environ.get("GITHUB_OUTPUT")
    if dest:
        with open(dest, "a") as fh:
            fh.write("timing_ok=%s\nworst_slack=%.3f\n" % ("true" if ok else "false", worst))
    return 0


if __name__ == "__main__":
    sys.exit(main())
