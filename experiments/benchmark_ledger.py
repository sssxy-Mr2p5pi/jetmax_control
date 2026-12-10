"""Offline comparison of SQLite settings on the filesystem used for this run."""
import argparse
from collections import defaultdict
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import platform
import sqlite3
import statistics
import tempfile
import time

from astrbot_ex.core.actions.ledger import ActionLedger, OwnerBinding
from astrbot_ex.core.actions.models import ActionCommand, ActionStatus


def run_mode(database, journal, synchronous, count):
    def configure(db):
        selected = db.execute(f"PRAGMA journal_mode={journal}").fetchone()[0]
        if selected != journal.lower():
            raise RuntimeError(f"SQLite did not select {journal}")
        db.execute(f"PRAGMA synchronous={synchronous}")

    durations = []
    owner = OwnerBinding("fixture", 1)
    with ActionLedger(database) as ledger:
        ledger._submit(configure).result()
        for index in range(count):
            cmd = ActionCommand(command_id=f"test-{index}", ex_session="benchmark",
                                goal_id="g", goal_revision=1, decision_id="decision",
                                owner=owner.owner, plugin_generation=1,
                                action_id="fixture.test", operation="start",
                                params={}, lease_ms=1000)
            start = time.monotonic_ns()
            result = ledger.admit(cmd, ("joint",), owner, task_id="fixture").result()
            assert result.admitted_new
            admitted = time.monotonic_ns()
            for status in (ActionStatus.ACCEPTED, ActionStatus.RUNNING, ActionStatus.SUCCEEDED):
                final = ledger.report(cmd.command_id, owner, status).result()
            end = time.monotonic_ns()
            assert not final.held_resources
            durations.append({"admission_ms": (admitted - start) / 1e6,
                              "four_transactions_ms": (end - start) / 1e6})
    return durations


def summary(rows):
    out = {"sample_count": len(rows)}
    for field in ("admission_ms", "four_transactions_ms"):
        values = sorted(row[field] for row in rows)
        out[field] = {"p50": round(statistics.median(values), 3),
                      "p95": round(values[math.ceil(.95 * len(values)) - 1], 3)}
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.parent.mkdir(exist_ok=True, parents=True)
    modes = [("DELETE", "FULL"), ("WAL", "FULL"), ("WAL", "NORMAL")]
    samples = defaultdict(list)
    with tempfile.TemporaryDirectory(dir=args.output.parent, prefix="sqlite-benchmark-") as tmp:
        for repeat in range(6):
            # Rotate which configuration receives the first/last run.
            order = modes[repeat % 3:] + modes[:repeat % 3]
            for journal, sync in order:
                key = journal + "+" + sync
                path = Path(tmp) / f"{repeat}-{key}.sqlite3"
                samples[key].append(run_mode(path, journal, sync, 21))
    results = {}
    for key, runs in samples.items():
        results[key] = {"first": summary([run[0] for run in runs]),
                        "subsequent": summary([row for run in runs for row in run[1:]]),
                        "runs": runs}
    report = {"utc": datetime.now(timezone.utc).isoformat(), "host": platform.node(),
              "sqlite_version": sqlite3.sqlite_version, "root": str(args.output.parent.resolve()),
              "protocol": "First command per freshly initialized database, then 20 on the same writer; 6 databases per setting. OS page cache left intact.",
              "results": results}
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    for mode, result in results.items():
        print(mode, result["first"], result["subsequent"])


if __name__ == "__main__":
    main()
