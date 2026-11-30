"""Pick the newest recorded run, optionally one from a specific Webots world.

``make sr-play`` used to take the newest ``server/artifacts/run_*`` directory,
so a smoke test or a follow/obstacle session silently became the SR scene. The
server now stores the world name the client reported in ``run.json``; this
helper reads it and prints the newest run from the wanted world. If no run
matches (older recordings have no ``run.json``) it falls back to the newest one
and says so on stderr, so the command still works.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ARTIFACTS = ROOT / "server" / "artifacts"


def world_of(run_dir: Path) -> str:
    try:
        data = json.loads((run_dir / "run.json").read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return ""
    return str(data.get("world") or "")


def pick(world: str | None = None) -> tuple[Path | None, bool]:
    """Newest run, preferring ``world``. Returns ``(run, matched)``."""
    runs = sorted((path for path in ARTIFACTS.glob("run_*") if path.is_dir()),
                  reverse=True)
    if not runs:
        return None, False
    if world:
        for run in runs:
            if world_of(run) == world:
                return run, True
    return runs[0], world is None


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--world", default=None,
                        help="only accept a run recorded from this world file")
    args = parser.parse_args()
    run, matched = pick(args.world)
    if run is None:
        raise SystemExit("no run yet: run 'make sr-record' first")
    if not matched:
        print(f"warning: no run recorded from {args.world}; using {run.name}",
              file=sys.stderr)
    print(run)


if __name__ == "__main__":
    main()
