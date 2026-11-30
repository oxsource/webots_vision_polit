#!/usr/bin/env python3
"""Download a curated subset of Kit Cidade Low Poly (CC0 1.0) into assets/.

The kit is fetched, not vendored: ``assets/`` is gitignored, the upstream
LICENSE travels with the data, and the pinned upstream commit keeps the
download reproducible.

Selection is a table rather than inline loops so the subset can be reviewed,
diffed and changed without touching the download logic.

Usage:
    python3 tools/fetch_kit_assets.py            # fetch missing files
    python3 tools/fetch_kit_assets.py --dry-run  # print the plan only
    python3 tools/fetch_kit_assets.py --force    # re-download everything
    python3 tools/fetch_kit_assets.py --dest DIR # override assets/ root
"""

from __future__ import annotations

import argparse
import json
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

# Pinned upstream commit (kayquer/kit-cidade-lowpoly) for reproducibility.
REF = "d9de7e25d476d8b8572971840b129c28a68e9cf7"
RAW = f"https://raw.githubusercontent.com/kayquer/kit-cidade-lowpoly/{REF}"

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_DEST = ROOT / "assets" / "kit-cidade-lowpoly"

# Curated subset: category -> model stems. "all" means every model in the
# category. Only these six groups plus the street lights needed for placement
# are taken; the kit's road tiles and terrain are deliberately excluded because
# the SR road geometry comes from track.json at real scale.
SELECTION: dict[str, list[str] | str] = {
    # vehicles: ego-adjacent traffic, lead cars, parked cars
    "veiculos": "all",  # 10 models
    # buildings, three tiers of density along the ring road
    "residencial": "all",  # 5
    "comercial": "all",  # 8
    "publicos": "all",  # 12
    "industrial": "all",  # 4
    # road tiles: kept as geometry reference for kerbs/pavement, not as the
    # SR carriageway (which is reconstructed from perception at real scale)
    "ruas": "all",  # 12
    # trees / shrubs: side-of-road vegetation
    "vegetacao": ["araucaria", "arbustos", "buriti", "ipe_amarelo"],
    # signals, signs and street lights
    "mobiliario": [
        "semaforo",
        "semaforo_pedestre",
        "placa_pare",
        "placa_educativa",
        "poste_luz",
        "poste_solar",
    ],
}

# Files kept next to the models so provenance survives without the network.
EXTRA_FILES = ["LICENSE", "CITATION.cff", "models/catalogo.json"]

CHUNK = 1 << 16


def known_stems(category: str, catalogue: dict) -> list[str]:
    return sorted(
        key.split("/", 1)[1] for key in catalogue if key.startswith(category + "/")
    )


def plan(catalogue: dict) -> list[str]:
    """Return repo-relative paths to download, in a stable order."""
    paths: list[str] = []
    for category, want in SELECTION.items():
        have = known_stems(category, catalogue)
        if not have:
            raise SystemExit(f"category not present upstream: {category}")
        if want == "all":
            picked = have
        else:
            missing = [stem for stem in want if stem not in have]
            if missing:
                raise SystemExit(f"unknown stems in {category}: {missing}")
            picked = sorted(want)
        paths.extend(f"models/{category}/{stem}.glb" for stem in picked)
    paths.extend(EXTRA_FILES)
    return paths


def fetch(rel: str, dest_root: Path, force: bool, attempts: int = 3) -> tuple[str, int, str]:
    out = dest_root / rel
    if out.exists() and out.stat().st_size > 0 and not force:
        return rel, out.stat().st_size, "skip"
    out.parent.mkdir(parents=True, exist_ok=True)
    url = f"{RAW}/{urllib.parse.quote(rel)}"
    payload: bytes | None = None
    last: Exception | None = None
    for attempt in range(attempts):
        try:
            with urllib.request.urlopen(url, timeout=60) as resp:
                payload = resp.read()
            break
        except urllib.error.HTTPError as exc:
            raise SystemExit(f"HTTP {exc.code} for {url}") from exc
        except (urllib.error.URLError, OSError) as exc:
            # Transient TLS/EOF drops from the CDN are common; retry briefly.
            last = exc
            time.sleep(0.6 * (attempt + 1))
    if payload is None:
        raise SystemExit(f"network error for {url}: {last}")
    out.write_bytes(payload)
    return rel, len(payload), "get"


def verify(dest_root: Path, rels: list[str]) -> list[str]:
    """Cheap integrity check: glb magic, non-empty, plausible JSON catalogue."""
    problems: list[str] = []
    for rel in rels:
        path = dest_root / rel
        if not path.is_file():
            problems.append(f"missing: {rel}")
            continue
        head = path.open("rb").read(4)
        if rel.endswith(".glb") and head != b"glTF":
            problems.append(f"not a glb: {rel}")
        elif path.stat().st_size == 0:
            problems.append(f"empty: {rel}")
    return problems


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dest", type=Path, default=DEFAULT_DEST)
    parser.add_argument("--force", action="store_true", help="re-download existing files")
    parser.add_argument("--dry-run", action="store_true", help="print the plan only")
    args = parser.parse_args(argv)

    catalogue_path = args.dest / "models" / "catalogo.json"
    if not catalogue_path.is_file():
        if args.dry_run:
            raise SystemExit("catalogue missing; run without --dry-run first")
        fetch("models/catalogo.json", args.dest, force=True)
    catalogue = json.loads(catalogue_path.read_text(encoding="utf-8"))

    targets = plan(catalogue)
    if args.dry_run:
        for rel in targets:
            print(rel)
        print(f"-- {len(targets)} files planned, ref {REF[:7]}")
        return 0

    total = 0
    for rel in targets:
        rel, size, state = fetch(rel, args.dest, args.force)
        total += size
        flag = "  " if state == "skip" else "++"
        print(f"{flag} {size:>8}  {rel}")

    problems = verify(args.dest, targets)
    glbs = [rel for rel in targets if rel.endswith(".glb")]
    print(f"\n{len(glbs)} models, {total / 1024 / 1024:.2f} MB, ref {REF[:7]}")
    if problems:
        print("problems:")
        for item in problems:
            print(f"  - {item}")
        return 1
    print("all files verified")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
