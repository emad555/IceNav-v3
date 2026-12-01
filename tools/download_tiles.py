#!/usr/bin/env python3
"""Download OSM slippy tiles into IceNav MAP/z/x/y.png layout."""

from __future__ import annotations

import argparse
import math
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path


def deg2num(lat_deg: float, lon_deg: float, zoom: int) -> tuple[int, int]:
    lat_rad = math.radians(lat_deg)
    n = 2.0**zoom
    xtile = int((lon_deg + 180.0) / 360.0 * n)
    ytile = int((1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n)
    return xtile, ytile


def tile_range(min_lat: float, max_lat: float, min_lon: float, max_lon: float, zoom: int):
    # Note: tile Y grows southward, so north lat -> smaller y
    x0, y_north = deg2num(max_lat, min_lon, zoom)
    x1, y_south = deg2num(min_lat, max_lon, zoom)
    return range(min(x0, x1), max(x0, x1) + 1), range(min(y_north, y_south), max(y_north, y_south) + 1)


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True, help="MAP root folder, e.g. E:/MAP")
    p.add_argument("--min-lat", type=float, required=True)
    p.add_argument("--max-lat", type=float, required=True)
    p.add_argument("--min-lon", type=float, required=True)
    p.add_argument("--max-lon", type=float, required=True)
    p.add_argument("--min-zoom", type=int, default=10)
    p.add_argument("--max-zoom", type=int, default=16)
    p.add_argument("--delay", type=float, default=0.15, help="Seconds between requests")
    p.add_argument(
        "--url",
        default="https://tile.openstreetmap.de/{z}/{x}/{y}.png",
        help="Tile URL template. The main OSM server returns a 403 block image for bulk downloads.",
    )
    args = p.parse_args()

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    opener = urllib.request.build_opener()
    opener.addheaders = [
        (
            "User-Agent",
            "IceNav-v3-local-sd-prep/0.3.2 (personal offline navigator; contact=local)",
        )
    ]
    urllib.request.install_opener(opener)

    planned = []
    for z in range(args.min_zoom, args.max_zoom + 1):
        xs, ys = tile_range(args.min_lat, args.max_lat, args.min_lon, args.max_lon, z)
        for x in xs:
            for y in ys:
                planned.append((z, x, y))

    print(f"Downloading {len(planned)} tiles -> {out}")
    ok = skip = fail = 0
    for i, (z, x, y) in enumerate(planned, 1):
        dest = out / str(z) / str(x) / f"{y}.png"
        if dest.exists() and dest.stat().st_size > 0:
            skip += 1
            continue
        dest.parent.mkdir(parents=True, exist_ok=True)
        url = args.url.format(z=z, x=x, y=y)
        try:
            urllib.request.urlretrieve(url, dest)
            ok += 1
        except urllib.error.HTTPError as e:
            fail += 1
            print(f"FAIL {z}/{x}/{y}: HTTP {e.code}", file=sys.stderr)
            if dest.exists():
                dest.unlink()
            if e.code == 429:
                time.sleep(5)
        except Exception as e:  # noqa: BLE001
            fail += 1
            print(f"FAIL {z}/{x}/{y}: {e}", file=sys.stderr)
            if dest.exists():
                dest.unlink()
        if i % 25 == 0 or i == len(planned):
            print(f"[{i}/{len(planned)}] downloaded={ok} skipped={skip} failed={fail}")
        time.sleep(args.delay)

    print(f"Done. downloaded={ok} skipped={skip} failed={fail}")
    return 0 if fail == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
