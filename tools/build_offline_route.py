#!/usr/bin/env python3
"""Build IceNav ROUTE.bin street graphs for central Al Ain.

Writes CAR, BIKE and WALK graphs in the packed format read by RouteReader:
0.05 degree cells, node offsets from the cell centre, bidirectional edges.
"""

from __future__ import annotations

import json
import math
import struct
import urllib.request
from collections import defaultdict
from pathlib import Path

BBOX = (24.18, 55.64, 24.32, 55.80)  # south, west, north, east
OVERPASS_SERVERS = (
    "https://overpass.kumi.systems/api/interpreter",
    "https://overpass-api.de/api/interpreter",
    "https://maps.mail.ru/osm/tools/overpass/api/interpreter",
)

CAR = {
    "motorway", "trunk", "primary", "secondary", "tertiary",
    "unclassified", "residential", "service", "living_street",
    "motorway_link", "trunk_link", "primary_link", "secondary_link", "tertiary_link",
}
BIKE = CAR | {"cycleway"} - {"motorway", "motorway_link"}
WALK = {
    "primary", "secondary", "tertiary", "unclassified", "residential",
    "service", "living_street", "pedestrian", "footway", "path", "steps",
    "cycleway", "track",
}
PROFILES = {"CAR": CAR, "BIKE": BIKE, "WALK": WALK}
SPEED_KMH = {"CAR": 40.0, "BIKE": 15.0, "WALK": 5.0}


def haversine(lat1, lon1, lat2, lon2) -> float:
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlmb = math.radians(lon2 - lon1)
    a = math.sin(dphi / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dlmb / 2) ** 2
    return 2 * r * math.asin(min(1.0, math.sqrt(a)))


def cell_of(lat: float, lon: float) -> tuple[int, int]:
    lat_e4 = int(math.floor(lat * 10000.0 / 500.0) * 500.0)
    lon_e4 = int(math.floor(lon * 10000.0 / 500.0) * 500.0)
    return lat_e4, lon_e4


def offsets(lat: float, lon: float, lat_e4: int, lon_e4: int) -> tuple[int, int]:
    step = 0.05 / 65536.0
    center_lat = (lat_e4 + 250) / 10000.0
    center_lon = (lon_e4 + 250) / 10000.0
    lat_off = int(round((lat - center_lat) / step))
    lon_off = int(round((lon - center_lon) / step))
    lat_off = max(-32767, min(32767, lat_off))
    lon_off = max(-32767, min(32767, lon_off))
    return lat_off, lon_off


def fetch_ways() -> list[dict]:
    s, w, n, e = BBOX
    query = f"""
[out:json][timeout:90];
(
  way["highway"]({s},{w},{n},{e});
);
out geom;
"""
    payload = None
    last_error = None
    body = query.encode("utf-8")
    for server in OVERPASS_SERVERS:
        req = urllib.request.Request(
            server,
            data=body,
            headers={"User-Agent": "IceNav-v3-s3-offline-route/0.3.2"},
        )
        try:
            with urllib.request.urlopen(req, timeout=40) as resp:
                payload = json.loads(resp.read().decode("utf-8"))
            print(f"overpass: {server}")
            break
        except Exception as exc:
            last_error = exc
            print(f"overpass failed {server}: {exc}")
    if payload is None:
        raise SystemExit(f"All Overpass servers failed: {last_error}")
    ways = []
    for el in payload.get("elements", []):
        if el.get("type") != "way":
            continue
        hw = el.get("tags", {}).get("highway")
        geom = el.get("geometry") or []
        if not hw or len(geom) < 2:
            continue
        ways.append({"highway": hw, "geom": [(p["lat"], p["lon"]) for p in geom],
                     "oneway": el.get("tags", {}).get("oneway", "no")})
    return ways


def build(ways: list[dict], allowed: set[str], speed_kmh: float) -> bytes:
    nodes: dict[tuple[float, float], int] = {}
    coords: list[tuple[float, float]] = []
    undirected: set[tuple[int, int]] = set()

    def node_id(lat: float, lon: float) -> int:
        key = (round(lat, 6), round(lon, 6))
        idx = nodes.get(key)
        if idx is None:
            idx = len(coords)
            nodes[key] = idx
            coords.append(key)
        return idx

    for way in ways:
        if way["highway"] not in allowed:
            continue
        ids = [node_id(lat, lon) for lat, lon in way["geom"]]
        oneway = way["oneway"] in ("yes", "1", "-1")
        reverse = way["oneway"] == "-1"
        for a, b in zip(ids, ids[1:]):
            if a == b:
                continue
            pair = (b, a) if reverse else (a, b)
            undirected.add(pair)
            if not oneway:
                undirected.add((pair[1], pair[0]))

    by_cell: dict[tuple[int, int], list[int]] = defaultdict(list)
    cell_of_node = []
    for i, (lat, lon) in enumerate(coords):
        cell = cell_of(lat, lon)
        cell_of_node.append(cell)
        by_cell[cell].append(i)

    cells = sorted(by_cell)
    global_of = [-1] * len(coords)
    cursor = 0
    for cell in cells:
        for local_i in by_cell[cell]:
            global_of[local_i] = cursor
            cursor += 1

    edges_by_src: dict[int, list[tuple[int, int, int]]] = defaultdict(list)
    speed_mps = max(speed_kmh, 1.0) * 1000.0 / 3600.0
    for src, dst in undirected:
        lat1, lon1 = coords[src]
        lat2, lon2 = coords[dst]
        dist = int(round(haversine(lat1, lon1, lat2, lon2)))
        if dist <= 0:
            dist = 1
        cost = max(1, int(round(dist / speed_mps * 10.0)))
        edges_by_src[global_of[src]].append((global_of[dst], cost, min(dist, 65535)))

    header = struct.pack("<4s7I", b"ROUT", 500, len(cells), 0, 0, 0, 0, 0)
    index = bytearray()
    data = bytearray()
    node_base = 0
    for cell in cells:
        members = by_cell[cell]
        lat_e4, lon_e4 = cell
        node_blob = bytearray()
        edge_blob = bytearray()
        edge_cursor = 0
        for local_i in members:
            lat, lon = coords[local_i]
            lat_off, lon_off = offsets(lat, lon, lat_e4, lon_e4)
            node_blob += struct.pack("<hhI", lat_off, lon_off, edge_cursor)
            gid = global_of[local_i]
            for dst, cost, dist in edges_by_src.get(gid, []):
                edge_blob += struct.pack("<IIHBB", dst, cost, dist, 0, 0)
                edge_cursor += 1
        index += struct.pack("<iiIHIH", lat_e4, lon_e4, node_base, len(members), len(data), edge_cursor)
        data += node_blob + edge_blob
        node_base += len(members)

    return bytes(header) + bytes(index) + bytes(data)


def main() -> None:
    print("Downloading Al Ain streets...")
    ways = fetch_ways()
    print(f"ways: {len(ways)}")
    out_root = Path(__file__).resolve().parent / "offline_route"
    for name, allowed in PROFILES.items():
        blob = build(ways, allowed, SPEED_KMH[name])
        dest = out_root / name / "ROUTE.bin"
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_bytes(blob)
        print(f"{name}: {len(blob)} bytes -> {dest}")
        if Path("E:/").exists():
            target = Path(f"E:/ROUTE/{name}/ROUTE.bin")
            if target.parent.exists():
                target.write_bytes(blob)
                print(f"  copied to {target}")


if __name__ == "__main__":
    main()
