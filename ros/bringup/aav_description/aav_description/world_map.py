"""
The map a peer runs on, for the peer-to-peer world's map check (DQ5).

No ROS. docs/designs/2026-12-14_p2p-world.md, sections 1 and 2: two peers place each
other's bodies only on the same **datum**; a different map hash is only a warning.

| Function | Gives |
|---|---|
| map_id() | 'campus@3f9a1c2e': the map's name @ the first 8 hex of a sha256 |
| datum() | (lat, lon): where map (0, 0) is |

The hash is of the RavenTiles layers the car uses (one map format, docs/map-tiles.md):
chunks.yaml, then every layer's file names and sizes, so an edited chunk changes it
without reading every tile. A world with no tiles (test_lot, road) hashes its world file.
"""

from __future__ import annotations

import hashlib
import os
from typing import Optional, Tuple

import yaml

# Hex digits kept of the sha256.
HASH_DIGITS = 8


def tiles_hash(tiles: str) -> str:
    """Return the sha256 (hex) of a RavenTiles folder: chunks.yaml and each layer's files."""
    digest = hashlib.sha256()
    manifest = os.path.join(tiles, 'chunks.yaml')
    with open(manifest, 'rb') as f:
        text = f.read()
    digest.update(text)
    layers = (yaml.safe_load(text) or {}).get('layers') or {}
    for layer in sorted(map(str, layers)):
        folder = os.path.join(tiles, layer)
        if not os.path.isdir(folder):
            continue
        for name in sorted(os.listdir(folder)):
            size = os.path.getsize(os.path.join(folder, name))
            digest.update(f'{layer}/{name}:{size}\n'.encode())
    return digest.hexdigest()


def file_hash(path: str) -> str:
    """Return the sha256 (hex) of a file."""
    digest = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()


def map_id(name: str, tiles: Optional[str] = None, world_file: Optional[str] = None) -> str:
    """
    Return 'name@hash8', the map's id.

    The hash is the tiles' when the folder has a chunks.yaml, else the world file's, else
    none: 'name@' (every other peer's hash differs, a warning only).
    """
    if tiles and os.path.isfile(os.path.join(tiles, 'chunks.yaml')):
        full = tiles_hash(tiles)
    elif world_file and os.path.isfile(world_file):
        full = file_hash(world_file)
    else:
        full = ''
    return f'{name}@{full[:HASH_DIGITS]}'


def datum(navsat_yaml: str, place_yaml: Optional[str] = None) -> Tuple[float, float]:
    """
    Return the latitude and longitude of the map's (0, 0).

    The place's datum (maps/<place>/place.yaml) when given and present, else
    navsat.yaml's (navsat_transform's `datum`).
    """
    if place_yaml and os.path.isfile(place_yaml):
        with open(place_yaml) as f:
            place = yaml.safe_load(f) or {}
        if place.get('datum'):
            lat, lon = place['datum'][:2]
            return float(lat), float(lon)
    with open(navsat_yaml) as f:
        data = yaml.safe_load(f) or {}
    for node in data.values():
        params = (node or {}).get('ros__parameters', {})
        if 'datum' in params:
            lat, lon = params['datum'][:2]
            return float(lat), float(lon)
    raise ValueError(f'{navsat_yaml}: no datum')
