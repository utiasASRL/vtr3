#!/usr/bin/env python3
# Copyright 2025, Autonomous Space Robotics Lab (ASRL)
# Licensed under the Apache License, Version 2.0
"""Download the console's satellite tiles around a point ahead of time.

Robots in the field often have no internet, and robot_bridge then shows blank tiles
for anything it hasn't cached. Run this with internet, on the robot or on a laptop
whose cache folder you copy to the robot, e.g.

  ros2 run vtr_gui cache_tiles 43.7822 -79.4661 --radius 800
  ros2 run vtr_gui cache_tiles 43.7822 -79.4661 --radius 800 --dry-run

Tiles go where robot_bridge looks for them ($VTRTEMP/gui_tile_cache/<z>/<y>/<x>.jpg,
or --cache to match the bridge's tile_cache parameter). Tiles already cached are skipped,
so running it again only fetches what's missing.
"""

import argparse
import io
import math
import os
import os.path as osp
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import requests
from PIL import Image

TILE_URL = "http://mt1.google.com/vt/lyrs=y&x={x}&y={y}&z={z}"   # the same source as robot_bridge
EARTH_CIRCUMFERENCE_M = 40075016.686
TYPICAL_TILE_KB = 25


def tile_xy(lat, lon, z):
  """Web Mercator tile holding a point, as fractional tile coordinates."""
  n = 2 ** z
  lat_r = math.radians(max(min(lat, 85.0511), -85.0511))
  x = (lon + 180.0) / 360.0 * n
  y = (1.0 - math.asinh(math.tan(lat_r)) / math.pi) / 2.0 * n
  return x, y


def tiles_around(lat, lon, radius_m, z):
  """Tiles covering the square of half-width radius_m centred on the point."""
  dlat = radius_m / 111320.0
  dlon = radius_m / (111320.0 * max(math.cos(math.radians(lat)), 1e-6))
  x0, y0 = tile_xy(lat + dlat, lon - dlon, z)   # north-west corner
  x1, y1 = tile_xy(lat - dlat, lon + dlon, z)   # south-east corner
  n = 2 ** z
  xs = range(max(int(x0), 0), min(int(x1), n - 1) + 1)
  ys = range(max(int(y0), 0), min(int(y1), n - 1) + 1)
  return [(x, y) for y in ys for x in xs]


def tile_size_m(lat, z):
  return EARTH_CIRCUMFERENCE_M * math.cos(math.radians(lat)) / 2 ** z


def save_tile(content, path):
  """Write atomically, so the bridge never serves a half-written file."""
  os.makedirs(osp.dirname(path), exist_ok=True)
  tmp = f"{path}.part{threading.get_ident()}"
  if content[:3] == b"\xff\xd8\xff":   # already a JPEG: keep Google's bytes
    with open(tmp, "wb") as f:
      f.write(content)
  else:
    Image.open(io.BytesIO(content)).convert("RGB").save(tmp, "JPEG", quality=90)
  os.replace(tmp, path)


def main(argv=None):
  p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  p.add_argument("lat", type=float, help="latitude of the centre, degrees")
  p.add_argument("lon", type=float, help="longitude of the centre, degrees")
  p.add_argument("--radius", type=float, default=500.0, help="half-width of the square to cache, metres (default 500)")
  p.add_argument("--min-zoom", type=int, default=12, help="coarsest zoom level (default 12)")
  p.add_argument("--max-zoom", type=int, default=20, help="finest zoom level; the console has none finer than 20 (default 20)")
  p.add_argument("--cache", default=osp.join(os.getenv("VTRTEMP", "/tmp"), "gui_tile_cache"),
                 help="tile cache folder (default $VTRTEMP/gui_tile_cache, robot_bridge's default)")
  p.add_argument("--workers", type=int, default=4, help="downloads at once (default 4)")
  p.add_argument("--max-tiles", type=int, default=20000, help="refuse to fetch more than this many tiles (default 20000)")
  p.add_argument("--dry-run", action="store_true", help="only report how many tiles would be fetched")
  a = p.parse_args(argv)

  if not (-90 <= a.lat <= 90 and -180 <= a.lon <= 180):
    p.error("latitude must be within ±90 and longitude within ±180 (did you swap them?)")
  if not 0 <= a.min_zoom <= a.max_zoom <= 22:
    p.error("zoom levels must satisfy 0 <= --min-zoom <= --max-zoom <= 22")

  jobs, cached = [], 0
  print(f"Area: {2 * a.radius:.0f} m square around {a.lat:.6f}, {a.lon:.6f}")
  print(f"Cache: {a.cache}")
  for z in range(a.min_zoom, a.max_zoom + 1):
    tiles = tiles_around(a.lat, a.lon, a.radius, z)
    todo = [(z, x, y) for x, y in tiles if not osp.isfile(osp.join(a.cache, str(z), str(y), f"{x}.jpg"))]
    cached += len(tiles) - len(todo)
    jobs += todo
    print(f"  zoom {z:2d}: {len(tiles):6d} tiles ({tile_size_m(a.lat, z):7.1f} m each), {len(todo):6d} to fetch")
  print(f"{len(jobs)} tiles to fetch (about {len(jobs) * TYPICAL_TILE_KB / 1024:.0f} MB), {cached} already cached")

  if a.dry_run or not jobs:
    return 0
  if len(jobs) > a.max_tiles:
    print(f"That is more than --max-tiles {a.max_tiles}. Shrink --radius or --max-zoom, or raise --max-tiles.", file=sys.stderr)
    return 1

  session = requests.Session()
  session.headers.update({"User-Agent": "vtr_gui-cache_tiles", "Accept": "image/webp,image/*,*/*;q=0.8"})
  lock = threading.Lock()
  done = {"ok": 0, "failed": 0}
  started = time.monotonic()

  def fetch(job):
    z, x, y = job
    path = osp.join(a.cache, str(z), str(y), f"{x}.jpg")
    for attempt in range(3):
      try:
        res = session.get(TILE_URL.format(x=x, y=y, z=z), timeout=(5, 15))
        if res.ok and res.content:
          save_tile(res.content, path)
          ok = True
          break
        if res.status_code in (403, 429):   # throttled: back off harder
          time.sleep(5 * (attempt + 1))
      except (requests.RequestException, OSError):
        pass
      time.sleep(1 + attempt)
    else:
      ok = False
    with lock:
      done["ok" if ok else "failed"] += 1
      n = done["ok"] + done["failed"]
      if n % 50 == 0 or n == len(jobs):
        print(f"\r  {n}/{len(jobs)} fetched, {done['failed']} failed, {time.monotonic() - started:.0f} s", end="", flush=True)

  pool = ThreadPoolExecutor(max_workers=max(1, a.workers))
  try:
    list(pool.map(fetch, jobs))
  except KeyboardInterrupt:
    pool.shutdown(wait=False, cancel_futures=True)
    print("\nStopped. Tiles fetched so far are kept; run again to fetch the rest.")
    return 130
  pool.shutdown()
  print()
  if done["failed"]:
    print(f"{done['failed']} tiles failed; run the same command again to retry them.", file=sys.stderr)
    return 1
  print("Done.")
  return 0


if __name__ == "__main__":
  sys.exit(main())
