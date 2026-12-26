#!/usr/bin/env python3
"""Download the radar, gyro, calibration and ground truth of FoMo sessions.

The FoMo dataset (CC BY 4.0, https://fomo.norlab.ulaval.ca) is a public bucket,
no account is needed. Finished files are skipped, so the script can be rerun.

usage: fetch_fomo.py <data folder> <deployment/session> [...]
"""
import concurrent.futures
import pathlib
import re
import sys
import time
import urllib.parse
import urllib.request

HOST = "https://fomo-dataset.s3.amazonaws.com/"
SMALL_FILES = (
    "gt.txt",
    "vectornav.csv",
    "calib/transforms.json",
    "calib/imu.json",
)


def list_files(prefix):
  """Return [(key, size)] of every object below the prefix."""
  files, token = [], None
  while True:
    query = {"list-type": 2, "prefix": prefix}
    if token:
      query["continuation-token"] = token
    url = HOST + "?" + urllib.parse.urlencode(query)
    with urllib.request.urlopen(url, timeout=60) as reply:  # nosec B310
      text = reply.read().decode()
    pairs = re.findall(r"<Key>([^<]+)</Key>.*?<Size>(\d+)</Size>", text)
    files += [(key, int(size)) for key, size in pairs]
    more = re.search(r"<NextContinuationToken>([^<]+)<", text)
    if not more:
      return files
    token = more.group(1)


def fetch(job):
  """Download one object unless it is already complete."""
  key, size, target = job
  if target.exists() and target.stat().st_size == size:
    return
  target.parent.mkdir(parents=True, exist_ok=True)
  for attempt in range(6):
    try:
      with urllib.request.urlopen(HOST + key, timeout=60) as reply:  # nosec B310
        data = reply.read()
      if len(data) == size:
        target.write_bytes(data)
        return
    except OSError as error:
      print(f"retry {key}: {error}", flush=True)
    time.sleep(2 * (attempt + 1))
  raise RuntimeError(f"could not download {key}")


def main():
  if len(sys.argv) < 3:
    sys.exit(__doc__)
  root = pathlib.Path(sys.argv[1])
  for session in sys.argv[2:]:
    prefix = f"data/{session}/"
    keys = list_files(prefix + "navtech/")
    for name in SMALL_FILES:
      keys += list_files(prefix + name)
    jobs = [(k, s, root / k[len("data/"):]) for k, s in keys]
    print(f"{session}: {len(jobs)} files, {sum(j[1] for j in jobs) / 1e6:.0f} MB", flush=True)
    with concurrent.futures.ThreadPoolExecutor(8) as pool:
      list(pool.map(fetch, jobs))


if __name__ == "__main__":
  main()
