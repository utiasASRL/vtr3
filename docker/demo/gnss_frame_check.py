#!/usr/bin/env python3
"""Measure the shift between the GNSS frames of two FoMo sessions with the lidar.

At eight places of the loop the nearest scan of each session is registered with the
scan of the teach session (point-to-plane ICP). The ground truth is the position of
the same lidar, so its difference must equal the ICP translation; what is left is a
shift of the ground truth. No radar data and nothing of VT&R3 is used.

usage: gnss_frame_check.py <data folder> <teach session> <repeat session> [...]
"""
import pathlib
import sys

import numpy as np
from scipy.spatial import cKDTree

from fetch_fomo import fetch, list_files

POINT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("i", "<f4"), ("ring", "<u2"), ("t", "<u8")])
PLACES = np.linspace(0.08, 0.92, 8)


class Session:

  def __init__(self, root, name):
    self.root, self.name = pathlib.Path(root), name
    self.truth = np.loadtxt(self.root / name / "gt.txt")[:, :3]
    files = list_files(f"data/{name}/robosense/")
    self.scans = {int(pathlib.Path(key).stem): (key, size) for key, size in files if key.endswith(".bin")}

  def pose(self, t):
    """Position, course and speed."""

    def at(when):
      return np.array([np.interp(when, self.truth[:, 0], self.truth[:, k]) for k in (1, 2)])

    step = at(t + 0.7) - at(t - 0.7)
    return at(t), np.arctan2(step[1], step[0])

  def scan_near(self, t):
    """Points (robot axes, thinned to 0.25 m) of the scan nearest to time t."""
    stamp = min(self.scans, key=lambda s: abs(s * 1e-6 - t))
    key, size = self.scans[stamp]
    target = self.root / key[len("data/"):]
    fetch((key, size, target))
    raw = np.fromfile(target, POINT)
    points = np.stack([raw["x"], raw["y"], raw["z"]], 1).astype(float)
    points = points[np.isfinite(points).all(axis=1)]
    reach = np.linalg.norm(points, axis=1)
    points = points[(reach > 3) & (reach < 60)]
    _, first = np.unique(np.floor(points / 0.25).astype(int), axis=0, return_index=True)
    # the lidar is mounted turned by 180 deg about z (calib/transforms.json)
    return points[first] * [-1, -1, 1], stamp * 1e-6


def normals(points):
  _, index = cKDTree(points).query(points, 12)
  near = points[index] - points[index].mean(1, keepdims=True)
  values, vectors = np.linalg.eigh(np.einsum("nki,nkj->nij", near, near))
  return vectors[:, :, 0], values[:, 0] / values.sum(1)


def rotation(vector):
  angle = np.linalg.norm(vector)
  x, y, z = vector / max(angle, 1e-12)
  skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
  return np.eye(3) + np.sin(angle) * skew + (1 - np.cos(angle)) * skew @ skew


def register(source, target, yaw, start):
  """Translation of the source in the frame of the target, median residual."""
  normal, flatness = normals(target)
  tree = cKDTree(target)
  rot, trans = rotation(np.array([0, 0, yaw])), np.array([*start, 0.0])
  for step in range(60):
    moved = source @ rot.T + trans
    dist, index = tree.query(moved)
    good = (dist < max(3 * 0.9**step, 0.4)) & (flatness[index] < 0.05)
    moved, plane = moved[good], normal[index[good]]
    error = np.sum((moved - target[index[good]]) * plane, axis=1)
    weight = 1 / (1 + (error / 0.1)**2)
    jac = np.hstack([np.cross(moved, plane), plane])
    delta = -np.linalg.solve(jac.T @ (jac * weight[:, None]), jac.T @ (weight * error))
    turn = rotation(delta[:3])
    rot, trans = turn @ rot, turn @ trans + delta[3:]
  return trans, np.median(np.abs(error))


def main():
  if len(sys.argv) < 4:
    sys.exit(__doc__)
  teach = Session(sys.argv[1], sys.argv[2])
  track = teach.truth[:, 1:3]
  arc = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(track, axis=0), axis=1))])
  for name in sys.argv[3:]:
    repeat, shifts = Session(sys.argv[1], name), []
    for place in PLACES:
      target, t = teach.scan_near(teach.truth[np.searchsorted(arc, place * arc[-1]), 0])
      origin, yaw = teach.pose(t)
      nearest = np.argmin(np.linalg.norm(repeat.truth[:, 1:3] - origin, axis=1))
      source, t = repeat.scan_near(repeat.truth[nearest, 0])
      position, course = repeat.pose(t)
      axes = rotation(np.array([0, 0, yaw]))[:2, :2]
      moved, residual = register(source, target, course - yaw, axes.T @ (position - origin))
      shifts.append(position - origin - axes @ moved[:2])
      print(f"{name} at {100 * place:.0f} %: shift {shifts[-1].round(3)} m, "
            f"residual {residual:.3f} m", flush=True)
    print(
        f"{name}: median shift east, north {np.median(shifts, axis=0).round(3)} m, "
        f"std {np.std(shifts, axis=0).round(3)}",
        flush=True)


if __name__ == "__main__":
  main()
