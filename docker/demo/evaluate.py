#!/usr/bin/env python3
"""Compare the lateral offset estimated by VT&R3 with the GNSS ground truth.

The paper reports two lateral errors of a repeat with respect to the teach path:
"T&R-estimated" (from localization) and "GPS-measured". Here both are computed
for every localization result, and their difference is the localization error.

The GNSS frames of the FoMo sessions are shifted against each other by up to 2 m
(gnss_frame_check.py measures this with the lidar). The second set of numbers,
"gnss_frames_aligned", has that constant shift removed from the ground truth.

All runs share the storage of the pose graph, they are told apart by their times.

usage: evaluate.py <graph parent folder> <teach session> <repeat session> [out.csv]
       evaluate.py <graph parent folder> <teach session>          (teach only)
"""
import json
import pathlib
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation

NEIGHBOURHOOD = 8.0  # m of path searched around the localization vertex
SKIP_START = 5.0  # m, the first metres while localization converges


def read_bag(folder):
  """Return the messages of a (single topic) VT&R3 storage folder."""
  info = rosbag2_py.Info().read_metadata(str(folder), "sqlite3")
  types = {t.topic_metadata.name: t.topic_metadata.type for t in info.topics_with_message_count}
  reader = rosbag2_py.SequentialReader()
  reader.open(rosbag2_py.StorageOptions(uri=str(folder), storage_id="sqlite3"),
              rosbag2_py.ConverterOptions("cdr", "cdr"))
  messages = []
  while reader.has_next():
    topic, data, _ = reader.read_next()
    messages.append(deserialize_message(data, get_message(types[topic])))
  return messages


def se3(xi):
  """Exponential map of lgmath: xi = [rho, phi], T = exp(xi^)."""
  xi = np.asarray(xi, dtype=float)
  rho, phi = xi[:3], xi[3:]
  angle = np.linalg.norm(phi)
  skew = np.array([[0, -phi[2], phi[1]], [phi[2], 0, -phi[0]], [-phi[1], phi[0], 0]])
  if angle < 1e-9:
    jac = np.eye(3) + 0.5 * skew
  else:
    jac = (np.eye(3) + (1 - np.cos(angle)) / angle**2 * skew + (angle - np.sin(angle)) / angle**3 * skew @ skew)
  out = np.eye(4)
  out[:3, :3] = Rotation.from_rotvec(phi).as_matrix()
  out[:3, 3] = jac @ rho
  return out


def unique_path(points, spacing):
  """Indices of points at least `spacing` apart, in order."""
  keep = [0]
  for i in range(1, len(points)):
    if np.linalg.norm(points[i] - points[keep[-1]]) >= spacing:
      keep.append(i)
  return np.array(keep)


def signed_offset(point, path, arc, centre):
  """Signed distance to a polyline near arc length `centre` (left positive)."""
  first = max(0, np.searchsorted(arc, centre - NEIGHBOURHOOD) - 1)
  last = min(len(path) - 1, np.searchsorted(arc, centre + NEIGHBOURHOOD) + 1)
  start, delta = path[first:last], np.diff(path[first:last + 1], axis=0)
  length = np.linalg.norm(delta, axis=1)
  tangent = delta / length[:, None]
  rel = point - start
  along = np.clip(np.sum(rel * tangent, axis=1), 0, length)
  dist = np.linalg.norm(rel - along[:, None] * tangent, axis=1)
  i = int(np.argmin(dist))
  side = np.sign(tangent[i, 0] * rel[i, 1] - tangent[i, 1] * rel[i, 0])
  return side * dist[i], arc[first + i] + along[i]


def arc_length(path):
  return np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))])


def load_truth(session):
  truth = np.loadtxt(pathlib.Path(session) / "gt.txt")
  return truth[:, 0], truth[:, 1:3]


def count_scans(session):
  return len(list((pathlib.Path(session) / "navtech").glob("*.png")))


def at_times(times, points, query):
  return np.stack([np.interp(query, times, points[:, k]) for k in range(2)], axis=1)


def during(messages, truth_t):
  """Messages of the run whose ground truth has these times."""
  return [m for m in messages if truth_t[0] - 5 <= m.timestamp * 1e-9 <= truth_t[-1] + 5]


def teach_track(graph, truth_t):
  """Odometry of the teach run: times and poses."""
  messages = during(read_bag(graph / "data" / "odometry_result"), truth_t)
  times = np.array([m.timestamp for m in messages]) * 1e-9
  poses = np.array([se3(m.t_world_robot.xi) for m in messages])
  order = np.argsort(times, kind="stable")
  return times[order], poses[order]


def drift(times, xy, truth_t, truth_xy, lengths=(100, 150, 200, 250, 300)):
  """KITTI-style translation drift in 2D (start aligned over the first metres)."""
  ref = at_times(truth_t, truth_xy, times)
  arc = arc_length(ref)
  out = {}
  for length in lengths:
    errors = []
    for i in range(0, len(ref), 4):
      j = np.searchsorted(arc, arc[i] + length)
      if j >= len(ref):
        break
      k = max(np.searchsorted(arc, arc[i] + 0.25 * length), i + 5)
      a, b = ref[i:k] - ref[i], xy[i:k] - xy[i]
      cross = np.sum(b[:, 0] * a[:, 1] - b[:, 1] * a[:, 0])
      angle = np.arctan2(cross, np.sum(a * b))
      rot = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
      errors.append(np.linalg.norm(rot @ (xy[j] - xy[i]) - (ref[j] - ref[i])))
    if errors:
      out[length] = float(100 * np.mean(errors) / length)
  return out


def frame_shift(teach, repeat):
  """GNSS frame of the repeat minus that of the teach, None if not measured."""
  table = json.loads(pathlib.Path(__file__).with_name("gnss_frames.json").read_text())
  names = [pathlib.Path(session).name for session in (teach, repeat)]
  if not all(name in table["shift"] for name in names):
    return None
  return np.array(table["shift"][names[1]]) - np.array(table["shift"][names[0]])


def compare(found, rep_t, rep_xy, track):
  """Lateral offset from the teach path of every localization, twice."""
  poses, times = track["poses"], track["times"]
  truth_t, truth_xy = track["truth_t"], track["truth_xy"]
  est_path, est_t, est_arc = track["est"]
  full, full_arc, ref_arc = track["full"]
  rows = []
  for m in found:
    t, tv = m.timestamp * 1e-9, m.vertex_timestamp * 1e-9
    if not rep_t[0] <= t <= rep_t[-1]:
      continue
    i = int(np.argmin(np.abs(times - tv)))
    in_vertex = np.linalg.inv(se3(m.t_robot_vertex.xi))
    here = poses[i] @ in_vertex
    est, _ = signed_offset(here[:2, 3], est_path, est_arc, np.interp(tv, est_t, est_arc))
    true_xy = at_times(rep_t, rep_xy, [t])[0]
    meas, s = signed_offset(true_xy, full, full_arc, ref_arc[i])
    # GNSS displacement from the vertex, along the local path direction
    before, after = at_times(truth_t, truth_xy, [tv - 0.5, tv + 0.5])
    course = after - before
    speed = np.linalg.norm(course)
    along = np.nan
    if speed > 0.3:
      step = true_xy - at_times(truth_t, truth_xy, [tv])[0]
      along = in_vertex[0, 3] - step @ course / speed
    rows.append((t, s, est, meas, est - meas, along, i))
  return np.array(rows)


def statistics(rows, length):
  # Past the end of the teach path there is no lateral offset, only a distance to its last point.
  use = rows[(rows[:, 1] > SKIP_START) & (rows[:, 1] < length - 1e-3)]
  err = use[:, 4]
  return {
      "path_covered_percent": 100 * (rows[:, 1].max() - rows[:, 1].min()) / length,
      "gnss_measured_rmse": np.sqrt(np.mean(use[:, 3]**2)),
      "gnss_measured_max": np.abs(use[:, 3]).max(),
      "tr_estimated_rmse": np.sqrt(np.mean(use[:, 2]**2)),
      "tr_estimated_max": np.abs(use[:, 2]).max(),
      "lateral_error_rmse": np.sqrt(np.mean(err**2)),
      "lateral_error_max": np.abs(err).max(),
      "lateral_error_mean": np.mean(err),
      "lateral_error_std": np.std(err),
      "longitudinal_error_rmse": np.sqrt(np.nanmean(use[:, 5]**2)),
      "correlation": np.corrcoef(use[:, 2], use[:, 3])[0, 1],
  }


def main():
  if len(sys.argv) not in (3, 4, 5):
    sys.exit(__doc__)
  graph = pathlib.Path(sys.argv[1]) / "graph"
  truth_t, truth_xy = load_truth(sys.argv[2])
  times, poses = teach_track(graph, truth_t)
  odo_xy = poses[:, :2, 3]
  keep = unique_path(odo_xy, 0.05)
  odo_length = arc_length(odo_xy[keep])[-1]
  ref = at_times(truth_t, truth_xy, times)
  gnss_path = ref[unique_path(ref, 0.05)]
  gnss_length = arc_length(gnss_path)[-1]
  scans = count_scans(sys.argv[2])
  result = {
      "teach_scans": scans,
      "teach_odometry": len(times),
      "teach_length_odometry": odo_length,
      "teach_length_gnss": gnss_length,
      "teach_drift_percent": drift(times, odo_xy, truth_t, truth_xy),
  }
  if len(sys.argv) > 3:
    rep_t, rep_xy = load_truth(sys.argv[3])
    found = during(read_bag(graph / "data" / "localization_result"), rep_t)
    full = truth_xy[unique_path(truth_xy, 0.1)]
    full_arc = arc_length(full)
    path_keep = unique_path(odo_xy, 0.1)
    est_path, est_t = odo_xy[path_keep], times[path_keep]
    est_arc = arc_length(est_path)
    # arc length of the GNSS path at the time of every teach sample
    ref_arc = np.interp(times, truth_t,
                        np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(truth_xy, axis=0), axis=1))]))
    ref_arc *= full_arc[-1] / ref_arc[-1]
    track = {
        "poses": poses,
        "times": times,
        "truth_t": truth_t,
        "truth_xy": truth_xy,
        "est": (est_path, est_t, est_arc),
        "full": (full, full_arc, ref_arc)
    }
    rows = compare(found, rep_t, rep_xy, track)
    if len(sys.argv) == 5:
      np.savetxt(sys.argv[4],
                 rows,
                 delimiter=",",
                 comments="",
                 fmt="%.4f",
                 header="time,path_m,estimated,measured,error,longitudinal,index")
    result.update({"repeat_scans": count_scans(sys.argv[3]), "localizations": len(found)})
    result.update(statistics(rows, full_arc[-1]))
    shift = frame_shift(sys.argv[2], sys.argv[3])
    if shift is not None:
      rows = compare(found, rep_t, rep_xy - shift, track)
      result["gnss_frames_aligned"] = {"shift_east_north": shift.tolist(), **statistics(rows, full_arc[-1])}
  print(json.dumps(result, indent=1, default=float))


if __name__ == "__main__":
  main()
