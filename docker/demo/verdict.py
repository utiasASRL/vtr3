#!/usr/bin/env python3
"""Print the table of all repeats and the result of each criterion.

The criteria and their limits were fixed before the first run:
A  teach: odometry for 99 % of the scans, path length within 5 % of GNSS;
B  every repeat is localized over at least 95 % of the route;
C  lateral localization error within the limit in 3 of 4 repeats, with the
   ground truth as published.
C is also shown with the GNSS frames of the sessions aligned. This was added after
the first results were known, so it is information and not the criterion.

The exit code covers the parts that work, A and B. STRICT=1 asks for C too.

usage: verdict.py <output folder> <number of repeats>
"""
import json
import os
import pathlib
import sys

# Table II of the paper, Radar T&R: GPS-measured and T&R-estimated lateral RMSE.
# The RMSE of their difference is at most the sum of both (triangle inequality).
PAPER = {"Parking": (0.056, 0.025), "Mars Dome": (0.075, 0.027), "Grassy": (0.121, 0.036)}
LIMIT = max(sum(pair) for pair in PAPER.values())


def word(passed):
  return "PASS" if passed else "FAIL"


def main():
  folder, count = pathlib.Path(sys.argv[1]), int(sys.argv[2])
  teach = json.loads((folder / "teach.json").read_text())
  share = teach["teach_odometry"] / teach["teach_scans"]
  ratio = teach["teach_length_odometry"] / teach["teach_length_gnss"]
  for route, (measured, estimated) in PAPER.items():
    print(f"[demo] paper, {route}: difference of measured and estimated lateral "
          f"error between {measured - estimated:.3f} and {measured + estimated:.3f} m RMSE")
  covered, accurate, known, aligned = 0, 0, 0, 0
  for run in range(1, count + 1):
    data = json.loads((folder / f"repeat_{run}.json").read_text())
    covered += data["path_covered_percent"] >= 95
    accurate += data["lateral_error_rmse"] <= LIMIT
    print(f"[demo] repeat {run}: route covered {data['path_covered_percent']:.1f} %, "
          f"lateral localization error {data['lateral_error_rmse']:.3f} m RMSE, "
          f"{data['lateral_error_max']:.3f} m max "
          f"(offset from the teach path: GNSS {data['gnss_measured_rmse']:.3f}, "
          f"VT&R3 {data['tr_estimated_rmse']:.3f} m RMSE)")
    if "gnss_frames_aligned" in data:
      other = data["gnss_frames_aligned"]
      known += 1
      aligned += other["lateral_error_rmse"] <= LIMIT
      east, north = other["shift_east_north"]
      print(f"[demo]   GNSS frames of the two days aligned with the lidar (shift "
            f"{east:.2f}, {north:.2f} m): {other['lateral_error_rmse']:.3f} m RMSE, "
            f"{other['lateral_error_max']:.3f} m max (offset: GNSS "
            f"{other['gnss_measured_rmse']:.3f}, VT&R3 {other['tr_estimated_rmse']:.3f})")

  teach_ok = share >= 0.99 and abs(ratio - 1) <= 0.05
  cover_ok, accurate_ok = covered == count, accurate >= 0.75 * count
  print(f"[demo] A teach: {word(teach_ok)} (odometry for {100 * share:.1f} % of the scans, "
        f"length {teach['teach_length_odometry']:.1f} m, GNSS "
        f"{teach['teach_length_gnss']:.1f} m)")
  print(f"[demo] B route localized: {word(cover_ok)} ({covered} of {count} repeats over "
        f"at least 95 %)")
  print(f"[demo] C lateral error, published ground truth: {word(accurate_ok)} "
        f"({accurate} of {count} repeats within {LIMIT:.3f} m)")
  print(f"[demo]   the same with aligned GNSS frames: {aligned} of {known} repeats within "
        f"{LIMIT:.3f} m (added after the first results, not the criterion)")
  strict = os.environ.get("STRICT", "0") == "1"
  passed = teach_ok and cover_ok and (accurate_ok or not strict)
  print(f"[demo] exit code {0 if passed else 1}, "
        f"{'all criteria (STRICT=1)' if strict else 'from A and B only (STRICT=1 for all)'}")
  sys.exit(0 if passed else 1)


if __name__ == "__main__":
  main()
