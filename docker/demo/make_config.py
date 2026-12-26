#!/usr/bin/env python3
"""Prepare the configurations of the demo from the files of the authors.

fomo_radar.yaml   settings of radar T&R for the FoMo dataset (fomo_rtr_wrapper)
repository.yaml   config/navtech_warthog_default.yaml of the repository, with the
                  constants of the radar used in FoMo (range bin, encoder, offset)

Two repairs, no value is changed:
* "modified_cacfar" is indented by one space too many in the FoMo file, which is
  not valid YAML;
* traj_qc_diag has 6 elements (SE(3): x y z rx ry rz) in both files, but since the
  radar odometry works in SE(2) the node stops with "Qc diagonal malformed. Must be
  3 elements!". The entries of x, y and yaw are kept, which gives the same
  [1.0, 0.001, 0.001] as the radar settings of the authors for the Boreas dataset
  (boreas_vtr_wrapper/runtime/config/radar_config.yaml).

usage: make_config.py <cir_warthog_default.yaml> <VT&R3 source folder> <output folder>
"""
import pathlib
import re
import sys

import yaml

KEY = "ros__parameters"
SENSOR = ("radar_resolution", "encoder_bin_size", "range_offset")


def load(path):
  text = pathlib.Path(path).read_text()
  text = re.sub(r"(?m)^ {9}modified_cacfar:", " " * 8 + "modified_cacfar:", text)
  return yaml.safe_load(text)["/**"][KEY]


def save(path, params):
  path.write_text(yaml.safe_dump({"/**": {KEY: params}}))


def main():
  source, folder = pathlib.Path(sys.argv[2]), pathlib.Path(sys.argv[3])
  radar = load(sys.argv[1])
  default = load(source / "config" / "navtech_warthog_default.yaml")
  module = source / "main/src/vtr_radar/src/modules/odometry/odometry_icp_module.cpp"
  if "Must be 3 elements" in module.read_text():
    for params in (radar, default):
      noise = params["odometry"]["icp"]["traj_qc_diag"]
      params["odometry"]["icp"]["traj_qc_diag"] = [noise[0], noise[1], noise[5]]

  constants = {**radar["preprocessing"]["conversion"], **radar["preprocessing"]["extraction"]}
  for stage in default["preprocessing"].values():
    for name in SENSOR:
      if name in stage:
        stage[name] = constants[name]

  save(folder / "fomo_radar.yaml", radar)
  save(folder / "repository.yaml", default)


if __name__ == "__main__":
  main()
