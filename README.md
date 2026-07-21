# Bundled FAST-Calib2 components

This directory contains the FAST-Calib2 components required by `calibutils`:

- the multi-scene camera-LiDAR rigid transform solver;
- the in-memory ArUco and LiDAR calibration-board scene extractor.

The sources were copied from the former workspace package at `src/fast_calib2`.
Standalone ROS nodes, bag readers, launch files, sample media, and Livox-specific
dependencies are intentionally excluded because `calibutils` does not use them.

These bundled components retain their original GPL-2.0-only licensing. See
[`LICENSE`](LICENSE). The rest of `calibutils` remains under its existing license.
