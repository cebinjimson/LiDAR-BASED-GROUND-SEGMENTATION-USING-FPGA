# FPGA-based LiDAR ground segmentation

An ECE project implementing a grid-based ground/non-ground classifier for
automotive LiDAR. The current Verilog implements the baseline rule; the Python
model compares the baseline with three FESTA-inspired variants before hardware changes.

## Algorithm and RTL

The host selects points in the region x = [0, 50), y = [-25, 25), z = [-3, 2) m,
then quantizes XYZ to signed 16-bit Q12.4 (6.25 cm resolution). The grid has
100 × 100 cells of size 0.5 m.

```text
KITTI XYZI scan → ROI / quantization (Python) → 64-bit point stream
                                                ↓
                                         lidar_axi_parser
                                                ↓
                                           grid_indexer
                                                ↓
                                          cell_height_ram
                                                ↓
                                         ground_classifier
                                                ↓
                                      32-bit label + cell indices
```

Pass 1 stores the minimum height per cell. Pass 2 replays the same frame and
classifies points within 3 fixed-point units (0.1875 m) of that minimum as ground.
The Python model also calculates maximum heights and compares the original and
modified FESTA rules, with an optional neighbour filter in Python.

## Run the Python model

Python 3.10+ and NumPy are required. From the repository root:

```sh
python -m pip install numpy
python -m unittest discover -s tests -v
python festa_model.py input_stimulus.hex
```

For a KITTI scan, replace the hex filename with the path to the .bin file.
For labelled scans, see [SemanticKITTI evaluation and preliminary results](PHASE2_STEP3.md).
See [the Phase 2 algorithm](PHASE2_STEP2.md) for threshold definitions and the paper reference.

Optional 3D visualization (green = ground, red = non-ground):

```sh
python -m pip install open3d
python cloudpointsinfreespace.py dataset/sequences/08/velodyne/000000.bin --method modified
```

Optional camera overlay requires OpenCV and matching KITTI raw camera images
and calibration files (not included with SemanticKITTI labels). Run
`python cloudpointsoverlayingonimage.py --help` for arguments.

## Step 4 — Experimental neighbour check

Run all four classifiers on the same labelled scans. Choose a new CSV filename
for each run.

```sh
python evaluate_semantickitti.py dataset/sequences --sequence 08 --max-frames 10 --csv results_step4.csv
```

The `neighbour` variant starts with `modified`. A cell loses its ground labels
if at least two occupied cells immediately left, right, ahead or behind have
minima more than 0.25 m lower (strictly more than four Q12.4 units).
Diagonals, empty cells and areas beyond the grid do not vote. This uses the
original minima for every cell, so rejections cannot propagate.

This project-specific test can remove false positives on elevated objects,
but may also suppress real ground on curbs or slopes. Compare ground IoU and
recall with `modified` on the same frames and validate on additional scans
before selecting the FPGA rule. No neighbour-based RTL changes have been made.

## Simulate the baseline RTL

With Icarus Verilog installed, from the repository root:

```sh
iverilog -g2012 -s tb_ground_seg -o ground_seg_sim.vvp tb_ground_seg.v ground_seg_top.v lidar_axi_parser.v grid_indexer.v cell_height_ram.v ground_classifier.v
vvp ground_seg_sim.vvp
```

The committed input and expected-output hex files form a 56,658-point baseline
regression fixture. To export a different scan separately:

```sh
python export_vectors.py dataset/sequences/08/velodyne/000000.bin --output-dir vectors
```

The exporter defaults to baseline labels because the RTL still implements the
baseline. To simulate a different fixture, also configure the testbench point
count and vector paths.

## Current status

- Baseline RTL and reference vectors are available for simulation.
- Modified FESTA rule evaluated on 10 labelled sequence 08 scans, with ground
  IoU of 94.50% versus 92.20% for the baseline. Preliminary, not a full benchmark.
- Neighbour evaluation on labelled data, RTL migration, stream handshake fixes and board deployment
  are pending. The design requires two passes and does not yet support output
  backpressure correctly.
- FPGA timing, resource use, power and end-to-end throughput have not been
  established by synthesis or board measurements.
