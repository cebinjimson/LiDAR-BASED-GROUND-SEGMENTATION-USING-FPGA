# Phase 2 — Step 2: FESTA-inspired Python reference model

The exporter and visualizers now use this shared model. The Verilog and
committed test vectors remain unchanged; the exporter still uses baseline
labels for the current RTL.

## Run

With Python 3.10+ and NumPy installed, from the repository root:

```sh
python -m pip install numpy
python -m unittest discover -s tests -v
python festa_model.py input_stimulus.hex
python festa_model.py path/to/000000.bin --output phase2_step2.npz
python festa_model.py path/to/000000.bin --precision float
```

The first segmentation command works with the already committed Q12.4 input
vectors; the second uses a raw KITTI or SemanticKITTI scan. The optional NPZ
stores source indices (for alignment with future ground-truth labels), original
ROI points, per-cell statistics, the three predicted masks and the parameters.
It refuses to overwrite an existing file. Hex inputs are already quantized and
filtered; their saved indices refer to the hex stream, not the raw scan.

## What changed

All three rules are evaluated on the same 100 x 100 grid with 0.5 m cells
and the original raw ROI: x in [0, 50), y in [-25, 25), z in [-3, 2) metres.
The existing fixed-point grid rounding and edge clipping are retained. Points
stay in input order. Each occupied cell stores a minimum and maximum elevation
as well as an occupancy count. Unoccupied cells are never classified.

1. **Baseline:** mark points within 0.20 m of the cell minimum (inclusive).
   Q12.4 conversion rounds this threshold to 3 units = 0.1875 m, matching
   the original exporter.
2. **Paper rule:** Algorithm 2, p. 38008 and Table II, p. 38009 of Carvalho et al.,
   “FESTA: FPGA-Enabled Ground Segmentation Technique for Automotive LiDAR,”
   IEEE Sensors Journal, 2024, DOI 10.1109/JSEN.2024.3470591.
   Require cell minimum < -1.0 m. For range >= 0.5 m, require point height
   minus minimum < 0.15 m. Otherwise require offset < range / 5.
3. **Modified rule:** same as paper rule, but use offset < 0.15 m in the
   low-range branch. This is our experimental modification, not the authors'
   rule. It can also keep low obstacles within the tolerance, so performance
   must be evaluated on labelled scans before selecting it for RTL.

The original paper's strict comparisons are preserved; in fixed mode the
coordinates have a 1/16 m step and comparisons use thresholds scaled into
those units. A 0.15 m strict height threshold permits offsets of 0, 1 or 2
integer units (0.125 m maximum). The low-range division uses multiplication
by the integer fraction before comparison rather than rounding it. These
reference rules are not claims of bit-accurate compatibility with future RTL;
threshold encoding, comparison widths and overflow must be specified there.

Only geometry is classified, not drivable-area safety. Ground point counts
and classifier agreement are descriptive results, not precision, recall or IoU.
Step 3 must use labelled scans and evaluate on identical ROI points and ground
class definitions. No neighbour checking, Verilog updates or board synthesis
are included in Step 2.

## Suggested guide discussion

Original FESTA uses an elevation eligibility gate and a min/max height range.
The paper's strict low-range rule can reject every point in a zero-range cell.
We propose a fixed 0.15 m flat-cell tolerance to prevent this, while keeping
the elevation gate and tall-cell rule. See [Step 3](PHASE2_STEP3.md) for the preliminary labelled evaluation.
With equal tall and flat tolerances the modified rule reduces to the elevation
gate and a single point-to-minimum comparison; the maximum is still calculated
for comparison with the original paper rule.
