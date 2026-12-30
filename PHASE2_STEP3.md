# Step 3 — SemanticKITTI evaluation

Download KITTI odometry Velodyne scans and SemanticKITTI semantic labels from
https://semantic-kitti.org/dataset.html. Merge them by sequence under
dataset/sequences/08/velodyne/*.bin and dataset/sequences/08/labels/*.label.
Use labelled sequence 08 initially; other labelled sequences 00–10 work too.

Run from repository root:

    python -m unittest discover -s tests -v
    python evaluate_semantickitti.py dataset/sequences --sequence 08 --max-frames 100 --csv results.csv

Remove --max-frames to evaluate every scan. Default precision is fixed;
use --precision float for a separate floating-point experiment.

Ground is defined for this project as road (40), parking (44), sidewalk (48),
other-ground (49), lane-marking (60), and terrain (72). Unlabelled (0),
outlier (1), other-structure (52), and other-object (99) are excluded,
following the ignored classes in the official semantic learning map.
This is a project-specific binary evaluation, not the official multiclass benchmark.
The lower 16 bits of labels are semantic IDs; the upper bits are instance IDs.
The same ROI and original point indices are used for all three classifiers.

Precision, recall, IoU, F1 and accuracy are computed from ground-positive
confusion counts summed across frames. Undefined ratios are NaN.
CSV includes per-frame and aggregate results. Report ROI coverage separately.
Do not tune thresholds on the same held-out scans used for final reporting.

No real dataset metrics have been measured yet. The committed tests use
synthetic labelled points and validate evaluation logic only.
