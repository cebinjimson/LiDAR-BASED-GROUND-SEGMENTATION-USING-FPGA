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

## Preliminary results — sequence 08

Reported by the project team from a local fixed-point run of the command:

    python evaluate_semantickitti.py dataset/sequences --sequence 08 --max-frames 10 --csv results.csv

10 frames; 1,231,628 raw points; 572,520 ROI points; 551,603 evaluated points.

| Method | Precision | Recall | Ground IoU | F1 | Accuracy |
| --- | ---: | ---: | ---: | ---: | ---: |
| Baseline | 0.9265 | 0.9948 | 0.9220 | 0.9594 | 0.9329 |
| Original FESTA rule | 0.9522 | 0.2918 | 0.2876 | 0.4467 | 0.4230 |
| Modified FESTA rule | 0.9629 | 0.9807 | 0.9450 | 0.9717 | 0.9544 |

The modified rule improves ground IoU by 2.30 percentage points over the
baseline, with higher precision and slightly lower recall. The original strict
flat-cell rule misses many ground points. These results cover only the first 10
scans, not the whole sequence, and were reported by the team rather than
independently rerun here. Use additional frames before choosing the final RTL
classifier. The unit tests verify implementation logic, not real-world accuracy.
