from pathlib import Path
import numpy as np

# 1. Load Raw LiDAR Scan
file_path = Path(r"C:\Users\cebin\Downloads\2011_09_26_drive_0005_sync\2011_09_26\2011_09_26_drive_0005_sync\velodyne_points\data\0000000011.bin")
raw_points = np.fromfile(str(file_path), dtype=np.float32).reshape(-1, 4)

# 2. ROI Filter (Matches hardware boundary checks)
x_min, x_max = 0.0, 50.0
y_min, y_max = -25.0, 25.0
z_min_bound, z_max_bound = -3.0, 2.0

roi_mask = (
    (raw_points[:, 0] >= x_min) & (raw_points[:, 0] < x_max) &
    (raw_points[:, 1] >= y_min) & (raw_points[:, 1] < y_max) &
    (raw_points[:, 2] >= z_min_bound) & (raw_points[:, 2] < z_max_bound)
)
pts_roi = raw_points[roi_mask]

# 3. Quantize to 16-bit Signed Q12.4
SCALE = 16
x_fx = np.int16(np.round(pts_roi[:, 0] * SCALE))
y_fx = np.int16(np.round(pts_roi[:, 1] * SCALE))
z_fx = np.int16(np.round(pts_roi[:, 2] * SCALE))
i_fx = np.uint16(np.clip(np.round(pts_roi[:, 3] * 65535), 0, 65535))

# 4. Grid Indexing & Minimum Z Calculation
gx = np.clip(((x_fx - 0) >> 3).astype(np.int32), 0, 99).astype(np.uint8)
gy = np.clip(((y_fx - (-25 * SCALE)) >> 3).astype(np.int32), 0, 99).astype(np.uint8)

z_grid_fx = np.full((100, 100), 32767, dtype=np.int16)
for i in range(len(pts_roi)):
    if z_fx[i] < z_grid_fx[gx[i], gy[i]]:
        z_grid_fx[gx[i], gy[i]] = z_fx[i]

# 5. Ground Classification (1 = Ground, 0 = Obstacle)
T_GROUND_FX = np.int16(np.round(0.20 * SCALE))
ground_flag = ((z_fx - z_grid_fx[gx, gy]) <= T_GROUND_FX).astype(np.uint8)

# 6. Export 64-bit Input Stimulus (X[16] | Y[16] | Z[16] | Intensity[16])
with open("input_stimulus.hex", "w") as f_in:
    for i in range(len(pts_roi)):
        x_u16 = np.uint16(x_fx[i])
        y_u16 = np.uint16(y_fx[i])
        z_u16 = np.uint16(z_fx[i])
        i_u16 = i_fx[i]
        f_in.write(f"{x_u16:04X}{y_u16:04X}{z_u16:04X}{i_u16:04X}\n")

# 7. Export 32-bit Golden Output (GroundFlag[1] | gx[7] | gy[7] | Reserved[16] | Valid[1])
with open("expected_output.hex", "w") as f_out:
    for i in range(len(pts_roi)):
        word = (int(ground_flag[i]) << 31) | (int(gx[i]) << 24) | (int(gy[i]) << 17) | 1
        f_out.write(f"{word:08X}\n")

print(f"Exported {len(pts_roi)} points to:")
print("  1. input_stimulus.hex  (64-bit AXI-Stream input words)")
print("  2. expected_output.hex (32-bit golden verification words)")