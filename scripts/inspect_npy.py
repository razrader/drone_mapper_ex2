import numpy as np

files = [
    "data_maps/single_voxel_x2_y4_z2.npy",
    "data_maps/single_voxel_x4_y4_z4.npy",
    "data_maps/five_voxels_y4_pattern.npy",
    "data_maps/two_full_x_planes_plus_upper_pattern.npy",
]

for f in files:
    arr = np.load(f)
    print(f"{f}: shape={arr.shape}, dtype={arr.dtype}")
    occupied = np.argwhere(arr != 0)
    for pos in occupied:
        print(f"  [{pos[0]},{pos[1]},{pos[2]}] = {arr[pos[0], pos[1], pos[2]]}")
    print()
