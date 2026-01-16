import os
import open3d as o3d
import numpy as np
from numpy.linalg import inv

BASE_DIR = "/storage/group/srl/slamAndMapping/Autoassess/results/E300L122060007_01584_391_1flight/ground-truth/"
INPUT_DIR = BASE_DIR
OUTPUT_DIR = BASE_DIR

def perturb_point_cloud(
    pcd,
    max_rot_deg=5.0,
    max_trans=0.1
):
    """
    pcd: open3d.geometry.PointCloud
    max_rot_deg: max rotation in degrees (applied independently to roll/pitch/yaw)
    max_trans: max translation in meters (applied independently to x/y/z)
    """

    # Random rotation (degrees → radians)
    roll, pitch, yaw = np.deg2rad(
        np.random.uniform(-max_rot_deg, max_rot_deg, size=3)
    )

    # Rotation matrices
    Rx = np.array([
        [1, 0, 0],
        [0, np.cos(roll), -np.sin(roll)],
        [0, np.sin(roll),  np.cos(roll)]
    ])

    Ry = np.array([
        [ np.cos(pitch), 0, np.sin(pitch)],
        [0, 1, 0],
        [-np.sin(pitch), 0, np.cos(pitch)]
    ])

    Rz = np.array([
        [np.cos(yaw), -np.sin(yaw), 0],
        [np.sin(yaw),  np.cos(yaw), 0],
        [0, 0, 1]
    ])

    R = Rz @ Ry @ Rx

    # Random translation
    t = np.random.uniform(-max_trans, max_trans, size=3)

    # Homogeneous transform
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t

    # Apply transform
    pcd.transform(T)

    print(inv(T))

    return pcd

os.makedirs(OUTPUT_DIR, exist_ok=True)

def convert_ply_to_pcd():
    ply_files = [f for f in os.listdir(INPUT_DIR) if f.lower().endswith(".ply")]

    if not ply_files:
        print("No PLY files found.")
        return

    for ply_file in ply_files:
        ply_path = os.path.join(INPUT_DIR, ply_file)
        pcd_path = os.path.join(
            OUTPUT_DIR,
            os.path.splitext(ply_file)[0] + ".pcd"
        )

        print(f"Converting: {ply_file}")

        # Read PLY
        pcd = o3d.io.read_point_cloud(ply_path)

        pcd = perturb_point_cloud(pcd, max_rot_deg=90.0, max_trans=3)

        if pcd.is_empty():
            print(f"  Skipped (empty point cloud): {ply_file}")
            continue

        # Write PCD
        o3d.io.write_point_cloud(pcd_path, pcd, write_ascii=True)
        pcd = o3d.io.read_point_cloud(pcd_path)
        o3d.visualization.draw_geometries([pcd])

    print("Conversion complete.")


if __name__ == "__main__":
    convert_ply_to_pcd()
