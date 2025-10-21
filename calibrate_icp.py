#!/usr/bin/env python3
"""
Perform ICP calibration between ZED2i and Ouster point clouds
"""

import numpy as np
import open3d as o3d
from pathlib import Path
from scipy.spatial.transform import Rotation


def xyz_rpy_to_matrix(x, y, z, roll, pitch, yaw):
    """Convert xyz + rpy to 4x4 transformation matrix"""
    # Create rotation matrix from roll, pitch, yaw
    r = Rotation.from_euler('xyz', [roll, pitch, yaw])
    rot_matrix = r.as_matrix()
    
    # Create 4x4 transformation matrix
    transform = np.eye(4)
    transform[:3, :3] = rot_matrix
    transform[:3, 3] = [x, y, z]
    
    return transform


def matrix_to_xyz_rpy(matrix):
    """Convert 4x4 transformation matrix to xyz + rpy"""
    x, y, z = matrix[:3, 3]
    r = Rotation.from_matrix(matrix[:3, :3])
    roll, pitch, yaw = r.as_euler('xyz')
    
    return x, y, z, roll, pitch, yaw


def preprocess_point_cloud(pcd, voxel_size, remove_outliers=True, nb_neighbors=20, std_ratio=2.0):
    """
    Preprocess point cloud: downsample and remove outliers
    
    Args:
        pcd: Open3D point cloud
        voxel_size: Voxel size for downsampling
        remove_outliers: Whether to remove statistical outliers
        nb_neighbors: Number of neighbors for outlier removal
        std_ratio: Standard deviation ratio for outlier removal
    
    Returns:
        Preprocessed point cloud
    """
    print(f"  Original points: {len(pcd.points)}")
    
    # Downsample with robust voxel size handling
    # Determine scene scale to pick a reasonable voxel size if needed
    min_bound = pcd.get_min_bound()
    max_bound = pcd.get_max_bound()
    diag = float(np.linalg.norm(max_bound - min_bound))
    if not np.isfinite(diag) or diag == 0.0:
        diag = 1.0

    # If provided voxel_size is invalid or too small for this scene, adapt it
    vs = float(voxel_size) if voxel_size and voxel_size > 0 else max(diag * 0.01, 1e-3)

    # Try progressively larger voxel sizes if Open3D rejects the value
    attempt = 0
    used_uniform_fallback = False
    while True:
        try:
            pcd_down = pcd.voxel_down_sample(vs)
            print(f"  Downsampled with voxel_size={vs:.6f}: {len(pcd_down.points)} points")
            break
        except Exception as e:
            attempt += 1
            if attempt > 5:
                # Fallback: uniform downsampling if voxel downsample keeps failing
                target_points = min(100000, max(10000, len(pcd.points) // 2))
                if target_points <= 0:
                    target_points = 50000
                every_k = max(1, len(pcd.points) // target_points)
                print(f"  Fallback: using uniform_down_sample(every_k_points={every_k})")
                pcd_down = pcd.uniform_down_sample(every_k)
                used_uniform_fallback = True
                break
            vs *= 2.0
            print(f"  Warning: voxel_size too small, increasing to {vs:.6f} and retrying...")
    
    # Remove outliers
    if remove_outliers:
        pcd_clean, ind = pcd_down.remove_statistical_outlier(
            nb_neighbors=nb_neighbors,
            std_ratio=std_ratio
        )
        print(f"  After outlier removal: {len(pcd_clean.points)}")
        pcd_down = pcd_clean
    
    # Estimate normals
    # Choose a reasonable radius for normal estimation
    normal_radius = max((vs * 2.0) if not used_uniform_fallback else (diag * 0.01), 1e-3)
    pcd_down.estimate_normals(
        search_param=o3d.geometry.KDTreeSearchParamHybrid(
            radius=normal_radius,
            max_nn=30
        )
    )
    
    return pcd_down


def perform_icp(source, target, initial_transform, max_iterations=100, 
                max_correspondence_distance=0.5, relative_fitness=1e-6, relative_rmse=1e-6):
    """
    Perform point-to-plane ICP registration
    
    Args:
        source: Source point cloud (to be transformed)
        target: Target point cloud (reference)
        initial_transform: Initial 4x4 transformation matrix
        max_iterations: Maximum ICP iterations
        max_correspondence_distance: Maximum correspondence distance
        relative_fitness: Relative fitness threshold
        relative_rmse: Relative RMSE threshold
    
    Returns:
        ICP result object
    """
    # Ensure correct types (config may load as strings)
    try:
        max_iterations = int(max_iterations)
    except Exception:
        max_iterations = 100
    try:
        max_correspondence_distance = float(max_correspondence_distance)
    except Exception:
        max_correspondence_distance = 0.5
    try:
        relative_fitness = float(relative_fitness)
    except Exception:
        relative_fitness = 1e-6
    try:
        relative_rmse = float(relative_rmse)
    except Exception:
        relative_rmse = 1e-6

    print("\nPerforming ICP alignment...")
    print(f"  Max iterations: {max_iterations}")
    print(f"  Max correspondence distance: {max_correspondence_distance}")
    
    # Point-to-plane ICP
    result = o3d.pipelines.registration.registration_icp(
        source, target, max_correspondence_distance, initial_transform,
        o3d.pipelines.registration.TransformationEstimationPointToPlane(),
        o3d.pipelines.registration.ICPConvergenceCriteria(
            relative_fitness=relative_fitness,
            relative_rmse=relative_rmse,
            max_iteration=max_iterations
        )
    )
    
    print(f"  Fitness: {result.fitness:.6f}")
    print(f"  Inlier RMSE: {result.inlier_rmse:.6f}")
    
    return result


def average_transformations(transformations):
    """
    Average multiple transformation matrices
    
    This uses a simple approach: average translations and average rotations (as quaternions)
    For more robust results, consider using robust statistics
    """
    if len(transformations) == 1:
        return transformations[0]
    
    print(f"\nAveraging {len(transformations)} transformations...")
    
    # Extract translations and rotations
    translations = []
    rotations = []
    
    for T in transformations:
        translations.append(T[:3, 3])
        r = Rotation.from_matrix(T[:3, :3])
        rotations.append(r)
    
    # Average translation
    avg_translation = np.mean(translations, axis=0)
    
    # Average rotation (using quaternion averaging)
    # Convert to quaternions
    quats = np.array([r.as_quat() for r in rotations])
    
    # Simple quaternion averaging (can be improved with weighted or robust methods)
    # Ensure all quaternions are in the same hemisphere
    for i in range(1, len(quats)):
        if np.dot(quats[0], quats[i]) < 0:
            quats[i] = -quats[i]
    
    avg_quat = np.mean(quats, axis=0)
    avg_quat /= np.linalg.norm(avg_quat)  # Normalize
    
    avg_rotation = Rotation.from_quat(avg_quat)
    
    # Construct averaged transformation matrix
    avg_transform = np.eye(4)
    avg_transform[:3, :3] = avg_rotation.as_matrix()
    avg_transform[:3, 3] = avg_translation
    
    return avg_transform


def calibrate(frame_pairs, initial_transform_params, icp_params, preprocessing_params):
    """
    Perform ICP calibration on multiple frame pairs
    
    Args:
        frame_pairs: List of (zed_path, ouster_path, timestamp) tuples
        initial_transform_params: Dict with x, y, z, roll, pitch, yaw
        icp_params: Dict with ICP parameters
        preprocessing_params: Dict with preprocessing parameters
    
    Returns:
        Final transformation matrix (4x4 numpy array)
    """
    # Convert initial transform to matrix
    initial_transform = xyz_rpy_to_matrix(
        initial_transform_params['x'],
        initial_transform_params['y'],
        initial_transform_params['z'],
        initial_transform_params['roll'],
        initial_transform_params['pitch'],
        initial_transform_params['yaw']
    )
    
    print("Initial transformation matrix:")
    print(initial_transform)
    
    transformations = []
    
    for idx, (zed_path, ouster_path, timestamp) in enumerate(frame_pairs):
        print(f"\n{'='*60}")
        print(f"Processing frame pair {idx + 1}/{len(frame_pairs)}")
        print(f"  ZED2i: {Path(zed_path).name}")
        print(f"  Ouster: {Path(ouster_path).name}")
        
        # Load point clouds
        zed_pcd = o3d.io.read_point_cloud(zed_path)
        ouster_pcd = o3d.io.read_point_cloud(ouster_path)
        
        # Preprocess point clouds
        print("\nPreprocessing ZED2i point cloud:")
        zed_processed = preprocess_point_cloud(
            zed_pcd,
            preprocessing_params['voxel_size'],
            preprocessing_params['remove_outliers'],
            preprocessing_params['outlier_nb_neighbors'],
            preprocessing_params['outlier_std_ratio']
        )
        
        print("\nPreprocessing Ouster point cloud:")
        ouster_processed = preprocess_point_cloud(
            ouster_pcd,
            preprocessing_params['voxel_size'],
            preprocessing_params['remove_outliers'],
            preprocessing_params['outlier_nb_neighbors'],
            preprocessing_params['outlier_std_ratio']
        )
        
        # Perform ICP (ZED2i is source, Ouster is target)
        result = perform_icp(
            zed_processed,
            ouster_processed,
            initial_transform,
            icp_params['max_iterations'],
            icp_params['max_correspondence_distance'],
            icp_params['relative_fitness'],
            icp_params['relative_rmse']
        )
        
        transformations.append(result.transformation)
        
        # Print transformation for this pair
        x, y, z, roll, pitch, yaw = matrix_to_xyz_rpy(result.transformation)
        print(f"\nTransformation for frame {idx}:")
        print(f"  Translation: x={x:.6f}, y={y:.6f}, z={z:.6f}")
        print(f"  Rotation (rad): roll={roll:.6f}, pitch={pitch:.6f}, yaw={yaw:.6f}")
        print(f"  Rotation (deg): roll={np.degrees(roll):.2f}, pitch={np.degrees(pitch):.2f}, yaw={np.degrees(yaw):.2f}")
    
    # Average transformations if multiple frames
    final_transform = average_transformations(transformations)
    
    print(f"\n{'='*60}")
    print("FINAL CALIBRATION RESULT")
    print(f"{'='*60}")
    print("\nFinal transformation matrix:")
    print(final_transform)
    
    x, y, z, roll, pitch, yaw = matrix_to_xyz_rpy(final_transform)
    print(f"\nTranslation: x={x:.6f}, y={y:.6f}, z={z:.6f}")
    print(f"Rotation (rad): roll={roll:.6f}, pitch={pitch:.6f}, yaw={yaw:.6f}")
    print(f"Rotation (deg): roll={np.degrees(roll):.2f}, pitch={np.degrees(pitch):.2f}, yaw={np.degrees(yaw):.2f}")
    
    return final_transform


if __name__ == "__main__":
    import yaml
    import sys
    
    if len(sys.argv) > 1:
        config_path = sys.argv[1]
    else:
        config_path = "config.yaml"
    
    with open(config_path, 'r') as f:
        config = yaml.safe_load(f)
    
    # Load extracted frame pairs
    output_dir = Path(config['output_dir'])
    frame_pairs = []
    
    for i in range(config['num_frames']):
        zed_path = output_dir / f"zed2i_frame_{i:03d}.pcd"
        ouster_path = output_dir / f"ouster_frame_{i:03d}.pcd"
        
        if zed_path.exists() and ouster_path.exists():
            frame_pairs.append((str(zed_path), str(ouster_path), 0))
    
    # Perform calibration
    final_transform = calibrate(
        frame_pairs,
        config['initial_transform'],
        config['icp'],
        config['preprocessing']
    )
    
    # Save result
    np.save(output_dir / "final_transformation.npy", final_transform)
    print(f"\nTransformation saved to {output_dir / 'final_transformation.npy'}")

