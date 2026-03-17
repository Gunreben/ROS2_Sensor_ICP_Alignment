#!/usr/bin/env python3
"""
Perform ICP calibration between ZED2i and Ouster point clouds
"""

import numpy as np
import open3d as o3d
from copy import deepcopy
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
    if len(pcd.points) == 0:
        raise ValueError("Point cloud is empty")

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


def build_registration_stages(icp_params, preprocessing_params):
    """Build coarse-to-fine registration stages from configuration."""
    configured_stages = icp_params.get('stages') or []
    method = str(icp_params.get('method', 'generalized')).strip().lower()
    relative_fitness = float(icp_params.get('relative_fitness', 1e-6))
    relative_rmse = float(icp_params.get('relative_rmse', 1e-6))

    if configured_stages:
        stages = []
        for stage in configured_stages:
            stages.append({
                'method': str(stage.get('method', method)).strip().lower(),
                'voxel_size': float(stage.get('voxel_size', preprocessing_params.get('voxel_size', 0.2))),
                'max_iterations': int(stage.get('max_iterations', icp_params.get('max_iterations', 100))),
                'max_correspondence_distance': float(
                    stage.get('max_correspondence_distance', icp_params.get('max_correspondence_distance', 0.5))
                ),
                'relative_fitness': float(stage.get('relative_fitness', relative_fitness)),
                'relative_rmse': float(stage.get('relative_rmse', relative_rmse)),
            })
        return stages

    return [{
        'method': method,
        'voxel_size': float(preprocessing_params.get('voxel_size', 0.2)),
        'max_iterations': int(icp_params.get('max_iterations', 100)),
        'max_correspondence_distance': float(icp_params.get('max_correspondence_distance', 0.5)),
        'relative_fitness': relative_fitness,
        'relative_rmse': relative_rmse,
    }]


def crop_to_overlap(source, target, initial_transform, padding=0.5, min_crop_points=500):
    """
    Transform source into target frame with the initial estimate, then crop both clouds
    to their shared axis-aligned bounding box intersection.
    """
    source_in_target = deepcopy(source)
    source_in_target.transform(initial_transform)

    source_bbox = source_in_target.get_axis_aligned_bounding_box()
    target_bbox = target.get_axis_aligned_bounding_box()

    min_bound = np.maximum(source_bbox.get_min_bound(), target_bbox.get_min_bound())
    max_bound = np.minimum(source_bbox.get_max_bound(), target_bbox.get_max_bound())

    if np.any(min_bound >= max_bound):
        print("  Overlap crop skipped: initial transform produced no bounding-box intersection")
        return source_in_target, target

    padding = max(0.0, float(padding))
    min_bound -= padding
    max_bound += padding
    bbox = o3d.geometry.AxisAlignedBoundingBox(min_bound=min_bound, max_bound=max_bound)

    cropped_source = source_in_target.crop(bbox)
    cropped_target = target.crop(bbox)

    if len(cropped_source.points) < min_crop_points or len(cropped_target.points) < min_crop_points:
        print("  Overlap crop skipped: too few points remained after cropping")
        return source_in_target, target

    print("  Applied overlap crop in target frame")
    print(f"    Source points after crop: {len(cropped_source.points)}")
    print(f"    Target points after crop: {len(cropped_target.points)}")

    return cropped_source, cropped_target


def perform_registration(source, target, initial_transform, method="generalized",
                         max_iterations=100, max_correspondence_distance=0.5,
                         relative_fitness=1e-6, relative_rmse=1e-6):
    """
    Perform registration using the requested ICP variant.
    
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

    method = str(method).strip().lower()

    print("\nPerforming registration...")
    print(f"  Method: {method}")
    print(f"  Max iterations: {max_iterations}")
    print(f"  Max correspondence distance: {max_correspondence_distance}")

    criteria = o3d.pipelines.registration.ICPConvergenceCriteria(
        relative_fitness=relative_fitness,
        relative_rmse=relative_rmse,
        max_iteration=max_iterations
    )

    if method == "generalized":
        try:
            result = o3d.pipelines.registration.registration_generalized_icp(
                source,
                target,
                max_correspondence_distance,
                initial_transform,
                o3d.pipelines.registration.TransformationEstimationForGeneralizedICP(),
                criteria,
            )
        except AttributeError:
            print("  Generalized ICP is unavailable in this Open3D build, falling back to point-to-plane")
            result = o3d.pipelines.registration.registration_icp(
                source,
                target,
                max_correspondence_distance,
                initial_transform,
                o3d.pipelines.registration.TransformationEstimationPointToPlane(),
                criteria,
            )
    else:
        result = o3d.pipelines.registration.registration_icp(
            source,
            target,
            max_correspondence_distance,
            initial_transform,
            o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            criteria,
        )
    
    print(f"  Fitness: {result.fitness:.6f}")
    print(f"  Inlier RMSE: {result.inlier_rmse:.6f}")
    
    return result


def filter_registration_results(results, icp_params):
    """Keep only the strongest frame registrations before averaging."""
    if len(results) <= 1:
        return results

    min_fitness = float(icp_params.get('min_fitness', 0.25))
    max_inlier_rmse = float(icp_params.get('max_inlier_rmse', 0.25))
    min_keep_ratio = float(icp_params.get('min_keep_ratio', 0.6))
    min_keep_count = max(1, int(np.ceil(len(results) * min_keep_ratio)))

    fitnesses = np.array([result['fitness'] for result in results], dtype=float)
    rmses = np.array([result['inlier_rmse'] for result in results], dtype=float)

    adaptive_min_fitness = max(min_fitness, float(np.median(fitnesses) * 0.8))
    median_rmse = float(np.median(rmses))
    adaptive_max_rmse = max_inlier_rmse
    if np.isfinite(median_rmse) and median_rmse > 0:
        adaptive_max_rmse = min(max_inlier_rmse, median_rmse * 1.5)

    selected = [
        result for result in results
        if result['fitness'] >= adaptive_min_fitness and result['inlier_rmse'] <= adaptive_max_rmse
    ]

    print("\nFiltering frame registrations before averaging...")
    print(f"  Adaptive min fitness: {adaptive_min_fitness:.6f}")
    print(f"  Adaptive max RMSE: {adaptive_max_rmse:.6f}")
    print(f"  Frames passing filters: {len(selected)}/{len(results)}")

    if len(selected) < min_keep_count:
        print("  Too few frames passed filters, keeping the best-scoring results instead")
        ranked = sorted(
            results,
            key=lambda result: (-result['fitness'], result['inlier_rmse'])
        )
        selected = ranked[:min_keep_count]

    return selected


def average_transformations(results):
    """
    Average multiple transformation matrices
    
    This uses weighted averages based on registration quality.
    """
    transformations = [result['transformation'] for result in results]

    if len(transformations) == 1:
        return transformations[0]
    
    print(f"\nAveraging {len(transformations)} transformations...")
    
    # Extract translations and rotations
    translations = []
    rotations = []
    
    weights = []

    for result, T in zip(results, transformations):
        translations.append(T[:3, 3])
        r = Rotation.from_matrix(T[:3, :3])
        rotations.append(r)
        weights.append(max(result['fitness'], 1e-6) / max(result['inlier_rmse'], 1e-6))

    weights = np.array(weights, dtype=float)
    weights /= np.sum(weights)
    
    # Average translation
    avg_translation = np.average(np.array(translations), axis=0, weights=weights)
    
    # Average rotation (using quaternion averaging)
    # Convert to quaternions
    quats = np.array([r.as_quat() for r in rotations])
    
    # Simple quaternion averaging (can be improved with weighted or robust methods)
    # Ensure all quaternions are in the same hemisphere
    for i in range(1, len(quats)):
        if np.dot(quats[0], quats[i]) < 0:
            quats[i] = -quats[i]
    
    avg_quat = np.average(quats, axis=0, weights=weights)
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
    
    stages = build_registration_stages(icp_params, preprocessing_params)
    registration_results = []
    
    for idx, (zed_path, ouster_path, timestamp) in enumerate(frame_pairs):
        print(f"\n{'='*60}")
        print(f"Processing frame pair {idx + 1}/{len(frame_pairs)}")
        print(f"  ZED2i: {Path(zed_path).name}")
        print(f"  Ouster: {Path(ouster_path).name}")
        
        # Load point clouds
        zed_pcd = o3d.io.read_point_cloud(zed_path)
        ouster_pcd = o3d.io.read_point_cloud(ouster_path)

        # Bring the source into the target frame using the manual estimate first.
        if preprocessing_params.get('crop_overlap', True):
            print("\nApplying overlap crop:")
            zed_registration, ouster_registration = crop_to_overlap(
                zed_pcd,
                ouster_pcd,
                initial_transform,
                preprocessing_params.get('overlap_padding', 0.5),
                int(preprocessing_params.get('min_crop_points', 500)),
            )
        else:
            zed_registration = deepcopy(zed_pcd)
            zed_registration.transform(initial_transform)
            ouster_registration = ouster_pcd

        current_delta = np.eye(4)
        result = None

        for stage_idx, stage in enumerate(stages):
            print(f"\nStage {stage_idx + 1}/{len(stages)}")
            print(f"  Voxel size: {stage['voxel_size']}")
            print(f"  Max correspondence distance: {stage['max_correspondence_distance']}")

            print("\nPreprocessing ZED2i point cloud:")
            zed_processed = preprocess_point_cloud(
                deepcopy(zed_registration),
                stage['voxel_size'],
                preprocessing_params['remove_outliers'],
                preprocessing_params['outlier_nb_neighbors'],
                preprocessing_params['outlier_std_ratio']
            )

            print("\nPreprocessing Ouster point cloud:")
            ouster_processed = preprocess_point_cloud(
                deepcopy(ouster_registration),
                stage['voxel_size'],
                preprocessing_params['remove_outliers'],
                preprocessing_params['outlier_nb_neighbors'],
                preprocessing_params['outlier_std_ratio']
            )

            result = perform_registration(
                zed_processed,
                ouster_processed,
                current_delta,
                method=stage['method'],
                max_iterations=stage['max_iterations'],
                max_correspondence_distance=stage['max_correspondence_distance'],
                relative_fitness=stage['relative_fitness'],
                relative_rmse=stage['relative_rmse'],
            )
            current_delta = result.transformation

        if result is None:
            continue

        final_frame_transform = current_delta @ initial_transform
        registration_results.append({
            'transformation': final_frame_transform,
            'fitness': float(result.fitness),
            'inlier_rmse': float(result.inlier_rmse),
        })
        
        # Print transformation for this pair
        x, y, z, roll, pitch, yaw = matrix_to_xyz_rpy(final_frame_transform)
        print(f"\nTransformation for frame {idx}:")
        print(f"  Translation: x={x:.6f}, y={y:.6f}, z={z:.6f}")
        print(f"  Rotation (rad): roll={roll:.6f}, pitch={pitch:.6f}, yaw={yaw:.6f}")
        print(f"  Rotation (deg): roll={np.degrees(roll):.2f}, pitch={np.degrees(pitch):.2f}, yaw={np.degrees(yaw):.2f}")
        print(f"  Final-stage fitness: {result.fitness:.6f}")
        print(f"  Final-stage RMSE: {result.inlier_rmse:.6f}")
    
    if not registration_results:
        raise RuntimeError("No valid frame registrations were produced")

    selected_results = filter_registration_results(registration_results, icp_params)

    # Average transformations if multiple frames
    final_transform = average_transformations(selected_results)
    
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

