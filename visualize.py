#!/usr/bin/env python3
"""
Visualize point cloud alignment before and after ICP
"""

import numpy as np
import open3d as o3d
from pathlib import Path


def visualize_alignment(zed_path, ouster_path, transformation=None, title="Point Cloud Alignment"):
    """
    Visualize alignment of two point clouds
    
    Args:
        zed_path: Path to ZED2i point cloud
        ouster_path: Path to Ouster point cloud
        transformation: 4x4 transformation matrix to apply to ZED2i (optional)
        title: Window title
    """
    print(f"\nVisualizing: {title}")
    print(f"  ZED2i: {Path(zed_path).name}")
    print(f"  Ouster: {Path(ouster_path).name}")
    
    # Load point clouds
    zed_pcd = o3d.io.read_point_cloud(str(zed_path))
    ouster_pcd = o3d.io.read_point_cloud(str(ouster_path))
    
    # Apply transformation if provided
    if transformation is not None:
        zed_pcd.transform(transformation)
        print("  Applied transformation to ZED2i")
    
    # Color point clouds for visualization
    zed_pcd.paint_uniform_color([1, 0, 0])      # Red for ZED2i
    ouster_pcd.paint_uniform_color([0, 1, 0])   # Green for Ouster
    
    # Create visualization
    print("\nVisualization controls:")
    print("  - Mouse: Rotate view")
    print("  - Mouse wheel: Zoom")
    print("  - Ctrl + Mouse: Pan")
    print("  - Q or ESC: Close window")
    print("\nColors:")
    print("  - Red: ZED2i point cloud")
    print("  - Green: Ouster point cloud")
    
    # Visualize
    o3d.visualization.draw_geometries(
        [zed_pcd, ouster_pcd],
        window_name=title,
        width=1280,
        height=720,
        left=50,
        top=50
    )


def visualize_before_after(zed_path, ouster_path, transformation):
    """
    Show before and after alignment in sequence
    
    Args:
        zed_path: Path to ZED2i point cloud
        ouster_path: Path to Ouster point cloud
        transformation: 4x4 transformation matrix
    """
    print("\n" + "="*60)
    print("BEFORE ALIGNMENT")
    print("="*60)
    visualize_alignment(zed_path, ouster_path, None, "Before ICP Alignment")
    
    print("\n" + "="*60)
    print("AFTER ALIGNMENT")
    print("="*60)
    visualize_alignment(zed_path, ouster_path, transformation, "After ICP Alignment")


def visualize_all_frames(frame_pairs, transformation):
    """
    Visualize all frame pairs with the final transformation
    
    Args:
        frame_pairs: List of (zed_path, ouster_path, timestamp) tuples
        transformation: 4x4 transformation matrix
    """
    for idx, (zed_path, ouster_path, _) in enumerate(frame_pairs):
        print(f"\n{'='*60}")
        print(f"Frame {idx + 1}/{len(frame_pairs)}")
        print(f"{'='*60}")
        visualize_alignment(
            zed_path, 
            ouster_path, 
            transformation,
            f"Frame {idx + 1} - After ICP Alignment"
        )


def create_combined_point_cloud(frame_pairs, transformation, output_path):
    """
    Create a combined point cloud from all frames with alignment applied
    
    Args:
        frame_pairs: List of (zed_path, ouster_path, timestamp) tuples
        transformation: 4x4 transformation matrix
        output_path: Path to save combined point cloud
    """
    combined_zed = o3d.geometry.PointCloud()
    combined_ouster = o3d.geometry.PointCloud()
    
    for zed_path, ouster_path, _ in frame_pairs:
        zed_pcd = o3d.io.read_point_cloud(str(zed_path))
        ouster_pcd = o3d.io.read_point_cloud(str(ouster_path))
        
        # Apply transformation to ZED2i
        zed_pcd.transform(transformation)
        
        # Combine
        combined_zed += zed_pcd
        combined_ouster += ouster_pcd
    
    # Color and combine
    combined_zed.paint_uniform_color([1, 0, 0])
    combined_ouster.paint_uniform_color([0, 1, 0])
    combined = combined_zed + combined_ouster
    
    # Save
    o3d.io.write_point_cloud(str(output_path), combined)
    print(f"\nCombined point cloud saved to {output_path}")
    
    # Visualize
    o3d.visualization.draw_geometries(
        [combined],
        window_name="Combined Point Cloud (All Frames)",
        width=1280,
        height=720
    )


if __name__ == "__main__":
    import yaml
    import sys
    
    if len(sys.argv) > 1:
        config_path = sys.argv[1]
    else:
        config_path = "config.yaml"
    
    with open(config_path, 'r') as f:
        config = yaml.safe_load(f)
    
    output_dir = Path(config['output_dir'])
    
    # Load transformation
    transform_path = output_dir / "final_transformation.npy"
    if not transform_path.exists():
        print(f"Error: Transformation file not found at {transform_path}")
        print("Please run calibration first.")
        sys.exit(1)
    
    transformation = np.load(transform_path)
    
    # Load frame pairs
    frame_pairs = []
    for i in range(config['num_frames']):
        zed_path = output_dir / f"zed2i_frame_{i:03d}.pcd"
        ouster_path = output_dir / f"ouster_frame_{i:03d}.pcd"
        
        if zed_path.exists() and ouster_path.exists():
            frame_pairs.append((str(zed_path), str(ouster_path), 0))
    
    if not frame_pairs:
        print("Error: No point cloud frames found.")
        print("Please run extraction first.")
        sys.exit(1)
    
    # Visualize first frame before and after
    visualize_before_after(frame_pairs[0][0], frame_pairs[0][1], transformation)
    
    # Optionally visualize all frames
    if len(frame_pairs) > 1:
        response = input(f"\nVisualize all {len(frame_pairs)} frames? (y/n): ")
        if response.lower() == 'y':
            visualize_all_frames(frame_pairs, transformation)
    
    # Create combined visualization
    response = input("\nCreate combined point cloud from all frames? (y/n): ")
    if response.lower() == 'y':
        combined_path = output_dir / "combined_aligned.pcd"
        create_combined_point_cloud(frame_pairs, transformation, combined_path)

