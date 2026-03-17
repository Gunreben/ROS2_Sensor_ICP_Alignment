#!/usr/bin/env python3
"""
Main pipeline for LiDAR-Camera calibration using ICP

This script orchestrates the entire calibration workflow:
1. Extract point cloud frames from ROS2 bag
2. Perform ICP calibration
3. Visualize results
4. Export to URDF format
"""

import argparse
import yaml
import sys
from pathlib import Path
import numpy as np

from extract_pointclouds import extract_pointclouds
from calibrate_icp import calibrate
from visualize import visualize_before_after, visualize_all_frames, create_combined_point_cloud
from export_urdf import export_to_urdf, export_transformation_summary


def load_config(config_path):
    """Load configuration from YAML file"""
    with open(config_path, 'r') as f:
        config = yaml.safe_load(f)
    return config


def validate_config(config):
    """Validate configuration parameters"""
    required_keys = ['bag_path', 'topics', 'num_frames', 'initial_transform', 'icp', 'preprocessing', 'output_dir']
    
    for key in required_keys:
        if key not in config:
            raise ValueError(f"Missing required configuration key: {key}")
    
    # Check bag file exists
    if not Path(config['bag_path']).exists():
        raise FileNotFoundError(f"Bag file not found: {config['bag_path']}")

    frame_timestep_sec = config.get('frame_timestep_sec')
    if frame_timestep_sec is not None and frame_timestep_sec < 0:
        raise ValueError("frame_timestep_sec must be non-negative")

    max_sync_diff_ms = config.get('sync', {}).get('max_diff_ms', 40.0)
    if max_sync_diff_ms <= 0:
        raise ValueError("sync.max_diff_ms must be positive")
    
    return True


def run_pipeline(config_path, extract=True, calibrate_flag=True, visualize_flag=True, export=True):
    """
    Run the complete calibration pipeline
    
    Args:
        config_path: Path to configuration file
        extract: Whether to extract point clouds from bag
        calibrate_flag: Whether to perform ICP calibration
        visualize_flag: Whether to visualize results
        export: Whether to export to URDF
    """
    print("="*60)
    print("LiDAR-Camera Calibration Pipeline")
    print("="*60)
    
    # Load configuration
    print(f"\nLoading configuration from: {config_path}")
    config = load_config(config_path)
    validate_config(config)
    
    output_dir = Path(config['output_dir'])
    output_dir.mkdir(parents=True, exist_ok=True)
    
    frame_pairs = []
    
    # Step 1: Extract point clouds
    if extract:
        print("\n" + "="*60)
        print("STEP 1: EXTRACTING POINT CLOUDS")
        print("="*60)
        
        frame_pairs = extract_pointclouds(
            config['bag_path'],
            config['topics'],
            config['num_frames'],
            config['output_dir'],
            config.get('frame_timestep_sec'),
            config.get('sync', {}).get('max_diff_ms', 40.0),
        )
        
        if not frame_pairs:
            print("Error: No frames extracted. Exiting.")
            sys.exit(1)
    else:
        print("\n" + "="*60)
        print("STEP 1: LOADING EXTRACTED POINT CLOUDS")
        print("="*60)
        
        # Load existing frames
        for i in range(config['num_frames']):
            zed_path = output_dir / f"zed2i_frame_{i:03d}.pcd"
            ouster_path = output_dir / f"ouster_frame_{i:03d}.pcd"
            
            if zed_path.exists() and ouster_path.exists():
                frame_pairs.append((str(zed_path), str(ouster_path), 0))
        
        print(f"Found {len(frame_pairs)} existing frame pairs")
        
        if not frame_pairs:
            print("Error: No extracted frames found. Run with --extract first.")
            sys.exit(1)
    
    # Step 2: Calibrate
    transformation = None
    if calibrate_flag:
        print("\n" + "="*60)
        print("STEP 2: PERFORMING ICP CALIBRATION")
        print("="*60)
        
        transformation = calibrate(
            frame_pairs,
            config['initial_transform'],
            config['icp'],
            config['preprocessing']
        )
        
        # Save transformation
        transform_path = output_dir / "final_transformation.npy"
        np.save(transform_path, transformation)
        print(f"\nTransformation saved to: {transform_path}")
    else:
        print("\n" + "="*60)
        print("STEP 2: LOADING EXISTING CALIBRATION")
        print("="*60)
        
        transform_path = output_dir / "final_transformation.npy"
        if transform_path.exists():
            transformation = np.load(transform_path)
            print(f"Loaded transformation from: {transform_path}")
        else:
            print("Error: No calibration result found. Run with --calibrate first.")
            sys.exit(1)
    
    # Step 3: Visualize
    if visualize_flag:
        print("\n" + "="*60)
        print("STEP 3: VISUALIZING RESULTS")
        print("="*60)
        
        # Visualize first frame before/after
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
    
    # Step 4: Export
    if export:
        print("\n" + "="*60)
        print("STEP 4: EXPORTING TO URDF")
        print("="*60)
        
        urdf_path = output_dir / "calibration.urdf"
        export_to_urdf(transformation, urdf_path)
        
        summary_path = output_dir / "calibration_summary.txt"
        export_transformation_summary(transformation, summary_path)
    
    print("\n" + "="*60)
    print("CALIBRATION COMPLETE")
    print("="*60)
    print(f"\nResults saved to: {output_dir}")
    print("\nGenerated files:")
    print(f"  - final_transformation.npy: Transformation matrix")
    print(f"  - calibration.urdf: URDF snippet")
    print(f"  - calibration_summary.txt: Detailed summary")
    if (output_dir / "combined_aligned.pcd").exists():
        print(f"  - combined_aligned.pcd: Combined point cloud")


def main():
    parser = argparse.ArgumentParser(
        description="LiDAR-Camera calibration using ICP",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Run complete pipeline
  python main.py --config config.yaml

  # Run only extraction
  python main.py --extract-only

  # Run calibration and visualization (skip extraction)
  python main.py --skip-extract --calibrate --visualize

  # Visualize existing results
  python main.py --skip-extract --skip-calibrate --visualize
        """
    )
    
    parser.add_argument(
        '--config', '-c',
        type=str,
        default='config.yaml',
        help='Path to configuration file (default: config.yaml)'
    )
    
    parser.add_argument(
        '--extract',
        action='store_true',
        help='Extract point clouds from bag'
    )
    
    parser.add_argument(
        '--calibrate',
        action='store_true',
        help='Perform ICP calibration'
    )
    
    parser.add_argument(
        '--visualize',
        action='store_true',
        help='Visualize results'
    )
    
    parser.add_argument(
        '--export',
        action='store_true',
        help='Export to URDF format'
    )
    
    parser.add_argument(
        '--extract-only',
        action='store_true',
        help='Only extract point clouds (skip other steps)'
    )
    
    parser.add_argument(
        '--skip-extract',
        action='store_true',
        help='Skip extraction step'
    )
    
    parser.add_argument(
        '--skip-calibrate',
        action='store_true',
        help='Skip calibration step'
    )
    
    parser.add_argument(
        '--skip-visualize',
        action='store_true',
        help='Skip visualization step'
    )
    
    parser.add_argument(
        '--skip-export',
        action='store_true',
        help='Skip export step'
    )
    
    args = parser.parse_args()
    
    # Determine which steps to run
    if args.extract_only:
        extract = True
        calibrate_flag = False
        visualize_flag = False
        export = False
    elif args.extract or args.calibrate or args.visualize or args.export:
        # If any step is explicitly enabled, only run those steps
        extract = args.extract
        calibrate_flag = args.calibrate
        visualize_flag = args.visualize
        export = args.export
    else:
        # Default: run all steps unless explicitly skipped
        extract = not args.skip_extract
        calibrate_flag = not args.skip_calibrate
        visualize_flag = not args.skip_visualize
        export = not args.skip_export
    
    try:
        run_pipeline(
            args.config,
            extract=extract,
            calibrate_flag=calibrate_flag,
            visualize_flag=visualize_flag,
            export=export
        )
    except Exception as e:
        print(f"\nError: {e}", file=sys.stderr)
        import traceback
        traceback.print_exc()
        sys.exit(1)


if __name__ == "__main__":
    main()

