#!/usr/bin/env python3
"""
Export calibration result to URDF format
"""

import numpy as np
from scipy.spatial.transform import Rotation
from pathlib import Path


def matrix_to_xyz_rpy(matrix):
    """Convert 4x4 transformation matrix to xyz + rpy"""
    x, y, z = matrix[:3, 3]
    r = Rotation.from_matrix(matrix[:3, :3])
    roll, pitch, yaw = r.as_euler('xyz')
    
    return x, y, z, roll, pitch, yaw


def export_to_urdf(transformation, output_path=None, parent_link="ouster_link", child_link="zed2i_link"):
    """
    Export transformation to URDF format
    
    Args:
        transformation: 4x4 transformation matrix
        output_path: Path to save URDF snippet (optional)
        parent_link: Parent link name (target/reference frame)
        child_link: Child link name (source frame being transformed)
    
    Returns:
        URDF string
    """
    x, y, z, roll, pitch, yaw = matrix_to_xyz_rpy(transformation)
    
    # Create URDF snippet
    urdf_snippet = f'''<!-- Calibration result: ZED2i to Ouster transformation -->
<!-- This joint defines the transform from {parent_link} to {child_link} -->
<joint name="{child_link}_to_{parent_link}_joint" type="fixed">
  <parent link="{parent_link}"/>
  <child link="{child_link}"/>
  <origin xyz="{x:.6f} {y:.6f} {z:.6f}" rpy="{roll:.6f} {pitch:.6f} {yaw:.6f}"/>
</joint>
'''
    
    # Print transformation details
    print("\n" + "="*60)
    print("URDF EXPORT")
    print("="*60)
    print(f"\nTransformation from {parent_link} to {child_link}:")
    print(f"  Translation (xyz in meters):")
    print(f"    x = {x:.6f}")
    print(f"    y = {y:.6f}")
    print(f"    z = {z:.6f}")
    print(f"\n  Rotation (rpy in radians):")
    print(f"    roll  = {roll:.6f} ({np.degrees(roll):.2f}°)")
    print(f"    pitch = {pitch:.6f} ({np.degrees(pitch):.2f}°)")
    print(f"    yaw   = {yaw:.6f} ({np.degrees(yaw):.2f}°)")
    
    print("\n" + "-"*60)
    print("URDF SNIPPET:")
    print("-"*60)
    print(urdf_snippet)
    
    # Save to file if path provided
    if output_path:
        output_path = Path(output_path)
        with open(output_path, 'w') as f:
            f.write(urdf_snippet)
        print(f"\nURDF snippet saved to: {output_path}")
    
    return urdf_snippet


def export_transformation_summary(transformation, output_path):
    """
    Export a complete summary of the calibration result
    
    Args:
        transformation: 4x4 transformation matrix
        output_path: Path to save summary
    """
    x, y, z, roll, pitch, yaw = matrix_to_xyz_rpy(transformation)
    
    summary = f'''ZED2i to Ouster LiDAR Calibration Result
{'='*60}

Transformation Matrix (4x4):
{transformation}

Translation (meters):
  x: {x:.6f}
  y: {y:.6f}
  z: {z:.6f}

Rotation (radians):
  roll:  {roll:.6f}
  pitch: {pitch:.6f}
  yaw:   {yaw:.6f}

Rotation (degrees):
  roll:  {np.degrees(roll):.2f}°
  pitch: {np.degrees(pitch):.2f}°
  yaw:   {np.degrees(yaw):.2f}°

URDF Format:
  xyz="{x:.6f} {y:.6f} {z:.6f}"
  rpy="{roll:.6f} {pitch:.6f} {yaw:.6f}"

Notes:
- This transformation takes points from the ZED2i frame to the Ouster frame
- For use in URDF, set the parent link to the reference frame (Ouster)
  and the child link to the frame being transformed (ZED2i)
- Always verify the alignment visually before using in production
'''
    
    output_path = Path(output_path)
    with open(output_path, 'w') as f:
        f.write(summary)
    
    print(f"\nCalibration summary saved to: {output_path}")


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
    
    # Export to URDF
    urdf_path = output_dir / "calibration.urdf"
    export_to_urdf(transformation, urdf_path)
    
    # Export summary
    summary_path = output_dir / "calibration_summary.txt"
    export_transformation_summary(transformation, summary_path)

