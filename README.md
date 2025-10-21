# LiDAR-Camera Calibration using ICP

This tool calibrates a ZED2i stereo camera and Ouster LiDAR sensor by extracting point cloud data from ROS2 bags (MCAP format) and performing ICP (Iterative Closest Point) alignment. The result is a transformation matrix that can be directly used in your robot's URDF.

## Features

- Extract synchronized point cloud frames from ROS2 bags (MCAP format)
- Configurable number of frames for robust calibration
- Manual initial alignment support for better ICP convergence
- Point-to-plane ICP with preprocessing (downsampling, outlier removal)
- Multi-frame calibration with transformation averaging
- Interactive visualization of alignment results
- Automatic export to URDF format

## Requirements

- Python 3.8+
- ROS2 bag file (MCAP format) with point cloud data from both sensors
- Both sensors must have overlapping field of view

## Installation

1. Clone or download this repository
2. Install dependencies:

```bash
pip install -r requirements.txt
```

## Quick Start

### 1. Configure the calibration

Edit `config.yaml` with your specific setup:

```yaml
# Path to your ROS2 bag file
bag_path: "/path/to/your/rosbag.mcap"

# Point cloud topic names
topics:
  zed2i: "/zed2i/zed_node/point_cloud/cloud_registered"
  ouster: "/ouster/points"

# Number of frames to extract and process
num_frames: 5

# Initial transformation estimate (rough manual alignment)
initial_transform:
  x: 0.0      # meters
  y: 0.0      # meters
  z: 0.0      # meters
  roll: 0.0   # radians
  pitch: 0.0  # radians
  yaw: 0.0    # radians
```

### 2. Find the correct topic names

If you don't know your topic names, inspect your bag file:

```bash
# Install ros2bag if not already installed
pip install rosbags-cli

# List topics in your bag
rosbags-info /path/to/your/rosbag.mcap
```

### 3. Run the calibration

Run the complete pipeline:

```bash
python main.py
```

Or run individual steps:

```bash
# Extract point clouds only
python main.py --extract-only

# Run calibration and visualization (skip extraction)
python main.py --skip-extract --calibrate --visualize

# Visualize existing results
python main.py --skip-extract --skip-calibrate --visualize
```

### 4. Review the results

After calibration, you'll find in the `output/` directory:

- `final_transformation.npy` - The 4x4 transformation matrix
- `calibration.urdf` - URDF snippet ready to use
- `calibration_summary.txt` - Detailed transformation information
- `zed2i_frame_*.pcd` - Extracted ZED2i point clouds
- `ouster_frame_*.pcd` - Extracted Ouster point clouds
- `combined_aligned.pcd` - Combined visualization (if created)

## Workflow

### Step 1: Data Collection

Record a ROS2 bag with both sensors viewing the same scene:

```bash
ros2 bag record /zed2i/zed_node/point_cloud/cloud_registered /ouster/points -o calibration_data
```

**Tips for good calibration data:**
- Ensure both sensors see the same features (walls, objects, etc.)
- Keep the scene static during recording
- Record 5-10 seconds of data
- Ensure good lighting for the ZED2i
- Include varied geometric features (corners, edges, planes)

### Step 2: Initial Alignment (Optional but Recommended)

For better ICP convergence, provide a rough initial transformation estimate in `config.yaml`. You can estimate this:

1. From mechanical measurements of sensor mounting
2. From CAD models
3. By visual inspection of the coordinate frames

### Step 3: Extract Point Clouds

The tool extracts synchronized frames from both sensors:

```bash
python extract_pointclouds.py
```

This creates `.pcd` files in the output directory.

### Step 4: Calibrate

Run ICP calibration on the extracted frames:

```bash
python calibrate_icp.py
```

This performs:
- Voxel downsampling (configurable)
- Statistical outlier removal
- Normal estimation
- Point-to-plane ICP alignment
- Transformation averaging (if multiple frames)

### Step 5: Visualize

Verify the alignment quality:

```bash
python visualize.py
```

You'll see:
- Before/after alignment comparison
- Red point cloud = ZED2i
- Green point cloud = Ouster

### Step 6: Export to URDF

Generate URDF snippet:

```bash
python export_urdf.py
```

Copy the generated URDF into your robot description file.

## Configuration Parameters

### ICP Parameters

```yaml
icp:
  max_iterations: 100           # Maximum ICP iterations
  max_correspondence_distance: 0.5  # Max distance for point correspondence (meters)
  relative_fitness: 1e-6        # Convergence criterion
  relative_rmse: 1e-6           # Convergence criterion
```

### Preprocessing Parameters

```yaml
preprocessing:
  voxel_size: 0.05              # Voxel size for downsampling (meters)
  remove_outliers: true         # Enable outlier removal
  outlier_nb_neighbors: 20      # Neighbors for outlier detection
  outlier_std_ratio: 2.0        # Standard deviation threshold
```

## Troubleshooting

### Poor alignment / ICP doesn't converge

1. **Provide a better initial transformation estimate**
   - Measure approximate sensor positions
   - Use CAD model information
   - Visualize before alignment to estimate the transform

2. **Adjust ICP parameters**
   - Increase `max_correspondence_distance` for larger initial misalignment
   - Increase `max_iterations`
   - Adjust `voxel_size` (larger = faster but less precise)

3. **Check data quality**
   - Ensure sufficient overlap between sensors
   - Verify both point clouds have enough features
   - Check for moving objects in the scene

### Topics not found in bag

- Verify topic names with `rosbags-info`
- Check that the bag was recorded correctly
- Ensure you're using ROS2 format (not ROS1)

### Out of memory errors

- Reduce `num_frames`
- Increase `voxel_size` for more aggressive downsampling
- Process frames one at a time manually

### Visualization window doesn't open

- Ensure you have a display (X11, Wayland)
- For SSH sessions, use X11 forwarding: `ssh -X`
- Or run without visualization: `python main.py --skip-visualize`

## Using the Calibration Result

### In URDF

Copy the generated joint from `output/calibration.urdf`:

```xml
<joint name="zed2i_link_to_ouster_link_joint" type="fixed">
  <parent link="ouster_link"/>
  <child link="zed2i_link"/>
  <origin xyz="0.123456 0.234567 0.345678" rpy="0.012345 0.023456 0.034567"/>
</joint>
```

### In ROS2 tf2

```python
from geometry_msgs.msg import TransformStamped
import numpy as np
from scipy.spatial.transform import Rotation

# Load transformation
transform = np.load('output/final_transformation.npy')

# Create TransformStamped message
t = TransformStamped()
t.header.frame_id = 'ouster_link'
t.child_frame_id = 'zed2i_link'
t.transform.translation.x = transform[0, 3]
t.transform.translation.y = transform[1, 3]
t.transform.translation.z = transform[2, 3]

r = Rotation.from_matrix(transform[:3, :3])
quat = r.as_quat()
t.transform.rotation.x = quat[0]
t.transform.rotation.y = quat[1]
t.transform.rotation.z = quat[2]
t.transform.rotation.w = quat[3]
```

## Advanced Usage

### Custom preprocessing

Modify `calibrate_icp.py` to adjust preprocessing:

```python
def preprocess_point_cloud(pcd, voxel_size, remove_outliers=True, nb_neighbors=20, std_ratio=2.0):
    # Add custom filtering here
    # Example: Crop to region of interest
    # pcd = pcd.crop(bounding_box)
    
    # ... existing code ...
```

### Multi-stage ICP

For difficult cases, use coarse-to-fine ICP:

```python
# Coarse alignment
result_coarse = perform_icp(source, target, initial, max_correspondence_distance=1.0)

# Fine alignment
result_fine = perform_icp(source, target, result_coarse.transformation, max_correspondence_distance=0.1)
```

### Robust transformation averaging

For better multi-frame results, consider using robust statistics (modify `calibrate_icp.py`):

```python
# Instead of simple mean, use median or RANSAC-based averaging
# This requires additional implementation
```

## License

This project is provided as-is for calibration purposes.

## Acknowledgments

- Open3D library for point cloud processing
- rosbags library for ROS2 bag reading
- PCL (Point Cloud Library) for ICP concepts

