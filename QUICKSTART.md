# Quick Start Guide

## Installation

```bash
# Option 1: Automatic setup
./setup.sh

# Option 2: Manual setup
pip install -r requirements.txt
```

## Usage

### 1. Configure

Edit `config.yaml`:
- Set `bag_path` to your MCAP file
- Update topic names for your sensors
- Adjust `num_frames` (5 is a good default)
- Optionally set `frame_timestep_sec` to space frames by elapsed time
- Set `sync.max_diff_ms` to control timestamp pairing tolerance
- Set initial transform estimate if known

### 2. Run Calibration

```bash
# Complete pipeline (extract, calibrate, visualize, export)
python main.py

# Or run steps individually:
python main.py --extract-only              # Extract point clouds
python main.py --skip-extract --calibrate  # Run calibration
python main.py --skip-extract --skip-calibrate --visualize  # Visualize
```

### 3. Results

Check the `output/` directory:
- `calibration.urdf` - Copy this into your robot URDF
- `calibration_summary.txt` - Full transformation details
- `final_transformation.npy` - Transformation matrix

## Example Config

```yaml
bag_path: "/path/to/your/data.mcap"

topics:
  zed2i: "/zed2i/zed_node/point_cloud/cloud_registered"
  ouster: "/ouster/points"

num_frames: 5
frame_timestep_sec: 2.0

sync:
  max_diff_ms: 40.0

initial_transform:
  x: 0.0
  y: 0.0
  z: 0.0
  roll: 0.0
  pitch: 0.0
  yaw: 0.0
```

## Troubleshooting

**Topics not found?**
```bash
pip install rosbags-cli
rosbags-info /path/to/your/bag.mcap
```

**ICP not converging?**
- Provide better initial transform estimate
- Increase `max_correspondence_distance` in config
- Check that sensors have overlapping view

**Poor alignment?**
- Increase `num_frames` for more robust result
- Verify scene is static during recording
- Ensure sufficient geometric features in overlap
- Tune `icp.stages` and `preprocessing.overlap_padding`

## Tips for Good Calibration

1. **Recording:**
   - Static scene
   - Both sensors see same features
   - 5-10 seconds of data
   - Rich geometry (corners, planes, edges)

2. **Configuration:**
   - Start with rough manual estimate
   - Use 5-10 frames
   - Adjust voxel size based on scene scale

3. **Verification:**
   - Always visualize results
   - Check alignment from multiple angles
   - Verify RMSE is reasonable (< 0.1m typical)

For detailed information, see README.md

