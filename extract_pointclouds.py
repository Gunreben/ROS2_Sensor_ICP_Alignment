#!/usr/bin/env python3
"""
Extract point cloud frames from ROS2 bag (MCAP format)
"""

import os
import struct
import numpy as np
from pathlib import Path
from rosbags.highlevel import AnyReader
import open3d as o3d


DEFAULT_MAX_SYNC_DIFF_NS = 40_000_000  # 40 ms


def read_point_field(cloud_data, field, point_step, num_points):
    """Read a specific field from PointCloud2 data"""
    dtype_map = {
        1: np.uint8,   # INT8
        2: np.uint8,   # UINT8
        3: np.int16,   # INT16
        4: np.uint16,  # UINT16
        5: np.int32,   # INT32
        6: np.uint32,  # UINT32
        7: np.float32, # FLOAT32
        8: np.float64  # FLOAT64
    }
    
    dtype = dtype_map.get(field.datatype, np.float32)
    offset = field.offset
    
    # Extract field data
    data = np.zeros(num_points, dtype=dtype)
    for i in range(num_points):
        start = i * point_step + offset
        end = start + np.dtype(dtype).itemsize
        data[i] = struct.unpack_from({
            np.uint8: 'B',
            np.int8: 'b',
            np.uint16: 'H',
            np.int16: 'h',
            np.uint32: 'I',
            np.int32: 'i',
            np.float32: 'f',
            np.float64: 'd'
        }[dtype], cloud_data, start)[0]
    
    return data


def pointcloud2_to_array(msg):
    """Convert ROS2 PointCloud2 message to numpy array (N x 3)"""
    # Get cloud dimensions
    num_points = msg.width * msg.height
    point_step = msg.point_step
    
    # Find x, y, z fields
    fields = {field.name: field for field in msg.fields}
    
    if 'x' not in fields or 'y' not in fields or 'z' not in fields:
        raise ValueError("PointCloud2 message must contain x, y, z fields")
    
    # Extract x, y, z coordinates
    x = read_point_field(msg.data, fields['x'], point_step, num_points)
    y = read_point_field(msg.data, fields['y'], point_step, num_points)
    z = read_point_field(msg.data, fields['z'], point_step, num_points)
    
    # Stack into Nx3 array
    points = np.column_stack((x, y, z))
    
    # Remove NaN and Inf values
    mask = np.isfinite(points).all(axis=1)
    points = points[mask]
    
    return points


def select_frame_messages(messages, num_frames, frame_timestep_sec=None):
    """Select messages either consecutively or at fixed time intervals."""
    if num_frames <= 0 or not messages:
        return []

    if frame_timestep_sec is None or frame_timestep_sec <= 0:
        return messages[:num_frames]

    timestep_ns = int(frame_timestep_sec * 1e9)
    start_ts = messages[0][0]
    selected_messages = []
    message_idx = 0

    for frame_idx in range(num_frames):
        target_ts = start_ts + frame_idx * timestep_ns

        while message_idx < len(messages) and messages[message_idx][0] < target_ts:
            message_idx += 1

        if message_idx >= len(messages):
            break

        selected_messages.append(messages[message_idx])
        message_idx += 1

    return selected_messages


def find_closest_message(messages, target_ts):
    """Find the message closest in time to the target timestamp."""
    closest_message = None
    min_diff = float('inf')

    for timestamp, msg in messages:
        time_diff = abs(timestamp - target_ts)
        if time_diff < min_diff:
            min_diff = time_diff
            closest_message = (timestamp, msg)

    return closest_message, min_diff


def extract_pointclouds(
    bag_path,
    topics,
    num_frames,
    output_dir,
    frame_timestep_sec=None,
    max_sync_diff_ms=40.0,
):
    """
    Extract point cloud frames from ROS2 bag
    
    Args:
        bag_path: Path to the MCAP file
        topics: Dictionary with 'zed2i' and 'ouster' topic names
        num_frames: Number of frames to extract
        output_dir: Directory to save extracted point clouds
        frame_timestep_sec: Optional time spacing between selected frames in seconds
        max_sync_diff_ms: Maximum allowed timestamp delta between paired frames
    
    Returns:
        List of tuples (zed_pcd_path, ouster_pcd_path, timestamp)
    """
    bag_path = Path(bag_path)
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    
    print(f"Reading bag file: {bag_path}")
    print(f"Extracting {num_frames} frames from topics:")
    print(f"  ZED2i: {topics['zed2i']}")
    print(f"  Ouster: {topics['ouster']}")
    if frame_timestep_sec is not None and frame_timestep_sec > 0:
        print(f"  Frame spacing: {frame_timestep_sec:.3f} seconds")
    else:
        print("  Frame spacing: consecutive synchronized frames")
    print(f"  Max sync delta: {max_sync_diff_ms:.1f} ms")

    try:
        max_sync_diff_ns = int(float(max_sync_diff_ms) * 1e6)
    except Exception:
        max_sync_diff_ns = DEFAULT_MAX_SYNC_DIFF_NS
    
    extracted_pairs = []
    
    # Open the bag file (AnyReader supports rosbag2/mcap seamlessly)
    with AnyReader([bag_path]) as reader:
        # Map topics to connections
        connections_by_topic = {c.topic: c for c in reader.connections}

        # Check if topics exist
        if topics['zed2i'] not in connections_by_topic:
            raise ValueError(f"Topic {topics['zed2i']} not found in bag")
        if topics['ouster'] not in connections_by_topic:
            raise ValueError(f"Topic {topics['ouster']} not found in bag")

        zed_conn = connections_by_topic[topics['zed2i']]
        ouster_conn = connections_by_topic[topics['ouster']]

        # Collect messages from both topics
        zed_messages = []  # (timestamp, msg)
        ouster_messages = []

        # Read all ZED messages
        for connection, timestamp, rawdata in reader.messages(connections=[zed_conn]):
            msg = reader.deserialize(rawdata, connection.msgtype)
            zed_messages.append((timestamp, msg))

        # Read all Ouster messages
        for connection, timestamp, rawdata in reader.messages(connections=[ouster_conn]):
            msg = reader.deserialize(rawdata, connection.msgtype)
            ouster_messages.append((timestamp, msg))

        print(f"Found {len(zed_messages)} ZED2i messages")
        print(f"Found {len(ouster_messages)} Ouster messages")

        # Sort by timestamp
        zed_messages.sort(key=lambda x: x[0])
        ouster_messages.sort(key=lambda x: x[0])

        selected_zed_messages = select_frame_messages(
            zed_messages,
            num_frames,
            frame_timestep_sec=frame_timestep_sec,
        )

        if frame_timestep_sec is not None and frame_timestep_sec > 0:
            print(f"Selected {len(selected_zed_messages)} ZED frames using timestamp spacing")

        # Extract synchronized frame pairs
        for frame_idx, (zed_ts, zed_msg) in enumerate(selected_zed_messages):
            closest_ouster, min_diff = find_closest_message(ouster_messages, zed_ts)

            if closest_ouster is None:
                continue

            # Skip if time difference is too large
            if min_diff > max_sync_diff_ns:
                continue

            # Convert messages to point clouds
            try:
                zed_points = pointcloud2_to_array(zed_msg)
                ouster_points = pointcloud2_to_array(closest_ouster[1])

                print(f"\nFrame {frame_idx}:")
                print(f"  ZED2i points: {len(zed_points)}")
                print(f"  Ouster points: {len(ouster_points)}")
                print(f"  Time diff: {min_diff / 1e6:.2f} ms")

                # Create Open3D point clouds
                zed_pcd = o3d.geometry.PointCloud()
                zed_pcd.points = o3d.utility.Vector3dVector(zed_points)

                ouster_pcd = o3d.geometry.PointCloud()
                ouster_pcd.points = o3d.utility.Vector3dVector(ouster_points)

                # Save point clouds
                zed_path = output_dir / f"zed2i_frame_{frame_idx:03d}.pcd"
                ouster_path = output_dir / f"ouster_frame_{frame_idx:03d}.pcd"

                o3d.io.write_point_cloud(str(zed_path), zed_pcd)
                o3d.io.write_point_cloud(str(ouster_path), ouster_pcd)

                print(f"  Saved to {zed_path.name} and {ouster_path.name}")

                extracted_pairs.append((str(zed_path), str(ouster_path), zed_ts))

            except Exception as e:
                print(f"  Error processing frame: {e}")
                continue
    
    print(f"\nSuccessfully extracted {len(extracted_pairs)} frame pairs")
    return extracted_pairs


if __name__ == "__main__":
    import yaml
    import sys
    
    if len(sys.argv) > 1:
        config_path = sys.argv[1]
    else:
        config_path = "config.yaml"
    
    with open(config_path, 'r') as f:
        config = yaml.safe_load(f)
    
    extract_pointclouds(
        config['bag_path'],
        config['topics'],
        config['num_frames'],
        config['output_dir'],
        config.get('frame_timestep_sec'),
        config.get('sync', {}).get('max_diff_ms', 40.0),
    )

