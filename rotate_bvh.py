#!/usr/bin/env python3
"""
BVH Root Proper Rotation Tool

Automatically processes all .bvh files in the same directory.
Rotates the root by 180° around Y-axis using rotation matrices.
Handles the ZYX Euler angle order correctly.

Output files are saved with "_rotated" suffix in the same directory.

Usage:
    python3 rotate_bvh.py

License:
    MIT License - See LICENSE file for details
"""

import sys
import math
import os
import glob


def deg2rad(deg):
    return deg * math.pi / 180.0


def rad2deg(rad):
    return rad * 180.0 / math.pi


def euler_zyx_to_matrix(z_deg, y_deg, x_deg):
    """
    Convert ZYX Euler angles to rotation matrix.
    Rotation order: Z first, then Y, then X
    """
    z = deg2rad(z_deg)
    y = deg2rad(y_deg)
    x = deg2rad(x_deg)

    # Z rotation matrix
    Rz = [
        [math.cos(z), -math.sin(z), 0],
        [math.sin(z), math.cos(z), 0],
        [0, 0, 1]
    ]

    # Y rotation matrix
    Ry = [
        [math.cos(y), 0, math.sin(y)],
        [0, 1, 0],
        [-math.sin(y), 0, math.cos(y)]
    ]

    # X rotation matrix
    Rx = [
        [1, 0, 0],
        [0, math.cos(x), -math.sin(x)],
        [0, math.sin(x), math.cos(x)]
    ]

    # Combined: R = Rz * Ry * Rx (ZYX order)
    # First: Ry * Rx
    RyRx = [[0]*3 for _ in range(3)]
    for i in range(3):
        for j in range(3):
            RyRx[i][j] = sum(Ry[i][k] * Rx[k][j] for k in range(3))

    # Then: Rz * (Ry * Rx)
    R = [[0]*3 for _ in range(3)]
    for i in range(3):
        for j in range(3):
            R[i][j] = sum(Rz[i][k] * RyRx[k][j] for k in range(3))

    return R


def matrix_multiply(M1, M2):
    """Multiply two 3x3 matrices"""
    result = [[0]*3 for _ in range(3)]
    for i in range(3):
        for j in range(3):
            result[i][j] = sum(M1[i][k] * M2[k][j] for k in range(3))
    return result


def matrix_to_euler_zyx(R):
    """
    Convert rotation matrix back to ZYX Euler angles.
    Returns angles in degrees.
    """
    # Extract angles from rotation matrix
    # For ZYX order: R = Rz * Ry * Rx

    # Y rotation
    sy = -R[2][0]
    cy = math.sqrt(R[0][0]**2 + R[1][0]**2)

    if cy > 1e-6:  # Not at gimbal lock
        y = math.atan2(sy, cy)
        x = math.atan2(R[2][1], R[2][2])
        z = math.atan2(R[1][0], R[0][0])
    else:  # Gimbal lock
        y = math.atan2(sy, cy)
        x = 0
        z = math.atan2(-R[0][1], R[1][1])

    return rad2deg(z), rad2deg(y), rad2deg(x)


def rotate_180_degrees_y_axis(x, y, z):
    """Rotate position 180° around Y-axis"""
    return (-x, y, -z)


def process_bvh_root_proper(input_file, output_file):
    """
    Process BVH: Properly rotate root using rotation matrices.
    """
    with open(input_file, 'r') as f:
        lines = f.readlines()

    in_motion_section = False

    # 180° rotation around Y-axis
    R_180_y = [
        [-1, 0, 0],
        [0, 1, 0],
        [0, 0, -1]
    ]

    with open(output_file, 'w') as f:
        for line in lines:
            stripped = line.strip()

            if stripped == 'MOTION':
                in_motion_section = True
                f.write(line)
                continue

            if not in_motion_section:
                # HIERARCHY section: Keep everything as-is
                f.write(line)
            else:
                # MOTION section
                if stripped.startswith('Frames:') or stripped.startswith('Frame Time:'):
                    f.write(line)
                elif stripped and not stripped.startswith('Frames') and not stripped.startswith('Frame Time'):
                    # Process motion data
                    values = line.split()
                    processed = []

                    # Process each value
                    i = 0
                    while i < len(values):
                        val_str = values[i]

                        # First 6 values are root channels: Xpos Ypos Zpos Zrot Yrot Xrot
                        if i < 3:
                            # Position values
                            try:
                                pos_x = float(values[0])
                                pos_y = float(values[1])
                                pos_z = float(values[2])

                                # Rotate position
                                pos_x, pos_y, pos_z = rotate_180_degrees_y_axis(pos_x, pos_y, pos_z)

                                if i == 0:
                                    processed.append(f"{pos_x:.6f}")
                                elif i == 1:
                                    processed.append(f"{pos_y:.6f}")
                                elif i == 2:
                                    processed.append(f"{pos_z:.6f}")
                            except ValueError:
                                processed.append(val_str)
                            i += 1

                        elif i >= 3 and i < 6:
                            # Rotation values (ZYX order)
                            try:
                                z_rot = float(values[3])
                                y_rot = float(values[4])
                                x_rot = float(values[5])

                                # Convert to rotation matrix
                                R_original = euler_zyx_to_matrix(z_rot, y_rot, x_rot)

                                # Apply 180° Y rotation: R_new = R_180_y * R_original
                                R_new = matrix_multiply(R_180_y, R_original)

                                # Convert back to Euler angles
                                z_new, y_new, x_new = matrix_to_euler_zyx(R_new)

                                if i == 3:
                                    processed.append(f"{z_new:.6f}")
                                elif i == 4:
                                    processed.append(f"{y_new:.6f}")
                                elif i == 5:
                                    processed.append(f"{x_new:.6f}")
                            except ValueError:
                                processed.append(val_str)
                            i += 1

                        else:
                            # All other joint data: keep unchanged
                            processed.append(val_str)
                            i += 1

                    f.write(' '.join(processed) + '\n')
                else:
                    f.write(line)


def main():
    # Get the directory where the script is located
    script_dir = os.path.dirname(os.path.abspath(__file__))

    # Find all .bvh files in the same directory
    bvh_files = glob.glob(os.path.join(script_dir, "*.bvh"))

    # Filter out files that already have "_rotated" suffix
    bvh_files = [f for f in bvh_files if not f.endswith("_rotated.bvh")]

    if not bvh_files:
        print("No BVH files found in the current directory.")
        print(f"Searched in: {script_dir}")
        sys.exit(0)

    print("=" * 70)
    print("BVH Root Proper Rotation Tool")
    print("=" * 70)
    print(f"\nFound {len(bvh_files)} BVH file(s) to process:\n")

    for bvh_file in bvh_files:
        print(f"  - {os.path.basename(bvh_file)}")

    print("\n" + "-" * 70)
    print("Processing...\n")

    success_count = 0
    for input_file in bvh_files:
        try:
            # Generate output filename
            base_name = os.path.splitext(input_file)[0]
            output_file = f"{base_name}_rotated.bvh"

            # Process the file
            process_bvh_root_proper(input_file, output_file)

            input_basename = os.path.basename(input_file)
            output_basename = os.path.basename(output_file)

            print(f"✓ {input_basename}")
            print(f"  → {output_basename}")
            print()

            success_count += 1

        except Exception as e:
            print(f"✗ Error processing {os.path.basename(input_file)}: {e}")
            print()

    print("-" * 70)
    print(f"\nCompleted: {success_count}/{len(bvh_files)} files processed successfully")
    print("\nChanges applied to each file:")
    print("  - Root position: Rotated 180° around Y-axis")
    print("  - Root rotation: Properly rotated using rotation matrices")
    print("  - Skeleton structure (OFFSET): UNCHANGED")
    print("  - Other joints: UNCHANGED")
    print("\nResult: Characters face backwards with correct rotations")
    print("=" * 70)


if __name__ == "__main__":
    main()
