"""
Visually pick start and goal by clicking on the ALREADY INFLATED map
(the same one used by the Dijkstra node). Prints the exact coordinates
and checks that both points are in free space.

Usage:
    python3 pick_start_goal.py maps/F1tenth_Map_walled.yaml --radius 0.20

On-screen instructions:
    1. Click ONCE for the START (marked in green)
    2. Click ONCE for the GOAL (marked in red)
    3. Close the window - the coordinates are printed in the terminal
"""
import argparse
import os

import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt


def load_map_as_occupancy(yaml_path):
    with open(yaml_path, 'r') as f:
        meta = yaml.safe_load(f)

    yaml_dir = os.path.dirname(os.path.abspath(yaml_path))
    image_path = os.path.join(yaml_dir, meta['image'])

    img = Image.open(image_path).convert('L')  # grayscale
    pgm_array = np.array(img)  # row 0 = TOP of the image (PGM convention)

    # map_server flips vertically when loading, so that row 0 of the
    # OccupancyGrid = MINIMUM y (origin). We replicate that here.
    ros_array = np.flipud(pgm_array)

    # Simple threshold: black=occupied(100), white=free(0), gray=unknown(-1)
    grid = np.full(ros_array.shape, -1, dtype=np.int8)
    grid[ros_array < 50] = 100
    grid[ros_array > 200] = 0

    resolution = meta['resolution']
    origin = meta['origin']
    return grid, resolution, origin


def inflate(grid, resolution, robot_radius):
    occupied = (grid == 100) | (grid == -1)
    free_mask = ~occupied
    dist = distance_transform_edt(free_mask)
    radius_cells = robot_radius / resolution
    inflated = grid.copy()
    inflated[dist <= radius_cells] = 100
    return inflated


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('yaml_path')
    parser.add_argument('--radius', type=float, default=0.20)
    args = parser.parse_args()

    grid, resolution, origin = load_map_as_occupancy(args.yaml_path)
    inflated = inflate(grid, resolution, args.radius)

    height, width = grid.shape
    x_min, y_min = origin[0], origin[1]
    x_max = x_min + width * resolution
    y_max = y_min + height * resolution

    fig, ax = plt.subplots(figsize=(6, 16))
    # Here origin='lower' IS correct: we already flipped the array above,
    # so row 0 really corresponds to y_min.
    ax.imshow(inflated, cmap='gray_r', origin='lower',
              extent=[x_min, x_max, y_min, y_max], vmin=-1, vmax=100)
    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.set_title(f'Click 1 = START (green) | Click 2 = GOAL (red) | radius={args.radius}m')
    ax.grid(True, alpha=0.3)
    ax.set_xticks(np.arange(np.floor(x_min), np.ceil(x_max) + 1, 0.5))
    ax.set_yticks(np.arange(np.floor(y_min), np.ceil(y_max) + 1, 0.5))
    ax.tick_params(axis='both', labelsize=6)
    plt.tight_layout()

    print("Click on the figure: START first, then GOAL...")
    pts = plt.ginput(2, timeout=0)

    def world_to_grid(x, y):
        gx = int((x - x_min) / resolution)
        gy = int((y - y_min) / resolution)
        return gx, gy

    def is_free(x, y):
        gx, gy = world_to_grid(x, y)
        if not (0 <= gx < width and 0 <= gy < height):
            return False, None
        return inflated[gy, gx] < 50, inflated[gy, gx]

    labels = ['START', 'GOAL']
    colors = ['green', 'red']
    print("\n--- Result ---")
    for (x, y), label, color in zip(pts, labels, colors):
        free, val = is_free(x, y)
        status = "FREE" if free else f"OCCUPIED/INFLATED (value={val})"
        print(f"{label}: x={x:.3f}, y={y:.3f}  ->  {status}")
        ax.plot(x, y, 'o', color=color, markersize=10)

    plt.savefig('pick_result.png', dpi=150)
    print("\nImage saved as pick_result.png with the points marked.")
    plt.show()


if __name__ == '__main__':
    main()
