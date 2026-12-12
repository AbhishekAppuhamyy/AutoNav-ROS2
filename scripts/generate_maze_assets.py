#!/usr/bin/env python3
"""
Generate Gazebo Maze World (.world), SDF Model (model.sdf, model.config),
and high-resolution Occupancy Grid Map (maze_map.pgm, maze_map.yaml)
for IE4060 Assignment 02: Autonomous Navigation of TurtleBot3 Burger in Gazebo (ROS 2 Jazzy).

Maze Geometry (Exact Match to Figure 1):
- 6 x 6 grid of 0.5 m x 0.5 m cells -> 3.0 m x 3.0 m total arena
- Centered at origin: x in [-1.5, +1.5], y in [-1.5, +1.5]
- Cell centers at: [-1.25, -0.75, -0.25, +0.25, +0.75, +1.25]
- Styled with a crisp white 6x6 tiled floor, subtle 0.5m grid lines, and two-tone
  architectural walls with dark top caps so Gazebo's 3D view matches Figure 1.
"""

from pathlib import Path
import numpy as np
from PIL import Image

REPO_ROOT = Path(__file__).resolve().parents[1]

WALL_THICKNESS = 0.04  # 4 cm wall thickness -> 0.46 m clear corridor width
WALL_HEIGHT = 0.50     # 50 cm wall height (detected by 2D LiDAR at z = 0.171 m)

# Exact 18 Wall segments matching Figure 1: (name, (cx, cy), (sx, sy))
HORIZONTAL_WALLS = [
    ("h_wall_1", (0.00,  1.50), (3.04, WALL_THICKNESS)),  # Top outer boundary (y = +1.50)
    ("h_wall_2", (0.25,  0.50), (1.50, WALL_THICKNESS)),  # Row 1|2, Col 2..4 (x in [-0.50, +1.00], y = +0.50)
    ("h_wall_3", (1.00,  0.00), (1.00, WALL_THICKNESS)),  # Row 2|3, Col 4..5 (x in [+0.50, +1.50], y =  0.00)
    ("h_wall_4", (-0.25, -0.50), (1.50, WALL_THICKNESS)), # Row 3|4, Col 1..3 (x in [-1.00, +0.50], y = -0.50)
    ("h_wall_5", (-1.25, -1.00), (0.50, WALL_THICKNESS)), # Row 4|5, Col 0    (x in [-1.50, -1.00], y = -1.00)
    ("h_wall_6", (0.25, -1.00), (1.50, WALL_THICKNESS)),  # Row 4|5, Col 2..4 (x in [-0.50, +1.00], y = -1.00)
    ("h_wall_7", (0.00, -1.50), (3.04, WALL_THICKNESS)),  # Bottom outer boundary (y = -1.50)
]

VERTICAL_WALLS = [
    ("v_wall_1",  (-1.50,  0.00), (WALL_THICKNESS, 3.04)), # Left outer boundary (x = -1.50)
    ("v_wall_2",  (-1.00,  0.25), (WALL_THICKNESS, 1.50)), # Col 0|1, Row 1..3 (x = -1.00, y in [-0.50, +1.00])
    ("v_wall_3",  (-0.50,  1.25), (WALL_THICKNESS, 0.50)), # Col 1|2, Row 0    (x = -0.50, y in [+1.00, +1.50])
    ("v_wall_4",  (-0.50,  0.25), (WALL_THICKNESS, 0.50)), # Col 1|2, Row 2    (x = -0.50, y in [ 0.00, +0.50])
    ("v_wall_5",  (0.00,   0.75), (WALL_THICKNESS, 0.50)), # Col 2|3, Row 1    (x =  0.00, y in [+0.50, +1.00])
    ("v_wall_6",  (0.00,  -0.25), (WALL_THICKNESS, 0.50)), # Col 2|3, Row 3    (x =  0.00, y in [-0.50,  0.00])
    ("v_wall_7",  (0.50,   1.25), (WALL_THICKNESS, 0.50)), # Col 3|4, Row 0    (x = +0.50, y in [+1.00, +1.50])
    ("v_wall_8",  (0.50,   0.25), (WALL_THICKNESS, 0.50)), # Col 3|4, Row 2    (x = +0.50, y in [ 0.00, +0.50])
    ("v_wall_9",  (1.00,   0.75), (WALL_THICKNESS, 0.50)), # Col 4|5, Row 1    (x = +1.00, y in [+0.50, +1.00])
    ("v_wall_10", (1.00,  -0.50), (WALL_THICKNESS, 1.00)), # Col 4|5, Row 3..4 (x = +1.00, y in [-1.00,  0.00])
    ("v_wall_11", (1.50,   0.00), (WALL_THICKNESS, 3.04)), # Right outer boundary (x = +1.50)
]

ALL_WALLS = HORIZONTAL_WALLS + VERTICAL_WALLS
OUTER_WALL_NAMES = {"h_wall_1", "h_wall_7", "v_wall_1", "v_wall_11"}


def format_floor_and_grid_links(indent="      "):
    """
    Create visual-only styled floor tile and 0.5 m grid lines matching Figure 1.
    No <collision> tags on the decorative grid lines so robot wheel physics remain 100% smooth.
    """
    lines = []
    # Crisp white-ivory arena floor tile (3.04m x 3.04m)
    lines.append(f"""{indent}<link name="arena_floor_visual">
{indent}  <pose>0.00 0.00 0.001 0 0 0</pose>
{indent}  <visual name="floor_tile">
{indent}    <geometry>
{indent}      <box><size>3.04 3.04 0.002</size></box>
{indent}    </geometry>
{indent}    <material>
{indent}      <ambient>0.95 0.96 0.98 1</ambient>
{indent}      <diffuse>0.95 0.96 0.98 1</diffuse>
{indent}      <specular>0.15 0.15 0.15 1</specular>
{indent}    </material>
{indent}  </visual>
{indent}</link>""")

    # Thin 0.50 m grid lines (visual-only) across x and y in {-1.0, -0.5, 0.0, +0.5, +1.0}
    grid_coords = [-1.00, -0.50, 0.00, 0.50, 1.00]
    for idx, c in enumerate(grid_coords, start=1):
        lines.append(f"""{indent}<link name="grid_line_x_{idx}">
{indent}  <pose>{c:.2f} 0.00 0.0022 0 0 0</pose>
{indent}  <visual name="v">
{indent}    <geometry><box><size>0.008 3.00 0.001</size></box></geometry>
{indent}    <material>
{indent}      <ambient>0.68 0.72 0.78 1</ambient>
{indent}      <diffuse>0.68 0.72 0.78 1</diffuse>
{indent}    </material>
{indent}  </visual>
{indent}</link>""")
        lines.append(f"""{indent}<link name="grid_line_y_{idx}">
{indent}  <pose>0.00 {c:.2f} 0.0022 0 0 0</pose>
{indent}  <visual name="v">
{indent}    <geometry><box><size>3.00 0.008 0.001</size></box></geometry>
{indent}    <material>
{indent}      <ambient>0.68 0.72 0.78 1</ambient>
{indent}      <diffuse>0.68 0.72 0.78 1</diffuse>
{indent}    </material>
{indent}  </visual>
{indent}</link>""")

    # Subtle start cell marker at (-0.75, -1.25)
    lines.append(f"""{indent}<link name="start_marker_visual">
{indent}  <pose>-0.75 -1.25 0.0025 0 0 0</pose>
{indent}  <visual name="start_pad">
{indent}    <geometry><cylinder><radius>0.11</radius><length>0.001</length></cylinder></geometry>
{indent}    <material>
{indent}      <ambient>0.18 0.65 0.38 1</ambient>
{indent}      <diffuse>0.18 0.65 0.38 1</diffuse>
{indent}    </material>
{indent}  </visual>
{indent}</link>""")
    return "\n".join(lines)


def format_wall_links(indent="      "):
    lines = []
    z_center = WALL_HEIGHT / 2.0
    cap_height = 0.016
    cap_z = WALL_HEIGHT / 2.0 + cap_height / 2.0

    for name, (cx, cy), (sx, sy) in ALL_WALLS:
        is_outer = name in OUTER_WALL_NAMES
        # Styled two-tone architectural walls: slate body + jet-black top cap (matching Figure 1 bold lines)
        body_color = "0.22 0.29 0.39 1" if is_outer else "0.30 0.38 0.49 1"
        cap_color = "0.06 0.08 0.12 1"
        base_color = "0.14 0.18 0.24 1"

        lines.append(f"""{indent}<link name="{name}">
{indent}  <pose>{cx:.2f} {cy:.2f} {z_center:.2f} 0 0 0</pose>
{indent}  <collision name="collision">
{indent}    <geometry>
{indent}      <box><size>{sx:.2f} {sy:.2f} {WALL_HEIGHT:.2f}</size></box>
{indent}    </geometry>
{indent}  </collision>
{indent}  <visual name="wall_body">
{indent}    <geometry>
{indent}      <box><size>{sx:.2f} {sy:.2f} {WALL_HEIGHT:.2f}</size></box>
{indent}    </geometry>
{indent}    <material>
{indent}      <ambient>{body_color}</ambient>
{indent}      <diffuse>{body_color}</diffuse>
{indent}      <specular>0.25 0.25 0.28 1</specular>
{indent}    </material>
{indent}  </visual>
{indent}  <visual name="wall_top_cap">
{indent}    <pose>0 0 {cap_z:.3f} 0 0 0</pose>
{indent}    <geometry>
{indent}      <box><size>{sx + 0.004:.3f} {sy + 0.004:.3f} {cap_height:.3f}</size></box>
{indent}    </geometry>
{indent}    <material>
{indent}      <ambient>{cap_color}</ambient>
{indent}      <diffuse>{cap_color}</diffuse>
{indent}      <specular>0.4 0.4 0.4 1</specular>
{indent}    </material>
{indent}  </visual>
{indent}  <visual name="wall_base_trim">
{indent}    <pose>0 0 {-z_center + 0.010:.3f} 0 0 0</pose>
{indent}    <geometry>
{indent}      <box><size>{sx + 0.006:.3f} {sy + 0.006:.3f} 0.020</size></box>
{indent}    </geometry>
{indent}    <material>
{indent}      <ambient>{base_color}</ambient>
{indent}      <diffuse>{base_color}</diffuse>
{indent}    </material>
{indent}  </visual>
{indent}</link>""")
    return "\n".join(lines)


def generate_world_and_sdf():
    worlds_dir = REPO_ROOT / "src" / "maze_world" / "worlds"
    model_dir = REPO_ROOT / "src" / "maze_world" / "models" / "maze"
    worlds_dir.mkdir(parents=True, exist_ok=True)
    model_dir.mkdir(parents=True, exist_ok=True)

    floor_links_world = format_floor_and_grid_links(indent="      ")
    wall_links_world = format_wall_links(indent="      ")

    world_xml = f"""<?xml version="1.0"?>
<sdf version="1.8">
  <world name="maze_world">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <!-- Gazebo Harmonic System Plugins (required for physics, spawning, LiDAR & IMU) -->
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <!-- Directional Sun Light -->
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.90 0.90 0.92 1</diffuse>
      <specular>0.25 0.25 0.25 1</specular>
      <attenuation>
        <range>1000</range>
        <constant>0.9</constant>
        <linear>0.01</linear>
        <quadratic>0.001</quadratic>
      </attenuation>
      <direction>-0.35 0.15 -0.92</direction>
    </light>

    <!-- Ground Plane -->
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
          <material>
            <ambient>0.78 0.80 0.84 1</ambient>
            <diffuse>0.78 0.80 0.84 1</diffuse>
            <specular>0.1 0.1 0.1 1</specular>
          </material>
        </visual>
      </link>
    </model>

    <!-- Figure 1 Robot Maze (6x6 Grid, 0.5m Cells, 3.0m x 3.0m) -->
    <model name="maze">
      <static>true</static>
{floor_links_world}
{wall_links_world}
    </model>

    <scene>
      <ambient>0.72 0.74 0.78 1</ambient>
      <background>0.86 0.89 0.94 1</background>
      <shadows>true</shadows>
    </scene>

    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>0.0 -2.1 4.3 0.0 1.12 1.5708</pose>
        <view_controller>orbit</view_controller>
      </camera>
    </gui>
  </world>
</sdf>
"""
    (worlds_dir / "maze.world").write_text(world_xml, encoding="utf-8")

    model_sdf = f"""<?xml version="1.0"?>
<sdf version="1.8">
  <model name="maze">
    <static>true</static>
{format_floor_and_grid_links(indent="    ")}
{format_wall_links(indent="    ")}
  </model>
</sdf>
"""
    (model_dir / "model.sdf").write_text(model_sdf, encoding="utf-8")

    model_config = """<?xml version="1.0"?>
<model>
  <name>maze</name>
  <version>1.0</version>
  <sdf version="1.8">model.sdf</sdf>
  <author>
    <name>IE4060 Robotics Project Team</name>
    <email>ie4060@sliit.lk</email>
  </author>
  <description>
    Custom 6x6 maze environment (0.5 m cell width, 3.0 m x 3.0 m total size)
    as specified in Figure 1 of the IE4060 Robotics and Intelligent Systems assignment.
  </description>
</model>
"""
    (model_dir / "model.config").write_text(model_config, encoding="utf-8")


def generate_occupancy_map():
    """
    Generate occupancy grid map at 0.02 m/pixel resolution over [-3.2, +3.2] x [-3.2, +3.2]
    (320 x 320 pixels) so that:
      1. 0.5 m corridors have 23 pixels of free clearance, and
      2. NavfnPlanner's hardcoded `max_cycles = nx * 4` (320 * 4 = 1280 steps) can trace
         even the longest winding paths across the entire 6x6 maze without aborting.
    """
    maps_dir = REPO_ROOT / "src" / "maze_navigation" / "maps"
    maps_dir.mkdir(parents=True, exist_ok=True)

    res = 0.02
    x_min, x_max = -3.2, 3.2
    y_min, y_max = -3.2, 3.2
    width = int(round((x_max - x_min) / res))   # 320
    height = int(round((y_max - y_min) / res))  # 320

    # Initialize unknown exterior (205), free interior (254), occupied walls (0)
    grid = np.full((height, width), 205, dtype=np.uint8)

    xs = x_min + (np.arange(width) + 0.5) * res
    ys = y_max - (np.arange(height) + 0.5) * res  # top row is y_max
    xx, yy = np.meshgrid(xs, ys)

    inside_maze = (xx >= -1.50) & (xx <= 1.50) & (yy >= -1.50) & (yy <= 1.50)
    grid[inside_maze] = 254

    for _, (cx, cy), (sx, sy) in ALL_WALLS:
        in_wall = (
            (xx >= cx - sx / 2.0) & (xx <= cx + sx / 2.0) &
            (yy >= cy - sy / 2.0) & (yy <= cy + sy / 2.0)
        )
        grid[in_wall] = 0

    Image.fromarray(grid, mode="L").save(maps_dir / "maze_map.pgm")

    map_yaml = f"""image: maze_map.pgm
mode: trinary
resolution: {res:.2f}
origin: [{x_min:.1f}, {y_min:.1f}, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
"""
    (maps_dir / "maze_map.yaml").write_text(map_yaml, encoding="utf-8")


if __name__ == "__main__":
    generate_world_and_sdf()
    generate_occupancy_map()
    print("Generated styled maze.world, model.sdf, model.config, maze_map.pgm, and maze_map.yaml successfully.")
