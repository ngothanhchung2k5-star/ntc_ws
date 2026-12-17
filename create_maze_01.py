
from pathlib import Path

WORLD_DIR = (
    Path.home()
    / "linorobot2_ws/src/linorobot2/"
      "linorobot2_gazebo/worlds"
)

WORLD_FILE = WORLD_DIR / "maze_01.sdf"

WALL_HEIGHT = 0.5
WALL_THICKNESS = 0.1

walls = []


def add_wall(name, x, y, sx, sy):
    walls.append(f"""
      <link name="{name}">
        <pose>{x:.3f} {y:.3f} {WALL_HEIGHT / 2:.3f} 0 0 0</pose>

        <collision name="collision">
          <geometry>
            <box>
              <size>{sx:.3f} {sy:.3f} {WALL_HEIGHT:.3f}</size>
            </box>
          </geometry>
        </collision>

        <visual name="visual">
          <geometry>
            <box>
              <size>{sx:.3f} {sy:.3f} {WALL_HEIGHT:.3f}</size>
            </box>
          </geometry>
          <material>
            <ambient>0.55 0.55 0.58 1</ambient>
            <diffuse>0.65 0.65 0.68 1</diffuse>
          </material>
        </visual>
      </link>
    """)


# Outer boundary: 6 x 6 m
add_wall("outer_west", -2.95, 0, 0.1, 6.0)
add_wall("outer_east",  2.95, 0, 0.1, 6.0)
add_wall("outer_south", 0, -2.95, 6.0, 0.1)
add_wall("outer_north", 0,  2.95, 6.0, 0.1)


# Five horizontal barriers.
# Openings alternate between left and right.
barrier_y = [-2.0, -1.0, 0.0, 1.0, 2.0]
gap_centers = [-2.0, 2.0, -2.0, 2.0, -2.0]

x_min = -2.90
x_max = 2.90
gap_width = 0.8

for i, (y, gap_center) in enumerate(
    zip(barrier_y, gap_centers), start=1
):
    gap_left = gap_center - gap_width / 2
    gap_right = gap_center + gap_width / 2

    left_length = gap_left - x_min
    right_length = x_max - gap_right

    if left_length > 0:
        add_wall(
            f"barrier_{i}_left",
            (x_min + gap_left) / 2,
            y,
            left_length,
            WALL_THICKNESS
        )

    if right_length > 0:
        add_wall(
            f"barrier_{i}_right",
            (gap_right + x_max) / 2,
            y,
            right_length,
            WALL_THICKNESS
        )


world = f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="maze_01">

    <gravity>0 0 -9.8</gravity>

    <physics name="default_physics" type="ode">
      <max_step_size>0.01</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>100</real_time_update_rate>
    </physics>

    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>

    <plugin filename="gz-sim-user-commands-system"
            name="gz::sim::systems::UserCommands"/>

    <plugin filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"/>

    <plugin filename="gz-sim-sensors-system"
            name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <light name="sun" type="directional">
      <pose>0 0 10 0 0 0</pose>
      <cast_shadows>true</cast_shadows>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="ground">
        <collision name="collision">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>20 20</size>
            </plane>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>20 20</size>
            </plane>
          </geometry>
          <material>
            <ambient>0.8 0.8 0.8 1</ambient>
            <diffuse>0.8 0.8 0.8 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <model name="maze_walls">
      <static>true</static>
      {''.join(walls)}
    </model>

  </world>
</sdf>
"""

WORLD_DIR.mkdir(parents=True, exist_ok=True)
WORLD_FILE.write_text(world, encoding="utf-8")

print(f"Maze generated: {WORLD_FILE}")
print(f"Number of wall links: {len(walls)}")
