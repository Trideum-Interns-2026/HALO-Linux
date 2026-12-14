#!/usr/bin/env python3
"""
Generate a Gazebo Sim world with one model + one level per map chunk.

Assumes:
  - All chunk meshes (e.g. chunk_00.obj, chunk_01.obj ... plus their .mtl and
    texture images) live in ONE model folder:  <models>/my_map/meshes/
  - Chunks were exported from Blender in world coordinates with
    Forward = Y, Up = Z (so they line up when all placed at pose 0 0 0).

Usage (inside the container):
  pip install trimesh --break-system-packages
  python3 gen_levels.py /workspace/Worlds/my_map/meshes \
      --out /workspace/Worlds/my_world_levels.sdf \
      --buffer 30 --performer x500_0

Then run:
  gz sim /workspace/Worlds/my_world_levels.sdf --levels
"""
import argparse
import glob
import os

import trimesh

ap = argparse.ArgumentParser()
ap.add_argument("meshes_dir", help="folder containing the chunk mesh files")
ap.add_argument("--pattern", default="Chunk_*.obj",
                help="glob for chunk files (matches Chunk_-1_-1.obj, Chunk_0_2.obj, ...)")
ap.add_argument("--rot", nargs=3, type=float, default=[0, 0, 0],
                metavar=("ROLL", "PITCH", "YAW"),
                help="rotation in DEGREES applied to every chunk around the world origin, "
                     "e.g. --rot 90 0 0 if the map loads standing on its side")
ap.add_argument("--offset", nargs=3, type=float, default=[0, 0, 0],
                metavar=("X", "Y", "Z"),
                help="move the whole map by this many meters, e.g. --offset 0 0 5 raises it 5 m")
ap.add_argument("--auto-ground", action="store_true",
                help="raise/lower the map so its lowest point sits at z = 0 "
                     "(any --offset Z is added on top)")
ap.add_argument("--no-fix-mtl", action="store_true",
                help="don't rewrite absolute texture paths in .mtl files")
ap.add_argument("--model-folder", default="my_map",
                help="model folder name used in model:// URIs")
ap.add_argument("--world-name", default=None,
                help="Gazebo world name (default: the --out file name without .sdf; PX4 needs "
                     "them equal, since PX4_GZ_WORLD names both the file and the world)")
ap.add_argument("--out", default="my_world_levels.sdf")
# GPS reference of the world origin (PX4 GPS, Geolocation and Tracking read positions from it).
# Defaults: Big Spring Park, downtown Huntsville (approximate; set the exported map's real origin).
ap.add_argument("--lat", type=float, default=34.7293, help="latitude of the origin, deg")
ap.add_argument("--lon", type=float, default=-86.5869, help="longitude of the origin, deg")
ap.add_argument("--elev", type=float, default=186.0,
                help="elevation of the origin, m above the WGS84 ellipsoid")
ap.add_argument("--sky", default="skybox/kloofendal_48d_partly_cloudy_puresky_1k_cubemap.dds",
                help="sky cubemap (DDS, made by gen_skybox.py), relative to the Worlds folder; "
                     "'' for a plain background")
ap.add_argument("--buffer", type=float, default=30.0,
                help="meters around each level where it starts loading")
ap.add_argument("--z-pad", type=float, default=100.0,
                help="extra height added to each level box so a flying drone stays inside")
ap.add_argument("--performer", default="",
                help="model name of the robot (only if it is in this world file)")
args = ap.parse_args()
if args.world_name is None:
    args.world_name = os.path.splitext(os.path.basename(args.out))[0]

files = sorted(glob.glob(os.path.join(args.meshes_dir, args.pattern)))
if not files:
    raise SystemExit(f"No files matching {args.pattern} in {args.meshes_dir}")

def fix_mtl(mtl_path, meshes_dir):
    """Strip folders from texture paths (map_Kd /home/.../model.jpg -> model.jpg)
    so Gazebo looks for the texture next to the mesh. Warns if it's missing."""
    keys = ("map_Kd", "map_Ka", "map_Ks", "map_Ke", "map_d", "map_Bump", "bump", "norm")
    changed, out = False, []
    with open(mtl_path) as f:
        for line in f:
            parts = line.strip().split(None, 1)
            if len(parts) == 2 and parts[0] in keys:
                tex = os.path.basename(parts[1].strip().replace("\\", "/"))
                if tex != parts[1].strip():
                    changed = True
                if not os.path.exists(os.path.join(meshes_dir, tex)):
                    missing.add(tex)
                line = f"{parts[0]} {tex}\n"
            out.append(line)
    if changed:
        with open(mtl_path, "w") as f:
            f.writelines(out)
        fixed.append(os.path.basename(mtl_path))


missing, fixed = set(), []
if not args.no_fix_mtl:
    for mtl in sorted(glob.glob(os.path.join(args.meshes_dir, "*.mtl"))):
        fix_mtl(mtl, args.meshes_dir)
    if fixed:
        print(f"Fixed texture paths in {len(fixed)} .mtl file(s)")
    if missing:
        print("WARNING: these textures are referenced but NOT in the meshes folder:")
        for t in sorted(missing):
            print(f"   {t}   <- copy it into {args.meshes_dir}")
    print()

import math
roll, pitch, yaw = (math.radians(a) for a in args.rot)
# SDF poses use fixed-axis roll/pitch/yaw (X, then Y, then Z) == 'sxyz'
R = trimesh.transformations.euler_matrix(roll, pitch, yaw, "sxyz")
rot_str = f"{roll:.6f} {pitch:.6f} {yaw:.6f}"

# Pass 1: measure every chunk (after rotation)
chunks = []
for path in files:
    mesh = trimesh.load(path, force="mesh", process=False, skip_materials=True)
    mesh.apply_transform(R)  # measure the chunk as it will sit in Gazebo
    chunks.append((path, mesh.bounds.copy()))
    del mesh

# Work out the vertical/horizontal shift
ox, oy, oz = args.offset
if args.auto_ground:
    lowest = min(b[0][2] for _, b in chunks)
    oz += -lowest
    print(f"Auto-ground: lowest point was z={lowest:.2f} m -> shifting map up {-lowest:.2f} m")
print(f"Map offset applied: x={ox:.2f} y={oy:.2f} z={oz:.2f}\n")

# Pass 2: write models + levels
models_xml, levels_xml = [], []
for path, bounds in chunks:
    fname = os.path.basename(path)
    name = os.path.splitext(fname)[0]
    (xmin, ymin, zmin), (xmax, ymax, zmax) = bounds
    xmin, xmax, ymin, ymax = xmin + ox, xmax + ox, ymin + oy, ymax + oy
    zmin, zmax = zmin + oz, zmax + oz
    cx, cy = (xmin + xmax) / 2, (ymin + ymax) / 2
    sx, sy = xmax - xmin, ymax - ymin
    sz = (zmax - zmin) + args.z_pad
    cz = zmin + sz / 2
    uri = f"model://{args.model_folder}/meshes/{fname}"
    print(f"{name}: center=({cx:.1f}, {cy:.1f}) size=({sx:.1f} x {sy:.1f} m)")

    models_xml.append(f"""
    <model name="{name}">
      <static>true</static>
      <pose>{ox:.3f} {oy:.3f} {oz:.3f} {rot_str}</pose>
      <link name="link">
        <visual name="visual">
          <geometry><mesh><uri>{uri}</uri></mesh></geometry>
        </visual>
        <collision name="collision">
          <geometry><mesh><uri>{uri}</uri></mesh></geometry>
        </collision>
      </link>
    </model>""")

    levels_xml.append(f"""
      <level name="level_{name}">
        <pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>
        <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
        <buffer>{args.buffer}</buffer>
        <ref>{name}</ref>
      </level>""")

performer_xml = ""
if args.performer:
    performer_xml = f"""
      <performer name="perf_{args.performer}">
        <ref>{args.performer}</ref>
        <geometry><box><size>2 2 2</size></box></geometry>
      </performer>"""

sky = ""
if args.sky:
    sky = f"      <sky>\n        <cubemap_uri>{args.sky}</cubemap_uri>\n      </sky>\n"

world = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{args.world_name}">

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <!-- A world that lists its own plugins does not get PX4's server.config set: PX4's IMU,
         GPS, barometer, compass and contact sensors need these or the vehicle cannot arm. -->
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>
    <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>

    <!-- Same step as PX4's default world. -->
    <physics name="4ms" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{args.lat}</latitude_deg>
      <longitude_deg>{args.lon}</longitude_deg>
      <elevation>{args.elev}</elevation>
    </spherical_coordinates>

    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.7 0.8 1 1</background>
      <shadows>false</shadows>
{sky}    </scene>

    <!-- Sun: directional light from the south-east, high in the sky, with shadows off for speed. -->
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 100 0 0 0</pose>
      <diffuse>0.9 0.9 0.85 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
      <attenuation>
        <range>2000</range>
        <constant>0.9</constant>
        <linear>0.01</linear>
        <quadratic>0.001</quadratic>
      </attenuation>
      <direction>-0.5 0.4 -0.9</direction>
    </light>
{''.join(models_xml)}

    <!-- Levels: chunks load/unload as the performer approaches -->
    <plugin name="gz::sim" filename="dummy">{performer_xml}
{''.join(levels_xml)}
    </plugin>

  </world>
</sdf>
"""

with open(args.out, "w") as f:
    f.write(world)
print(f"\nWrote {args.out} with {len(files)} chunks/levels.")
print(f"Fly it: PX4_GZ_WORLDS={os.path.dirname(os.path.abspath(args.out))} "
      f"PX4_GZ_WORLD={args.world_name} fly   (needs {args.model_folder}/ on GZ_SIM_RESOURCE_PATH)")