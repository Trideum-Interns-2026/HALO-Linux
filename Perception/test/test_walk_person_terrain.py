"""Terrain following for the animated person (Perception/scripts/walk_person.py): the heightmap
sampler and finding the heightmap in a Gazebo scene. No Gazebo or display needed."""
import importlib.util
import math
import os
import sys
import types

import pytest

SCRIPT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                      "scripts", "walk_person.py")


@pytest.fixture(scope="module")
def wp():
    # The terrain code needs no window; stub tkinter where python3-tk isn't installed (CI).
    saved = sys.modules.get("tkinter")
    if saved is None:
        try:
            import tkinter  # noqa: F401
        except ImportError:
            sys.modules["tkinter"] = types.ModuleType("tkinter")
    try:
        spec = importlib.util.spec_from_file_location("walk_person", SCRIPT)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    finally:
        if saved is None and isinstance(sys.modules.get("tkinter"), types.ModuleType) \
                and not hasattr(sys.modules["tkinter"], "Tk"):
            del sys.modules["tkinter"]
    return module


# 3x3 grid over 20 x 10 m centred on the origin: columns step 10 m in x, rows 5 m in y,
# top row is +y. Heights are distinct so a flipped or transposed lookup fails.
GRID = [[1.0, 2.0, 3.0],
        [4.0, 5.0, 6.0],
        [7.0, 8.0, 9.0]]


@pytest.mark.parametrize("x, y, z", [
    (0.0, 0.0, 5.0),      # centre
    (-10.0, 5.0, 1.0),    # top-left = (-x, +y)
    (10.0, 5.0, 3.0),     # top-right
    (-10.0, -5.0, 7.0),   # bottom-left = (-x, -y)
    (10.0, -5.0, 9.0),    # bottom-right
    (5.0, 0.0, 5.5),      # halfway between columns
    (0.0, 2.5, 3.5),      # halfway between rows
    (5.0, 2.5, 4.0),      # bilinear in both
])
def test_grid_points_and_bilinear(wp, x, y, z):
    hm = wp.Heightmap(GRID, (20.0, 10.0, 0.0), (0.0, 0.0, 0.0))
    assert hm.ground_z(x, y) == pytest.approx(z)


def test_origin_shifts_the_map(wp):
    hm = wp.Heightmap(GRID, (20.0, 10.0, 0.0), (-17.55, 1.09, 0.0))
    assert hm.ground_z(-17.55, 1.09) == pytest.approx(5.0)
    assert hm.ground_z(-27.55, 6.09) == pytest.approx(1.0)


@pytest.mark.parametrize("x, y, z", [(1e6, 0.0, 6.0), (-1e6, 0.0, 4.0), (0.0, 1e6, 2.0),
                                     (1e6, -1e6, 9.0)])
def test_outside_the_map_clamps_to_the_edge(wp, x, y, z):
    hm = wp.Heightmap(GRID, (20.0, 10.0, 0.0), (0.0, 0.0, 0.0))
    assert hm.ground_z(x, y) == pytest.approx(z)


def test_flat_ground_is_zero(wp):
    assert wp.FlatGround().ground_z(123.0, -45.0) == 0.0


@pytest.mark.parametrize("mode, top", [("I;16", 65535), ("L", 255)])
def test_from_image_scales_pixels_by_size_z_and_adds_origin_z(wp, tmp_path, mode, top):
    image = pytest.importorskip("PIL.Image")
    img = image.new(mode, (3, 3), 0)
    img.putpixel((2, 0), top)            # top-right pixel = full height
    img.putpixel((1, 1), top // 2 + 1)   # centre ~ half height
    path = tmp_path / "hm.png"
    img.save(path)
    hm = wp.Heightmap.from_image(str(path), (20.0, 10.0, 27.4), (0.0, 0.0, -1.81))
    assert hm.ground_z(10.0, 5.0) == pytest.approx(27.4 - 1.81)
    assert hm.ground_z(-10.0, -5.0) == pytest.approx(-1.81)
    assert hm.ground_z(0.0, 0.0) == pytest.approx(27.4 / 2 - 1.81, abs=0.1)


def scene_msgs():
    scene_pb2 = pytest.importorskip("gz.msgs10.scene_pb2")
    return scene_pb2


def test_finds_a_heightmap_in_a_nested_model(wp):
    scene = scene_msgs().Scene()
    outer = scene.model.add()
    outer.link.add().visual.add()                     # a plain visual first
    inner = outer.model.add()
    hm = inner.link.add().visual.add().geometry.heightmap
    hm.filename = "/abs/height_map.png"
    hm.size.x, hm.size.y, hm.size.z = 100.0, 50.0, 10.0
    found = wp.find_heightmap_geom(scene)
    assert found is not None and found.filename == "/abs/height_map.png"
    assert found.size.x == 100.0


def test_no_heightmap_means_none(wp):
    scene = scene_msgs().Scene()
    scene.model.add().link.add().visual.add().geometry.box.size.x = 1.0
    assert wp.find_heightmap_geom(scene) is None


def test_actor_pose_places_the_hips_by_facing_and_keeps_a_unit_quaternion(wp):
    anims = {"walk": {"root_t": [0.0, 1.0], "root_x": [0.0, 0.2], "root_y": [0.0, 0.0],
                      "root_z": [1.0, 1.1], "root_q": [[1, 0, 0, 0], [1, 0, 0, 0]]},
             "idle": {}}
    # facing +Y (90 deg): the clip's 0.1 m forward offset at t = 0.5 moves him along +Y
    hx, hy, up, q = wp.actor_pose(anims, 1.0, "walk", 0.5, 3.0, 4.0, math.pi / 2)
    assert (hx, hy, up) == pytest.approx((3.0, 4.1, 0.05))
    assert q == pytest.approx((math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4)))
    # a clip without hip keys: no offset, facing only
    assert wp.actor_pose(anims, 1.0, "idle", 0.3, 1.0, 2.0, 0.0) == (1.0, 2.0, 0.0, (1.0, 0, 0, 0))


# ---- mesh terrain (Big Spring Park): MeshGround, parse_obj, poses, resolve_uri ------------------

def square(x0, y0, x1, y1, z):
    """Two triangles covering the square, flat at height z."""
    return [[(x0, y0, z), (x1, y0, z), (x1, y1, z)], [(x0, y0, z), (x1, y1, z), (x0, y1, z)]]


def test_mesh_flat_triangle_pair(wp):
    ground = wp.MeshGround(square(0.0, 0.0, 4.0, 4.0, 2.0))
    for x, y in [(1.0, 1.0), (3.0, 1.0), (1.0, 3.0), (2.0, 2.0), (0.0, 0.0), (4.0, 4.0),
                 (4.0, 0.0), (0.0, 4.0)]:         # inside, on the diagonal, on the corners
        assert ground.ground_z(x, y) == pytest.approx(2.0), (x, y)
        assert ground.ground_z(x, y, 2.0) == pytest.approx(2.0), (x, y)


@pytest.mark.parametrize("x, y", [(-0.01, 1.0), (4.01, 1.0), (1.0, -0.01), (1.0, 4.01),
                                  (100.0, 100.0), (-50.0, -50.0)])
def test_mesh_no_surface_under_the_point(wp, x, y):
    ground = wp.MeshGround(square(0.0, 0.0, 4.0, 4.0, 2.0))
    assert ground.surfaces(x, y) == []
    assert ground.ground_z(x, y) == 0.0                 # spawning in a gap: zero
    assert ground.ground_z(x, y, 3.25) == 3.25          # walking into a gap: keep the height


@pytest.mark.parametrize("x, y, z", [(0.0, 0.0, 0.0), (2.0, 1.0, 1.0), (4.0, 3.0, 2.0),
                                     (3.5, 0.2, 1.75), (1.0, 3.9, 0.5)])
def test_mesh_slope(wp, x, y, z):
    sloped = [[(px, py, 0.5 * px) for px, py, _ in tri]
              for tri in square(0.0, 0.0, 4.0, 4.0, 0.0)]
    assert wp.MeshGround(sloped).ground_z(x, y) == pytest.approx(z)


@pytest.mark.parametrize("ref_z, expected", [
    (0.0, 0.5),      # the step is 0.5 m up: climbed
    (0.5, 0.5),
    (0.2, 0.5),
    (5.0, 5.0),      # standing on the roof
    (4.4, 5.0),      # exactly MAX_STEP_UP_M below the roof: climbed
    (4.39, 0.5),     # just too low for the roof: stays on the lower surface it can reach
])
def test_mesh_stacked_surfaces_with_a_reference_height(wp, ref_z, expected):
    tris = (square(0, 0, 4, 4, 0.0) + square(0, 0, 4, 4, 0.5) + square(0, 0, 4, 4, 5.0))
    ground = wp.MeshGround(tris)
    assert ground.surfaces(1.0, 0.5) == pytest.approx([0.0, 0.5, 5.0])
    assert ground.ground_z(1.0, 0.5, ref_z) == pytest.approx(expected)


@pytest.mark.parametrize("step, climbed", [(0.3, True), (0.6, True), (0.61, False),
                                           (2.0, False)])
def test_mesh_step_up_limit(wp, step, climbed):
    ground = wp.MeshGround(square(0, 0, 4, 4, 0.0) + square(0, 0, 4, 4, step))
    assert wp.MAX_STEP_UP_M == pytest.approx(0.6)
    assert ground.ground_z(1.0, 1.0, 0.0) == pytest.approx(step if climbed else 0.0)


def test_mesh_every_surface_too_high_keeps_the_reference_height(wp):
    ground = wp.MeshGround(square(0, 0, 4, 4, 8.0))     # he walked into a building's footprint
    assert ground.ground_z(1.0, 1.0, 1.0) == 1.0


def test_mesh_without_reference_picks_the_lowest_surface(wp):
    ground = wp.MeshGround(square(0, 0, 4, 4, 5.0) + square(0, 0, 4, 4, 0.0)
                           + square(0, 0, 4, 4, 11.0))
    assert ground.surfaces(1.0, 0.5) == pytest.approx([0.0, 5.0, 11.0])
    assert ground.ground_z(1.0, 1.0) == pytest.approx(0.0)
    assert ground.ground_z(1.0, 1.0, None) == pytest.approx(0.0)


def test_mesh_triangles_spanning_several_grid_cells(wp):
    cell = wp.MESH_CELL_M
    size = 10 * cell                                    # one triangle over about 50 cells
    big = [[(0.0, 0.0, 1.0), (size, 0.0, 1.0), (0.0, size, 1.0)]]
    ground = wp.MeshGround(big)
    for x, y in [(0.5, 0.5), (size - 2.0, 0.5), (0.5, size - 2.0), (size / 3, size / 3),
                 (cell, cell), (cell * 3 + 0.1, cell * 2 + 0.1)]:
        assert ground.ground_z(x, y) == pytest.approx(1.0), (x, y)
    assert ground.surfaces(size * 0.9, size * 0.9) == []     # past the hypotenuse
    assert ground.surfaces(size + cell, 0.5) == []


def test_mesh_triangles_in_negative_coordinates_and_across_zero(wp):
    ground = wp.MeshGround(square(-9.0, -7.0, 3.0, 5.0, 1.5))
    for x, y in [(-8.5, -6.5), (-0.1, -0.1), (0.1, 0.1), (2.9, 4.9), (-1.0, 2.0)]:
        assert ground.ground_z(x, y) == pytest.approx(1.5), (x, y)
    assert ground.surfaces(-9.5, 0.0) == []


def test_mesh_vertical_triangles_are_ignored(wp):
    wall = [[(0.0, 2.0, 0.0), (4.0, 2.0, 0.0), (0.0, 2.0, 6.0)],       # in the plane y = 2
            [(1.0, 0.0, 0.0), (1.0, 4.0, 0.0), (1.0, 0.0, 6.0)]]       # in the plane x = 1
    ground = wp.MeshGround(wall)
    for x, y in [(1.0, 2.0), (0.5, 2.0), (1.0, 1.0), (1.0, 3.0)]:
        assert ground.surfaces(x, y) == [], (x, y)
    assert ground.ground_z(1.0, 2.0, 0.7) == 0.7
    # a wall standing on a floor does not become a surface; the floor still is
    both = wp.MeshGround(wall + square(0, 0, 4, 4, 0.25))
    assert both.surfaces(1.0, 2.0) == pytest.approx([0.25])
    assert both.ground_z(1.0, 2.0, 0.25) == pytest.approx(0.25)


def test_mesh_accepts_a_numpy_array(wp):
    np = pytest.importorskip("numpy")
    ground = wp.MeshGround(np.array(square(0, 0, 4, 4, 2.0)))
    assert ground.ground_z(1.0, 1.0) == pytest.approx(2.0)


# -- parse_obj

def write_obj(tmp_path, text):
    path = tmp_path / "mesh.obj"
    path.write_text(text)
    return str(path)


def test_parse_obj_triangle(wp, tmp_path):
    path = write_obj(tmp_path, "# a comment\nv 0 0 0\nv 1 0 0\nv 0 1 0.5\nf 1 2 3\n")
    assert wp.parse_obj(path) == [((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.5))]


def test_parse_obj_quad_is_fanned_into_two_triangles(wp, tmp_path):
    path = write_obj(tmp_path, "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n")
    a, b, c, d = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (1.0, 1.0, 0.0), (0.0, 1.0, 0.0)]
    assert wp.parse_obj(path) == [(a, b, c), (a, c, d)]


def test_parse_obj_polygon_with_five_vertices_gives_three_triangles(wp, tmp_path):
    verts = "".join("v %d %d 0\n" % (i, i * i) for i in range(5))
    tris = wp.parse_obj(write_obj(tmp_path, verts + "f 1 2 3 4 5\n"))
    assert len(tris) == 3
    assert all(t[0] == (0.0, 0.0, 0.0) for t in tris)


def test_parse_obj_negative_indices_count_back_from_the_last_vertex(wp, tmp_path):
    text = ("v 0 0 0\nv 1 0 0\nv 0 1 0\nf -3 -2 -1\n"       # first face: the three so far
            "v 5 5 5\nf -4 -2 -1\n")                          # second: vertices 1, 3, 4
    tris = wp.parse_obj(write_obj(tmp_path, text))
    assert tris[0] == ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
    assert tris[1] == ((0.0, 0.0, 0.0), (0.0, 1.0, 0.0), (5.0, 5.0, 5.0))


def test_parse_obj_slash_tokens_use_only_the_vertex_index(wp, tmp_path):
    text = ("v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0 0\nvt 1 0\nvt 0 1\nvn 0 0 1\n"
            "f 1/1/1 2/2/1 3/3/1\nf 1//1 2//1 3//1\nf 1/1 2/2 3/3\n")
    tris = wp.parse_obj(write_obj(tmp_path, text))
    assert len(tris) == 3
    assert all(t == ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)) for t in tris)


def test_parse_obj_without_faces_is_empty(wp, tmp_path):
    assert wp.parse_obj(write_obj(tmp_path, "v 0 0 0\nvt 0 0\no thing\n")) == []
    assert wp.parse_obj(write_obj(tmp_path, "")) == []


def test_parse_obj_output_feeds_mesh_ground(wp, tmp_path):
    path = write_obj(tmp_path, "v 0 0 3\nv 4 0 3\nv 4 4 3\nv 0 4 3\nf 1 2 3 4\n")
    assert wp.MeshGround(wp.parse_obj(path)).ground_z(1.0, 2.0) == pytest.approx(3.0)


# -- quaternions, poses, transform_triangles

IDENTITY = (1.0, 0.0, 0.0, 0.0)
ROLL = 1.570796


def roll_q(angle=ROLL):
    return (math.cos(angle / 2), math.sin(angle / 2), 0.0, 0.0)


def yaw_q(angle):
    return (math.cos(angle / 2), 0.0, 0.0, math.sin(angle / 2))


def test_quat_rotate_identity_keeps_the_vector(wp):
    assert wp.quat_rotate(IDENTITY, (1.0, -2.0, 3.0)) == pytest.approx((1.0, -2.0, 3.0))


@pytest.mark.parametrize("v, expected", [
    ((0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),      # mesh +y -> world +z
    ((0.0, 0.0, 1.0), (0.0, -1.0, 0.0)),     # mesh +z -> world -y
    ((1.0, 0.0, 0.0), (1.0, 0.0, 0.0)),      # the roll axis does not move
    ((0.0, 2.0, 3.0), (0.0, -3.0, 2.0)),
])
def test_quat_rotate_roll_90_degrees(wp, v, expected):
    assert wp.quat_rotate(roll_q(), v) == pytest.approx(expected, abs=1e-5)


@pytest.mark.parametrize("v", [(1.0, 0.0, 0.0), (0.3, -4.0, 2.5)])
def test_quat_rotate_keeps_length(wp, v):
    q = wp.quat_mul(roll_q(0.7), yaw_q(1.9))
    assert math.dist((0, 0, 0), wp.quat_rotate(q, v)) == pytest.approx(math.dist((0, 0, 0), v))


def test_compose_translates_and_rotates_the_child(wp):
    parent = ((10.0, 20.0, 30.0), IDENTITY)
    child = ((1.0, 2.0, 3.0), IDENTITY)
    pos, q = wp.compose(parent, child)
    assert pos == pytest.approx((11.0, 22.0, 33.0))
    assert q == pytest.approx(IDENTITY)
    pos, q = wp.compose(((10.0, 0.0, 0.0), yaw_q(math.pi / 2)), ((1.0, 0.0, 0.0), IDENTITY))
    assert pos == pytest.approx((10.0, 1.0, 0.0), abs=1e-9)    # +x of the child is +y of the world
    assert q == pytest.approx(yaw_q(math.pi / 2))


def test_compose_multiplies_orientations_parent_first(wp):
    _, q = wp.compose(((0, 0, 0), yaw_q(0.4)), ((0, 0, 0), yaw_q(0.5)))
    assert q == pytest.approx(yaw_q(0.9))
    # parent roll, then the child's own yaw is applied in the rolled frame
    _, q = wp.compose(((0, 0, 0), roll_q()), ((0, 0, 0), yaw_q(math.pi / 2)))
    assert wp.quat_rotate(q, (1.0, 0.0, 0.0)) == pytest.approx((0.0, 0.0, 1.0), abs=1e-5)


def test_pose_tuple_unset_orientation_is_identity(wp):
    pose = types.SimpleNamespace(
        position=types.SimpleNamespace(x=1.0, y=2.0, z=3.0),
        orientation=types.SimpleNamespace(w=0.0, x=0.0, y=0.0, z=0.0))
    assert wp.pose_tuple(pose) == ((1.0, 2.0, 3.0), IDENTITY)
    pose.orientation = types.SimpleNamespace(w=0.5, x=0.5, y=0.5, z=0.5)
    assert wp.pose_tuple(pose) == ((1.0, 2.0, 3.0), (0.5, 0.5, 0.5, 0.5))


def test_transform_triangles_identity_pose_and_unit_scale_changes_nothing(wp):
    tris = [[(0.0, 0.0, 0.0), (1.0, 2.0, 3.0), (-1.0, 0.5, 2.0)]]
    out = wp.transform_triangles(tris, ((0.0, 0.0, 0.0), IDENTITY), (1.0, 1.0, 1.0))
    assert out[0] == pytest.approx(tris[0])


def test_transform_triangles_scales_before_placing(wp):
    tris = [[(1.0, 1.0, 1.0), (2.0, 0.0, 0.0), (0.0, 0.0, 0.0)]]
    out = wp.transform_triangles(tris, ((10.0, 20.0, 30.0), IDENTITY), (2.0, 3.0, 4.0))
    assert out[0][0] == pytest.approx((12.0, 23.0, 34.0))
    assert out[0][1] == pytest.approx((14.0, 20.0, 30.0))
    assert out[0][2] == pytest.approx((10.0, 20.0, 30.0))


def test_transform_triangles_roll_puts_mesh_y_up_in_the_world(wp):
    tris = [[(0.0, 0.0, 0.0), (0.0, 2.0, 0.0), (0.0, 0.0, 1.0)]]
    out = wp.transform_triangles(tris, ((5.0, 6.0, 7.0), roll_q()), (1.0, 1.0, 1.0))
    assert out[0][0] == pytest.approx((5.0, 6.0, 7.0), abs=1e-5)
    assert out[0][1] == pytest.approx((5.0, 6.0, 9.0), abs=1e-5)       # +y -> +z
    assert out[0][2] == pytest.approx((5.0, 5.0, 7.0), abs=1e-5)       # +z -> -y


def test_rolled_mesh_becomes_ground_in_the_world(wp):
    # a mesh floor at mesh y = 3 (the Big Spring chunks are exported y-up) after a 90 degree roll
    # lies flat at world z = 3 and covers world y = -mesh z
    floor = [[(0.0, 3.0, 0.0), (4.0, 3.0, 0.0), (0.0, 3.0, -4.0)]]
    placed = wp.transform_triangles(floor, ((0.0, 0.0, 0.0), roll_q()), (1.0, 1.0, 1.0))
    ground = wp.MeshGround(placed)
    assert ground.ground_z(1.0, 1.0) == pytest.approx(3.0, abs=1e-4)
    assert ground.surfaces(1.0, -1.0) == []                             # not mirrored


def test_mesh_triangles_in_world_reads_and_places_an_obj(wp, tmp_path):
    path = write_obj(tmp_path, "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n")
    out = wp.mesh_triangles_in_world(path, ((1.0, 1.0, 1.0), IDENTITY), (2.0, 2.0, 2.0))
    assert out[0] == pytest.approx([(1.0, 1.0, 1.0), (3.0, 1.0, 1.0), (1.0, 3.0, 1.0)])


# -- resolve_uri

def test_resolve_uri_file_scheme_and_absolute_path(wp, tmp_path):
    mesh = tmp_path / "a.obj"
    mesh.write_text("v 0 0 0\n")
    assert wp.resolve_uri("file://" + str(mesh), []) == str(mesh)
    assert wp.resolve_uri(str(mesh), []) == str(mesh)
    assert wp.resolve_uri("file://" + str(tmp_path / "nope.obj"), [str(tmp_path)]) is None
    assert wp.resolve_uri(str(tmp_path / "nope.obj"), [str(tmp_path)]) is None
    assert wp.resolve_uri(str(tmp_path), []) is None                    # a directory is no mesh


def test_resolve_uri_model_found_in_the_second_search_dir(wp, tmp_path):
    first, second = tmp_path / "one", tmp_path / "two"
    (first / "map").mkdir(parents=True)
    (second / "map").mkdir(parents=True)
    (second / "map" / "chunk.obj").write_text("v 0 0 0\n")
    assert wp.resolve_uri("model://map/chunk.obj", [str(first), str(second)]) == \
        os.path.join(str(second), "map", "chunk.obj")


def test_resolve_uri_first_search_dir_wins(wp, tmp_path):
    dirs = []
    for name in ("one", "two"):
        d = tmp_path / name
        (d / "map").mkdir(parents=True)
        (d / "map" / "chunk.obj").write_text("v 0 0 0\n")
        dirs.append(str(d))
    assert wp.resolve_uri("model://map/chunk.obj", dirs) == os.path.join(dirs[0], "map",
                                                                         "chunk.obj")


def test_resolve_uri_model_skips_empty_entries_and_missing_files(wp, tmp_path):
    assert wp.resolve_uri("model://map/chunk.obj", ["", None, str(tmp_path)]) is None
    assert wp.resolve_uri("model://map/chunk.obj", []) is None


# -- the optional third argument of the other grounds

def test_heightmap_and_flat_ground_accept_a_reference_height(wp):
    hm = wp.Heightmap(GRID, (20.0, 10.0, 0.0), (0.0, 0.0, 0.0))
    assert hm.ground_z(5.0, 2.5, 99.0) == pytest.approx(hm.ground_z(5.0, 2.5)) == \
        pytest.approx(4.0)
    assert hm.ground_z(5.0, 2.5, None) == pytest.approx(4.0)
    assert wp.FlatGround().ground_z(1.0, 2.0, 7.5) == 0.0
    assert wp.FlatGround().ground_z(1.0, 2.0, None) == 0.0
    assert wp.FlatGround().ground_z(1.0, 2.0) == 0.0
