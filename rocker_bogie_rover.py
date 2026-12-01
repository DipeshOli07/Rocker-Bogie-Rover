import bpy
import math
import os
import csv
import random
from mathutils import Vector, Matrix

# ==========================================================
# ROCKER-BOGIE ROVER | FINAL BUILD
# Author: Dipesh Oli
#
# One script that builds the whole scene: an obstacle-course terrain, a
# six-wheeled rover with a rocker-bogie suspension, its electronics bay
# (ESP32, motor drivers, battery, radios, sensors, wiring), placement labels,
# dimension drawings, cameras, lights, and a 300-frame driving animation.
#
# HOW TO RUN (Blender 4.x / 5.x):
#   1. Open Blender, switch to the "Scripting" workspace.
#   2. Text > Open > choose this file, then click "Run Script" (play button).
#   3. Press Space in the 3D viewport to play the animation.
#   Running it again first deletes the old scene, so it is safe to re-run.
#   Tested on Blender 5.0.1 (headless). Uses standard API calls only.
#
# UNITS: 1 Blender unit = 10 cm (the scene is set to centimetres), so the
# chassis is 33 x 15 cm and the wheels are 11.6 cm across.
#
# THE SUSPENSION (one side; the other side is a mirror image)
#
#            body  ======[P]======            P = rocker pivot on the body
#                         /      \
#            rocker  ----/--------\-----> F    F = front wheel
#                       /
#                     [B]  <- bogie pivot (at the rear end of the rocker)
#                     /  \
#              bogie /    \
#                  R        M              R = rear wheel, M = middle wheel
#
#  - The BOGIE (B-M, B-R) is a rigid triangle that swings about B.
#  - The ROCKER (B-F) is a rigid arm that swings about B as well; the body
#    is carried at P on the rocker, and a DIFFERENTIAL BAR joins the left
#    and right rocker pivots (the body tilts with the rockers).
#  - Every frame the script solves the two joint angles (bogie angle beta,
#    rocker angle alpha) so that ALL THREE wheels touch the ground while
#    all arm lengths stay exactly the same.
#
# OPTIONAL ENVIRONMENT VARIABLES (only for running Blender from a terminal):
#   ROVER_CSV          write a per-frame log (joint angles, clearance) to a CSV
#   ROVER_BLEND        save the finished scene to this .blend path
#   ROVER_RENDER_DIR   also render preview images (uses Cycles on the CPU)
#   ROVER_PCT, ROVER_SAMPLES, ROVER_PERSP_FRAMES, ROVER_SIDE_FRAMES, ROVER_ONLY
#                      render size / quality / which frames and shots
# ==========================================================

# ---------------- USER SETTINGS ----------------
FRAME_START, FRAME_END = 1, 300
FPS = 24
X_START, X_END = -10.5, 12.0    # travel of the bogie pivot B
WHEEL_RADIUS = 0.58             # outer radius (tyre + lugs)
TIRE_RADIUS = 0.54              # tyre body radius (lugs add 0.04)
WHEEL_WIDTH = 0.38
WHEEL_Y = 1.75                  # wheel centre distance from centreline
MOTOR_STACK = 0.48              # gearbox + motor + encoder length beside each wheel
MOTOR_Y0 = WHEEL_Y - WHEEL_WIDTH / 2 - MOTOR_STACK   # inner end of the motor stack

# Rocker-bogie geometry (metres), measured from the bogie pivot B
H_B = 0.50                      # wheel-centre line is H_B below B at rest
BOGIE_HALF = 0.90               # B -> middle wheel / rear wheel (forward/back)
ROCKER_X = 2.70                 # B -> front wheel (forward)
PIV_X = 0.95                    # B -> body pivot P along the rocker
BODY_LIFT = 0.70                # chassis centre sits this far above P
Y_ROCKER, Y_BOGIE = 0.86, 0.99  # side positions of the arms

# Optional headless outputs (leave unset when running in the GUI)
CSV_PATH = os.environ.get("ROVER_CSV")
RENDER_DIR = os.environ.get("ROVER_RENDER_DIR")
SAVE_BLEND = os.environ.get("ROVER_BLEND")

# ==========================================================
# 1. RESET SCENE (also removes leftovers from earlier runs)
# ==========================================================
if bpy.context.object and bpy.context.object.mode != 'OBJECT':
    bpy.ops.object.mode_set(mode='OBJECT')
bpy.ops.object.select_all(action='SELECT')
bpy.ops.object.delete(use_global=False)

for coll in (bpy.data.meshes, bpy.data.materials,
             bpy.data.cameras, bpy.data.lights):
    for block in list(coll):
        if block.users == 0:
            coll.remove(block)

try:  # linear interpolation for new keys, if the preference exists
    bpy.context.preferences.edit.keyframe_new_interpolation_type = 'LINEAR'
except Exception:
    pass


# ==========================================================
# 2. MATERIALS
# ==========================================================
def make_material(name, color, metallic=0.0, roughness=0.45,
                  emission=None, strength=0.0, alpha=1.0):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*color, alpha)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf:
        if alpha < 1.0:
            bsdf.inputs["Alpha"].default_value = alpha
            for attr, val in (("surface_render_method", "BLENDED"), ("blend_method", "BLEND")):
                try:
                    setattr(mat, attr, val)
                except Exception:
                    pass
        bsdf.inputs["Base Color"].default_value = (*color, 1.0)
        bsdf.inputs["Metallic"].default_value = metallic
        bsdf.inputs["Roughness"].default_value = roughness
        if emission is not None:
            try:
                bsdf.inputs["Emission Color"].default_value = (*emission, 1.0)
                bsdf.inputs["Emission Strength"].default_value = strength
            except KeyError:
                pass
    return mat


def make_terrain_material():
    """Earth colour that gets lighter with height (dark valleys, pale ridges)."""
    mat = make_material("Terrain | Earth", (0.34, 0.25, 0.16), 0.0, 0.95)
    try:
        nodes, links = mat.node_tree.nodes, mat.node_tree.links
        bsdf = nodes.get("Principled BSDF")
        geo = nodes.new("ShaderNodeNewGeometry")
        sep = nodes.new("ShaderNodeSeparateXYZ")
        rng = nodes.new("ShaderNodeMapRange")
        ramp = nodes.new("ShaderNodeValToRGB")
        rng.inputs["From Min"].default_value = 0.0
        rng.inputs["From Max"].default_value = 0.9
        links.new(geo.outputs["Position"], sep.inputs["Vector"])
        links.new(sep.outputs["Z"], rng.inputs["Value"])
        links.new(rng.outputs["Result"], ramp.inputs["Fac"])
        links.new(ramp.outputs["Color"], bsdf.inputs["Base Color"])
        ramp.color_ramp.elements[0].color = (0.30, 0.21, 0.13, 1.0)
        ramp.color_ramp.elements[1].color = (0.56, 0.44, 0.30, 1.0)
    except Exception as err:
        print("Terrain colour ramp skipped:", err)
    return mat


MAT_CHASSIS = make_material("Chassis | Deep Blue", (0.06, 0.22, 0.52), 0.45, 0.35)
MAT_METAL = make_material("Suspension | Aluminum", (0.65, 0.70, 0.75), 0.80, 0.35)
MAT_ORANGE = make_material("Safety Details | Orange", (1.0, 0.25, 0.035), 0.10, 0.35)
MAT_RUBBER = make_material("Tires | Rubber", (0.025, 0.03, 0.04), 0.0, 0.85)
MAT_LUG = make_material("Tire Lugs | Rubber", (0.09, 0.095, 0.105), 0.0, 0.9)
MAT_TERRAIN = make_terrain_material()
MAT_BASE = make_material("Foundation | Dark", (0.15, 0.16, 0.18), 0.0, 0.8)
MAT_GLASS = make_material("Camera Lens | Dark", (0.02, 0.03, 0.05), 0.9, 0.1)
MAT_PANEL = make_material("Solar Panel | Blue", (0.02, 0.06, 0.22), 0.6, 0.2)
MAT_WHITE = make_material("Dish | White", (0.88, 0.89, 0.91), 0.2, 0.4)
MAT_DARK = make_material("Dark Metal", (0.07, 0.075, 0.085), 0.7, 0.4)
MAT_LIGHT = make_material("Headlight | Emissive", (1.0, 0.95, 0.8), 0.0, 0.3,
                          emission=(1.0, 0.92, 0.7), strength=8.0)
MAT_ROCK = make_material("Boulder | Rock", (0.30, 0.27, 0.24), 0.0, 0.95)
MAT_PCB_GREEN = make_material("PCB | Green", (0.02, 0.28, 0.09), 0.1, 0.45)
MAT_PCB_RED = make_material("PCB | Red", (0.55, 0.03, 0.03), 0.1, 0.45)
MAT_PCB_BLUE = make_material("PCB | Blue", (0.03, 0.12, 0.55), 0.1, 0.45)
MAT_SILVER = make_material("Silver Metal", (0.78, 0.80, 0.83), 0.95, 0.25)
MAT_BLACK = make_material("Black Plastic", (0.015, 0.015, 0.02), 0.0, 0.5)
MAT_GOLD = make_material("Gold / Brass", (0.85, 0.62, 0.15), 0.9, 0.3)
MAT_CELL = make_material("Li-ion Cell | Blue", (0.05, 0.18, 0.60), 0.2, 0.4)
MAT_TERMINAL = make_material("Terminal Block | Blue", (0.05, 0.25, 0.85), 0.0, 0.5)
MAT_RED = make_material("Red Switch", (0.8, 0.05, 0.05), 0.0, 0.4)
MAT_CLEAR = make_material("Clear Acrylic Lid", (0.75, 0.85, 0.95), 0.0, 0.1, alpha=0.22)
MAT_LED_CLEAR = make_material("IR LED | Clear", (0.88, 0.92, 1.0), 0.0, 0.1)
MAT_LED_R = make_material("LED | Red", (1.0, 0.05, 0.05), 0.0, 0.3, emission=(1, 0.05, 0.05), strength=6.0)
MAT_LED_G = make_material("LED | Green", (0.05, 1.0, 0.1), 0.0, 0.3, emission=(0.05, 1, 0.1), strength=6.0)
MAT_LED_B = make_material("LED | Blue", (0.1, 0.3, 1.0), 0.0, 0.3, emission=(0.1, 0.3, 1), strength=6.0)
MAT_TEXT = make_material("Label Text", (0.02, 0.03, 0.08), 0.0, 0.6)
MAT_PAPER = make_material("Label Backing", (1.0, 1.0, 1.0), 0.0, 0.9, alpha=0.6)
MAT_WIRE_R = make_material("Wire | Red", (0.85, 0.05, 0.05), 0.0, 0.5)
MAT_WIRE_K = make_material("Wire | Black", (0.02, 0.02, 0.025), 0.0, 0.5)
MAT_WIRE_Y = make_material("Wire | Yellow", (0.95, 0.8, 0.05), 0.0, 0.5)
MAT_WIRE_G = make_material("Wire | Green", (0.05, 0.65, 0.12), 0.0, 0.5)
MAT_WIRE_B = make_material("Wire | Blue", (0.08, 0.25, 0.9), 0.0, 0.5)
MAT_WIRE_O = make_material("Wire | Orange", (1.0, 0.45, 0.05), 0.0, 0.5)
MAT_LEADER = make_material("Label Leader", (0.9, 0.2, 0.05), 0.0, 0.5, emission=(0.9, 0.2, 0.05), strength=1.5)


# ==========================================================
# 3. TERRAIN (obstacle course) + WHEEL CLEARANCE (pure maths)
# ==========================================================
#   x = -6.0   narrow rock ridge
#   x = -3.0   hill
#   x =  0.5   tall hill (highest bump)
#   x =  3.3   hill
#   x =  4.6 - 5.8   ramp up to a raised platform (0.55 m)
#   x =  5.8 - 8.0   platform
#   x =  8.0 - 9.2   ramp down
#   x = 10.4   final sharp rock ridge
BUMPS = [(-6.0, 0.45, 0.55), (-3.0, 0.65, 1.0), (0.5, 0.85, 1.2),
         (3.3, 0.60, 0.9), (10.4, 0.50, 0.40)]       # (centre, height, width)
PLATFORM_HEIGHT = 0.55


def smoothstep(a, b, x):
    t = min(1.0, max(0.0, (x - a) / (b - a)))
    return t * t * (3.0 - 2.0 * t)


def terrain_height(x):
    h = sum(a * math.exp(-((x - c) / w) ** 2) for c, a, w in BUMPS)
    h += PLATFORM_HEIGHT * (smoothstep(4.6, 5.8, x) - smoothstep(8.0, 9.2, x))
    return h


def wheel_center_height(x, samples=81):
    """Lowest wheel-centre height at x so the wheel circle just
    touches (never penetrates) the terrain."""
    best = -999.0
    for i in range(samples):
        dx = -WHEEL_RADIUS + 2.0 * WHEEL_RADIUS * i / (samples - 1)
        circle = math.sqrt(max(0.0, WHEEL_RADIUS ** 2 - dx ** 2))
        best = max(best, terrain_height(x + dx) + circle)
    return best + 0.025


# --- fast look-up table of the wheel-centre height (ground "offset curve") ---
LUT_X0, LUT_DX = -18.0, 0.005
LUT = [wheel_center_height(LUT_X0 + i * LUT_DX) for i in range(int(36.0 / LUT_DX) + 2)]


def zc(x):
    f = (x - LUT_X0) / LUT_DX
    i = max(0, min(len(LUT) - 2, int(f)))
    t = f - i
    return LUT[i] * (1 - t) + LUT[i + 1] * t


def find_root(f, lo, hi, guess, n=160):
    """Scan [lo, hi] for sign changes of f, refine each by bisection and
    return the root closest to `guess` (keeps the motion continuous)."""
    xs = [lo + (hi - lo) * i / n for i in range(n + 1)]
    vals = [f(x) for x in xs]
    roots = []
    for i in range(n):
        if vals[i] * vals[i + 1] < 0:
            a, b, fa = xs[i], xs[i + 1], vals[i]
            for _ in range(40):
                m = 0.5 * (a + b)
                fm = f(m)
                if fa * fm <= 0:
                    b = m
                else:
                    a, fa = m, fm
            roots.append(0.5 * (a + b))
    return min(roots, key=lambda r: abs(r - guess)) if roots else None


def solve_pose(x_b, beta_guess=0.0, alpha_guess=0.0):
    """x_b = x of the bogie pivot B. Returns every joint and wheel position.
    beta  = bogie angle (world), alpha = rocker angle (world), both radians,
    positive = front end up."""
    # 1) BOGIE: find beta (and the height of B) so that the middle and rear
    #    wheels both rest on the ground
    def f_bogie(beta):
        c, s = math.cos(beta), math.sin(beta)
        x_m, x_r = x_b + BOGIE_HALF * c + H_B * s, x_b - BOGIE_HALF * c + H_B * s
        return 2 * BOGIE_HALF * s - (zc(x_m) - zc(x_r))

    beta = find_root(f_bogie, -0.8, 0.8, beta_guess)
    if beta is None:
        beta = beta_guess
    c, s = math.cos(beta), math.sin(beta)
    x_m, x_r = x_b + BOGIE_HALF * c + H_B * s, x_b - BOGIE_HALF * c + H_B * s
    z_b = zc(x_m) - (BOGIE_HALF * s - H_B * c)
    z_m = z_b + BOGIE_HALF * s - H_B * c
    z_r = z_b - BOGIE_HALF * s - H_B * c

    # 2) ROCKER: find alpha so the front wheel rests on the ground
    def f_rocker(alpha):
        ca, sa = math.cos(alpha), math.sin(alpha)
        return (z_b + ROCKER_X * sa - H_B * ca) - zc(x_b + ROCKER_X * ca + H_B * sa)

    alpha = find_root(f_rocker, -0.9, 0.9, alpha_guess)
    if alpha is None:
        alpha = alpha_guess
    ca, sa = math.cos(alpha), math.sin(alpha)
    x_f = x_b + ROCKER_X * ca + H_B * sa
    z_f = z_b + ROCKER_X * sa - H_B * ca

    # 3) BODY: carried at pivot P on the rocker; tilts with the rocker
    p_z = -H_B * PIV_X / ROCKER_X
    x_p = x_b + PIV_X * ca - p_z * sa
    z_p = z_b + PIV_X * sa + p_z * ca
    body = (x_p - BODY_LIFT * sa, z_p + BODY_LIFT * ca)
    return {"B": (x_b, z_b), "R": (x_r, z_r), "M": (x_m, z_m), "F": (x_f, z_f),
            "alpha": alpha, "beta": beta, "P": (x_p, z_p), "body": body}


# ==========================================================
# 4. GEOMETRY HELPERS
# ==========================================================
def smooth(obj):
    try:
        bpy.ops.object.shade_smooth_by_angle(angle=math.radians(40))
    except Exception:
        pass


def create_cube(name, location, dimensions, material, bevel=0.05):
    bpy.ops.mesh.primitive_cube_add(size=1, location=location)
    obj = bpy.context.object
    obj.name = name
    obj.dimensions = dimensions
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    if bevel > 0:
        mod = obj.modifiers.new("Rounded Edges", "BEVEL")
        mod.width = bevel
        mod.segments = 3
        smooth(obj)
    obj.data.materials.append(material)
    return obj


def create_cylinder(name, radius, depth, material, axis='Z', verts=32):
    """Cylinder whose MESH axis is Z (default), Y or X.
    Object rotation stays zero so it can be animated cleanly."""
    bpy.ops.mesh.primitive_cylinder_add(vertices=verts, radius=radius, depth=depth)
    obj = bpy.context.object
    obj.name = name
    if axis == 'Y':
        obj.rotation_euler = (math.pi / 2, 0, 0)
    elif axis == 'X':
        obj.rotation_euler = (0, math.pi / 2, 0)
    if axis in ('X', 'Y'):
        bpy.ops.object.transform_apply(location=False, rotation=True, scale=False)
    obj.data.materials.append(material)
    smooth(obj)
    return obj


def create_sphere(name, radius, material):
    bpy.ops.mesh.primitive_uv_sphere_add(radius=radius, segments=24, ring_count=12)
    obj = bpy.context.object
    obj.name = name
    obj.data.materials.append(material)
    smooth(obj)
    return obj


def attach(child, parent, loc, rot=(0, 0, 0)):
    child.parent = parent
    child.location = loc
    child.rotation_euler = rot


def arm_link(name, parent, start, angle_deg, length, radius, material):
    """Static cylinder link of the robotic arm, in the chassis' local space.
    angle_deg tilts the link in the X-Z plane (90 = forward, 180 = down)."""
    a = math.radians(angle_deg)
    d = Vector((math.sin(a), 0, math.cos(a)))
    centre = Vector(start) + d * (length / 2)
    link = create_cylinder(name, radius, length, material)
    attach(link, parent, centre, (0, a, 0))
    return Vector(start) + d * length, d


_prev_quat = {}


def key_loc_euler(obj, frame):
    obj.keyframe_insert(data_path="location", frame=frame)
    obj.keyframe_insert(data_path="rotation_euler", frame=frame)


def place_beam(obj, a, b, frame):
    """Unit-length cylinder (mesh axis Z) stretched between two points.
    Length is animated through SCALE, because a mesh cannot be keyed."""
    a, b = Vector(a), Vector(b)
    d = b - a
    obj.location = (a + b) / 2
    obj.scale = (1, 1, d.length)
    obj.rotation_mode = 'QUATERNION'
    q = d.to_track_quat('Z', 'Y')
    prev = _prev_quat.get(obj.name)
    if prev is not None and q.dot(prev) < 0:
        q.negate()                      # keep quaternion continuous
    _prev_quat[obj.name] = q.copy()
    obj.rotation_quaternion = q
    obj.keyframe_insert(data_path="location", frame=frame)
    obj.keyframe_insert(data_path="rotation_quaternion", frame=frame)
    obj.keyframe_insert(data_path="scale", frame=frame)


# ==========================================================
# 5. TERRAIN MESH + FOUNDATION + BOULDERS
# ==========================================================
NX, NY = 320, 36
X_MIN, X_MAX, Y_MIN, Y_MAX = -16, 16, -5, 5

verts, faces = [], []
for i in range(NX + 1):
    x = X_MIN + (X_MAX - X_MIN) * i / NX
    for j in range(NY + 1):
        y = Y_MIN + (Y_MAX - Y_MIN) * j / NY
        verts.append((x, y, terrain_height(x)))

for i in range(NX):
    for j in range(NY):
        a = i * (NY + 1) + j
        b = a + 1
        c = (i + 1) * (NY + 1) + j + 1
        d = (i + 1) * (NY + 1) + j
        faces.append((a, d, c, b))      # counter-clockwise => normals point UP

# Vertical side walls so the terrain is a solid slab (visible in side views)
BASE_Z = -0.002
for j, flip in ((0, False), (NY, True)):
    top_idx = [i * (NY + 1) + j for i in range(NX + 1)]
    bot_idx = []
    for i in range(NX + 1):
        x, y, _ = verts[top_idx[i]]
        verts.append((x, y, BASE_Z))
        bot_idx.append(len(verts) - 1)
    for i in range(NX):
        quad = (top_idx[i], bot_idx[i], bot_idx[i + 1], top_idx[i + 1])
        faces.append(quad[::-1] if flip else quad)

terrain_mesh = bpy.data.meshes.new("Terrain Surface Mesh")
terrain_mesh.from_pydata(verts, [], faces)
terrain_mesh.update()
terrain_obj = bpy.data.objects.new("Uneven Terrain", terrain_mesh)
bpy.context.collection.objects.link(terrain_obj)
terrain_obj.data.materials.append(MAT_TERRAIN)
for p in terrain_mesh.polygons:
    p.use_smooth = True

create_cube("Terrain Foundation", (0, 0, -0.252), (32, 10, 0.5), MAT_BASE, bevel=0)

# Decorative boulders along the edges (outside the rover's path, so they
# do not affect the wheel calculation; they just make the scene look real)
rng = random.Random(11)
for k in range(18):
    bx = rng.uniform(-15.0, 15.0)
    by = rng.uniform(2.9, 3.9)          # far side only (keeps side views clear)
    r = rng.uniform(0.18, 0.5)
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=2, radius=r,
                                          location=(bx, by, terrain_height(bx) + 0.3 * r))
    rock = bpy.context.object
    rock.name = f"Boulder {k}"
    for v in rock.data.vertices:
        v.co = v.co * rng.uniform(0.85, 1.12)
    rock.scale = (rng.uniform(0.8, 1.3), rng.uniform(0.8, 1.3), rng.uniform(0.6, 0.9))
    rock.rotation_euler = (rng.uniform(0, 3), rng.uniform(0, 3), rng.uniform(0, 3))
    rock.data.materials.append(MAT_ROCK)

# ==========================================================
# 6. ROVER BODY: shell, electronics bay, sensors, antennas
#    All parts are PARENTED to the chassis. 1 unit = 10 cm, so the
#    chassis is 33 x 15 cm and the parts are real-size (ESP32 = 52 x 28 mm).
# ==========================================================
GROUPS = {}          # name of Blender collection -> list of objects
LID_ITEMS = []       # everything that sits on / above the lid
Z_FLOOR = -0.275     # top face of the chassis floor plate
BODY_NOTE = "chassis-local axes: x = forward, y = right, z = up"


def tag(obj, group, lid=False):
    GROUPS.setdefault(group, []).append(obj)
    if lid:
        LID_ITEMS.append(obj)
    return obj


chassis = bpy.data.objects.new("Main Chassis", None)
bpy.context.collection.objects.link(chassis)
chassis.empty_display_type = 'ARROWS'
chassis.empty_display_size = 0.6


def part(name, group, loc, dims, mat, rot=(0, 0, 0), bevel=0.0, lid=False, parent=None):
    o = create_cube(name, (0, 0, 0), dims, mat, bevel=bevel)
    attach(o, parent or chassis, loc, rot)
    return tag(o, group, lid)


def pipe(name, group, loc, radius, depth, mat, axis='Z', lid=False, verts=24, parent=None):
    o = create_cylinder(name, radius, depth, mat, axis=axis, verts=verts)
    attach(o, parent or chassis, loc)
    return tag(o, group, lid)


def ball(name, group, loc, radius, mat, lid=False, parent=None):
    o = create_sphere(name, radius, mat)
    attach(o, parent or chassis, loc)
    return tag(o, group, lid)


def board(name, group, cx, cy, size, mat, lift=0.08):
    """A PCB held on four standoffs above the chassis floor."""
    z = Z_FLOOR + lift + size[2] / 2
    part(name, group, (cx, cy, z), size, mat)
    for sx in (-1, 1):
        for sy in (-1, 1):
            pipe(f"{name} Standoff", group,
                 (cx + sx * (size[0] / 2 - 0.04), cy + sy * (size[1] / 2 - 0.04), Z_FLOOR + lift / 2),
                 0.022, lift, MAT_GOLD, verts=12)
    return z


# ---------- shell: floor plate, four walls, clear acrylic lid ----------
part("Chassis Floor Plate", "Chassis Shell", (0, 0, -0.30), (3.3, 1.5, 0.05), MAT_CHASSIS)
part("Front Wall", "Chassis Shell", (1.625, 0, 0.025), (0.05, 1.5, 0.6), MAT_CHASSIS)
part("Rear Wall", "Chassis Shell", (-1.625, 0, 0.025), (0.05, 1.5, 0.6), MAT_CHASSIS)
part("Left Wall", "Chassis Shell", (0, -0.725, 0.025), (3.2, 0.05, 0.6), MAT_CHASSIS)
part("Right Wall", "Chassis Shell", (0, 0.725, 0.025), (3.2, 0.05, 0.6), MAT_CHASSIS)
part("Top Lid (clear acrylic)", "Chassis Shell", (0, 0, 0.345), (3.3, 1.5, 0.04), MAT_CLEAR, lid=True)
for s_ in (-1, 1):
    part(f"Side Stripe {s_}", "Chassis Shell", (0, s_ * 0.765, 0.12), (2.4, 0.03, 0.08), MAT_ORANGE)
for lx in (-1.5, 0.0, 1.5):
    for ly in (-0.65, 0.65):
        pipe("Lid Screw (M3)", "Chassis Shell", (lx, ly, 0.38), 0.035, 0.03, MAT_SILVER, lid=True, verts=12)

# rear panel: power switch and charge port
part("Power Switch", "Chassis Shell", (-1.69, 0.30, 0.05), (0.08, 0.15, 0.10), MAT_BLACK)
pipe("Power Switch Toggle", "Chassis Shell", (-1.76, 0.30, 0.05), 0.03, 0.07, MAT_RED, axis='X', verts=12)
part("USB-C Charge Port", "Chassis Shell", (-1.675, -0.30, 0.05), (0.05, 0.20, 0.08), MAT_SILVER)

# bumpers and vent slots
part("Front Bumper", "Chassis Shell", (1.75, 0, -0.22), (0.10, 1.30, 0.10), MAT_BLACK, bevel=0.02)
part("Rear Bumper", "Chassis Shell", (-1.75, 0, -0.22), (0.10, 1.30, 0.10), MAT_BLACK, bevel=0.02)
for s_ in (-1, 1):
    for vx in (-0.9, -0.6, -0.3, 0.0):
        part("Vent Slot", "Chassis Shell", (vx, s_ * 0.748, -0.17), (0.25, 0.012, 0.05), MAT_BLACK)

# ---------- electronics bay (inside the shell) ----------
# main controller: ESP32 DevKit at the front, antenna end pointing to the right wall
zb = board("ESP32 DevKit PCB", "Electronics", 1.28, 0, (0.28, 0.52, 0.03), MAT_PCB_GREEN)
part("ESP32 Shield Can", "Electronics", (1.28, -0.02, zb + 0.04), (0.17, 0.20, 0.05), MAT_SILVER)
part("ESP32 Antenna Trace", "Electronics", (1.28, 0.22, zb + 0.018), (0.20, 0.10, 0.005), MAT_GOLD)
part("ESP32 USB Port", "Electronics", (1.28, -0.28, zb + 0.03), (0.09, 0.09, 0.03), MAT_SILVER)
for sx in (-1, 1):
    part("ESP32 Header Pins", "Electronics", (1.28 + sx * 0.115, 0, zb + 0.03), (0.025, 0.46, 0.03), MAT_BLACK)


def l298n(name, cx):
    z = board(f"{name} PCB", "Electronics", cx, 0, (0.43, 0.43, 0.03), MAT_PCB_RED)
    part(f"{name} Heatsink", "Electronics", (cx, 0, z + 0.115), (0.16, 0.30, 0.20), MAT_BLACK)
    for k, (dx, dy) in enumerate([(-0.13, 0.185), (0.13, 0.185), (-0.13, -0.185), (0.13, -0.185)]):
        part(f"{name} Terminal {k}", "Electronics", (cx + dx, dy, z + 0.06), (0.10, 0.08, 0.09), MAT_TERMINAL)


l298n("Motor Driver (rear pair)", -1.25)
l298n("Motor Driver (middle pair)", 0.25)
l298n("Motor Driver (front pair)", 0.85)

# battery: 3S Li-ion pack (3 x 18650) low and centred, over the rocker pivot
part("Battery Tray", "Electronics", (-0.45, 0, Z_FLOOR + 0.015), (0.72, 0.62, 0.03), MAT_BLACK)
for k, yy in enumerate((-0.2, 0.0, 0.2)):
    pipe(f"Li-ion Cell {k + 1} (18650)", "Electronics", (-0.45, yy, Z_FLOOR + 0.12), 0.09, 0.65, MAT_CELL, axis='X')
for sx in (-1, 1):
    part("Battery Holder End", "Electronics", (-0.45 + sx * 0.345, 0, Z_FLOOR + 0.13), (0.03, 0.62, 0.20), MAT_BLACK)

# power: buck converter (battery voltage -> 5 V), IMU for tilt sensing
zb = board("Buck Converter PCB", "Electronics", -0.45, 0.5, (0.43, 0.21, 0.03), MAT_PCB_BLUE)
pipe("Buck Inductor", "Electronics", (-0.53, 0.5, zb + 0.065), 0.07, 0.10, MAT_GOLD)
pipe("Buck Capacitor", "Electronics", (-0.33, 0.5, zb + 0.075), 0.045, 0.12, MAT_SILVER)
zb = board("IMU MPU6050 PCB", "Electronics", -0.45, -0.5, (0.21, 0.16, 0.02), MAT_PCB_BLUE)
part("IMU Chip", "Electronics", (-0.45, -0.5, zb + 0.02), (0.05, 0.05, 0.02), MAT_BLACK)
zb = board("3.3V Regulator AMS1117 PCB", "Electronics", -0.80, 0.5, (0.17, 0.12, 0.02), MAT_PCB_RED)
part("AMS1117 Chip", "Electronics", (-0.80, 0.5, zb + 0.02), (0.07, 0.07, 0.025), MAT_BLACK)
part("Fuse Holder (5 A)", "Electronics", (-0.85, -0.5, Z_FLOOR + 0.03), (0.16, 0.08, 0.06), MAT_WIRE_Y)

# radios at the rear corners: left = RX (commands in), right = TX (telemetry out)
for sy, nm in ((-1, "RX"), (1, "TX")):
    ax_ = -1.4 if sy < 0 else -1.1          # RX / TX staggered so both show in side view
    zb = board(f"{nm} Radio nRF24L01 PCB", "Electronics", ax_, sy * 0.55, (0.32, 0.16, 0.02), MAT_PCB_GREEN)
    part(f"{nm} Radio Shield", "Electronics", (ax_ + 0.02, sy * 0.55, zb + 0.025), (0.14, 0.12, 0.03), MAT_SILVER)
    pipe(f"{nm} SMA Pigtail", "Electronics", (ax_, sy * 0.55, (zb + 0.345) / 2), 0.015, 0.345 - zb, MAT_BLACK, verts=12)


# ---------- wiring harness (illustrative routes, colour coded) ----------
def wire(name, pts, mat, r=0.012):
    """Straight wire segments joined end to end, parented to the chassis."""
    for a_, b_ in zip(pts[:-1], pts[1:]):
        a_, b_ = Vector(a_), Vector(b_)
        d = b_ - a_
        seg = create_cylinder(name, r, 1.0, mat, verts=8)
        seg.parent = chassis
        seg.location = (a_ + b_) / 2
        seg.rotation_mode = 'QUATERNION'
        up = 'X' if abs(d.normalized().y) > 0.99 else 'Y'
        seg.rotation_quaternion = d.to_track_quat('Z', up)
        seg.scale = (1, 1, d.length)
        tag(seg, "Wiring")


DRV = (-1.25, 0.25, 0.85)               # motor driver x positions (rear, middle, front)
Z_BUS, Z_TERM = -0.215, -0.07           # wire height on the floor / top of a terminal block
for sy, mat, nm in ((1, MAT_WIRE_R, "Power + (12 V)"), (-1, MAT_WIRE_K, "Power - (GND)")):
    tx = [cx + sy * 0.13 for cx in DRV]            # +12 V on the +y terminal, GND on the -y terminal
    wire(nm, [(-0.1, sy * 0.2, -0.16), (-0.1, sy * 0.34, Z_BUS), (tx[2], sy * 0.34, Z_BUS)], mat)   # battery -> bus
    wire(nm, [(tx[0], sy * 0.34, Z_BUS), (tx[0], sy * 0.185, Z_TERM)], mat)
    wire(nm, [(tx[1], sy * 0.34, Z_BUS), (tx[1], sy * 0.185, Z_TERM)], mat)
    wire(nm, [(tx[2], sy * 0.34, Z_BUS), (tx[2], sy * 0.185, Z_TERM)], mat)
    wire(nm, [(tx[0], sy * 0.34, Z_BUS), (tx[1], sy * 0.34, Z_BUS)], mat)
wire("Buck input (+)", [(-0.45, 0.34, Z_BUS), (-0.45, 0.40, -0.15)], MAT_WIRE_R)
wire("Buck output 5 V", [(-0.24, 0.5, -0.14), (-0.24, 0.5, 0.05), (1.17, 0.5, 0.05), (1.17, 0.22, -0.12)], MAT_WIRE_O)
for y_sig, mat, nm, off in ((-0.19, MAT_WIRE_Y, "Signal (direction)", 0.0), (-0.21, MAT_WIRE_G, "Signal (PWM speed)", 0.04)):
    wire(nm, [(1.165, y_sig, -0.13), (1.165, y_sig, 0.08), (DRV[0] + off, y_sig, 0.08)], mat, r=0.01)
    for cx in DRV:
        wire(nm, [(cx + off, y_sig, 0.08), (cx + off, y_sig, -0.14)], mat, r=0.01)
# motor leads: out of each driver, over the top, through a cable gland in the side wall
for cx in DRV:
    for sy, mat, tx_ in ((1, MAT_WIRE_B, cx - 0.13), (-1, MAT_WIRE_B, cx + 0.13)):
        wire("Motor lead", [(tx_, sy * 0.185, Z_TERM), (tx_, sy * 0.185, -0.04), (tx_, sy * 0.70, -0.04), (tx_, sy * 0.78, -0.04)], mat)
        pipe("Cable Gland", "Chassis Shell", (tx_, sy * 0.78, -0.04), 0.04, 0.06, MAT_BLACK, axis='Y', verts=12)

# ---------- front sensors ----------
part("Ultrasonic Sensor HC-SR04 PCB", "Sensors", (1.67, 0, 0.0), (0.03, 0.45, 0.20), MAT_PCB_BLUE)
for sy, nm in ((-1, "L"), (1, "R")):
    pipe(f"Ultrasonic Transducer {nm}", "Sensors", (1.745, sy * 0.13, 0.0), 0.08, 0.12, MAT_SILVER, axis='X')

for sy, nm in ((-1, "L"), (1, "R")):
    ir = part(f"IR Obstacle Sensor {nm} PCB", "Sensors", (1.66, sy * 0.58, 0.05), (0.03, 0.31, 0.14),
              MAT_PCB_GREEN, rot=(0, 0, sy * math.radians(35)))
    for dy, mat, what in ((-0.08, MAT_LED_CLEAR, "Emitter"), (0.08, MAT_BLACK, "Receiver")):
        ball(f"IR {nm} {what}", "Sensors", (0.03, dy, 0), 0.035, mat, parent=ir)
    part(f"IR {nm} Trim Pot", "Sensors", (-0.02, 0, -0.04), (0.02, 0.05, 0.05), MAT_TERMINAL, parent=ir)

for sy, nm in ((-1, "L"), (1, "R")):       # downward-facing cliff sensors under the floor
    cs = part(f"IR Cliff Sensor {nm} PCB", "Sensors", (1.3, sy * 0.45, -0.355), (0.31, 0.14, 0.02), MAT_PCB_GREEN)
    for dx, mat, what in ((-0.08, MAT_LED_CLEAR, "Emitter"), (0.08, MAT_BLACK, "Receiver")):
        ball(f"IR Cliff {nm} {what}", "Sensors", (dx, 0, -0.03), 0.035, mat, parent=cs)
    for dx in (-0.12, 0.12):
        pipe(f"IR Cliff {nm} Spacer", "Sensors", (1.3 + dx, sy * 0.45, -0.34), 0.02, 0.03, MAT_GOLD, verts=12)

for sy in (-1, 1):
    part(f"Headlight {sy}", "Sensors", (1.68, sy * 0.38, 0.15), (0.06, 0.15, 0.10), MAT_LIGHT)

# ---------- on top of the lid: payload, solar panel, camera mast, antennas, LEDs ----------
part("Payload Box (science instrument)", "Lid Equipment", (-0.85, 0, 0.575), (0.9, 0.8, 0.42), MAT_ORANGE, bevel=0.04, lid=True)
part("Solar Panel", "Lid Equipment", (0.15, 0, 0.385), (0.8, 1.0, 0.04), MAT_PANEL, lid=True)
pipe("Camera Mast", "Lid Equipment", (0.85, 0, 0.665), 0.04, 0.6, MAT_METAL, lid=True)
part("ESP32-CAM Module", "Sensors", (0.85, 0, 1.045), (0.30, 0.50, 0.16), MAT_ORANGE, bevel=0.03, lid=True)
pipe("ESP32-CAM Lens", "Sensors", (1.025, 0, 1.045), 0.06, 0.05, MAT_GLASS, axis='X', lid=True)

for sy, nm, mat, length in ((-1, "RX", MAT_BLACK, 0.95), (1, "TX", MAT_ORANGE, 0.65)):
    ax_ = -1.4 if sy < 0 else -1.1
    pipe(f"{nm} Antenna Base", "Antennas", (ax_, sy * 0.55, 0.405), 0.07, 0.08, MAT_METAL, lid=True)
    pipe(f"{nm} Antenna Whip", "Antennas", (ax_, sy * 0.55, 0.445 + length / 2), 0.02, length, mat, lid=True)
    ball(f"{nm} Antenna Tip", "Antennas", (ax_, sy * 0.55, 0.445 + length), 0.035, mat, lid=True)

for k, mat in enumerate((MAT_LED_R, MAT_LED_G, MAT_LED_B)):
    ball(f"Status LED {k + 1}", "Lid Equipment", (1.35, (k - 1) * 0.15, 0.385), 0.03, mat, lid=True)

# ---------- differential bar under the body, joining both rocker pivots ----------
tag(create_cylinder("Differential Bar", 0.045, 2 * (Y_ROCKER + 0.04), MAT_ORANGE, axis='Y'), "Suspension")
attach(GROUPS["Suspension"][-1], chassis, (0, 0, -BODY_LIFT))
for s_ in (-1, 1):
    cap = tag(create_sphere(f"Rocker Pivot Cap {s_}", 0.09, MAT_DARK), "Suspension")
    attach(cap, chassis, (0, s_ * (Y_ROCKER + 0.04), -BODY_LIFT))
    fl = tag(create_cylinder(f"Rocker Pivot Flange {s_}", 0.13, 0.03, MAT_SILVER, axis='Y'), "Suspension")
    attach(fl, chassis, (0, s_ * 0.80, -BODY_LIFT))
    hanger = tag(create_cylinder(f"Bar Hanger {s_}", 0.05, BODY_LIFT - 0.325 + 0.02, MAT_METAL), "Suspension")
    attach(hanger, chassis, (0, s_ * 0.4, -(BODY_LIFT + 0.325) / 2))

# ==========================================================
# 7. WHEELS + ROCKER-BOGIE SUSPENSION
# ==========================================================
SIDES = [-1, 1]
WHEEL_LABELS = ["Rear", "Middle", "Front"]      # index 0 = R, 1 = M, 2 = F
BEAM_Y = {0: Y_BOGIE, 1: Y_BOGIE, 2: Y_ROCKER}  # which arm each wheel hangs on

wheels, axles, joints = {}, {}, {}
rockers, bogie_f, bogie_r, pivots = {}, {}, {}, {}

for s in SIDES:
    side = "Left" if s < 0 else "Right"
    for i, wl in enumerate(WHEEL_LABELS):
        name = f"{side} {wl}"
        tire = create_cylinder(f"{name} Tire", TIRE_RADIUS, WHEEL_WIDTH, MAT_RUBBER, axis='Y', verts=48)
        tire.rotation_mode = 'XYZ'
        wheels[(s, i)] = tire

        # tread lugs make the rolling motion visible
        for k in range(12):
            ang = 2 * math.pi * k / 12
            lug = create_cube(f"{name} Lug {k}", (0, 0, 0),
                              (0.13, WHEEL_WIDTH, 0.08), MAT_LUG, bevel=0)
            attach(lug, tire,
                   (TIRE_RADIUS * math.sin(ang), 0, TIRE_RADIUS * math.cos(ang)),
                   (0, ang, 0))

        # hub disc, three spokes and a centre cap on the outer face
        face_y = s * (WHEEL_WIDTH / 2 + 0.02)
        hub = create_cylinder(f"{name} Hub", 0.20, 0.06, MAT_ORANGE, axis='Y')
        attach(hub, tire, (0, face_y, 0))
        for k in range(3):
            spoke = create_cube(f"{name} Spoke {k}", (0, 0, 0), (0.80, 0.04, 0.09), MAT_ORANGE, bevel=0)
            attach(spoke, tire, (0, face_y + s * 0.02, 0), (0, k * math.pi / 3, 0))
        cap = create_cylinder(f"{name} Hub Cap", 0.07, 0.05, MAT_DARK, axis='Y')
        attach(cap, tire, (0, face_y + s * 0.05, 0))

        rim = create_cylinder(f"{name} Rim", 0.43, 0.03, MAT_SILVER, axis='Y', verts=48)
        attach(rim, tire, (0, face_y - s * 0.015, 0))
        for k in range(6):
            ang6 = math.radians(30 + 60 * k)
            bolt = create_cylinder(f"{name} Wheel Bolt", 0.025, 0.03, MAT_DARK, axis='Y', verts=8)
            attach(bolt, tire, (0.33 * math.sin(ang6), face_y + s * 0.045, 0.33 * math.cos(ang6)))

        axle_len = MOTOR_Y0 - BEAM_Y[i]
        axle = create_cylinder(f"{name} Axle", 0.055, axle_len, MAT_METAL, axis='Y')
        axles[(s, i)] = axle
        # geared DC motor between the arm and the wheel: gearbox (at the wheel),
        # motor can, and encoder disc (at the arm end). Children of the axle, so
        # they follow the wheel centre but do not spin with the tyre.
        y_c = s * (BEAM_Y[i] + MOTOR_Y0) / 2
        face = WHEEL_Y - WHEEL_WIDTH / 2
        gb = create_cube(f"{name} Motor Gearbox", (0, 0, 0), (0.28, 0.16, 0.28), MAT_SILVER, bevel=0.02)
        attach(gb, axle, (0, s * (face - 0.08) - y_c, 0))
        can = create_cylinder(f"{name} Motor Can", 0.125, 0.28, MAT_DARK, axis='Y')
        attach(can, axle, (0, s * (face - 0.16 - 0.14) - y_c, 0))
        enc = create_cylinder(f"{name} Motor Encoder", 0.11, 0.04, MAT_PCB_GREEN, axis='Y')
        attach(enc, axle, (0, s * (face - 0.16 - 0.28 - 0.02) - y_c, 0))
        joints[(s, i)] = create_sphere(f"{name} Joint", 0.10, MAT_METAL)

    rockers[s] = create_cylinder(f"{side} Rocker Arm", 0.075, 1.0, MAT_METAL)
    bogie_f[s] = create_cylinder(f"{side} Bogie Arm (front)", 0.065, 1.0, MAT_ORANGE)
    bogie_r[s] = create_cylinder(f"{side} Bogie Arm (rear)", 0.065, 1.0, MAT_ORANGE)
    pivots[s] = create_cylinder(f"{side} Bogie Pivot", 0.10, 0.30, MAT_DARK, axis='Y')
    for sg in (-1, 1):
        fl = create_cylinder(f"{side} Bogie Pivot Flange", 0.14, 0.03, MAT_SILVER, axis='Y')
        attach(fl, pivots[s], (0, sg * 0.165, 0))
        bh = create_cylinder(f"{side} Bogie Pivot Bolt", 0.05, 0.03, MAT_DARK, axis='Y', verts=6)
        attach(bh, pivots[s], (0, sg * 0.195, 0))

# ==========================================================
# 8. CAMERAS (animated to follow the rover)
# ==========================================================
scene = bpy.context.scene
scene.frame_start, scene.frame_end = FRAME_START, FRAME_END
scene.render.fps = FPS

target = bpy.data.objects.new("Camera Target", None)
bpy.context.collection.objects.link(target)

bpy.ops.object.camera_add(location=(0, -14.5, 4.8))
camera = bpy.context.object
camera.name = "Rover Camera"
camera.data.lens = 35
track = camera.constraints.new('TRACK_TO')
track.target = target
track.track_axis = 'TRACK_NEGATIVE_Z'
track.up_axis = 'UP_Y'

bpy.ops.object.camera_add(location=(0, -22, 2.2), rotation=(math.pi / 2, 0, 0))
side_cam = bpy.context.object
side_cam.name = "Side Profile Camera"
side_cam.data.type = 'ORTHO'
side_cam.data.ortho_scale = 13.0

bpy.ops.object.camera_add(location=(0.5, -26, 2.5), rotation=(math.pi / 2, 0, 0))
overview_cam = bpy.context.object
overview_cam.name = "Terrain Overview Camera"
overview_cam.data.type = 'ORTHO'
overview_cam.data.ortho_scale = 34.0
scene.camera = camera

# ==========================================================
# 9. ANIMATION (one key per frame; solved joint angles)
# ==========================================================
roll = {k: 0.0 for k in wheels}
last_pos = {}
log_rows = []
clear_points = [Vector((lx, 0, -0.325)) for lx in [-1.6 + 0.4 * n for n in range(9)]]
clear_points += [Vector((1.3, 0, -0.39)), Vector((0, 0, -BODY_LIFT - 0.045)), Vector((1.8, 0, -0.27)), Vector((-1.8, 0, -0.27))]
prev_beta, prev_alpha = 0.0, 0.0

for frame in range(FRAME_START, FRAME_END + 1):
    t = (frame - FRAME_START) / (FRAME_END - FRAME_START)
    x_b = X_START + t * (X_END - X_START)
    pose = solve_pose(x_b, prev_beta, prev_alpha)
    alpha, beta = pose["alpha"], pose["beta"]
    prev_beta, prev_alpha = beta, alpha
    Bp, Rp, Mp, Fp = pose["B"], pose["R"], pose["M"], pose["F"]
    body_x, body_z = pose["body"]

    # chassis (all body parts follow automatically); body tilt = rocker angle
    chassis.location = (body_x, 0, body_z)
    chassis.rotation_euler = (0, -alpha, 0)   # -Y rotation = nose up
    key_loc_euler(chassis, frame)
    R = Matrix.Rotation(-alpha, 3, 'Y')
    origin = Vector((body_x, 0, body_z))

    # cameras follow the rover
    target.location = (body_x, 0, body_z - 0.3)
    target.keyframe_insert(data_path="location", frame=frame)
    camera.location = (body_x + 6.5, -14.5, 4.8)
    camera.keyframe_insert(data_path="location", frame=frame)
    side_cam.location = (body_x, -22, 2.2)
    side_cam.keyframe_insert(data_path="location", frame=frame)

    wheel_xz = [Rp, Mp, Fp]
    for s in SIDES:
        for i in range(3):
            x, z = wheel_xz[i]
            prev = last_pos.get((s, i))
            if prev is not None:
                roll[(s, i)] += math.hypot(x - prev[0], z - prev[1]) / WHEEL_RADIUS
            last_pos[(s, i)] = (x, z)

            tire = wheels[(s, i)]
            tire.location = (x, s * WHEEL_Y, z)
            tire.rotation_euler = (0, roll[(s, i)], 0)   # rolls about the axle
            key_loc_euler(tire, frame)

            by = BEAM_Y[i]
            ax = axles[(s, i)]
            ax.location = (x, s * (by + MOTOR_Y0) / 2, z)
            ax.keyframe_insert(data_path="location", frame=frame)

            jt = joints[(s, i)]
            jt.location = (x, s * by, z)
            jt.keyframe_insert(data_path="location", frame=frame)

        yb, yr = s * Y_BOGIE, s * Y_ROCKER
        place_beam(rockers[s], (Bp[0], yr, Bp[1]), (Fp[0], yr, Fp[1]), frame)   # rocker B -> F
        place_beam(bogie_f[s], (Bp[0], yb, Bp[1]), (Mp[0], yb, Mp[1]), frame)   # bogie  B -> M
        place_beam(bogie_r[s], (Bp[0], yb, Bp[1]), (Rp[0], yb, Rp[1]), frame)   # bogie  B -> R
        pivots[s].location = (Bp[0], s * (Y_ROCKER + Y_BOGIE) / 2, Bp[1])
        pivots[s].keyframe_insert(data_path="location", frame=frame)

    # ---- log for the report ----
    resid = max(abs(p[1] - wheel_center_height(p[0])) for p in wheel_xz)
    clear = 99.0
    for lp in clear_points:
        p = origin + R @ lp
        clear = min(clear, p.z - terrain_height(p.x))
    log_rows.append([frame, round(Bp[0], 4), round(Bp[1], 4), round(Rp[0], 4), round(Rp[1], 4),
                     round(Mp[0], 4), round(Mp[1], 4), round(Fp[0], 4), round(Fp[1], 4),
                     round(math.degrees(alpha), 3), round(math.degrees(beta), 3),
                     round(body_x, 4), round(body_z, 4), round(clear, 4), f"{resid:.2e}"])

if CSV_PATH:
    with open(CSV_PATH, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["frame", "x_B", "z_B", "x_R", "z_R", "x_M", "z_M", "x_F", "z_F",
                    "rocker_deg", "bogie_deg", "body_x", "body_z",
                    "min_clearance", "wheel_ground_residual"])
        w.writerows(log_rows)

# ---- joint data stored on the objects (Object Properties > Custom Properties) ----
_b0, _b1 = min(r[10] for r in log_rows), max(r[10] for r in log_rows)
_a0, _a1 = min(r[9] for r in log_rows), max(r[9] for r in log_rows)
for s in SIDES:
    pivots[s]["Joint"] = "Bogie pivot B (bogie swings about it)"
    pivots[s]["Type"] = "Revolute hinge, axis Y"
    pivots[s]["Planned limit (deg)"] = "-30 to +30"
    pivots[s]["Used in run (deg)"] = f"{_b0:.0f} to {_b1:.0f}"
    rockers[s]["Joint"] = "Rocker arm (swings about bogie pivot B, carried at body pivot P)"
    rockers[s]["Type"] = "Revolute hinge, axis Y"
    rockers[s]["Planned limit (deg)"] = "-20 to +20"
    rockers[s]["Used in run (deg)"] = f"{_a0:.0f} to {_a1:.0f}"
    for i in range(3):
        wheels[(s, i)]["Joint"] = "Wheel axle"
        wheels[(s, i)]["Type"] = "Continuous rotation, one geared DC motor per wheel"
chassis["Body (cm)"] = "33 x 15 x 6.5"
chassis["Wheel diameter (cm)"] = "11.6"
chassis["Units"] = "1 Blender unit = 10 cm"

# ==========================================================
# 9b. PLACEMENT LABELS + DESIGN CAMERAS
#     Labels are 3D text with leader lines pointing at each part. They are
#     hidden in normal renders (hide_render) but visible in the viewport.
# ==========================================================
p0 = solve_pose(X_START)
ox, oz = p0["body"]                      # chassis origin at frame 1 (flat ground)
Bp0, Fp0, Rp0 = p0["B"], p0["F"], p0["R"]


def W(local):                            # chassis-local -> world at frame 1
    return Vector((ox + local[0], local[1], oz + local[2]))


LABELS_SIDE, LABELS_TOP = [], []
DIMS_SIDE, DIMS_TOP = [], []


def add_label(text, pos, rot, bucket, size=0.17, align='LEFT'):
    curve = bpy.data.curves.new("Label", 'FONT')
    curve.body, curve.size, curve.align_x = text, size, align
    o = bpy.data.objects.new("Label: " + text, curve)
    bpy.context.collection.objects.link(o)
    o.location, o.rotation_euler = pos, rot
    o.data.materials.append(MAT_TEXT)
    if bucket is LABELS_TOP or bucket is DIMS_TOP:      # pale backing so text is readable on the terrain
        w = len(text) * 0.108 + 0.15
        rz = rot[2]
        if bucket is LABELS_TOP:                         # left-aligned text
            c = Vector((pos[0] + w / 2 - 0.07, pos[1] + 0.07, pos[2] - 0.03))
        else:                                            # centred text, possibly rotated 90 degrees
            off = Vector((0, 0.07, 0))
            off.rotate(Matrix.Rotation(rz, 3, 'Z'))
            c = Vector((pos[0], pos[1], pos[2] - 0.03)) + off
        bk = create_cube("Label backing", tuple(c), (w, 0.30, 0.01), MAT_PAPER, bevel=0)
        bk.rotation_euler = (0, 0, rz)
        bk.hide_render = True
        try:
            bk.visible_shadow = False
        except Exception:
            pass
        bucket.append(bk)
    o.hide_render = True
    try:
        o.visible_shadow = False
    except Exception:
        pass
    bucket.append(o)


def add_leader(p_label, p_part, bucket):
    a, b = Vector(p_label), Vector(p_part)
    d = b - a
    ln = create_cylinder("Leader line", 0.012, 1.0, MAT_LEADER, verts=8)
    ln.location, ln.scale = (a + b) / 2, (1, 1, d.length)
    ln.rotation_mode = 'QUATERNION'
    ln.rotation_quaternion = d.to_track_quat('Z', 'Y')
    dot = create_sphere("Leader dot", 0.04, MAT_LEADER)
    dot.location = b
    for o in (ln, dot):
        o.hide_render = True
        try:
            o.visible_shadow = False
        except Exception:
            pass
        bucket.append(o)


# ---- side view (looking at the left side of the rover) ----
Y_LBL = -3.2
SIDE_LEFT = [
    ("RX antenna (commands in)", W((-1.4, -0.55, 1.4))),
    ("TX antenna (telemetry out)", W((-1.1, 0.55, 1.0))),
    ("Payload box (science instrument)", W((-0.85, -0.4, 0.58))),
    ("Power switch + USB-C charge port", W((-1.7, -0.3, 0.05))),
    ("Differential bar (joins both rockers)", W((0, -0.5, -BODY_LIFT))),
    ("Bogie arm + pivot bearing", Vector((Bp0[0], -0.925, Bp0[1]))),
    ("Rear wheel (dia 116 mm, lugged tyre)", Vector((Rp0[0], -WHEEL_Y - 0.19, Rp0[1] + 0.4))),
    ("Rear geared motor (JGA25-370 type)", Vector((Rp0[0], -1.26, Rp0[1]))),
]
SIDE_RIGHT = [
    ("ESP32-CAM (mast camera)", W((1.025, 0, 1.045))),
    ("Solar panel (trickle charge)", W((0.15, -0.5, 0.385))),
    ("Headlights (x2)", W((1.68, -0.38, 0.15))),
    ("Ultrasonic sensor HC-SR04", W((1.805, -0.13, 0))),
    ("IR obstacle sensors (x2, angled 35 deg)", W((1.67, -0.6, 0.05))),
    ("IR cliff sensors (x2, under the floor)", W((1.3, -0.45, -0.37))),
    ("Rocker arm", Vector(((Bp0[0] + Fp0[0]) / 2, -Y_ROCKER, (Bp0[1] + Fp0[1]) / 2))),
    ("Front wheel + geared motor", Vector((Fp0[0], -1.3, Fp0[1]))),
]
for k, (text, anchor) in enumerate(SIDE_LEFT):
    pos = Vector((ox - 2.7, Y_LBL, oz + 3.3 - 0.45 * k))
    add_label(text, pos, (math.pi / 2, 0, 0), LABELS_SIDE, align='RIGHT')
    add_leader(pos + Vector((0.05, 0, 0.07)), anchor, LABELS_SIDE)
for k, (text, anchor) in enumerate(SIDE_RIGHT):
    pos = Vector((ox + 2.7, Y_LBL, oz + 3.3 - 0.40 * k))
    add_label(text, pos, (math.pi / 2, 0, 0), LABELS_SIDE)
    add_leader(pos + Vector((-0.05, 0, 0.07)), anchor, LABELS_SIDE)

# ---- top view (lid removed so the electronics bay is visible) ----
TOP = [
    ("TX radio nRF24L01 (telemetry out)", W((-1.1, 0.55, 0)), (-4.6, 2.55)),
    ("Buck converter (battery volts to 5 V)", W((-0.45, 0.5, 0)), (-2.2, 2.25)),
    ("3.3 V regulator (AMS1117)", W((-0.8, 0.5, 0)), (-5.4, 2.05)),
    ("Fuse holder (5 A)", W((-0.85, -0.5, 0)), (-1.6, -2.2)),
    ("ESP32 DevKit (main controller)", W((1.28, 0.2, 0)), (-0.5, 2.55)),
    ("Motor driver L298N (front pair)", W((0.85, 0.2, 0)), (1.6, 2.25)),
    ("Front-right geared motor", Vector((Fp0[0], 1.26, 0)), (3.0, 2.55)),
    ("RX radio nRF24L01 (commands in)", W((-1.4, -0.55, 0)), (-4.6, -3.0)),
    ("IMU MPU6050 (tilt sensing)", W((-0.45, -0.5, 0)), (-3.2, -2.6)),
    ("Battery 3S Li-ion (3 x 18650)", W((-0.45, -0.1, 0)), (-1.5, -3.0)),
    ("Motor driver (middle pair)", W((0.25, -0.2, 0)), (-0.3, -2.6)),
    ("Motor driver (rear pair)", W((-1.25, -0.2, 0)), (-4.6, -2.2)),
    ("Ultrasonic HC-SR04 (front)", W((1.8, 0.0, 0)), (2.5, -2.6)),
    ("IR obstacle sensors (x2)", W((1.67, -0.6, 0)), (2.5, -3.0)),
]
Z_TOP = 3.2
for text, anchor, (dx, ly) in TOP:
    pos = Vector((ox + dx, ly, Z_TOP))
    add_label(text, pos, (0, 0, 0), LABELS_TOP)
    add_leader(pos + Vector((0.0, 0.07, 0)), Vector((anchor.x, anchor.y, 0.3)), LABELS_TOP)


# ---- dimensioned drawings (cm values are computed from the model itself) ----
def _line(a, b, bucket, r):
    a, b = Vector(a), Vector(b)
    d = b - a
    ln = create_cylinder("Dimension line", r, 1.0, MAT_LEADER, verts=8)
    ln.location, ln.scale = (a + b) / 2, (1, 1, d.length)
    ln.rotation_mode = 'QUATERNION'
    up = 'X' if abs(d.normalized().y) > 0.99 else 'Y'
    ln.rotation_quaternion = d.to_track_quat('Z', up)
    ln.hide_render = True
    try:
        ln.visible_shadow = False
    except Exception:
        pass
    bucket.append(ln)


def ext(a, b, bucket):
    _line(a, b, bucket, 0.006)


def dim(a, b, text, perp, text_pos, rot, bucket, align='CENTER'):
    _line(a, b, bucket, 0.011)
    for p in (Vector(a), Vector(b)):
        _line(p - perp * 0.12, p + perp * 0.12, bucket, 0.011)
    add_label(text, text_pos, rot, bucket, align=align)


def cm(u):
    return f"{u * 10:.1f} cm"


ROT_H = (math.pi / 2, 0, 0)                 # side-view text, horizontal
ROT_V = (math.pi / 2, -math.pi / 2, 0)      # side-view text, reading upward
Yd = -2.6
xR0, zR0 = Rp0
xF0, zF0 = Fp0
Z_UP = Vector((0, 0, 1))
X_RT = Vector((1, 0, 0))
Y_UP = Vector((0, 1, 0))


def P3(x, z):
    return Vector((x, Yd, z))


# side view
zd = oz + 2.0
dim(P3(xR0, zd), P3(xF0, zd), "Wheelbase " + cm(xF0 - xR0), Z_UP, P3((xR0 + xF0) / 2, zd + 0.12), ROT_H, DIMS_SIDE)
ext(P3(xR0, zR0), P3(xR0, zd), DIMS_SIDE)
ext(P3(xF0, zF0), P3(xF0, zd), DIMS_SIDE)
zd2 = oz + 2.5
dim(P3(ox - 1.65, zd2), P3(ox + 1.65, zd2), "Body length " + cm(3.3), Z_UP, P3(ox, zd2 + 0.12), ROT_H, DIMS_SIDE)
ext(P3(ox - 1.65, oz + 0.33), P3(ox - 1.65, zd2), DIMS_SIDE)
ext(P3(ox + 1.65, oz + 0.33), P3(ox + 1.65, zd2), DIMS_SIDE)
xd = xR0 - 0.95
dim(P3(xd, zR0 - WHEEL_RADIUS), P3(xd, zR0 + WHEEL_RADIUS), "Wheel diameter " + cm(2 * WHEEL_RADIUS),
    X_RT, P3(xd - 0.14, 0.15), ROT_V, DIMS_SIDE, align='LEFT')
ext(P3(xR0, zR0 + WHEEL_RADIUS), P3(xd, zR0 + WHEEL_RADIUS), DIMS_SIDE)
ext(P3(xR0, zR0 - WHEEL_RADIUS), P3(xd, zR0 - WHEEL_RADIUS), DIMS_SIDE)
z_floor = oz - 0.325
xd2 = xF0 + 1.15
dim(P3(xd2, 0), P3(xd2, z_floor), "Ground clearance " + cm(z_floor), X_RT, P3(xd2 + 0.14, 0.15), ROT_V, DIMS_SIDE, align='LEFT')
ext(P3(ox + 1.65, z_floor), P3(xd2, z_floor), DIMS_SIDE)
ext(P3(xF0 + 0.6, 0), P3(xd2, 0), DIMS_SIDE)
z_tip = oz + 1.43
xd3 = xR0 - 1.9
dim(P3(xd3, 0), P3(xd3, z_tip), "Overall height " + cm(z_tip), X_RT, P3(xd3 - 0.14, 0.15), ROT_V, DIMS_SIDE, align='LEFT')
ext(P3(ox - 1.4, z_tip), P3(xd3, z_tip), DIMS_SIDE)

# top view
Zd = 3.4
ROT_TV = (0, 0, math.pi / 2)                # top-view text reading upward


def Q(x, y):
    return Vector((x, y, Zd))


half = WHEEL_Y + WHEEL_WIDTH / 2
xw = ox - 2.6
dim(Q(xw, -0.75), Q(xw, 0.75), "Body width " + cm(1.5), X_RT, Q(xw - 0.2, 0), ROT_TV, DIMS_TOP)
ext(Q(ox - 1.65, 0.75), Q(xw, 0.75), DIMS_TOP)
ext(Q(ox - 1.65, -0.75), Q(xw, -0.75), DIMS_TOP)
xo = ox - 3.5
dim(Q(xo, -half), Q(xo, half), "Overall width " + cm(2 * half), X_RT, Q(xo - 0.2, 0), ROT_TV, DIMS_TOP)
ext(Q(xR0 - 0.58, half), Q(xo, half), DIMS_TOP)
ext(Q(xR0 - 0.58, -half), Q(xo, -half), DIMS_TOP)
xt = xF0 + 1.2
dim(Q(xt, -WHEEL_Y), Q(xt, WHEEL_Y), "Track (wheel centre to centre) " + cm(2 * WHEEL_Y), X_RT, Q(xt + 0.2, 0), ROT_TV, DIMS_TOP)
ext(Q(xF0, -WHEEL_Y), Q(xt, -WHEEL_Y), DIMS_TOP)
ext(Q(xF0, WHEEL_Y), Q(xt, WHEEL_Y), DIMS_TOP)
yl = 2.75
dim(Q(xR0 - 0.58, yl), Q(xF0 + 0.58, yl), "Overall length " + cm(xF0 - xR0 + 2 * 0.58), Y_UP, Q((xR0 + xF0) / 2, yl + 0.22), (0, 0, 0), DIMS_TOP)
ext(Q(xR0 - 0.58, half), Q(xR0 - 0.58, yl), DIMS_TOP)
ext(Q(xF0 + 0.58, half), Q(xF0 + 0.58, yl), DIMS_TOP)
yb = -2.75
dim(Q(ox - 1.65, yb), Q(ox + 1.65, yb), "Body length " + cm(3.3), Y_UP, Q(ox, yb - 0.3), (0, 0, 0), DIMS_TOP)
ext(Q(ox - 1.65, -0.75), Q(ox - 1.65, yb), DIMS_TOP)
ext(Q(ox + 1.65, -0.75), Q(ox + 1.65, yb), DIMS_TOP)

# ---- extra cameras for the design views ----
bpy.ops.object.camera_add(location=(ox, 0, 10), rotation=(0, 0, 0))
top_cam = bpy.context.object
top_cam.name = "Design Top Camera"
top_cam.data.type, top_cam.data.ortho_scale = 'ORTHO', 14.0

bpy.ops.object.camera_add(location=(ox + 12, 0, oz + 0.3), rotation=(math.pi / 2, 0, math.pi / 2))
front_cam = bpy.context.object
front_cam.name = "Design Front Camera"
front_cam.data.type, front_cam.data.ortho_scale = 'ORTHO', 6.5

design_target = bpy.data.objects.new("Design Target", None)
bpy.context.collection.objects.link(design_target)
design_target.location = (ox, 0, oz + 0.9)
bpy.ops.object.camera_add(location=(ox + 6.2, -6.6, oz + 6.4))
iso_cam = bpy.context.object
iso_cam.name = "Design Iso Camera"
iso_cam.data.lens = 32
tc = iso_cam.constraints.new('TRACK_TO')
tc.target, tc.track_axis, tc.up_axis = design_target, 'TRACK_NEGATIVE_Z', 'UP_Y'

# ==========================================================
# 10. LIGHTING + WORLD
# ==========================================================
bpy.ops.object.light_add(type='SUN', location=(6, -8, 12),
                         rotation=(math.radians(48), math.radians(8), math.radians(35)))
sun = bpy.context.object
sun.name = "Sun"
sun.data.energy = 3.5

bpy.ops.object.light_add(type='AREA', location=(0, -6, 9))
fill = bpy.context.object
fill.name = "Large Soft Light"
fill.data.energy = 1200
fill.data.shape = 'DISK'
fill.data.size = 8

world = bpy.data.worlds.new("Sky")
scene.world = world
try:
    world.use_nodes = True
except Exception:
    pass
if world.node_tree:
    bg = world.node_tree.nodes.get("Background")
    if bg:
        bg.inputs[0].default_value = (0.62, 0.72, 0.86, 1.0)
        bg.inputs[1].default_value = 0.9

# ==========================================================
# 11. RENDER SETTINGS
# ==========================================================
for eng in ("BLENDER_EEVEE_NEXT", "BLENDER_EEVEE"):   # name differs by version
    try:
        scene.render.engine = eng
        break
    except TypeError:
        continue

if RENDER_DIR:   # headless machines have no GPU/OpenGL -> use Cycles on CPU
    scene.render.engine = 'CYCLES'
    scene.cycles.device = 'CPU'
    scene.cycles.samples = int(os.environ.get('ROVER_SAMPLES', 40))
    scene.cycles.use_denoising = True

scene.render.resolution_x = 1280
scene.render.resolution_y = 720
scene.render.resolution_percentage = int(os.environ.get('ROVER_PCT', 100))
scene.render.image_settings.file_format = 'PNG'
# 1 Blender unit = 10 cm, so sizes show in centimetres in the UI
scene.unit_settings.system = 'METRIC'
scene.unit_settings.scale_length = 0.1
scene.unit_settings.length_unit = 'CENTIMETERS'
scene.view_settings.view_transform = 'Standard'

# ==========================================================
# 12. VIEWPORT + FINAL STATE
# ==========================================================
scene.frame_set(FRAME_START)
bpy.ops.object.select_all(action='DESELECT')
chassis.select_set(True)
bpy.context.view_layer.objects.active = chassis

if bpy.context.screen:
    for area in bpy.context.screen.areas:
        if area.type == 'VIEW_3D':
            area.spaces.active.shading.color_type = 'MATERIAL'

# ---------------- organise into collections ----------------
def classify(o):
    n = o.name
    if n.startswith("Label") or n.startswith("Leader"):
        return "Labels (placement notes)"
    if n.startswith(("Uneven Terrain", "Terrain", "Boulder")):
        return "Terrain"
    if "Motor" in n:
        return "Motors"
    if any(k in n for k in (" Tire", " Lug ", " Hub", " Spoke ", " Rim", "Wheel Bolt")):
        return "Wheels"
    if any(k in n for k in ("Rocker Arm", "Bogie", "Axle", "Joint", "Differential", "Bar Hanger", "Pivot Cap", "Pivot Flange", "Pivot Bolt")):
        return "Suspension"
    return None


_tagged = {o.name: g for g, objs in GROUPS.items() for o in objs}
_tagged["Main Chassis"] = "Chassis Shell"
for o in list(bpy.data.objects):
    g = _tagged.get(o.name) or classify(o)
    if not g:
        continue
    coll = bpy.data.collections.get(g) or bpy.data.collections.new(g)
    if coll.name not in scene.collection.children:
        scene.collection.children.link(coll)
    for c in list(o.users_collection):
        c.objects.unlink(o)
    coll.objects.link(o)

# ---------------- optional headless renders ----------------
if RENDER_DIR:
    os.makedirs(RENDER_DIR, exist_ok=True)

    def _frames(env, default):
        v = os.environ.get(env)
        return [int(x) for x in v.split(",")] if v else default

    ONLY = os.environ.get("ROVER_ONLY")

    def shot(cam, name, frame=1):
        if ONLY and name not in ONLY.split(","):
            return
        scene.camera = cam
        scene.frame_set(frame)
        scene.render.filepath = os.path.join(RENDER_DIR, f"{name}.png")
        bpy.ops.render.render(write_still=True)

    def vis(objs, on):
        for o in objs:
            o.hide_render = not on

    # design views: rover at rest on flat ground (frame 1)
    vis(LABELS_SIDE, True)
    shot(side_cam, "design_side")
    vis(LABELS_SIDE, False)
    vis(LID_ITEMS, False)
    vis(LABELS_TOP, True)
    shot(top_cam, "design_top")
    vis(LABELS_TOP, False)
    vis(LID_ITEMS, True)
    vis(DIMS_SIDE, True)
    shot(side_cam, "design_dim_side")
    vis(DIMS_SIDE, False)
    vis(DIMS_TOP, True)
    shot(top_cam, "design_dim_top")
    vis(DIMS_TOP, False)
    shot(front_cam, "design_front")
    shot(iso_cam, "design_iso")
    for o in LID_ITEMS:
        o.location.z += 1.5
    shot(iso_cam, "design_exploded")
    for o in LID_ITEMS:
        o.location.z -= 1.5
    # driving over the terrain
    for f in _frames("ROVER_PERSP_FRAMES", [108, 168]):
        shot(camera, f"run_persp_{f:03d}", f)
    for f in _frames("ROVER_SIDE_FRAMES", [127]):
        shot(side_cam, f"run_side_{f:03d}", f)
    scene.camera = camera
    scene.frame_set(FRAME_START)

if SAVE_BLEND:
    bpy.ops.wm.save_as_mainfile(filepath=SAVE_BLEND)

n_meshes = sum(1 for o in bpy.data.objects if o.type == 'MESH')
print("====================================")
print("ROVER BUILT SUCCESSFULLY")
print(f"Animation: frames {FRAME_START}-{FRAME_END} at {FPS} fps")
print(f"Mesh objects: {n_meshes}")
print(f"Worst clearance (body, arm, power unit): {min(r[13] for r in log_rows):.3f} m")
print(f"Rocker angle range: {min(r[9] for r in log_rows):.1f} to {max(r[9] for r in log_rows):.1f} deg")
print(f"Bogie angle range: {min(r[10] for r in log_rows):.1f} to {max(r[10] for r in log_rows):.1f} deg")
print(f"Worst wheel-ground residual: {max(float(r[14]) for r in log_rows):.2e} m")
print("====================================")
