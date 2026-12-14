"""
Procedural studio beauty shot for the "beautiful videos with LLMs" article.

Builds a dark studio cove, a polished champagne-gold torus-knot sculpture on a
satin-black plinth, a warm window light / cool rim light setup, an 85 mm f/2.8
camera with a slow dolly-orbit, and renders a 9-second 1920x1080 30 fps shot.

Everything is generated in bpy: no external assets. The scene is deterministic.

Run (full render, frames written as PNG):
    blender -b --factory-startup --python-exit-code 1 --python scene.py

Run (quick look: one half-resolution frame):
    DEMO_TEST=1 blender -b --factory-startup --python-exit-code 1 --python scene.py

Environment overrides:
    DEMO_TEST=1        render one frame (frame 135) to $DEMO_OUT/test.png
    DEMO_ENGINE=...    EEVEE (default) or CYCLES
    DEMO_EEVEE_SAMPLES / DEMO_CYCLES_SAMPLES
    DEMO_RES_PERCENT   resolution percentage (default 50 in test, else 100)
    DEMO_OUT=...       output directory (default /tmp/blender-demo-frames-<pid>)
    DEMO_TEST_FRAME    frame used in test mode (default 135)
    DEMO_RENDER_START / DEMO_RENDER_END   render a sub-range (resume / preview)
"""

import math
import os
import time

import bpy
from mathutils import Vector

# --------------------------------------------------------------------------- #
# Configuration
# --------------------------------------------------------------------------- #
FPS = 30
SECONDS = 9
FRAME_START = 1
FRAME_END = int(FRAME_START + FPS * SECONDS - 1)  # 270

RES_X, RES_Y = 1920, 1080

TEST = os.environ.get("DEMO_TEST") == "1"
ENGINE = os.environ.get("DEMO_ENGINE", "EEVEE").upper()
EEVEE_SAMPLES = int(os.environ.get("DEMO_EEVEE_SAMPLES", "16"))
CYCLES_SAMPLES = int(os.environ.get("DEMO_CYCLES_SAMPLES", "96"))
RES_PERCENT = int(os.environ.get(
    "DEMO_RES_PERCENT", "50" if TEST else "100"
))
OUT_DIR = os.environ.get(
    "DEMO_OUT", "/tmp/blender-demo-frames-%d" % os.getpid()
)
TEST_FRAME = int(os.environ.get("DEMO_TEST_FRAME", "135"))

# Optional sub-range for previews / resuming a render (defaults to the full shot).
RENDER_START = int(os.environ.get("DEMO_RENDER_START", str(FRAME_START)))
RENDER_END = int(os.environ.get("DEMO_RENDER_END", str(FRAME_END)))

KNOT_SCALE = 0.22
PLINTH_RADIUS = 0.56
PLINTH_HEIGHT = 0.32


def smooth(t):
    """Smootherstep for the slow camera move."""
    t = min(1.0, max(0.0, t))
    return t * t * t * (t * (t * 6.0 - 15.0) + 10.0)


def set_prop(obj, name, value):
    """Set a property if this Blender build has it (version-tolerant)."""
    if hasattr(obj, name):
        try:
            setattr(obj, name, value)
            return True
        except Exception:
            return False
    return False


def ensure_nodes(owner):
    """Make sure a material/world owns a node tree (Blender 5-safe)."""
    if getattr(owner, "node_tree", None) is None:
        owner.use_nodes = True


# --------------------------------------------------------------------------- #
# Scene reset
# --------------------------------------------------------------------------- #
scene = bpy.context.scene
for obj in list(bpy.data.objects):
    bpy.data.objects.remove(obj, do_unlink=True)
for block in (bpy.data.meshes, bpy.data.curves, bpy.data.materials,
              bpy.data.lights, bpy.data.cameras, bpy.data.node_groups):
    for item in list(block):
        if item.users == 0:
            block.remove(item)

scene.frame_start = FRAME_START
scene.frame_end = FRAME_END
scene.render.fps = FPS
scene.render.fps_base = 1.0


# --------------------------------------------------------------------------- #
# World: subtle studio gradient (dark warm floor haze -> cool near-black zenith)
# --------------------------------------------------------------------------- #
world = bpy.data.worlds.new("StudioWorld")
scene.world = world
ensure_nodes(world)
nt = world.node_tree
nt.nodes.clear()

w_out = nt.nodes.new("ShaderNodeOutputWorld")
w_out.location = (500, 0)
w_bg = nt.nodes.new("ShaderNodeBackground")
w_bg.location = (280, 0)
w_bg.inputs["Strength"].default_value = 0.45

w_coord = nt.nodes.new("ShaderNodeTexCoord")
w_coord.location = (-600, 0)
w_sep = nt.nodes.new("ShaderNodeSeparateXYZ")
w_sep.location = (-420, 0)
w_map = nt.nodes.new("ShaderNodeMapRange")
w_map.location = (-240, 0)
w_map.inputs["From Min"].default_value = -1.0
w_map.inputs["From Max"].default_value = 1.0
w_map.inputs["To Min"].default_value = 0.0
w_map.inputs["To Max"].default_value = 1.0

w_ramp = nt.nodes.new("ShaderNodeValToRGB")
w_ramp.location = (-40, 0)
w_ramp.color_ramp.elements[0].position = 0.0
w_ramp.color_ramp.elements[0].color = (0.030, 0.024, 0.020, 1.0)  # warm low haze
w_ramp.color_ramp.elements[1].position = 1.0
w_ramp.color_ramp.elements[1].color = (0.004, 0.006, 0.012, 1.0)  # cool zenith
mid = w_ramp.color_ramp.elements.new(0.45)
mid.color = (0.016, 0.017, 0.022, 1.0)

nt.links.new(w_coord.outputs["Generated"], w_sep.inputs["Vector"])
nt.links.new(w_sep.outputs["Z"], w_map.inputs["Value"])
nt.links.new(w_map.outputs["Result"], w_ramp.inputs["Fac"])
nt.links.new(w_ramp.outputs["Color"], w_bg.inputs["Color"])
nt.links.new(w_bg.outputs["Background"], w_out.inputs["Surface"])


# --------------------------------------------------------------------------- #
# Infinity cove (floor curving into a back wall)
# --------------------------------------------------------------------------- #
def build_cove():
    profile = []
    floor_pts = 26
    for i in range(floor_pts):
        y = -9.0 + (2.2 + 9.0) * i / (floor_pts - 1)
        profile.append((y, 0.0))
    arc_pts = 26
    radius, cy, cz = 1.8, 2.2, 1.8
    for i in range(1, arc_pts + 1):
        a = math.radians(90.0) * i / arc_pts
        profile.append((cy + radius * math.sin(a), cz - radius * math.cos(a)))
    wall_pts = 14
    for i in range(1, wall_pts + 1):
        z = cz + (7.5 - cz) * i / wall_pts
        profile.append((cy + radius, z))

    mesh = bpy.data.meshes.new("Cove")
    obj = bpy.data.objects.new("Cove", mesh)
    scene.collection.objects.link(obj)

    xs = (-9.0, 9.0)
    verts = [(x, y, z) for (y, z) in profile for x in xs]
    n = len(profile)
    faces, mat_idx = [], []
    for j in range(n - 1):
        a = j * 2
        faces.append((a, a + 1, a + 3, a + 2))
        z_mid = 0.5 * (profile[j][1] + profile[j + 1][1])
        mat_idx.append(0 if z_mid < 0.001 else 1)
    mesh.from_pydata(verts, [], faces)
    mesh.update()
    obj.data.materials.append(floor_material())
    obj.data.materials.append(wall_material())
    for poly, mi in zip(mesh.polygons, mat_idx):
        poly.material_index = mi
    for poly in mesh.polygons:
        poly.use_smooth = True
    return obj


def floor_material():
    mat = bpy.data.materials.new("CoveFloor")
    ensure_nodes(mat)
    bsdf = mat.node_tree.nodes["Principled BSDF"]
    bsdf.inputs["Base Color"].default_value = (0.020, 0.017, 0.014, 1.0)
    bsdf.inputs["Metallic"].default_value = 0.0
    bsdf.inputs["Roughness"].default_value = 0.22
    bsdf.inputs["IOR"].default_value = 1.45
    bsdf.inputs["Specular IOR Level"].default_value = 0.6
    return mat


def wall_material():
    mat = bpy.data.materials.new("CoveWall")
    ensure_nodes(mat)
    bsdf = mat.node_tree.nodes["Principled BSDF"]
    bsdf.inputs["Base Color"].default_value = (0.013, 0.0105, 0.0075, 1.0)
    bsdf.inputs["Metallic"].default_value = 0.0
    bsdf.inputs["Roughness"].default_value = 0.95
    bsdf.inputs["Specular IOR Level"].default_value = 0.0
    return mat


cove = build_cove()


# --------------------------------------------------------------------------- #
# Plinth: satin black metal disc with a soft bevel
# --------------------------------------------------------------------------- #
bpy.ops.mesh.primitive_cylinder_add(
    vertices=96, radius=PLINTH_RADIUS, depth=PLINTH_HEIGHT,
    end_fill_type="NGON", location=(0.0, 0.0, PLINTH_HEIGHT / 2.0),
)
plinth = bpy.context.active_object
plinth.name = "Plinth"

bev = plinth.modifiers.new("Bevel", "BEVEL")
bev.width = 0.012
bev.segments = 3
bev.limit_method = "ANGLE"
bpy.context.view_layer.objects.active = plinth
bpy.ops.object.modifier_apply(modifier=bev.name)
bpy.ops.object.shade_smooth_by_angle(angle=math.radians(35.0))

plinth_mat = bpy.data.materials.new("PlinthMetal")
ensure_nodes(plinth_mat)
pb = plinth_mat.node_tree.nodes["Principled BSDF"]
pb.inputs["Base Color"].default_value = (0.035, 0.033, 0.036, 1.0)
pb.inputs["Metallic"].default_value = 0.4
pb.inputs["Roughness"].default_value = 0.30
pb.inputs["Specular IOR Level"].default_value = 0.5
plinth.data.materials.append(plinth_mat)


# --------------------------------------------------------------------------- #
# Hero: trefoil torus knot as a polished champagne-gold sculpture
# --------------------------------------------------------------------------- #
def build_knot():
    p, q, n = 2, 3, 2200
    curve = bpy.data.curves.new("KnotCurve", "CURVE")
    curve.dimensions = "3D"
    curve.resolution_u = 1
    spline = curve.splines.new("POLY")
    spline.points.add(n - 1)
    for i in range(n):
        t = 2.0 * math.pi * i / n
        r = 2.0 + math.cos(q * t)
        x = r * math.cos(p * t)
        y = r * math.sin(p * t)
        z = math.sin(q * t)
        spline.points[i].co = (x, y, z, 1.0)
    spline.use_smooth = True
    curve.bevel_depth = 0.55
    curve.bevel_resolution = 8
    curve.use_fill_caps = True

    obj = bpy.data.objects.new("TorusKnot", curve)
    scene.collection.objects.link(obj)
    obj.scale = (KNOT_SCALE, KNOT_SCALE, KNOT_SCALE)
    obj.rotation_euler = (
        math.radians(74.0),
        math.radians(-10.0),
        math.radians(20.0),
    )

    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    bpy.ops.object.convert(target="MESH")
    knot = bpy.context.active_object
    knot.name = "TorusKnot"
    bpy.ops.object.shade_smooth()

    # Rest the lowest vertex of the sculpture on the plinth. (The local
    # axis-aligned bound box over-estimates once the object is rotated, so use
    # the evaluated mesh vertices instead.)
    bpy.context.view_layer.update()
    min_z = min((knot.matrix_world @ v.co).z for v in knot.data.vertices)
    knot.location.z += (PLINTH_HEIGHT + 0.004 - min_z)
    bpy.context.view_layer.update()
    zs = [(knot.matrix_world @ v.co).z for v in knot.data.vertices]
    xs = [(knot.matrix_world @ v.co).x for v in knot.data.vertices]
    print("SUBJECT: z %.3f..%.3f  x %.3f..%.3f"
          % (min(zs), max(zs), min(xs), max(xs)))
    return knot


def knot_material():
    mat = bpy.data.materials.new("ChampagneGold")
    ensure_nodes(mat)
    nodes = mat.node_tree.nodes
    links = mat.node_tree.links
    bsdf = nodes["Principled BSDF"]
    bsdf.inputs["Base Color"].default_value = (0.86, 0.74, 0.56, 1.0)
    bsdf.inputs["Metallic"].default_value = 1.0
    bsdf.inputs["Roughness"].default_value = 0.13
    bsdf.inputs["Specular IOR Level"].default_value = 0.5
    bsdf.inputs["Coat Weight"].default_value = 0.15
    bsdf.inputs["Coat Roughness"].default_value = 0.08

    noise = nodes.new("ShaderNodeTexNoise")
    noise.location = (-620, -160)
    noise.inputs["Scale"].default_value = 7.0
    noise.inputs["Detail"].default_value = 4.0
    noise.inputs["Roughness"].default_value = 0.55
    ramp = nodes.new("ShaderNodeValToRGB")
    ramp.location = (-400, -160)
    ramp.color_ramp.elements[0].position = 0.30
    ramp.color_ramp.elements[0].color = (0.085, 0.085, 0.085, 1.0)
    ramp.color_ramp.elements[1].position = 0.75
    ramp.color_ramp.elements[1].color = (0.165, 0.165, 0.165, 1.0)
    links.new(noise.outputs["Fac"], ramp.inputs["Fac"])
    links.new(ramp.outputs["Color"], bsdf.inputs["Roughness"])
    return mat


knot = build_knot()
knot.data.materials.append(knot_material())


# --------------------------------------------------------------------------- #
# Lighting: warm window key, warm top softbox, cool rim, cool fill
# --------------------------------------------------------------------------- #
def add_area(name, location, target, size, size_y, energy, color,
             shape="RECTANGLE"):
    data = bpy.data.lights.new(name, "AREA")
    data.shape = shape
    data.size = size
    data.size_y = size_y
    data.energy = energy
    data.color = color
    data.use_shadow = True
    obj = bpy.data.objects.new(name, data)
    scene.collection.objects.link(obj)
    obj.location = location
    direction = Vector(target) - Vector(location)
    obj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
    return obj


add_area(
    "Window_Warm", (-4.9, -0.9, 2.7), (0.0, 0.0, 1.0),
    4.2, 3.0, 760.0, (1.0, 0.70, 0.40),
)
add_area(
    "Key_Warm", (-2.1, -3.4, 4.2), (0.0, 0.0, 1.0),
    2.4, 1.7, 420.0, (1.0, 0.86, 0.68),
)
add_area(
    "Rim_Cool", (2.6, 2.2, 2.8), (0.0, 0.0, 1.05),
    1.8, 0.9, 2100.0, (0.36, 0.58, 1.0),
)
add_area(
    "Fill_Cool", (3.9, -2.7, 1.5), (0.0, 0.0, 0.9),
    3.2, 2.3, 150.0, (0.55, 0.72, 1.0),
)
add_area(
    "Backdrop_Cool", (4.6, 0.2, 2.6), (1.8, 4.0, 1.8),
    2.6, 1.9, 70.0, (0.55, 0.70, 1.0),
)
add_area(
    "Top_Soft", (0.4, 0.3, 5.3), (0.0, 0.0, 0.9),
    2.2, 2.2, 150.0, (1.0, 0.94, 0.86),
)


# --------------------------------------------------------------------------- #
# Camera: 85 mm, f/2.8, slow dolly-in + tiny orbit, 1 cm past the surface focus
# --------------------------------------------------------------------------- #
def camera_state(t):
    s = smooth(t)
    theta = math.radians(-8.0 + 4.5 * s)   # gentle orbit toward +X
    radius = 8.45 - 0.60 * s               # dolly in
    height = 1.40 + 0.10 * s
    aim = Vector((-0.16, 0.0, 0.97))
    pos = Vector((
        aim.x + radius * math.sin(theta),
        aim.y - radius * math.cos(theta),
        height,
    ))
    rot = (aim - pos).to_track_quat("-Z", "Y")
    return pos, rot, aim


cam_data = bpy.data.cameras.new("ShotCam")
cam_data.lens = 85.0
cam_data.sensor_width = 36.0
cam_data.sensor_fit = "AUTO"
cam_data.clip_start = 0.1
cam_data.clip_end = 200.0
cam = bpy.data.objects.new("ShotCam", cam_data)
scene.collection.objects.link(cam)
scene.camera = cam

cam_data.dof.use_dof = True
cam_data.dof.aperture_fstop = 2.8
cam_data.dof.aperture_blades = 0
cam.rotation_mode = "QUATERNION"

focus_target = bpy.data.objects.new("FocusTarget", None)
scene.collection.objects.link(focus_target)
focus_target.empty_display_type = "PLAIN_AXES"
focus_target.empty_display_size = 0.08
cam_data.dof.focus_object = focus_target

# Keyframe the camera at start / middle / end.
keyed_frames = [FRAME_START, (FRAME_START + FRAME_END) // 2, FRAME_END]
camera_positions = {}
for i, frame in enumerate(keyed_frames):
    pos, rot, aim = camera_state(i / (len(keyed_frames) - 1))
    camera_positions[frame] = pos
    cam.location = pos
    cam.rotation_quaternion = rot
    cam.keyframe_insert("location", frame=frame)
    cam.keyframe_insert("rotation_quaternion", frame=frame)

# Place the focus point 1 cm behind the knot surface along each camera ray,
# then keyframe it so focus tracks the sculpture through the push-in.
mesh_world = [knot.matrix_world @ v.co for v in knot.data.vertices]
for frame in keyed_frames:
    cam_pos = camera_positions[frame]
    nearest = min(mesh_world, key=lambda v: (v - cam_pos).length)
    ray_dir = (nearest - cam_pos).normalized()
    focus_target.location = nearest + ray_dir * 0.01
    focus_target.keyframe_insert("location", frame=frame)

# Keyframe defaults are Bezier with auto-clamped handles: a gentle ease in/out.


# --------------------------------------------------------------------------- #
# Render settings
# --------------------------------------------------------------------------- #
scene.render.resolution_x = RES_X
scene.render.resolution_y = RES_Y
scene.render.resolution_percentage = RES_PERCENT
scene.render.image_settings.file_format = "PNG"
scene.render.image_settings.color_mode = "RGB"
scene.render.image_settings.color_depth = "8"
scene.render.image_settings.compression = 15
scene.render.film_transparent = False
scene.render.use_compositing = True

# Color management: AgX, gentle contrast, tasteful exposure.
scene.view_settings.view_transform = "AgX"
scene.view_settings.look = "AgX - Medium High Contrast"
scene.view_settings.exposure = 0.12
scene.view_settings.gamma = 1.0

if ENGINE == "CYCLES":
    scene.render.engine = "CYCLES"
    scene.cycles.samples = CYCLES_SAMPLES
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.adaptive_threshold = 0.02
    scene.cycles.use_denoising = True
    set_prop(scene.cycles, "denoiser", "OPENIMAGEDENOISE")
    set_prop(scene.cycles, "denoising_input_passes", "RGB_ALBEDO_NORMAL")
    scene.cycles.max_bounces = 8
    scene.cycles.glossy_bounces = 6
    scene.cycles.transmission_bounces = 4
    scene.cycles.caustics_reflective = False
    scene.cycles.caustics_refractive = False
    scene.cycles.seed = 7
    try:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        prefs.compute_device_type = "METAL"
        prefs.get_devices()
        for dev in prefs.devices:
            dev.use = dev.type == "METAL"
        if any(dev.use for dev in prefs.devices):
            scene.cycles.device = "GPU"
            print("CYCLES: using Metal GPU")
        else:
            scene.cycles.device = "CPU"
    except Exception as exc:
        scene.cycles.device = "CPU"
        print("CYCLES: GPU setup failed (%s), using CPU" % exc)
else:
    scene.render.engine = "BLENDER_EEVEE"
    scene.eevee.taa_render_samples = EEVEE_SAMPLES
    set_prop(scene.eevee, "use_raytracing", True)
    set_prop(scene.eevee, "ray_tracing_method", "SCREEN")
    rt = getattr(scene.eevee, "ray_tracing_options", None)
    if rt:
        set_prop(rt, "resolution_scale", "2")
        set_prop(rt, "trace_max_roughness", 0.6)
        set_prop(rt, "screen_trace_quality", 0.5)
        set_prop(rt, "use_denoise", True)
    set_prop(scene.eevee, "use_shadows", True)
    set_prop(scene.eevee, "shadow_ray_count", 2)
    set_prop(scene.eevee, "shadow_step_count", 8)
    set_prop(scene.eevee, "use_fast_gi", True)
    set_prop(scene.eevee, "fast_gi_distance", 1.5)
    set_prop(scene.eevee, "fast_gi_resolution", "2")
    set_prop(scene.eevee, "bokeh_max_size", 160.0)
    set_prop(scene.eevee, "bokeh_threshold", 0.8)
    print("EEVEE: %d samples" % EEVEE_SAMPLES)

scene.render.use_motion_blur = False


# --------------------------------------------------------------------------- #
# Compositor: subtle bloom for the highlights
# --------------------------------------------------------------------------- #
def build_bloom():
    tree = bpy.data.node_groups.new("StudioComp", "CompositorNodeTree")
    tree.interface.new_socket(name="Image", in_out="OUTPUT",
                              socket_type="NodeSocketColor")
    rl = tree.nodes.new("CompositorNodeRLayers")
    rl.location = (-400, 0)
    glare = tree.nodes.new("CompositorNodeGlare")
    glare.location = (-120, 0)
    glare.inputs["Type"].default_value = "Bloom"
    glare.inputs["Quality"].default_value = "High"
    glare.inputs["Threshold"].default_value = 1.2
    glare.inputs["Strength"].default_value = 0.05
    glare.inputs["Size"].default_value = 0.45
    glare.inputs["Saturation"].default_value = 0.9
    out = tree.nodes.new("NodeGroupOutput")
    out.location = (200, 0)
    tree.links.new(rl.outputs["Image"], glare.inputs["Image"])
    tree.links.new(glare.outputs["Image"], out.inputs["Image"])
    scene.compositing_node_group = tree


build_bloom()


# --------------------------------------------------------------------------- #
# Render
# --------------------------------------------------------------------------- #
def render_frames():
    os.makedirs(OUT_DIR, exist_ok=True)
    if TEST:
        scene.frame_set(TEST_FRAME)
        scene.render.filepath = os.path.join(OUT_DIR, "test.png")
        t0 = time.time()
        bpy.ops.render.render(write_still=True)
        print("TEST RENDER: %.2fs -> %s" % (time.time() - t0,
                                            scene.render.filepath))
        return

    t0 = time.time()
    total = RENDER_END - RENDER_START + 1
    for frame in range(RENDER_START, RENDER_END + 1):
        scene.frame_set(frame)
        scene.render.filepath = os.path.join(
            OUT_DIR, "frame_%04d.png" % frame
        )
        t_frame = time.time()
        bpy.ops.render.render(write_still=True)
        elapsed = time.time() - t0
        done = frame - RENDER_START + 1
        eta = elapsed / done * (total - done)
        print(
            "FRAME %4d/%d  %.2fs/frame  elapsed %.0fs  eta %.0fs"
            % (frame, RENDER_END, time.time() - t_frame, elapsed, eta),
            flush=True,
        )
    print("RENDER DONE: %d frames in %.1fs -> %s"
          % (total, time.time() - t0, OUT_DIR))


render_frames()
