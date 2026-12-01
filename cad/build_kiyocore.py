# Kiyocore — photo-matched round multi-deck mecanum rover.
# Headless Blender build + Cycles render + GLB export (assembled & exploded).
import bpy, bmesh, math, os
from mathutils import Vector, Quaternion, Matrix

OUT = "V:/romi-lab/kiyocore_out"
os.makedirs(OUT, exist_ok=True)
TAU = math.tau

# ---------- scene reset ----------
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene

ROBOT = []            # every robot mesh (for GLB export + explode)
DECKS = {"base": [], "driver": [], "compute": [], "sensor": [], "camera": [], "cam": []}

def _tag(obj, deck=None):
    ROBOT.append(obj)
    if deck: DECKS[deck].append(obj)
    return obj

# ---------- material helper (version-safe Principled) ----------
_mats = {}
def mat(name, color, metallic=0.0, rough=0.6, transmission=0.0, ior=1.45):
    if name in _mats: return _mats[name]
    m = bpy.data.materials.new(name); m.use_nodes = True
    b = m.node_tree.nodes.get("Principled BSDF")
    def P(k, v):
        i = b.inputs.get(k)
        if i is not None:
            try: i.default_value = v
            except Exception: pass
    P("Base Color", (*color, 1.0)); P("Metallic", metallic); P("Roughness", rough)
    P("Transmission Weight", transmission); P("Transmission", transmission)
    P("IOR", ior); P("Specular IOR Level", 0.5); P("Specular", 0.5)
    _mats[name] = m
    return m

def setmat(obj, m):
    obj.data.materials.clear(); obj.data.materials.append(m)

# ---------- primitive helpers (real-size, scale applied) ----------
def cyl(r, h, loc=(0,0,0), verts=48, rot=None):
    bpy.ops.mesh.primitive_cylinder_add(radius=r, depth=h, vertices=verts, location=loc)
    o = bpy.context.active_object
    if rot is not None: o.rotation_euler = rot
    return o

def box(sx, sy, sz, loc=(0,0,0), rot=None):
    bpy.ops.mesh.primitive_cube_add(size=1, location=loc)
    o = bpy.context.active_object
    o.dimensions = (sx, sy, sz)
    bpy.context.view_layer.objects.update()
    if rot is not None: o.rotation_euler = rot
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    return o

def disc(r, h, loc=(0,0,0), verts=64):   # a thin cylinder = deck plate
    return cyl(r, h, loc, verts=verts)

def join(objs, name):
    bpy.ops.object.select_all(action='DESELECT')
    for o in objs: o.select_set(True)
    bpy.context.view_layer.objects.active = objs[0]
    bpy.ops.object.join()
    o = bpy.context.active_object; o.name = name
    return o

def bevel(obj, w=0.0007, seg=2):
    md = obj.modifiers.new("bevel", 'BEVEL')
    md.width = w; md.segments = seg; md.limit_method = 'ANGLE'; md.angle_limit = math.radians(40)
    md.harden_normals = False; md.use_clamp_overlap = True

# ---------- materials ----------
M_ACRYLIC = mat("acrylic_white", (0.90,0.92,0.93), 0.0, 0.32, transmission=0.18, ior=1.49)
M_MDF     = mat("mdf_tan",       (0.60,0.38,0.14), 0.0, 0.78)
M_BRASS   = mat("brass",         (0.83,0.58,0.14), 1.0, 0.30)
M_BLACKP  = mat("black_plastic", (0.045,0.045,0.05),0.0, 0.55)
M_DARK    = mat("dark_roller",   (0.10,0.10,0.11), 0.0, 0.70)
M_GREEN   = mat("lime_hub",      (0.40,0.85,0.05), 0.0, 0.42)
M_METAL   = mat("motor_metal",   (0.55,0.56,0.58), 0.85,0.38)
M_TEAL    = mat("battery_teal",  (0.0,0.62,0.56), 0.0, 0.42)
M_WHITE   = mat("powerbank_white",(0.90,0.91,0.92),0.0, 0.42)
M_PCBGRN  = mat("pi_green",      (0.03,0.48,0.14), 0.0, 0.55)
M_BLUE    = mat("esp_blue",      (0.03,0.08,0.48), 0.0, 0.50)
M_BUCK    = mat("buck_blue",     (0.03,0.20,0.82), 0.0, 0.48)
M_HEAT    = mat("heatsink",      (0.18,0.18,0.20), 0.9, 0.45)
M_SILVER  = mat("silver",        (0.78,0.78,0.80), 0.9, 0.35)
M_SLATE   = mat("phone_slate",   (0.10,0.11,0.13), 0.2, 0.40)
M_LENS    = mat("lens",          (0.02,0.02,0.03), 0.3, 0.15)
M_TXT     = mat("kiyo_text",     (0.12,0.12,0.13), 0.0, 0.5)
# cables
M_CWHITE  = mat("cable_white",   (0.88,0.88,0.90), 0.0, 0.5)
M_CRED    = mat("cable_red",     (0.55,0.08,0.08), 0.0, 0.5)
M_CBLACK  = mat("cable_black",   (0.05,0.05,0.06), 0.0, 0.5)
M_CYEL    = mat("cable_yellow",  (0.6,0.5,0.05), 0.0, 0.5)

# ---------- geometry constants ----------
R = 0.10                 # deck radius (200mm dia)
T = 0.0035               # plate thickness
Z = {"base":0.0, "driver":0.047, "compute":0.094, "sensor":0.141, "camera":0.206}
DECK_MAT = {"base":M_MDF, "driver":M_MDF, "compute":M_ACRYLIC, "sensor":M_ACRYLIC, "camera":M_ACRYLIC}

# ---------- decks ----------
for name, z in Z.items():
    p = disc(R, T, (0,0,z)); p.name = f"deck_{name}"
    setmat(p, DECK_MAT[name]); bevel(p, 0.0009); _tag(p, name)

# kiyocore engraving on top plate
bpy.ops.object.text_add(location=(0,0, Z["camera"]+T/2+0.0004))
txt = bpy.context.active_object; txt.data.body = "kiyocore"
txt.data.align_x='CENTER'; txt.data.align_y='CENTER'; txt.data.size=0.022
txt.data.extrude=0.0006
bpy.ops.object.convert(target='MESH'); setmat(txt, M_TXT); _tag(txt, "camera")

# ---------- standoffs: 6 around edge, alt brass/black, full height ----------
z0 = -0.004; z1 = Z["camera"]+T/2
hgt = z1 - z0; zc = (z0+z1)/2
for i in range(6):
    a = i/6*TAU + math.radians(30)
    x,y = 0.089*math.cos(a), 0.089*math.sin(a)
    s = cyl(0.0022, hgt, (x,y,zc), verts=12)
    setmat(s, M_BRASS if i%2==0 else M_BLACKP); bevel(s,0.0004); _tag(s)  # standoffs stay on explode

# ---------- mecanum wheel ----------
def wheel(loc, az):
    parts=[]
    hub = cyl(0.026, 0.020, (0,0,0), verts=28, rot=(math.radians(90),0,0)); setmat(hub,M_GREEN); parts.append(hub)
    for s in (-1,1):   # green side cheeks
        c = cyl(0.028, 0.004, (0, s*0.012, 0), verts=28, rot=(math.radians(90),0,0)); setmat(c,M_GREEN); parts.append(c)
    radial_r = 0.0245
    for i in range(9):
        ang = i/9*TAU
        radial = Vector((math.cos(ang),0,math.sin(ang)))
        axis = Quaternion(radial, math.radians(45)) @ Vector((0,1,0))
        rol = cyl(0.0050, 0.026, (radial.x*radial_r, 0, radial.z*radial_r), verts=10)
        rol.rotation_euler = axis.to_track_quat('Z','Y').to_euler()
        setmat(rol, M_DARK); parts.append(rol)
    w = join(parts, "wheel")
    w.rotation_euler = (0,0,az)
    w.location = loc
    bevel(w, 0.0005); return w

# ---------- base: motors, wheels, battery ----------
wheel_r = 0.098
for i in range(4):
    a = math.radians(45) + i*math.radians(90)
    x,y = wheel_r*math.cos(a), wheel_r*math.sin(a)
    _tag(wheel((x,y,-0.006), a + math.radians(90)), "base")
    # motor can tucked inboard of each wheel
    mx,my = 0.060*math.cos(a), 0.060*math.sin(a)
    mot = cyl(0.0125, 0.045, (mx,my,-0.006), verts=20,
              rot=(0,math.radians(90), a))
    setmat(mot, M_METAL); bevel(mot,0.0005); _tag(mot,"base")

# teal 18650 pack under base deck (4 cells)
for i in range(4):
    bx = -0.03 + (i%2)*0.06; by = -0.016 + (i//2)*0.032
    cell = cyl(0.0095, 0.066, (bx,by,-0.016), verts=20, rot=(0,math.radians(90),0))
    setmat(cell, M_TEAL); bevel(cell,0.0006); _tag(cell,"base")
bms = box(0.05,0.03,0.008,(0,0,0.016)); setmat(bms,M_BLUE); bevel(bms); _tag(bms,"base")

# ---------- driver deck: 2x L298N (+heatsink), ESP32, IMU, buck ----------
def board(sx,sy,sz,loc,m,deck):
    o=box(sx,sy,sz,loc); setmat(o,m); bevel(o); _tag(o,deck); return o
zz = Z["driver"]+T/2
l1 = board(0.043,0.043,0.006,(-0.03, 0.03, zz+0.003), M_BLACKP,"driver")
l2 = board(0.043,0.043,0.006,( 0.03, 0.03, zz+0.003), M_BLACKP,"driver")
for lx in (-0.03,0.03):
    hs = board(0.03,0.012,0.012,(lx,0.045,zz+0.006), M_HEAT,"driver")
board(0.051,0.028,0.006,(0.0,-0.03,zz+0.003), M_BLUE,"driver")   # ESP32-WROOM
board(0.021,0.016,0.004,(-0.045,-0.02,zz+0.002), M_BLACKP,"driver")  # MPU6050
board(0.022,0.017,0.006,(0.045,-0.015,zz+0.003), M_BUCK,"driver")   # buck

# ---------- compute deck: Raspberry Pi 4B + white power bank ----------
zc = Z["compute"]+T/2
pi = board(0.056,0.085,0.006,(-0.022,0.0,zc+0.003), M_PCBGRN,"compute")
# USB/ethernet silver blocks on Pi
for off in (-0.028,-0.010,0.012):
    board(0.016,0.013,0.010,(-0.022+0.028, off, zc+0.009), M_SILVER,"compute")
pb = box(0.090,0.034,0.022,(0.028,0.0,zc+0.013)); setmat(pb,M_WHITE); bevel(pb,0.0012); _tag(pb,"compute")
# USB ports on power bank (dark slots)
for sx in (-0.012,0.012):
    board(0.010,0.004,0.006,(0.028+sx,0.018,zc+0.013), M_BLACKP,"compute")

# ---------- sensor deck: RPLIDAR A1 centered ----------
zl = Z["sensor"]+T/2
base_l = cyl(0.035,0.028,(0,0,zl+0.014),verts=40); setmat(base_l,M_BLACKP); bevel(base_l,0.0008); _tag(base_l,"sensor")
dome = cyl(0.030,0.014,(0,0,zl+0.035),verts=40); setmat(dome,M_BLACKP); bevel(dome,0.001); _tag(dome,"sensor")
cap  = cyl(0.020,0.006,(0,0,zl+0.045),verts=32); setmat(cap,M_DARK); bevel(cap); _tag(cap,"sensor")

# ---------- cam place: small tripod + smartphone (portrait) above top ----------
cam_z = Z["camera"]+0.055
# tripod legs (3, splayed outward)
for i in range(3):
    a=i/3*TAU
    leg=cyl(0.0018,0.072,(0.02*math.cos(a),0.02*math.sin(a), Z["camera"]+T/2+0.028),verts=8)
    leg.rotation_euler=(0.35*math.sin(a), -0.35*math.cos(a), 0)
    setmat(leg,M_BLACKP); bevel(leg,0.0004); _tag(leg,"cam")
head=cyl(0.006,0.010,(0,0,cam_z-0.010),verts=12); setmat(head,M_BLACKP); bevel(head); _tag(head,"cam")
phone=box(0.035,0.008,0.072,(0,0,cam_z+0.028)); setmat(phone,M_SLATE); bevel(phone,0.0008); _tag(phone,"cam")
lens=cyl(0.006,0.004,(0.010,-0.005,cam_z+0.050),verts=20,rot=(math.radians(90),0,0)); setmat(lens,M_LENS); bevel(lens); _tag(lens,"cam")

# ---------- a few neat cables ----------
def cable(p0,p1,m,r=0.0022):
    cu=bpy.data.curves.new("cab",'CURVE'); cu.dimensions='3D'; cu.bevel_depth=r; cu.bevel_resolution=3
    sp=cu.splines.new('BEZIER'); sp.bezier_points.add(2)
    pts=[Vector(p0), (Vector(p0)+Vector(p1))/2+Vector((0,0.03,0.01)), Vector(p1)]
    for bp,co in zip(sp.bezier_points,pts):
        bp.co=co; bp.handle_left_type='AUTO'; bp.handle_right_type='AUTO'
    ob=bpy.data.objects.new("cable",cu); bpy.context.collection.objects.link(ob)
    setmat(ob,m); _tag(ob)  # cables static
cable((0.028,0.0,zc+0.025),(0.0,-0.02,Z["sensor"]), M_CWHITE)
cable((-0.03,0.03,zz+0.006),( -0.02,0.04,zc), M_CRED)
cable((0.02,-0.02,zz+0.006),(0.0,-0.03,zc), M_CYEL)

# ---------- backdrop + lights ----------
bpy.ops.mesh.primitive_plane_add(size=5, location=(0,0,-0.040)); floor=bpy.context.active_object
setmat(floor, mat("backdrop",(0.86,0.87,0.88),0,0.9))
bpy.ops.mesh.primitive_plane_add(size=5, location=(0,1.1,0.9)); wall=bpy.context.active_object
wall.rotation_euler=(math.radians(90),0,0); setmat(wall, _mats["backdrop"])

tgt = bpy.data.objects.new("tgt", None); bpy.context.collection.objects.link(tgt); tgt.location=(0,0,0.07)
def area(name,loc,size,power):
    l=bpy.data.lights.new(name,'AREA'); l.size=size; l.energy=power
    o=bpy.data.objects.new(name,l); bpy.context.collection.objects.link(o); o.location=loc
    c=o.constraints.new('TRACK_TO'); c.target=tgt; c.track_axis='TRACK_NEGATIVE_Z'; c.up_axis='UP_Y'
    return o
area("key",(0.55,-0.55,0.75),0.7,48)
area("fill",(-0.65,-0.35,0.45),1.1,16)
area("rim",(-0.15,0.65,0.70),0.6,48)
area("back",(0.0,0.9,1.3),2.6,55)   # lifts backdrop toward white
world=bpy.data.worlds.new("w"); scene.world=world; world.use_nodes=True
world.node_tree.nodes["Background"].inputs[0].default_value=(1,1,1,1)
world.node_tree.nodes["Background"].inputs[1].default_value=0.10

# ---------- camera ----------
camd=bpy.data.cameras.new("cam"); camd.lens=85; camobj=bpy.data.objects.new("cam",camd)
bpy.context.collection.objects.link(camobj); scene.camera=camobj
cc=camobj.constraints.new('TRACK_TO'); cc.target=tgt; cc.track_axis='TRACK_NEGATIVE_Z'; cc.up_axis='UP_Y'
def place_cam(center,d,az,elev):
    tgt.location=center
    camobj.location=(d*math.cos(elev)*math.sin(az), -d*math.cos(elev)*math.cos(az), center[2]+d*math.sin(elev))

# ---------- render settings ----------
scene.render.engine='CYCLES'
try:
    prefs=bpy.context.preferences.addons['cycles'].preferences
    for backend in ('OPTIX','CUDA','HIP','ONEAPI'):
        try:
            prefs.compute_device_type=backend; prefs.refresh_devices()
            if any(d.type!='CPU' for d in prefs.devices):
                for d in prefs.devices: d.use=True
                scene.cycles.device='GPU'; print("GPU backend:",backend); break
        except Exception as e: print("backend fail",backend,e)
except Exception as e: print("no gpu prefs",e)
scene.cycles.samples=512
scene.cycles.use_adaptive_sampling=True
scene.cycles.adaptive_threshold=0.004
scene.cycles.use_denoising=True
scene.cycles.time_limit=150          # per-frame cap (s) for speed
scene.render.resolution_x=2400; scene.render.resolution_y=1800
scene.render.image_settings.file_format='PNG'
try: scene.view_settings.view_transform='Filmic'; scene.view_settings.exposure=0.3
except Exception: pass
try: scene.view_settings.look='High Contrast'
except Exception:
    try: scene.view_settings.look='Filmic - High Contrast'
    except Exception: pass

# shade smooth round parts for clean highlights
for o in ROBOT:
    try:
        if o.type=='MESH' and len(o.data.polygons)>20:
            for p in o.data.polygons: p.use_smooth=True
    except Exception: pass

bpy.context.view_layer.update()

# ---------- save blend ----------
bpy.ops.wm.save_as_mainfile(filepath=f"{OUT}/kiyocore.blend")

# ---------- export GLB (assembled) ----------
def export_glb(path):
    bpy.ops.object.select_all(action='DESELECT')
    for o in ROBOT:
        try: o.select_set(True)
        except Exception: pass
    bpy.ops.export_scene.gltf(filepath=path, export_format='GLB',
        use_selection=True, export_apply=True, export_yup=True)

export_glb(f"{OUT}/kiyocore_assembled.glb")

# ---------- render assembled ----------
place_cam((0,0,0.15), 1.34, math.radians(42), math.radians(30))
bpy.context.view_layer.update()
scene.render.filepath=f"{OUT}/render_assembled.png"; bpy.ops.render.render(write_still=True)

# ---------- explode: slide decks up along standoffs ----------
EXPL={"base":0.0,"driver":0.06,"compute":0.12,"sensor":0.18,"camera":0.24,"cam":0.30}
for deck,off in EXPL.items():
    for o in DECKS[deck]:
        o.location.z += off
bpy.context.view_layer.update()
export_glb(f"{OUT}/kiyocore_exploded.glb")
place_cam((0,0,0.31), 2.2, math.radians(42), math.radians(25))
bpy.context.view_layer.update()
scene.render.filepath=f"{OUT}/render_exploded.png"; bpy.ops.render.render(write_still=True)

with open(f"{OUT}/DONE.txt","w") as f: f.write("ok\n")
print("KIYOCORE_BUILD_DONE objects=%d" % len(ROBOT))
