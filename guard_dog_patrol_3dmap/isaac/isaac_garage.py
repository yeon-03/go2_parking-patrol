#!/usr/bin/env python3

import argparse, math, os, sys, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
import garage_common as G

ap = argparse.ArgumentParser()
ap.add_argument("--cars", default="half"); ap.add_argument("--ceil", type=float, default=2.7)
ap.add_argument("--seed", type=int, default=0); ap.add_argument("--sway", type=float, default=2.0)
ap.add_argument("--seconds", type=float, default=0, help="앞부분만 (0 = 전체)"); ap.add_argument("--out", default=os.path.join(HERE, "scans.npz"))
ap.add_argument("--npts", type=int, default=5000); ap.add_argument("--hz", type=float, default=10.0)
ap.add_argument("--fps", type=float, default=60.0); ap.add_argument("--slot-depth", type=float, default=5.0)
a = ap.parse_args()

from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import carb, omni.usd, omni.timeline
import omni.replicator.core as rep
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, UsdLux
from isaacsim.sensors.experimental.rtx import Lidar, LidarSensor, parse_generic_model_output_data

st = carb.settings.get_settings()
st.set("/app/player/useFixedTimeStepping", True); st.set("/app/runLoops/main/rateLimitEnabled", False)
stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(stage, 1.0)
stage.SetTimeCodesPerSecond(a.fps)
UsdGeom.Xform.Define(stage, "/World")

def material(name, base, coating="none", attrs=(), color=(0.5, 0.5, 0.5), rough=0.5, opacity=1.0):
    path = f"/World/Looks/{name}"; m = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/Shader"); sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
    sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(opacity)
    m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    p = m.GetPrim()
    p.CreateAttribute("omni:simready:nonvisual:base", Sdf.ValueTypeNames.Token).Set(base)
    p.CreateAttribute("omni:simready:nonvisual:coating", Sdf.ValueTypeNames.Token).Set(coating)
    p.CreateAttribute("omni:simready:nonvisual:attributes", Sdf.ValueTypeNames.TokenArray).Set(list(attrs))
    return m

M = {"floor": material("floor", "concrete", "clearcoat", color=(0.45, 0.47, 0.5), rough=0.15),
     "ceil": material("ceil", "concrete", color=(0.7, 0.7, 0.7)),
     "pillar": material("pillar", "concrete", "paint", color=(0.85, 0.85, 0.8)),
     "car": material("car", "steel", "paint_clearcoat", color=(0.6, 0.6, 0.65), rough=0.2),
     "car_dark": material("car_dark", "steel", "paint_clearcoat", color=(0.03, 0.03, 0.03), rough=0.2),
     "glass": material("glass", "clear_glass", attrs=("visually_transparent",), color=(0.1, 0.12, 0.15), rough=0.05, opacity=0.3),
     "tire": material("tire", "rubber", color=(0.05, 0.05, 0.05)),
     "line": material("line", "concrete", "paint", color=(0.9, 0.9, 0.9))}

def box(path, x0, x1, y0, y1, z0, z1, mat):
    c = UsdGeom.Cube.Define(stage, path); c.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(c); xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
    xf.AddScaleOp().Set(Gf.Vec3f(x1 - x0, y1 - y0, z1 - z0))
    UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(M[mat]); return c

box("/World/floor", -6, 21, -10, 14, -0.1, 0.0, "floor")
box("/World/ceiling", -6, 21, -10, 14, a.ceil, a.ceil + 0.2, "ceil")
for i, x in enumerate((0.0, 7.5, 15.0)):
    for j, y in enumerate((-2.0 - G.PIL / 2, 5.6 + G.PIL / 2)):
        box(f"/World/pillar_{i}{j}", x - G.PIL / 2, x + G.PIL / 2, y - G.PIL / 2, y + G.PIL / 2, 0, a.ceil, "pillar")
rng = np.random.default_rng(100 + a.seed)
slots = [(x0 + G.SLOT_W * (k + 0.5), y0, s) for x0 in (0.3, 8.1) for k in range(3) for y0, s in ((-2.0, -1), (5.6, 1))]
for n_, (cx, y0, s) in enumerate(slots):
    for dx in (-G.SLOT_W / 2, G.SLOT_W / 2):
        ya, yb = sorted((y0, y0 + s * a.slot_depth)); box(f"/World/line_{n_}_{int(dx > 0)}", cx + dx - 0.05, cx + dx + 0.05, ya, yb, 0, 0.002, "line")
ncar = {"full": 12, "half": 6, "none": 0}[a.cars]
for k, i in enumerate(rng.choice(12, ncar, replace=False)):
    cx, y0, s = slots[i]; cx += rng.uniform(-0.15, 0.15); h = rng.uniform(1.45, 1.75)
    dark = bool(rng.random() < 0.4); body = "car_dark" if dark else "car"
    yc = y0 + s * 3.0; L, W = 4.8, 1.85; p = f"/World/car_{k}"; UsdGeom.Xform.Define(stage, p)
    box(p + "/body", cx - W / 2, cx + W / 2, yc - L / 2, yc + L / 2, 0.18, 0.18 + 0.65, body)
    box(p + "/roof", cx - W / 2 + 0.1, cx + W / 2 - 0.1, yc - 0.9, yc + 1.0, h - 0.08, h, body)
    box(p + "/glass", cx - W / 2 + 0.12, cx + W / 2 - 0.12, yc - 1.2, yc + 1.25, 0.83, h - 0.08, "glass")
    for wx in (-1, 1):
        for wy in (-1, 1):
            box(p + f"/tire_{wx+1}{wy+1}", cx + wx * (W / 2 - 0.2) - 0.11, cx + wx * (W / 2 - 0.2) + 0.11,
                yc + wy * 1.45 - 0.33, yc + wy * 1.45 + 0.33, 0, 0.66, "tire")
light = UsdLux.DomeLight.Define(stage, "/World/dome"); light.CreateIntensityAttr(800)

t, S, roll, pitch, zb = G.trajectory(sway=a.sway, seed=a.seed); N = len(t)
if a.seconds > 0:
    N = min(N, int(a.seconds * 200))

def lidar_pose(tt):
    i = min(int(round(tt * 200)), N - 1)
    Rb = G.body_R(roll[i], pitch[i], S[i, 2]); pb = np.array([S[i, 0], S[i, 1], zb[i]])
    return Rb @ G.R_MOUNT, pb + Rb @ G.LIDAR_XYZ

rig = UsdGeom.Xform.Define(stage, "/World/rig"); rig_xf = UsdGeom.Xformable(rig); rig_xf.ClearXformOpOrder()
op_t = rig_xf.AddTranslateOp(); op_o = rig_xf.AddOrientOp(precision=UsdGeom.XformOp.PrecisionDouble)

def set_rig(tt):
    R, p = lidar_pose(tt); x, y, z, w = G.quat_from_R(R)
    op_t.Set(Gf.Vec3d(*map(float, p))); op_o.Set(Gf.Quatd(float(w), Gf.Vec3d(float(x), float(y), float(z))))

lidar = Lidar.create(path="/World/rig/L1", config="Example_Solid_State", tick_rate=a.hz, accumulate_outputs=True)
prim = stage.GetPrimAtPath("/World/rig/L1")
er = np.random.default_rng(7); n = a.npts
az = er.uniform(-180, 180, n); el = np.degrees(np.arcsin(er.uniform(0, 1, n)))
order = np.argsort(az); az, el = az[order], el[order]
fire = np.linspace(0, 1e9 / a.hz * 0.98, n).astype(np.uint32)
E = "omni:sensor:Core:emitterState:s001:"
for at in prim.GetAttributes():
    nm = at.GetName()
    if nm.startswith(E) and nm != E + "roi":
        v = at.Get()
        if v is not None and hasattr(v, "__len__") and len(v) > 1:
            tn = str(at.GetTypeName())
            if nm == E + "azimuthDeg": at.Set(az.astype(np.float32).tolist())
            elif nm == E + "elevationDeg": at.Set(el.astype(np.float32).tolist())
            elif nm == E + "fireTimeNs": at.Set(fire.tolist())
            elif nm == E + "channelId": at.Set(list(range(1, n + 1)))
            elif tn.startswith("float"): at.Set([0.0] * n)
            else: at.Set([0] * n)
def S_(k, v):
    prim.GetAttribute("omni:sensor:Core:" + k).Set(v)
S_("numberOfEmitters", n); S_("numberOfChannels", n); S_("numLines", 1); S_("numRaysPerLine", [n])
S_("scanRateBaseHz", int(a.hz)); S_("reportRateBaseHz", int(a.hz)); S_("patternFiringRateHz", int(a.hz))
S_("nearRangeM", 0.05); S_("farRangeM", 30.0); S_("maxReturns", 1); S_("rangeAccuracyM", 0.02)
print("LIDAR", {k: prim.GetAttribute("omni:sensor:Core:" + k).Get() for k in ("scanType", "numberOfEmitters", "scanRateBaseHz", "nearRangeM", "farRangeM")}, flush=True)
sensor = LidarSensor(lidar, annotators=[])

FR = []
class Grab(rep.Writer):
    def __init__(self):
        self.data_structure = "renderProduct"; self.annotators = [rep.annotators.get("GenericModelOutput")]
    def write(self, data):
        for _, rp in data.get("renderProducts", {}).items():
            raw = rp.get("GenericModelOutput"); raw = raw.get("data") if isinstance(raw, dict) else raw
            g = parse_generic_model_output_data(raw)
            if g.numElements == 0:
                continue
            P = np.stack([np.asarray(g.x), np.asarray(g.y), np.asarray(g.z)], 1).astype(np.float32)
            if str(g.elementsCoordsType).upper().endswith("SPHERICAL"):
                azr, elr, r = np.radians(P[:, 0]), np.radians(P[:, 1]), P[:, 2]
                P = np.stack([r * np.cos(elr) * np.cos(azr), r * np.cos(elr) * np.sin(azr), r * np.sin(elr)], 1).astype(np.float32)
            FR.append((int(g.timestampNs), P, np.asarray(g.scalar, np.float32).copy(),
                       np.asarray(g.timeOffsetNs, np.int64).copy(), str(g.elementsCoordsType)))
rep.WriterRegistry.register(Grab); sensor.attach_writer("Grab")

tl = omni.timeline.get_timeline_interface(); set_rig(0.0)
for _ in range(10):
    app.update()
tl.play(); app.update()
dt = 1.0 / a.fps; t_sim0 = tl.get_current_time(); w0 = time.time(); k = 0; T_end = (N - 1) / 200
print(f"ISAAC_START 장면 준비 끝, 경로 {T_end:.0f}초 시뮬 시작", flush=True)
while True:
    ts = tl.get_current_time() - t_sim0
    if ts > T_end:
        break
    set_rig(ts); app.update(); k += 1
    if k % int(a.fps * 10) == 0:
        print(f"  sim {ts:6.1f}/{T_end:.0f}s  스캔 {len(FR)}개  (실제 {time.time()-w0:.0f}s)", flush=True)
for _ in range(5):
    app.update()
tl.stop()
print(f"ISAAC_DONE 스캔 {len(FR)}개, 실제 {time.time()-w0:.0f}s, 좌표형식 {FR[0][4] if FR else '-'}", flush=True)
if FR:
    ts_ns = np.array([f[0] for f in FR], np.int64); cnt = np.array([len(f[1]) for f in FR])
    np.savez_compressed(a.out, ts_ns=ts_ns, t_sim0_ns=np.int64(round(t_sim0 * 1e9)), cnt=cnt, pts=np.concatenate([f[1] for f in FR]),
                        inten=np.concatenate([f[2] for f in FR]), toff=np.concatenate([f[3] for f in FR]),
                        seed=a.seed, cars=a.cars, sway=a.sway)
    print(f"저장 {a.out}: 스캔당 점 중앙 {int(np.median(cnt))}", flush=True)
app.close()
