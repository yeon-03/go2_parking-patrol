import argparse, json, math, os, socket, struct, time
import numpy as np
from PIL import Image
ap = argparse.ArgumentParser(); ap.add_argument("--map", default=os.path.expanduser("~/map_sim/nav/garage_v2"))
ap.add_argument("--npts", type=int, default=4150); ap.add_argument("--hz", type=float, default=15.0); ap.add_argument("--fps", type=float, default=60.0)
ap.add_argument("--h", type=float, default=1.5, help="장애물 블록 높이 m"); ap.add_argument("--gui", action="store_true")
ap.add_argument("--vox", default="", help="3D 복셀 상자(npy, make_3d_assets.py) — 있으면 2D 지도 대신 3D 그대로")
a = ap.parse_args()
from isaacsim import SimulationApp
app = SimulationApp({"headless": not a.gui})
import carb, omni.usd, omni.timeline
import omni.replicator.core as rep
from pxr import Gf, Sdf, UsdGeom, UsdShade, UsdLux
from isaacsim.sensors.experimental.rtx import Lidar, LidarSensor, parse_generic_model_output_data
st = carb.settings.get_settings(); st.set("/app/player/useFixedTimeStepping", True); st.set("/app/runLoops/main/rateLimitEnabled", False)
stage = omni.usd.get_context().get_stage(); UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(stage, 1.0)
stage.SetTimeCodesPerSecond(a.fps); UsdGeom.Xform.Define(stage, "/World")
def material(name, base, coating="none", color=(0.5, 0.5, 0.5)):
    path = f"/World/Looks/{name}"; m = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/Shader"); sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color)); m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    p = m.GetPrim(); p.CreateAttribute("omni:simready:nonvisual:base", Sdf.ValueTypeNames.Token).Set(base)
    p.CreateAttribute("omni:simready:nonvisual:coating", Sdf.ValueTypeNames.Token).Set(coating)
    p.CreateAttribute("omni:simready:nonvisual:attributes", Sdf.ValueTypeNames.TokenArray).Set([]); return m
M = {"floor": material("floor", "concrete", "clearcoat", (0.45, 0.47, 0.5)), "obs": material("obs", "concrete", "paint", (0.8, 0.8, 0.75))}
def box(path, x0, x1, y0, y1, z0, z1, mat):
    c = UsdGeom.Cube.Define(stage, path); c.CreateSizeAttr(1.0); xf = UsdGeom.Xformable(c); xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)); xf.AddScaleOp().Set(Gf.Vec3f(x1 - x0, y1 - y0, z1 - z0))
    UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(M[mat])
def box_rot(path, cx, cy, L, W, H, yaw, mat):

    c = UsdGeom.Cube.Define(stage, path); c.CreateSizeAttr(1.0); xf = UsdGeom.Xformable(c); xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(cx, cy, H / 2)); xf.AddOrientOp().Set(Gf.Quatf(math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))); xf.AddScaleOp().Set(Gf.Vec3f(L, W, H))
    UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(M[mat])

import yaml
Y = yaml.safe_load(open(a.map + ".yaml")); res = Y["resolution"]; ox, oy = Y["origin"][:2]
occ = (np.array(Image.open(os.path.join(os.path.dirname(a.map + ".yaml"), Y["image"])))[::-1] < 128)
H_, W_ = occ.shape; used = np.zeros_like(occ); nb = 0
if a.vox:
    for b in np.load(a.vox): box(f"/World/obs/v{nb}", *map(float, b), "obs"); nb += 1
    occ = np.zeros_like(occ)
for r in range(H_):
    c = 0
    while c < W_:
        if occ[r, c] and not used[r, c]:
            c1 = c
            while c1 + 1 < W_ and occ[r, c1 + 1] and not used[r, c1 + 1]: c1 += 1
            r1 = r
            while r1 + 1 < H_ and occ[r1 + 1, c:c1 + 1].all() and not used[r1 + 1, c:c1 + 1].any(): r1 += 1
            used[r:r1 + 1, c:c1 + 1] = True
            box(f"/World/obs/b{nb}", ox + c * res, ox + (c1 + 1) * res, oy + r * res, oy + (r1 + 1) * res, 0, a.h, "obs"); nb += 1
            c = c1 + 1
        else: c += 1
box("/World/floor", ox, ox + W_ * res, oy, oy + H_ * res, -0.1, 0.0, "floor")
UsdLux.DomeLight.Define(stage, "/World/dome").CreateIntensityAttr(800)
print(f"장면: 지도 {W_}x{H_} 칸 → 블록 {nb}개", flush=True)

L = np.load(os.path.expanduser("~/map_sim/field/R_base_lidar_cloudbase.npz")); R_BL, T_BL = L["R"], L["t"]; BODY_Z = 0.32
S0 = json.load(open(a.map + "_start.json")); pose = [S0["x"], S0["y"], S0["yaw"]]; vel = [0.0, 0.0, 0.0]
rig = UsdGeom.Xform.Define(stage, "/World/rig"); xf = UsdGeom.Xformable(rig); xf.ClearXformOpOrder()
op_t = xf.AddTranslateOp(); op_o = xf.AddOrientOp(precision=UsdGeom.XformOp.PrecisionDouble)
def quat(R):
    w = math.sqrt(max(0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    if w > 1e-3: return (R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w
    from scipy.spatial.transform import Rotation; return tuple(Rotation.from_matrix(R).as_quat())
def set_rig():
    c, s = math.cos(pose[2]), math.sin(pose[2]); Rb = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    p = np.array([pose[0], pose[1], BODY_Z]) + Rb @ T_BL; x, y, z, w = quat(Rb @ R_BL)
    op_t.Set(Gf.Vec3d(*map(float, p))); op_o.Set(Gf.Quatd(float(w), Gf.Vec3d(float(x), float(y), float(z))))
lidar = Lidar.create(path="/World/rig/L1", config="Example_Solid_State", tick_rate=a.hz, accumulate_outputs=True)
prim = stage.GetPrimAtPath("/World/rig/L1"); er = np.random.default_rng(7); n = a.npts
az = er.uniform(-180, 180, n); el = np.degrees(np.arcsin(er.uniform(0, 1, n))); o_ = np.argsort(az); az, el = az[o_], el[o_]
fire = np.linspace(0, 1e9 / a.hz * 0.98, n).astype(np.uint32); E = "omni:sensor:Core:emitterState:s001:"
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
def S_(k, v): prim.GetAttribute("omni:sensor:Core:" + k).Set(v)
S_("numberOfEmitters", n); S_("numberOfChannels", n); S_("numLines", 1); S_("numRaysPerLine", [n])
S_("scanRateBaseHz", int(a.hz)); S_("reportRateBaseHz", int(a.hz)); S_("patternFiringRateHz", int(a.hz))
S_("nearRangeM", 0.05); S_("farRangeM", 30.0); S_("maxReturns", 1); S_("rangeAccuracyM", 0.02)
sensor = LidarSensor(lidar, annotators=[])
out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); DST = ("127.0.0.1", 47001)
inp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); inp.bind(("127.0.0.1", 47002)); inp.setblocking(False)
class Grab(rep.Writer):
    def __init__(self): self.data_structure = "renderProduct"; self.annotators = [rep.annotators.get("GenericModelOutput")]
    def write(self, data):
        for _, rp in data.get("renderProducts", {}).items():
            raw = rp.get("GenericModelOutput"); raw = raw.get("data") if isinstance(raw, dict) else raw
            g = parse_generic_model_output_data(raw)
            if g.numElements == 0: continue
            P = np.stack([np.asarray(g.x), np.asarray(g.y), np.asarray(g.z)], 1).astype(np.float32)
            if str(g.elementsCoordsType).upper().endswith("SPHERICAL"):
                azr, elr, r = np.radians(P[:, 0]), np.radians(P[:, 1]), P[:, 2]
                P = np.stack([r * np.cos(elr) * np.cos(azr), r * np.cos(elr) * np.sin(azr), r * np.sin(elr)], 1).astype(np.float32)
            P = P[np.isfinite(P).all(1)][:5000]
            out.sendto(b"C" + struct.pack("<ddddI", time.time(), *pose, len(P)) + P.tobytes(), DST)
rep.WriterRegistry.register(Grab); sensor.attach_writer("Grab")
tl = omni.timeline.get_timeline_interface(); set_rig()
for _ in range(10): app.update()
NOB = [0]
tl.play(); app.update(); dt = 1.0 / a.fps; w0 = time.time(); k = 0; t_cmd = 0.0
print("ISAAC_LIVE_READY 가상 Go2 준비 (UDP 47001/47002)", flush=True)
try:
    while app.is_running():
        try:
            while True:
                d, _ = inp.recvfrom(256)
                if len(d) == 41 and d[:1] == b"O":
                    x0, x1, y0, y1, hh = struct.unpack("<5d", d[1:41]); NOB[0] += 1; box(f"/World/extra/o{NOB[0]}", x0, x1, y0, y1, 0, hh, "obs"); print(f"장애물 추가 {NOB[0]}: x {x0:.1f}~{x1:.1f} y {y0:.1f}~{y1:.1f} 높이 {hh}", flush=True)
                elif len(d) == 49 and d[:1] == b"R":
                    cx, cy, L_, W2, hh, yw = struct.unpack("<6d", d[1:49]); NOB[0] += 1; box_rot(f"/World/extra/r{NOB[0]}", cx, cy, L_, W2, hh, yw, "obs")
                elif len(d) == 41 and d[:1] == b"M":
                    x0, x1, y0, y1, hh = struct.unpack("<5d", d[1:41]); stage.RemovePrim("/World/mover")
                    if hh > 0: box("/World/mover/b", x0, x1, y0, y1, 0, hh, "obs")
                elif len(d) == 1 and d == b"X":
                    stage.RemovePrim("/World/extra"); print("장애물 모두 지움", flush=True)
                elif len(d) == 24: vel[:] = struct.unpack("<ddd", d[:24]); t_cmd = time.time()
        except BlockingIOError: pass
        if time.time() - t_cmd > 0.5: vel[:] = [0.0, 0.0, 0.0]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        pose[0] += (c * vel[0] - s * vel[1]) * dt; pose[1] += (s * vel[0] + c * vel[1]) * dt; pose[2] = (pose[2] + vel[2] * dt + math.pi) % (2 * math.pi) - math.pi
        set_rig(); app.update(); k += 1
        out.sendto(b"P" + struct.pack("<dddd", time.time(), *pose), DST)
        lag = w0 + k * dt - time.time()
        if lag > 0: time.sleep(lag)
        if k % int(a.fps * 10) == 0: print(f"  {k*dt:6.0f}s 위치 ({pose[0]:.2f},{pose[1]:.2f}) {math.degrees(pose[2]):.0f}°  실시간 대비 {(time.time()-w0)/(k*dt):.2f}배 느림", flush=True)
except KeyboardInterrupt: pass
tl.stop(); app.close()
