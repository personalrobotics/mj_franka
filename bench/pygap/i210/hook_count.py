"""#210: how many times one mj_step calls mjcb_time, on this process's mujoco (exact count, via a
counting ctypes callback installed in place of the import's hook; not a timing)."""
import ctypes, json, sys, mujoco
xml, contact = sys.argv[1], len(sys.argv) > 2 and sys.argv[2] == "contact"
lib = ctypes.CDLL(f"libmujoco.so.{mujoco.__version__}")
hook = ctypes.c_void_p.in_dll(lib, "mjcb_time")
orig = hook.value
n = [0]
CB = ctypes.CFUNCTYPE(ctypes.c_double)
def tick():
    n[0] += 1
    return float(n[0])
cb = CB(tick)
spec = mujoco.MjSpec.from_file(xml)
m0 = spec.compile(); d0 = mujoco.MjData(m0)
home = mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_KEY, "home")
mujoco.mj_resetDataKeyframe(m0, d0, home); mujoco.mj_forward(m0, d0)
if contact:
    p = d0.xpos[m0.nbody - 1].copy()
    g = spec.worldbody.add_geom(); g.type = mujoco.mjtGeom.mjGEOM_SPHERE; g.size[0] = 0.05
    g.pos = [p[0] + 0.20, p[1], p[2]]; g.contype, g.conaffinity = 1, 2
m = spec.compile(); d = mujoco.MjData(m)
mujoco.mj_resetDataKeyframe(m, d, home)
hook.value = ctypes.cast(cb, ctypes.c_void_p).value
for k, f in (("mj_step", lambda: mujoco.mj_step(m, d)), ("mj_forward", lambda: mujoco.mj_forward(m, d)),
             ("mj_step1+2", lambda: (mujoco.mj_step1(m, d), mujoco.mj_step2(m, d)))):
    n[0] = 0
    for _ in range(100):
        f()
    print(json.dumps({"mujoco": mujoco.__version__, "contact": contact, "call": k, "hook_calls_per_call": n[0] / 100, "nthread": getattr(m.opt, "ccd_iterations", None) and None, "ncon": int(d.ncon), "nefc": int(d.nefc), "integrator": int(m.opt.integrator), "solver": int(m.opt.solver), "timestep": m.opt.timestep}))
hook.value = orig
