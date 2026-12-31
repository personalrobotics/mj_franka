"""#210: which libmujoco functions call mjcb_time during one mj_step (not a timing). Each call's
backtrace is reduced to its innermost libmujoco frame, named by dladdr's nearest exported symbol."""
import collections, ctypes, sys, mujoco
xml = sys.argv[1]
lib = ctypes.CDLL(f"libmujoco.so.{mujoco.__version__}")
hook = ctypes.c_void_p.in_dll(lib, "mjcb_time")
orig = hook.value
libc = ctypes.CDLL(None)
class Info(ctypes.Structure):
    _fields_ = [("fname", ctypes.c_char_p), ("fbase", ctypes.c_void_p), ("sname", ctypes.c_char_p), ("saddr", ctypes.c_void_p)]
buf = (ctypes.c_void_p * 64)()
seq = []
def where():
    k = libc.backtrace(buf, 64)
    names = []
    for j in range(k):
        i = Info()
        if libc.dladdr(ctypes.c_void_p(buf[j]), ctypes.byref(i)) and i.fname and b"libmujoco" in i.fname:
            names.append(f"{(i.sname or b'?').decode()}+{buf[j] - (i.saddr or i.fbase):#x}")
    return names
def tick():
    seq.append(where())
    return 0.0
cb = ctypes.CFUNCTYPE(ctypes.c_double)(tick)
m = mujoco.MjModel.from_xml_path(xml); d = mujoco.MjData(m)
mujoco.mj_resetDataKeyframe(m, d, mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, "home"))
mujoco.mj_step(m, d)
hook.value = ctypes.cast(cb, ctypes.c_void_p).value
mujoco.mj_step(m, d)
hook.value = orig
print(f"mujoco {mujoco.__version__}: {len(seq)} calls in one mj_step")
c = collections.Counter(s[0].split("+")[0] if s else "?" for s in seq)
for k, v in sorted(c.items()): print(f"  innermost {k}: {v}")
for i, s in enumerate(seq): print(f"  {i:2d} " + " < ".join(x.split("+")[0] for x in s[:4]))
