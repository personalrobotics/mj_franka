"""#210: where does the mjcb_time hook that `import mujoco` sets point? Prints the mapping
(file, file offset) holding the hook's address, and the nearest dynamic symbol."""
import ctypes, sys, mujoco
hook = ctypes.c_void_p.in_dll(ctypes.CDLL(f"libmujoco.so.{mujoco.__version__}"), "mjcb_time").value
for line in open("/proc/self/maps"):
    a, perms, off, dev, inode, *path = line.split()
    lo, hi = (int(x, 16) for x in a.split("-"))
    if lo <= hook < hi:
        print(f"mujoco {mujoco.__version__} hook {hook:#x} in {path[0] if path else '?'} perms {perms} fileoff {int(off,16)+hook-lo:#x}")
class Info(ctypes.Structure):
    _fields_ = [("fname", ctypes.c_char_p), ("fbase", ctypes.c_void_p), ("sname", ctypes.c_char_p), ("saddr", ctypes.c_void_p)]
i = Info(); libc = ctypes.CDLL(None)
libc.dladdr(ctypes.c_void_p(hook), ctypes.byref(i))
print("dladdr", i.fname, i.sname, hex(hook - (i.saddr or hook)), "fbase", hex(i.fbase or 0), "rel", hex(hook - (i.fbase or 0)))
