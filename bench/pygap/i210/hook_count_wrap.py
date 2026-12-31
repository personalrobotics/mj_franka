"""#210: run a script (bench/py_rollout_bench.py) with mjcb_time replaced by a counting callback,
and report on stderr how many times it was called (exact; not a timing).

    python -I hook_count_wrap.py <script> <args ...>
"""
import atexit, ctypes, runpy, sys, threading
import mujoco
hook = ctypes.c_void_p.in_dll(ctypes.CDLL(f"libmujoco.so.{mujoco.__version__}"), "mjcb_time")
if not hook.value:
    sys.exit("hook_count_wrap: expected mjcb_time set by the import")
n = [0]
lock = threading.Lock()
def tick():
    with lock:
        n[0] += 1
    return 0.0
cb = ctypes.CFUNCTYPE(ctypes.c_double)(tick)
hook.value = ctypes.cast(cb, ctypes.c_void_p).value
atexit.register(lambda: print(f"hook_count_wrap: mujoco {mujoco.__version__} mjcb_time calls {n[0]}", file=sys.stderr))
script, sys.argv = sys.argv[1], sys.argv[1:]
sys.path.insert(0, script.rsplit("/", 1)[0])
runpy.run_path(script, run_name="__main__")
