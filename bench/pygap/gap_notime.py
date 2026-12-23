"""Clear MuJoCo's mjcb_time hook after importing mujoco (bench/pygap/README.md): a diagnostic
control, not a fix. Linux.

The mujoco package's _callbacks extension sets libmujoco's global mjcb_time when it is imported.
mujoco.get_mjcb_time() still returns None, and mujoco.set_mjcb_time(None) leaves the pointer set,
so this module clears the C global directly. It reports the pointer before and after on stderr,
and fails unless the hook was set and is now clear.

    python -I gap_notime.py <script> <args ...>    run <script> as __main__ with the hook clear
    import gap_notime                              (embedded) clear it in this process
"""

import ctypes
import runpy
import sys

import mujoco

_hook = ctypes.c_void_p.in_dll(ctypes.CDLL(f"libmujoco.so.{mujoco.__version__}"), "mjcb_time")
_before = _hook.value
_hook.value = None
print(f"gap_notime: mjcb_time {_before and hex(_before)} -> {_hook.value}", file=sys.stderr)
if not _before or _hook.value:
    sys.exit("gap_notime: expected mjcb_time set by the import and clear after")

if __name__ == "__main__":
    script, sys.argv = sys.argv[1], sys.argv[1:]
    sys.path.insert(0, script.rsplit("/", 1)[0])
    runpy.run_path(script, run_name="__main__")
