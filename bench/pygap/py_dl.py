"""Run libgap_frozen.so's instrument (bench/rollout_bench.cpp) from a Python process
(bench/pygap/README.md): import the modules MJF_GAP_IMPORTS names (comma-separated), load the
library MJF_GAP_FROZEN names with ctypes, and call it with this script's arguments. The work and
the JSON line are rollout_bench's; only the process around it differs.
"""

import ctypes
import os
import sys

for mod in filter(None, os.environ.get("MJF_GAP_IMPORTS", "").split(",")):
    __import__(mod)
lib = ctypes.CDLL(os.environ["MJF_GAP_FROZEN"])
run = lib._Z11frozen_mainiPPc
run.argtypes = [ctypes.c_int, ctypes.POINTER(ctypes.c_char_p)]
args = ["rollout_bench", *sys.argv[1:]]
argv = (ctypes.c_char_p * len(args))(*(a.encode() for a in args))
rc = run(len(args), argv)
ctypes.CDLL(None).fflush(None)
sys.exit(rc)
