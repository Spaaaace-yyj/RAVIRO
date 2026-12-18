"""Run the simulator's C++ renderer and range rig with a headless EGL context."""
import ctypes as C
import sys
from pathlib import Path
from mujoco.egl import GLContext

context = GLContext(640, 480)
context.make_current()
try:
    module = C.CDLL(str(Path(sys.argv[1]).resolve()))
    module.simulate.argtypes = [C.c_char_p, C.c_int, C.c_int]
    failures = [module.simulate(sys.argv[2].encode(), down, shock)
                for shock in (0, 1, 2, 3, 4, 5, 6) for down in (0, 1)]
finally:
    context.free()
raise SystemExit(int(any(failures)))
