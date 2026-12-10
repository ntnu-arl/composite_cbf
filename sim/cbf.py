"""ctypes wrapper around the C++ CbfSafetyFilter (built from ../src by sim/CMakeLists.txt)."""

import ctypes
import pathlib
import sys

import numpy as np
import yaml

SIM_DIR = pathlib.Path(__file__).resolve().parent
PKG_DIR = SIM_DIR.parent
DEFAULT_FILTER_CFG = PKG_DIR / "config" / "anymal.yaml"

# status flags, mirror of CbfStatus in CbfSafetyFilter.hpp
CBF_WARN_OBS_TIMEOUT = 1 << 0
CBF_WARN_CMD_TIMEOUT = 1 << 1
CBF_ERR_NAN_OUTPUT = 1 << 2
CBF_ERR_ODOM_TIMEOUT = 1 << 3
CBF_ERR_OBS_STREAM_LOST = 1 << 4
STOP_FLAGS = CBF_WARN_CMD_TIMEOUT | CBF_ERR_NAN_OUTPUT | CBF_ERR_ODOM_TIMEOUT | CBF_ERR_OBS_STREAM_LOST

# node-level parameters that are not part of CbfConfig
NODE_PARAMS = {"frame_body", "ctrl_freq", "output_frame_viz"}
INPUT_MODES = {"acceleration": 0, "velocity": 1}


def status_str(status):
    names = []
    if status & CBF_WARN_OBS_TIMEOUT:
        names.append("OBS_TIMEOUT")
    if status & CBF_WARN_CMD_TIMEOUT:
        names.append("CMD_TIMEOUT")
    if status & CBF_ERR_NAN_OUTPUT:
        names.append("NAN_OUTPUT")
    if status & CBF_ERR_ODOM_TIMEOUT:
        names.append("ODOM_TIMEOUT")
    if status & CBF_ERR_OBS_STREAM_LOST:
        names.append("OBS_STREAM_LOST")
    return "|".join(names) if names else "OK"


def _find_lib():
    for name in ("libcbf_capi.dylib", "libcbf_capi.so"):
        p = SIM_DIR / "build" / name
        if p.exists():
            return p
    sys.exit(
        "CBF library not found. Build it first:\n"
        "  cmake -S sim -B sim/build -DCMAKE_BUILD_TYPE=Release && cmake --build sim/build"
    )


def load_filter_config(path=DEFAULT_FILTER_CFG):
    """Load the node's ROS 2 parameter file (<node>: ros__parameters: {...}) as a flat dict."""
    with open(path) as f:
        cfg = yaml.safe_load(f) or {}
    if len(cfg) == 1:
        inner = next(iter(cfg.values()))
        if isinstance(inner, dict) and "ros__parameters" in inner:
            cfg = inner["ros__parameters"]
    return dict(cfg)


class CbfFilter:
    def __init__(self, params=None):
        lib = ctypes.CDLL(str(_find_lib()))
        lib.cbf_create.restype = ctypes.c_void_p
        lib.cbf_destroy.argtypes = [ctypes.c_void_p]
        lib.cbf_set_param.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_double]
        lib.cbf_set_param.restype = ctypes.c_int
        for fn in (lib.cbf_set_cmd, lib.cbf_set_vel):
            fn.argtypes = [ctypes.c_void_p] + [ctypes.c_double] * 5  # vx, vy, vz, wz, t
        lib.cbf_set_obstacles.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_float), ctypes.c_int, ctypes.c_double]
        lib.cbf_apply.argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.POINTER(ctypes.c_float)]
        lib.cbf_apply.restype = ctypes.c_uint
        self._lib = lib
        self._h = lib.cbf_create()
        self._out = (ctypes.c_float * 3)()
        if params:
            self.set_params(params)

    def __del__(self):
        if getattr(self, "_h", None):
            self._lib.cbf_destroy(self._h)
            self._h = None

    def set_params(self, params):
        for k, v in params.items():
            if k in NODE_PARAMS:
                continue
            if k == "input_mode":
                if v not in INPUT_MODES:
                    raise ValueError(f"input_mode must be one of {list(INPUT_MODES)}, got '{v}'")
                v = INPUT_MODES[v]
            if not self._lib.cbf_set_param(self._h, k.encode(), float(v)):
                print(f"[cbf] warning: unknown filter parameter '{k}' ignored")

    def set_cmd(self, v, wz, t):
        """Desired base velocity (vx, vy) and yaw rate."""
        self._lib.cbf_set_cmd(self._h, float(v[0]), float(v[1]), 0.0, float(wz), t)

    def set_vel(self, v, wz, t):
        """Measured base velocity (vx, vy) and yaw rate."""
        self._lib.cbf_set_vel(self._h, float(v[0]), float(v[1]), 0.0, float(wz), t)

    def set_obstacles(self, pts_xy, t):
        """pts_xy: (N, 2) array of obstacle points in the cloud frame (base frame if lidar_offset is 0)."""
        n = len(pts_xy)
        xyz = np.zeros((n, 3), dtype=np.float32)
        if n:
            xyz[:, :2] = pts_xy
        xyz = np.ascontiguousarray(xyz)
        self._lib.cbf_set_obstacles(self._h, xyz.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), n, t)

    def apply(self, t):
        status = self._lib.cbf_apply(self._h, t, self._out)
        return np.array([self._out[0], self._out[1]]), status
