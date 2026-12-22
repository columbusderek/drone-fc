"""The C++ vision core (vision/core) behind the Python tracker's interface.

CoreTracker is a CubeTracker whose marker finding and pose come from the compiled library; same arguments, same
results (tools/compare_core.py checks it on saved pictures).  Build it on the machine that runs it:

    cmake -S core -B core/build && cmake --build core/build -j
"""
import ctypes as C
import os
from pathlib import Path

import numpy as np

from .track import CubePose, CubeTracker

MAX_MARKERS = 16
BUILD = Path(__file__).resolve().parents[1] / 'core' / 'build'


class _Detections(C.Structure):
    _fields_ = [('n', C.c_int32 * 2), ('id', C.c_int32 * MAX_MARKERS * 2), ('px', C.c_double * 2 * 4 * MAX_MARKERS * 2)]


class _Pose(C.Structure):
    _fields_ = [('ok', C.c_int32), ('has_pose', C.c_int32), ('n_l', C.c_int32), ('n_r', C.c_int32),
                ('n_corners', C.c_int32), ('ids_l', C.c_int32 * MAX_MARKERS), ('ids_r', C.c_int32 * MAX_MARKERS),
                ('T', C.c_double * 16), ('rms_px', C.c_double), ('max_px', C.c_double),
                ('method', C.c_char * 16), ('reason', C.c_char * 64)]


class _Options(C.Structure):
    _fields_ = [('min_view_cos', C.c_double), ('marker_gate_px', C.c_double), ('joint_gate_px', C.c_double),
                ('stereo_only', C.c_int32), ('allow_mono', C.c_int32), ('full_every', C.c_int32)]


def library_path():
    """The built library, or None (P6V_CORE_LIB overrides the place)."""
    env = os.environ.get('P6V_CORE_LIB')
    places = [Path(env)] if env else [BUILD / 'libp6v_core.so', BUILD / 'Release' / 'p6v_core.dll']
    return next((p for p in places if p.is_file()), None)


def _load():
    path = library_path()
    if path is None:
        raise FileNotFoundError('C++ core not built: cmake -S core -B core/build && cmake --build core/build -j')
    lib = C.CDLL(str(path))
    dbl = C.POINTER(C.c_double)
    lib.p6v_tracker_new.restype = C.c_void_p
    lib.p6v_tracker_new.argtypes = [dbl, dbl, dbl, dbl, dbl, C.c_int32, C.POINTER(C.c_int32), dbl, C.POINTER(_Options)]
    lib.p6v_hw_clock.restype = C.c_double
    lib.p6v_hw_clock.argtypes = []
    lib.p6v_tracker_free.restype = None
    lib.p6v_tracker_free.argtypes = [C.c_void_p]
    lib.p6v_detect.argtypes = [C.c_void_p, C.c_void_p, C.c_void_p, C.c_int32, C.c_int32, C.c_int32, C.POINTER(_Detections)]
    lib.p6v_estimate.argtypes = [C.c_void_p, C.POINTER(_Detections), C.POINTER(_Pose)]
    return lib


class CoreTracker(CubeTracker):
    def __init__(self, spec, rig, full_every=15, **kw):
        super().__init__(spec, rig, **kw)
        self._t = None
        self._lib = _load()
        ids = np.array(sorted(self.model), np.int32)
        corners = np.ascontiguousarray([self.model[i] for i in ids], dtype=float)
        a = lambda x, n: np.ascontiguousarray(x, dtype=float).reshape(n)
        p = lambda x: x.ctypes.data_as(C.POINTER(C.c_double))
        arrays = [a(rig.K_l, 9), a(rig.d_l, 5), a(rig.K_r, 9), a(rig.d_r, 5), a(rig.T_rl, 16)]
        opt = _Options(self.min_view_cos, self.marker_gate_px, self.joint_gate_px, self.stereo_only, self.allow_mono,
                       full_every)
        self._t = self._lib.p6v_tracker_new(*map(p, arrays), len(ids), ids.ctypes.data_as(C.POINTER(C.c_int32)),
                                            p(corners), C.byref(opt))
        if not self._t:
            raise RuntimeError('C++ tracker could not be created')

    def __del__(self):
        if getattr(self, '_t', None):
            self._lib.p6v_tracker_free(self._t)
            self._t = None

    def hw_clock(self):
        """Now, on the clock of the Jetson camera's time stamps (s); -1 where there is none."""
        return self._lib.p6v_hw_clock()

    def _detect(self, left, right, live):
        left, right = np.ascontiguousarray(left), np.ascontiguousarray(right)
        if left.ndim != 2 or left.shape != right.shape or left.dtype != np.uint8 or right.dtype != np.uint8:
            raise ValueError('two 8-bit grey images of the same size are needed')
        d = _Detections()
        rc = self._lib.p6v_detect(self._t, left.ctypes.data, right.ctypes.data, left.shape[1], left.shape[0], live,
                                  C.byref(d))
        if rc:
            raise RuntimeError(f'p6v_detect failed ({rc})')
        px = np.ctypeslib.as_array(d.px)
        return tuple({int(d.id[e][i]): px[e, i].copy() for i in range(d.n[e])} for e in (0, 1))

    def detect_pair(self, left, right):
        return self._detect(left, right, 0)

    def detect_next(self, left, right, restart=False):
        """Consecutive frames: looks near the last markers first (one caller at a time).  restart: the first one."""
        return self._detect(left, right, 2 if restart else 1)

    def estimate(self, left, right, dets=None):
        dets = dets if dets is not None else self.detect_pair(left, right)
        d, o = _Detections(), _Pose()
        for e in (0, 1):
            if len(dets[e]) > MAX_MARKERS or not set(dets[e]) <= set(self.model):
                raise ValueError(f'unexpected markers {sorted(dets[e])}')
            d.n[e] = len(dets[e])
            for k, i in enumerate(sorted(dets[e])):
                d.id[e][k] = int(i)
                np.ctypeslib.as_array(d.px)[e, k] = dets[e][i]
        rc = self._lib.p6v_estimate(self._t, C.byref(d), C.byref(o))
        if rc:
            raise RuntimeError(f'p6v_estimate failed ({rc})')
        ids_l, ids_r, why = list(o.ids_l[:o.n_l]), list(o.ids_r[:o.n_r]), o.reason.decode()
        if not o.has_pose:
            return CubePose(False, ids_l=ids_l, ids_r=ids_r, reason=why)
        return CubePose(bool(o.ok), np.array(o.T).reshape(4, 4), o.rms_px, o.max_px, ids_l, ids_r, o.n_corners,
                        o.method.decode(), why)


def make_tracker(spec, rig, engine='auto', printer=print, **kw):
    """CoreTracker if it is built (or engine='cpp'), else the Python CubeTracker."""
    if engine == 'cpp' or (engine == 'auto' and library_path() is not None):
        try:
            t = CoreTracker(spec, rig, **kw)
            printer(f'tracker: C++ core ({library_path()})')
            return t
        except (OSError, AttributeError) as exc:
            if engine == 'cpp':
                raise
            printer(f'C++ core not usable: {exc}')
    printer('tracker: Python')
    return CubeTracker(spec, rig, **kw)
