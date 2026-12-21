import ctypes as ct
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt as original

kernel = ct.CDLL(str(Path(__file__).resolve().with_name("project.so"))).edt
kernel.argtypes = [
    ct.c_int,
    ct.c_int,
    np.ctypeslib.ndpointer(dtype=np.bool_, ndim=2, flags="C_CONTIGUOUS"),
    np.ctypeslib.ndpointer(dtype=np.float64, ndim=2, flags="C_CONTIGUOUS"),
]


def distance_transform_edt(mask):
    a = np.ascontiguousarray(mask, dtype=bool)
    out = np.empty(a.shape, dtype=float)
    if not kernel(*a.shape, a, out):
        return original(a)
    return out
