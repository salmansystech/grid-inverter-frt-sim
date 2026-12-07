"""ctypes binding to the compiled C controller (firmware/include/inv_ctrl.h)."""
import ctypes
import os
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_BUILD_DIR = REPO_ROOT / "firmware" / "build"

PARAM_FIELDS = ("Ts", "wn", "Vpk", "Ipk", "L1", "Vdc_ref", "m_max", "k_sogi",
                "kp_pll", "ki_pll", "dw_max", "pll_frt_scale", "kp_i", "ki_i",
                "kp_dc", "ki_dc", "i_max", "u_frt_on", "u_frt_off", "k_frt",
                "tau_u", "did_max")
STATE_FIELDS = ("va", "qva", "vb", "qvb", "theta", "w", "pll_int", "dc_int",
                "int_d", "int_q", "id_ref", "u_f")
OUT_FIELDS = ("theta", "f", "u_pos", "id", "iq", "id_ref", "iq_ref")

# enum inv_ctrl_struct
SIZEOF_INDEX = {"params": 0, "state": 1, "meas": 2, "ref": 3, "out": 4, "real": 5}


def _library_path(precision: str) -> Path:
    build_dir = Path(os.environ.get("INV_CTRL_BUILD_DIR", DEFAULT_BUILD_DIR))
    name = f"inv_ctrl_{precision}_shared"
    if sys.platform == "win32":
        candidates = [f"lib{name}.dll", f"{name}.dll"]
    elif sys.platform == "darwin":
        candidates = [f"lib{name}.dylib"]
    else:
        candidates = [f"lib{name}.so"]
    for directory in (build_dir, build_dir / "Release", build_dir / "Debug"):
        for candidate in candidates:
            if (directory / candidate).exists():
                return directory / candidate
    raise FileNotFoundError(
        f"C controller library ({' or '.join(candidates)}) not found in {build_dir}. "
        "Build it first: cmake -S firmware -B firmware/build && cmake --build firmware/build")


class CController:
    """One instance of the C controller in single or double precision."""

    def __init__(self, precision: str = "float"):
        if precision not in ("float", "double"):
            raise ValueError("precision must be 'float' or 'double'")
        self.precision = precision
        lib = ctypes.CDLL(str(_library_path(precision)))
        real = ctypes.c_float if precision == "float" else ctypes.c_double

        class Params(ctypes.Structure):
            _fields_ = [(name, real) for name in PARAM_FIELDS]

        class State(ctypes.Structure):
            _fields_ = [(name, real) for name in STATE_FIELDS] + [("frt", ctypes.c_bool)]

        class Meas(ctypes.Structure):
            _fields_ = [("i_ab", real * 2), ("v_ab", real * 2), ("vdc", real)]

        class Ref(ctypes.Structure):
            _fields_ = [("q", real), ("enable", ctypes.c_bool)]

        class Out(ctypes.Structure):
            _fields_ = ([("m_ab", real * 2)] + [(name, real) for name in OUT_FIELDS]
                        + [("frt", ctypes.c_bool)])

        lib.inv_ctrl_sizeof.argtypes = [ctypes.c_int]
        lib.inv_ctrl_sizeof.restype = ctypes.c_size_t
        for key, struct in (("params", Params), ("state", State), ("meas", Meas),
                            ("ref", Ref), ("out", Out), ("real", real)):
            expected = lib.inv_ctrl_sizeof(SIZEOF_INDEX[key])
            if ctypes.sizeof(struct) != expected:
                raise RuntimeError(f"Struct layout mismatch for {key}: Python "
                                   f"{ctypes.sizeof(struct)} bytes, C {expected} bytes")

        lib.inv_ctrl_default_params.argtypes = [ctypes.POINTER(Params)]
        lib.inv_ctrl_init.argtypes = [ctypes.POINTER(State), ctypes.POINTER(Params)]
        lib.inv_ctrl_step.argtypes = [ctypes.POINTER(State), ctypes.POINTER(Meas),
                                      ctypes.POINTER(Ref), ctypes.POINTER(Params),
                                      ctypes.POINTER(Out)]
        for fn in (lib.inv_ctrl_default_params, lib.inv_ctrl_init, lib.inv_ctrl_step):
            fn.restype = None

        self._lib = lib
        self.params = Params()
        self.state = State()
        self.meas = Meas()
        self.ref = Ref()
        self.out = Out()
        lib.inv_ctrl_default_params(ctypes.byref(self.params))
        self.reset()

        # Pre-built pointers: ctypes.byref on every call would dominate run time
        self._step_args = (ctypes.byref(self.state), ctypes.byref(self.meas),
                           ctypes.byref(self.ref), ctypes.byref(self.params),
                           ctypes.byref(self.out))

    def reset(self):
        self._lib.inv_ctrl_init(ctypes.byref(self.state), ctypes.byref(self.params))

    def step(self, i_ab, v_ab, vdc: float, q: float, enable: bool):
        """Run one control period; returns the output struct (reused)."""
        m = self.meas
        m.i_ab[0], m.i_ab[1] = i_ab
        m.v_ab[0], m.v_ab[1] = v_ab
        m.vdc = vdc
        self.ref.q = q
        self.ref.enable = enable
        self._lib.inv_ctrl_step(*self._step_args)
        return self.out
