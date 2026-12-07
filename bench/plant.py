"""Plant model: LCL filter, Thevenin grid and DC link with brake chopper.

Port of src/params/default_params.m (plant part) and src/plant/*.m. The AC
side is the same exact zero-order-hold discretisation; the inner loop uses
plain floats because numpy is slower than scalar maths for 3x3 matrices.
"""
import math
from dataclasses import dataclass

import numpy as np
from scipy.linalg import expm

SQRT3 = math.sqrt(3.0)


@dataclass(frozen=True)
class PlantParams:
    """Ratings, plant and timing values of the 10 kVA inverter."""
    Sn: float = 10e3            # rated apparent power [VA]
    Vll: float = 400.0          # grid line-to-line voltage [V rms]
    fn: float = 50.0            # nominal grid frequency [Hz]
    L1: float = 5e-3            # converter-side inductor [H]
    R1: float = 0.05            # its ESR [Ohm]
    Cf: float = 10e-6           # filter capacitor [F]
    Rd: float = 4.0             # series damping resistor [Ohm]
    L2: float = 2e-3            # grid-side inductor [H]
    R2: float = 0.05            # its ESR [Ohm]
    XR: float = 10.0            # X/R ratio of the grid impedance
    Vdc_ref: float = 750.0      # [V]
    Cdc: float = 2e-3           # [F]
    Rch: float = 40.0           # chopper resistor [Ohm]
    Ts: float = 1e-4            # control period [s]
    n_sub: int = 10             # plant steps per control period

    @property
    def wn(self) -> float:
        return 2 * math.pi * self.fn

    @property
    def Vpk(self) -> float:
        """Phase voltage peak = 1 pu voltage [V]"""
        return self.Vll * math.sqrt(2 / 3)

    @property
    def Ipk(self) -> float:
        """Phase current peak = 1 pu current [A]"""
        return 2 * self.Sn / (3 * self.Vpk)

    @property
    def h(self) -> float:
        """Plant step [s]"""
        return self.Ts / self.n_sub

    @property
    def Vch_start(self) -> float:
        return 1.08 * self.Vdc_ref

    @property
    def Vch_full(self) -> float:
        return 1.12 * self.Vdc_ref


def clarke(a: float, b: float, c: float):
    """Amplitude-invariant Clarke transform, abc -> (alpha, beta)."""
    return 2 / 3 * (a - 0.5 * b - 0.5 * c), (b - c) / SQRT3


def inv_clarke(alpha: float, beta: float):
    """Inverse amplitude-invariant Clarke transform, (alpha, beta) -> abc."""
    return (alpha,
            -0.5 * alpha + SQRT3 / 2 * beta,
            -0.5 * alpha - SQRT3 / 2 * beta)


def grid_source(P: PlantParams, u_abc, theta: float):
    """Grid source voltage (alpha, beta) behind the grid impedance."""
    va = P.Vpk * u_abc[0] * math.cos(theta)
    vb = P.Vpk * u_abc[1] * math.cos(theta - 2 * math.pi / 3)
    vc = P.Vpk * u_abc[2] * math.cos(theta + 2 * math.pi / 3)
    return clarke(va, vb, vc)


class Plant:
    """Average-model power stage. State per axis: x = [i1, vc, i2]."""

    def __init__(self, P: PlantParams, scr: float):
        self.P = P
        # Grid Thevenin impedance from the short-circuit ratio
        zg = P.Vll ** 2 / (scr * P.Sn)
        rg = zg / math.sqrt(1 + P.XR ** 2)
        lg = rg * P.XR / P.wn

        l1, r1, c, rd = P.L1, P.R1, P.Cf, P.Rd
        l2, r2 = P.L2 + lg, P.R2 + rg
        A = np.array([[-(r1 + rd) / l1, -1 / l1, rd / l1],
                      [1 / c, 0.0, -1 / c],
                      [rd / l2, 1 / l2, -(r2 + rd) / l2]])
        B = np.array([[1 / l1, 0.0],
                      [0.0, 0.0],
                      [0.0, -1 / l2]])
        M = np.zeros((5, 5))
        M[:3, :3] = A
        M[:3, 3:] = B
        Md = expm(M * P.h)
        self.Ad = Md[:3, :3].tolist()
        self.Bd = Md[:3, 3:].tolist()

        # Columns: alpha, beta. Capacitor starts at the grid voltage (angle 0)
        self.x = [[0.0, 0.0], [P.Vpk, 0.0], [0.0, 0.0]]
        self.vdc = P.Vdc_ref
        self.chop = 0.0   # chopper duty (0..1)

    def meas(self):
        """Signals a real controller would sample: PCC voltage, converter
        current and grid current, each as (alpha, beta)."""
        x, rd = self.x, self.P.Rd
        i1 = (x[0][0], x[0][1])
        i2 = (x[2][0], x[2][1])
        v = (x[1][0] + rd * (i1[0] - i2[0]), x[1][1] + rd * (i1[1] - i2[1]))
        return v, i1, i2

    def step(self, m_ab, vs_ab, psrc: float):
        """Advance by one plant step with modulation m_ab, grid source
        voltage vs_ab and DC source power psrc [W]."""
        P, x, Ad, Bd = self.P, self.x, self.Ad, self.Bd
        vdc = self.vdc
        v_inv = (m_ab[0] * vdc, m_ab[1] * vdc)

        # AC power drawn from the DC link
        pac = 1.5 * (v_inv[0] * x[0][0] + v_inv[1] * x[0][1])

        self.x = [[Ad[i][0] * x[0][ax] + Ad[i][1] * x[1][ax] + Ad[i][2] * x[2][ax]
                   + Bd[i][0] * v_inv[ax] + Bd[i][1] * vs_ab[ax]
                   for ax in (0, 1)]
                  for i in range(3)]

        # PWM brake chopper: duty rises linearly between Vch_start and Vch_full
        self.chop = min(max((vdc - P.Vch_start) / (P.Vch_full - P.Vch_start), 0.0), 1.0)

        dvdc = ((psrc - pac) / vdc - self.chop * vdc / P.Rch) / P.Cdc
        self.vdc = max(vdc + P.h * dvdc, 1.0)
