"""Plant loader + controller evaluation for the RX PMW3389 loops (2026-12-09).

Wraps pmw3360_position_control/tools/pmw_loop_design.py (sibling repo, cloned at
~/sibling_repos/pmw3360_position_control) but reads this repo's open-loop sweeps in
results/rx_pmw_20261209/ instead of that repo's hardwired files.

  prefix "open_bode_new_" = Ripple Control 0x0D = 0x07 (reset value)
  prefix "open_bode_r00_" = 0x0D = 0x00 (~4 ms less sensor delay)  <- in use
Points with < 1 count of motion are dropped; fmax=130 keeps the Y 117 Hz mode and
drops the sub-count noise above it.
"""
import glob, os, sys
import numpy as np

sys.path.insert(0, os.path.expanduser("~/sibling_repos/pmw3360_position_control/tools"))
import pmw_loop_design as D  # noqa: E402

RES = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                   "results", "rx_pmw_20261209")
DC_GAIN = {"y": 0.267, "x": 0.306}      # ROM counts/DAC, dac_steps_20261209T204701Z
SLOPE = {"open_bode_new_": 5.2e-3, "open_bode_r00_": 1.1e-3}   # >fmax phase slope
FS = 3300
FQ = np.unique(np.exp(np.linspace(np.log(0.05), np.log(FS / 2 * 0.999), 3000)))


def load(axis, prefix="open_bode_r00_", fmax=130):
    pts = {}
    for p in sorted(glob.glob(os.path.join(RES, "%s%s_*.npz" % (prefix, axis)))):
        d = np.load(p)
        amp = float(d["amp"])
        for f, g, ph, da in zip(d["freq"], d["gain"], d["phase_deg"], d["dac_amp"]):
            if 5 <= f <= fmax and g * da >= 1.0 and (f not in pts or amp > pts[f][2]):
                pts[f] = (g, ph, amp)
    f = np.array(sorted(pts))
    g = np.array([pts[k][0] for k in f])
    ph = np.degrees(np.unwrap(np.radians([pts[k][1] for k in f])))
    return D.full_plant(FQ, f, g, ph, DC_GAIN[axis], SLOPE[prefix])


def evaluate(P, kp, ki, kd, fc, notch):
    """Gains as the firmware takes them (kp, ki, kd plain; fc Hz; notch (Hz, Q))."""
    p = (kp / 1000, ki / 1000, kd / 1000, fc, notch, None)
    Cy, Cr = D.ctrl(FQ, FS, *p)
    L = Cy * P
    Tr = Cr * P / (1 + L)
    return Tr, D.evaluate(p, FQ, P, FS)


def at(Tr, f):
    return np.interp(f, FQ, Tr.real) + 1j * np.interp(f, FQ, Tr.imag)
