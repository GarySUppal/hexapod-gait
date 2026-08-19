"""
Hexapod Physics Simulation — MuJoCo backend

Run standalone:  python hexapod_mujoco.py
With GUI params: python hexapod_mujoco.py params.json
Install:         pip install mujoco

Why MuJoCo instead of PyBullet?
  PyBullet (last release 2021) has no pre-built wheel for Python 3.13.
  MuJoCo (Google DeepMind, actively maintained) ships pre-compiled wheels
  for all current Python/OS combinations and has better physics fidelity.

Audit note (July 2026, mass model updated August 2026):
  This model is a qualitative physics experiment, not proof that the physical
  robot will walk. Component masses are now represented (see MASS MODEL below)
  but they are INHERITED from the portfolio project log, undated and never
  re-weighed on this robot -- see hexapod_context.md. Centre of mass, contact
  properties still need to be measured and represented. The nominal
  full-amplitude foot path is parity-checked against firmware, but the model
  does not reproduce sensor timing, command ramps, or servo compliance.
"""

import math
import sys
import time
import json
import textwrap

import numpy as np
import mujoco
import mujoco.viewer

# ──────────────────────────────────────────────────────────────────────────────
# CONSTANTS  (mirror FIRMWARE dict in hexapod_simulation.py)
# ──────────────────────────────────────────────────────────────────────────────
CALIB_R     = 140.0    # mm — servo-centre calibration radius, NOT the gait radius
REST_Z      = -75.0    # mm — foot height below coxa pivot (= body height above ground)
BODY_RADIUS = 92.58    # mm — body centre to coxa pivot
Lc          = 60.0     # mm — coxa link length
Lf          = 45.5     # mm — femur link length
Lt          = 120.68   # mm — tibia link length
STEP_LENGTH = 65.0     # mm — full stride length (shared by both gaits)
FRONT_STEP_HEIGHT_MULT = 1.2

# ──────────────────────────────────────────────────────────────────────────────
# GAIT CONFIGURATIONS  (mirror hexapod_gait_controller.ino — check_parity.py enforces it)
#
# Measured mass 1.34 kg, MG90S stall 0.216 N·m. Femur moment arm is
# (foot radius − Lc), so tucking the feet in is what buys torque margin.
#
#   gait    feet down          femur torque   % stall   peak femur rate
#   wave    5, always          0.184 N·m        85%      178 °/s
#   tripod  3, for 40% cycle   0.351 N·m       162%      385 °/s   (cap 220)
#
# Tripod cannot be held on this robot. Wave is the default in the firmware and
# here, so this model describes what the robot actually does.
# ──────────────────────────────────────────────────────────────────────────────
WAVE_STANCE_FRAC = 0.85    # NOT 5/6 — that leaves zero handover margin
WAVE_STEP_HEIGHT = 20.0
WAVE_REST_R      = 130.0
WAVE_GAIT_PERIOD = 6.5

TRIPOD_STANCE_FRAC = 0.75
TRIPOD_STEP_HEIGHT = 30.0
TRIPOD_REST_R      = 140.0
TRIPOD_GAIT_PERIOD = 2.2

GAIT = "wave"          # "wave" or "tripod" — must match firmware's gaitType

if GAIT == "wave":
    REST_R, STEP_HEIGHT = WAVE_REST_R, WAVE_STEP_HEIGHT
    STANCE_FRAC, GAIT_PERIOD = WAVE_STANCE_FRAC, WAVE_GAIT_PERIOD
else:
    REST_R, STEP_HEIGHT = TRIPOD_REST_R, TRIPOD_STEP_HEIGHT
    STANCE_FRAC, GAIT_PERIOD = TRIPOD_STANCE_FRAC, TRIPOD_GAIT_PERIOD

S = 1e-3               # mm → metres for MuJoCo (SI units)

# Body box half-extents
BODY_HX, BODY_HY, BODY_HZ = 100.0, 75.0, 15.0   # mm

# MG90S servo specs at 6V
SERVO_KP         = 60.0    # position gain N·m/rad
SERVO_FORCE_MAX  = 0.216   # N·m — approximate MG90S stall torque at 6 V

# ── MASS MODEL ────────────────────────────────────────────────────────────────
# Inherited from the portfolio project log, NOT re-weighed on this robot. The
# measured budget there is: body+legs (no battery) 1020 g, each leg 90 g with
# its femur and tibia servos but WITHOUT the coxa servo, coxa servo 9 g, LiPo
# 318 g -> ~1338 g all up. See hexapod_context.md for the full table and its
# caveats.
#
# Structural density falls out of that: 90 g leg - 2 x 9 g hanging servos = 72 g
# of printed PLA+ spread over Lc+Lf+Lt = 226.2 mm.
K_STRUCT = 0.32      # g/mm — PLA+ linear mass density of printed structure
M_SERVO  = 0.009     # kg — one MG90S
# Body = 426 g electronics/chassis/wiring + 318 g LiPo + 6 x 9 g coxa servos.
# The coxa servos live on the body at each pivot, so they are body mass, not
# link mass -- they do not swing with the leg.
BODY_MASS = 0.798    # kg

# Direction the swing foot moves, relative to rest_z.
#   -1.0 -> swing foot is driven DOWN, into the ground
#   +1.0 -> swing foot lifts UP, clear of the ground
#
# SETTLED 2026-08-08 on hardware. The long-standing -1.0 was not a sign error:
# the femur and tibia servos ran backwards relative to the IK, so a "downward"
# target produced a physical lift and the robot walked anyway. The firmware now
# fixes the joint directions at the source (invertFemur / invertTibia), so +1.0
# is both what the code says and what the robot does. Change it here, in
# hexapod_simulation.py, and in the firmware together.
Z_LIFT_SIGN = +1.0

# Leg phase offsets — match firmware initLeg() exactly
# Tripod A (swing together, phase ≈ 0):   LF, LR, RM
# Tripod B (swing together, phase ≈ 0.5): LM, RF, RR
# Swing starts at phase == -offset, so a LARGER offset swings EARLIER. The front
# legs lead their tripod by 0.05. (Was -0.05/0.45, which made them swing late.)
TRIPOD_PHASE = [
    ("LF",  -30.0,  0.05),   # Tripod A — leads (mates at 0.0)
    ("LM",  -90.0,  0.5),    # Tripod B
    ("LR", -150.0,  0.0),    # Tripod A
    ("RF",   30.0,  0.55),   # Tripod B — leads (mates at 0.5)
    ("RM",   90.0,  0.0),    # Tripod A
    ("RR",  150.0,  0.5),    # Tripod B
]

# Wave: one leg swings at a time, lift order LR, RR, LM, RM, LF, RF.
# The k-th leg to lift gets offset (6−k)/6. Measured support margins with the
# CoM at the body origin and feet at 130 mm: 112.6 mm all six down, 65.0 mm with
# one foot up and no stride (the geometric ceiling), 52.9 mm for this order
# through a full cycle, 58.0 mm for up-one-side-down-the-other. Alternating is
# kept for roll behaviour the static polygon cannot show, not for margin.
WAVE_PHASE = [
    ("LF",  -30.0,  0.333333),   # 5th to lift
    ("LM",  -90.0,  0.666667),   # 3rd
    ("LR", -150.0,  0.0),        # 1st — leads
    ("RF",   30.0,  0.166667),   # 6th
    ("RM",   90.0,  0.5),        # 4th
    ("RR",  150.0,  0.833333),   # 2nd
]

LEG_DEFS = WAVE_PHASE if GAIT == "wave" else TRIPOD_PHASE

# Colours for MJCF (RGBA)
_COL_BODY  = "0.25 0.25 0.75 1"
_COL_COXA  = "0.9 0.55 0.1 1"
_COL_FEMUR = "0.1 0.75 0.3 1"
_COL_TIBIA = "0.2 0.6 1.0 1"
_COL_FOOT  = "1.0 0.3 0.1 1"


# ──────────────────────────────────────────────────────────────────────────────
# GAIT MATH  (verbatim from hexapod_simulation.py — keep in sync)
# ──────────────────────────────────────────────────────────────────────────────

def smooth5(t):
    """Quintic smoothstep — zero velocity AND acceleration at both endpoints."""
    t = max(0.0, min(1.0, t))
    return t**3 * (t * (t * 6.0 - 15.0) + 10.0)


def normalize_phase(p):
    return math.fmod(p, 1.0) % 1.0


def ik_teensy(X, Y, Z):
    """
    Closed-form IK using the firmware's geometry and angle convention.
    X, Y, Z in mm, measured from the coxa-pivot origin in the leg frame.
    Returns (alpha_deg, theta_F_deg, theta_T_deg).

    Coxa:  sweeps in the XY plane;   α  = atan2(Y, X)
    Femur: elevation angle;          θF = depends on D and knee config
    Tibia: knee bend from straight;  θT = 0° fully straight, ~115° at rest
    """
    alpha = math.degrees(math.atan2(Y, X))
    r = math.hypot(X, Y) - Lc      # horizontal reach beyond femur pivot
    if r < 0:
        r = 0.0
    D = math.hypot(r, Z)            # straight-line femur-pivot → foot
    if D < 1e-9:
        return alpha, 0.0, 0.0

    cT = max(-1.0, min(1.0, (Lf**2 + Lt**2 - D**2) / (2.0 * Lf * Lt)))
    theta_T = 180.0 - math.degrees(math.acos(cT))

    cF = max(-1.0, min(1.0, (Lf**2 + D**2 - Lt**2) / (2.0 * Lf * D)))
    theta_F = math.degrees(math.atan2(Z, r)) + math.degrees(math.acos(cF))

    return alpha, theta_F, theta_T


def foot_path_baseline(lp, step_len, step_ht, stance_frac, rest_z):
    """
    Returns (strideS, footZ_mm) for normalised leg phase lp ∈ [0, 1).

    strideS ∈ [−0.5, +0.5] — dimensionless stride scalar:
      Swing  −0.5 → +0.5  (foot resets forward in body frame)
      Stance +0.5 → −0.5  (foot planted; body slides forward over it), LINEAR

    Stance is linear because a planted foot is stuck to the floor: at constant
    body speed the foot must track backward at a constant rate, −1/stance_frac
    per cycle. Swing is a cubic that leaves and arrives at exactly that rate, so
    the foot touches down already matching ground speed instead of landing
    stopped and scraping. Endpoint slope m = −sf/stance_frac (−1/3 at 0.75);
    cubic through f(0)=−0.5, f(1)=+0.5, f'(0)=f'(1)=m.

    footZ is offset from rest by Z_LIFT_SIGN * step_ht — see that constant.
    """
    sf = 1.0 - stance_frac

    if lp < sf:
        u = lp / sf
        m = -sf / stance_frac              # endpoint slope, swing-local units
        a = 2.0 * m - 2.0                  # u^3 coefficient
        b = 3.0 - 3.0 * m                  # u^2 coefficient (= -1.5*a)
        strideS = ((a * u + b) * u + m) * u - 0.5
        bell = smooth5(u) * smooth5(1.0 - u) * 4.0
        footZ = rest_z + Z_LIFT_SIGN * step_ht * bell
    else:
        u = (lp - sf) / stance_frac
        strideS = 0.5 - u                  # constant rate
        footZ = rest_z

    return strideS, footZ


# ──────────────────────────────────────────────────────────────────────────────
# LEG GEOMETRY
# ──────────────────────────────────────────────────────────────────────────────

def make_legs():
    a0, f0, t0 = ik_teensy(REST_R, 0.0, REST_Z)
    legs = []
    for name, mount_deg, phase_off in LEG_DEFS:
        m = math.radians(mount_deg)
        cos_m = math.cos(m)
        sin_m = math.sin(m)
        legs.append({
            'name':    name,
            'mount':   mount_deg,
            'phase':   phase_off,
            'cos_m':   cos_m,
            'sin_m':   sin_m,
            'pivot_x': BODY_RADIUS * cos_m,
            'pivot_y': BODY_RADIUS * sin_m,
            'rest_x':  (BODY_RADIUS + REST_R) * cos_m,
            'rest_y':  (BODY_RADIUS + REST_R) * sin_m,
            'a0': a0, 'f0': f0, 't0': t0,
            'step_height_mult': FRONT_STEP_HEIGHT_MULT if name in ('LF', 'RF') else 1.0,
        })
    return legs


# ──────────────────────────────────────────────────────────────────────────────
# MJCF GENERATION
# ──────────────────────────────────────────────────────────────────────────────

def _leg_xml(name, mount_deg, masses):
    """Generate MJCF XML for one 3-DOF leg at the given mount angle.

    masses = (m_coxa_kg, m_femur_kg, m_tibia_kg), computed by build_mjcf_xml().
    Every geom carries an explicit mass: without one MuJoCo invents a mass from
    default density and capsule volume, which for these 4 mm capsules came out
    at 3-4 g per link -- an order of magnitude light.
    """
    euler = f"0 0 {mount_deg}"

    # Link lengths in metres
    lc = Lc * S
    lf = Lf * S
    lt = Lt * S

    mc, mf, mt = masses

    # Place the coxa pivot on the measured body radius. The leg frame is then
    # rotated so its X axis points radially outward.
    pivot_x = BODY_RADIUS * S * math.cos(math.radians(mount_deg))
    pivot_y = BODY_RADIUS * S * math.sin(math.radians(mount_deg))
    return f"""
      <body name="{name}_coxa" pos="{pivot_x} {pivot_y} 0" euler="{euler}">
        <joint name="{name}_j0" type="hinge" axis="0 0 1" damping="0.004"
               range="-1.57 1.57"/>
        <geom type="capsule" fromto="0 0 0  {lc} 0 0" size="0.004"
              rgba="{_COL_COXA}" mass="{mc:.5f}"/>
        <body name="{name}_femur" pos="{lc} 0 0">
          <joint name="{name}_j1" type="hinge" axis="0 1 0" damping="0.004"
                 range="-1.57 2.09"/>
          <geom type="capsule" fromto="0 0 0  {lf} 0 0" size="0.004"
                rgba="{_COL_FEMUR}" mass="{mf:.5f}"/>
          <body name="{name}_tibia" pos="{lf} 0 0">
            <joint name="{name}_j2" type="hinge" axis="0 -1 0" damping="0.004"
                   range="0 3.14"/>
            <geom type="capsule" fromto="0 0 0  {lt} 0 0" size="0.003"
                  rgba="{_COL_TIBIA}" mass="{mt:.5f}"/>
            <geom name="{name}_foot" type="sphere" pos="{lt} 0 0"
                  size="0.006" rgba="{_COL_FOOT}" mass="0"/>
          </body>
        </body>
      </body>"""


def _actuator_xml(name):
    """Three position actuators (coxa/femur/tibia) for one leg."""
    f = SERVO_FORCE_MAX
    kp = SERVO_KP
    return (
        f'    <position name="{name}_a0" joint="{name}_j0" kp="{kp}" '
        f'forcerange="-{f} {f}"/>\n'
        f'    <position name="{name}_a1" joint="{name}_j1" kp="{kp}" '
        f'forcerange="-{f} {f}"/>\n'
        f'    <position name="{name}_a2" joint="{name}_j2" kp="{kp}" '
        f'forcerange="-{f} {f}"/>\n'
    )


def build_mjcf_xml(params=None):
    """
    Generate a complete MuJoCo XML (MJCF) string for the hexapod.

    Key design choices:
    - freejoint on the base body: body can translate and rotate freely under physics.
    - Coxa joints mounted at BODY_RADIUS, with REST_R measured outward from each
      coxa pivot as required by the firmware IK geometry.
    - capsule geoms: smooth contact with rounded ends, no collision artefacts
      at the tibia tip.  The small foot sphere is the primary contact point.
    - position actuators: MuJoCo's built-in PD servo model.  Force is clipped
      to the MG90S stall torque so the physics reflects real servo limits.
    - explicit masses on every geom, from the inherited budget (see MASS MODEL).
    """
    if params is None:
        params = {}

    rest_z = params.get('REST_Z', REST_Z)

    # Per-link masses. Coxa link is printed structure only -- its servo is bolted
    # to the body at the pivot and is counted in BODY_MASS. The femur and tibia
    # servos hang off the leg and swing with it, so they are lumped into those
    # links.
    k = params.get('k', K_STRUCT)
    m_coxa  = k * Lc / 1000.0
    m_femur = k * Lf / 1000.0 + M_SERVO
    m_tibia = k * Lt / 1000.0 + M_SERVO
    leg_masses = (m_coxa, m_femur, m_tibia)

    body_mass = params.get('body_mass', BODY_MASS)

    # Body height above ground = |REST_Z|.
    # The coxa pivots share the body's Z height, so the foot at REST_Z below
    # a coxa pivot lands exactly at z=0 (the ground plane).
    # Do NOT add BODY_HZ here — the body box is centred at body_z, so its
    # bottom is at (body_z − BODY_HZ) which is comfortably above the ground.
    body_z = abs(rest_z) * S

    legs_xml = "\n".join(_leg_xml(name, mount_deg, leg_masses)
                         for name, mount_deg, _ in LEG_DEFS)

    actuators_xml = "".join(_actuator_xml(name)
                            for name, _, _ in LEG_DEFS)

    bx, by, bz = BODY_HX * S, BODY_HY * S, BODY_HZ * S

    xml = f"""
<mujoco model="hexapod">
  <option timestep="0.002" integrator="implicitfast" iterations="50"
          solver="Newton" gravity="0 0 -9.81"/>

  <asset>
    <texture name="grid" type="2d" builtin="checker" width="256" height="256"
             rgb1="0.8 0.8 0.8" rgb2="0.6 0.6 0.6"/>
    <material name="grid" texture="grid" texrepeat="5 5" reflectance="0.2"/>
  </asset>

  <worldbody>
    <!-- Ground plane -->
    <geom type="plane" size="3 3 0.1" material="grid"/>

    <!-- Hexapod body — placed so feet are at ground level at REST_Z -->
    <body name="base" pos="0 0 {body_z:.4f}">
      <freejoint name="root"/>
      <geom type="box" size="{bx} {by} {bz}" rgba="{_COL_BODY}" mass="{body_mass}"/>
      {legs_xml}
    </body>
  </worldbody>

  <actuator>
{actuators_xml}  </actuator>
</mujoco>
"""
    return textwrap.dedent(xml)


# ──────────────────────────────────────────────────────────────────────────────
# GAIT CONTROL
# ──────────────────────────────────────────────────────────────────────────────

def set_leg_targets(data, legs, t, params):
    """
    Compute joint targets for all 6 legs at simulation time t and write to
    data.ctrl[].  Uses the same body-frame stride logic as the firmware.

    During stance: foot slides from +half_stride to −half_stride in the body
    X direction.  The body is effectively "walking over" the planted feet —
    which is what produces real forward motion under physics.
    """
    step_len   = params.get('step_len',    STEP_LENGTH)
    step_ht    = params.get('step_ht',     STEP_HEIGHT)
    stance_fr  = params.get('stance_frac', STANCE_FRAC)
    rest_z     = params.get('REST_Z',      REST_Z)
    period     = params.get('period',      GAIT_PERIOD)
    cmd_x      = params.get('cmd_x',  1.0)   # forward = 1
    cmd_y      = params.get('cmd_y',  0.0)   # strafe

    phase = normalize_phase(t / period)

    for li, leg in enumerate(legs):
        lp = normalize_phase(phase + leg['phase'])
        strideS, footZ = foot_path_baseline(lp, step_len, step_ht, stance_fr, rest_z)
        if lp < (1.0 - stance_fr):
            footZ = rest_z + (footZ - rest_z) * leg['step_height_mult']

        # Body-frame foot position (stride in the commanded direction)
        fx_body = leg['rest_x'] + strideS * cmd_x * step_len
        fy_body = leg['rest_y'] + strideS * cmd_y * step_len

        # Translate to the coxa pivot, then rotate body frame → leg frame.
        rel_x = fx_body - leg['pivot_x']
        rel_y = fy_body - leg['pivot_y']
        fx_leg =  rel_x * leg['cos_m'] + rel_y * leg['sin_m']
        fy_leg = -rel_x * leg['sin_m'] + rel_y * leg['cos_m']

        alpha, theta_F, theta_T = ik_teensy(fx_leg, fy_leg, footZ)

        # MuJoCo actuator indices: leg i → ctrl[3i], ctrl[3i+1], ctrl[3i+2]
        data.ctrl[li * 3]     =  math.radians(alpha)    # coxa
        data.ctrl[li * 3 + 1] = -math.radians(theta_F)  # femur — IK +ve=above horiz; MuJoCo +ve=downward
        data.ctrl[li * 3 + 2] = -math.radians(theta_T)  # tibia — IK +ve=toward ground; MuJoCo axis inverted


# ──────────────────────────────────────────────────────────────────────────────
# MAIN
# ──────────────────────────────────────────────────────────────────────────────

def main():
    params = {}
    if len(sys.argv) > 1:
        try:
            with open(sys.argv[1]) as fh:
                params = json.load(fh)
            print(f"[hexapod_mujoco] Loaded params from {sys.argv[1]}")
        except Exception as e:
            print(f"[hexapod_mujoco] Could not load params ({e}), using defaults")

    legs = make_legs()

    # Build and load the MJCF model
    xml = build_mjcf_xml(params)
    try:
        model = mujoco.MjModel.from_xml_string(xml)
    except Exception as e:
        print(f"[hexapod_mujoco] MJCF load failed: {e}")
        print("--- XML ---")
        print(xml)
        sys.exit(1)

    data = mujoco.MjData(model)

    # ── Set rest-pose initial conditions ─────────────────────────────────────
    # The free joint occupies qpos[0:7] = [x, y, z, qw, qx, qy, qz].
    # Hinge joints follow: qpos[7 + 3*li + joint_offset].
    # Initialise to rest-pose IK angles so the robot stands before the gait.
    a0, f0, t0 = ik_teensy(REST_R, 0.0, REST_Z)
    for li in range(6):
        data.qpos[7 + li * 3 + 0] =  0.0                    # coxa (radial at rest)
        data.qpos[7 + li * 3 + 1] = -math.radians(f0)      # femur (negated — see set_leg_targets)
        data.qpos[7 + li * 3 + 2] = -math.radians(t0)      # tibia (negated)

    # Matching ctrl targets
    for li in range(6):
        data.ctrl[li * 3 + 0] =  0.0
        data.ctrl[li * 3 + 1] = -math.radians(f0)
        data.ctrl[li * 3 + 2] = -math.radians(t0)

    mujoco.mj_forward(model, data)   # compute initial positions

    # ── Allow servos to settle before gait starts ─────────────────────────────
    # Run 0.5 s of simulation (250 steps at dt=0.002 s) with joints locked
    # at rest pose.  This prevents the body from dropping suddenly.
    print("[hexapod_mujoco] Settling rest pose (0.5 s)…")
    for _ in range(250):
        mujoco.mj_step(model, data)

    # ── Gait loop with passive viewer ─────────────────────────────────────────
    dt = model.opt.timestep          # 0.002 s
    sim_time = 0.0

    print("[hexapod_mujoco] Starting gait — close the window to quit")
    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.distance = 0.7
        viewer.cam.azimuth  = 135
        viewer.cam.elevation = -20

        wall_start = time.perf_counter()

        while viewer.is_running():
            step_start = time.perf_counter()

            set_leg_targets(data, legs, sim_time, params)
            mujoco.mj_step(model, data)
            sim_time += dt

            viewer.sync()

            # Throttle to real time: each physics step should take dt seconds
            elapsed = time.perf_counter() - step_start
            if elapsed < dt:
                time.sleep(dt - elapsed)

    print("[hexapod_mujoco] Window closed.")


if __name__ == '__main__':
    main()
