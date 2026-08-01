"""
Hexapod Physics Simulation — MuJoCo backend
(Named hexapod_pybullet.py to match the "Launch Physics Sim" button in the GUI.)

Run standalone:  python hexapod_pybullet.py
With GUI params: python hexapod_pybullet.py params.json
Install:         pip install mujoco

Why MuJoCo instead of PyBullet?
  PyBullet (last release 2021) has no pre-built wheel for Python 3.13.
  MuJoCo (Google DeepMind, actively maintained) ships pre-compiled wheels
  for all current Python/OS combinations and has better physics fidelity.

Audit note (July 2026):
  This model is a qualitative physics experiment, not proof that the physical
  robot will walk. Complete robot mass, centre of mass, distributed component
  masses, contact properties, and firmware trajectory parity still need to be
  measured and represented.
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
REST_R      = 140.0    # mm — foot rest distance measured from coxa pivot
REST_Z      = -75.0    # mm — foot height below coxa pivot (= body height above ground)
BODY_RADIUS = 92.58    # mm — body centre to coxa pivot
Lc          = 60.0     # mm — coxa link length
Lf          = 45.5     # mm — femur link length
Lt          = 120.68   # mm — tibia link length
STEP_LENGTH = 65.0     # mm — full stride length
STEP_HEIGHT = 30.0     # mm — foot lift above ground during swing
STANCE_FRAC = 0.75     # fraction of gait cycle spent in stance
GAIT_PERIOD = 2.2      # seconds per full gait cycle

S = 1e-3               # mm → metres for MuJoCo (SI units)

# Body box half-extents
BODY_HX, BODY_HY, BODY_HZ = 100.0, 75.0, 15.0   # mm

# MG90S servo specs at 6V
SERVO_KP         = 60.0    # position gain N·m/rad
SERVO_FORCE_MAX  = 0.216   # N·m — approximate MG90S stall torque at 6 V

# Leg phase offsets — match firmware initLeg() exactly
# Tripod A (swing together, phase ≈ 0):   LF, LR, RM
# Tripod B (swing together, phase ≈ 0.5): LM, RF, RR
LEG_DEFS = [
    ("LF",  -30.0, -0.05),   # Tripod A
    ("LM",  -90.0,  0.5),    # Tripod B
    ("LR", -150.0,  0.0),    # Tripod A
    ("RF",   30.0,  0.45),   # Tripod B
    ("RM",   90.0,  0.0),    # Tripod A
    ("RR",  150.0,  0.5),    # Tripod B
]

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
      Swing  −0.5 → +0.5  (foot lifts and resets forward in body frame)
      Stance +0.5 → −0.5  (foot planted; body slides forward over it)

    footZ > rest_z means foot higher than rest (less negative = lifted up).
    """
    sf = 1.0 - stance_frac

    if lp < sf:
        w = lp / sf
        u = 0.5 * (1.0 - math.cos(math.pi * w))
        strideS = -0.5 + u
        bell = smooth5(w) * smooth5(1.0 - w) * 4.0
        footZ = rest_z + step_ht * bell       # less negative = lifted
    else:
        w = (lp - sf) / stance_frac
        u = 0.5 * (1.0 - math.cos(math.pi * w))
        strideS = 0.5 - u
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
        })
    return legs


# ──────────────────────────────────────────────────────────────────────────────
# MJCF GENERATION
# ──────────────────────────────────────────────────────────────────────────────

def _leg_xml(name, mount_deg):
    """Generate MJCF XML for one 3-DOF leg at the given mount angle."""
    euler = f"0 0 {mount_deg}"

    # Link lengths in metres
    lc = Lc * S
    lf = Lf * S
    lt = Lt * S

    # Place the coxa pivot on the measured body radius. The leg frame is then
    # rotated so its X axis points radially outward.
    pivot_x = BODY_RADIUS * S * math.cos(math.radians(mount_deg))
    pivot_y = BODY_RADIUS * S * math.sin(math.radians(mount_deg))
    return f"""
      <body name="{name}_coxa" pos="{pivot_x} {pivot_y} 0" euler="{euler}">
        <joint name="{name}_j0" type="hinge" axis="0 0 1" damping="0.004"
               range="-1.57 1.57"/>
        <geom type="capsule" fromto="0 0 0  {lc} 0 0" size="0.004"
              rgba="{_COL_COXA}"/>
        <body name="{name}_femur" pos="{lc} 0 0">
          <joint name="{name}_j1" type="hinge" axis="0 1 0" damping="0.004"
                 range="-1.57 2.09"/>
          <geom type="capsule" fromto="0 0 0  {lf} 0 0" size="0.004"
                rgba="{_COL_FEMUR}"/>
          <body name="{name}_tibia" pos="{lf} 0 0">
            <joint name="{name}_j2" type="hinge" axis="0 -1 0" damping="0.004"
                   range="0 3.14"/>
            <geom type="capsule" fromto="0 0 0  {lt} 0 0" size="0.003"
                  rgba="{_COL_TIBIA}"/>
            <geom name="{name}_foot" type="sphere" pos="{lt} 0 0"
                  size="0.006" rgba="{_COL_FOOT}"/>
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
    """
    if params is None:
        params = {}

    rest_z = params.get('REST_Z', REST_Z)

    # Body height above ground = |REST_Z|.
    # The coxa pivots share the body's Z height, so the foot at REST_Z below
    # a coxa pivot lands exactly at z=0 (the ground plane).
    # Do NOT add BODY_HZ here — the body box is centred at body_z, so its
    # bottom is at (body_z − BODY_HZ) which is comfortably above the ground.
    body_z = abs(rest_z) * S

    legs_xml = "\n".join(_leg_xml(name, mount_deg)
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
      <geom type="box" size="{bx} {by} {bz}" rgba="{_COL_BODY}" mass="0.25"/>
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
            print(f"[hexapod_pybullet] Loaded params from {sys.argv[1]}")
        except Exception as e:
            print(f"[hexapod_pybullet] Could not load params ({e}), using defaults")

    legs = make_legs()

    # Build and load the MJCF model
    xml = build_mjcf_xml(params)
    try:
        model = mujoco.MjModel.from_xml_string(xml)
    except Exception as e:
        print(f"[hexapod_pybullet] MJCF load failed: {e}")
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
    print("[hexapod_pybullet] Settling rest pose (0.5 s)…")
    for _ in range(250):
        mujoco.mj_step(model, data)

    # ── Gait loop with passive viewer ─────────────────────────────────────────
    dt = model.opt.timestep          # 0.002 s
    sim_time = 0.0

    print("[hexapod_pybullet] Starting gait — close the window to quit")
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

    print("[hexapod_pybullet] Window closed.")


if __name__ == '__main__':
    main()
