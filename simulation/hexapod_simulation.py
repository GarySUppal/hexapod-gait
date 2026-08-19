"""
Hexapod Gait Workbench — Python GUI
Ported from hexapod_matlab.md (hexapod_baseline_workbench.m)

Run:  python hexapod_simulation.py
Deps: pip install numpy matplotlib scipy
      tkinter ships with Python — no install needed.

Parameter note:
  Firmware (hexapod_code.md) uses REST_Z=-75, STEP_LENGTH=65, GAIT_PERIOD=2.2s.
  MATLAB baseline used REST_Z=-65, STEP_LENGTH=40 — those are kept as reference
  but GUI defaults load the firmware values.

Parity note (August 2026):
  The full-amplitude foot path, front-leg lift multiplier, joint directions and
  tibia trim now match the saved firmware. The workbench still omits command
  ramps, sensor timing, compliance and load, so it remains a design diagnostic
  rather than physical validation.

Geometry note:
  Leg mount angles are ±30/90/150° — uniform 60° spacing, matches firmware
  and the current hardware notes.
  Tibia is 120.68 mm (firmware); context doc says 120.4 mm — firmware used.
"""

import tkinter as tk
from tkinter import ttk
import numpy as np
import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.path import Path as MplPath
from scipy.spatial import ConvexHull, QhullError

# ──────────────────────────────────────────────────────────────────────────────
# FIRMWARE REFERENCE VALUES  (used as GUI defaults and for export snippet)
# ──────────────────────────────────────────────────────────────────────────────
# ──────────────────────────────────────────────────────────────────────────────
# GAIT CONFIGURATIONS  (mirror hexapod_gait_controller.ino — check_parity.py enforces it)
#
# Measured mass 1.34 kg, MG90S stall 0.216 N·m. The femur's moment arm is
# (foot radius − L_COXA), so pulling the feet in is what buys torque margin.
#
#   gait    feet down          femur torque   % stall   peak femur rate
#   wave    5, always          0.184 N·m        85%      178 °/s
#   tripod  3, for 40% cycle   0.351 N·m       162%      385 °/s   (cap 220)
#
# Tripod cannot be held on this robot. Wave is the firmware default, so it is
# the default here too — this workbench is supposed to describe the real robot.
# ──────────────────────────────────────────────────────────────────────────────
CALIB_R = 140.0        # servo-centre calibration radius, NOT the gait radius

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
    ACTIVE_REST_R, ACTIVE_STEP_HEIGHT = WAVE_REST_R, WAVE_STEP_HEIGHT
    ACTIVE_STANCE_FRAC, ACTIVE_GAIT_PERIOD = WAVE_STANCE_FRAC, WAVE_GAIT_PERIOD
else:
    ACTIVE_REST_R, ACTIVE_STEP_HEIGHT = TRIPOD_REST_R, TRIPOD_STEP_HEIGHT
    ACTIVE_STANCE_FRAC, ACTIVE_GAIT_PERIOD = TRIPOD_STANCE_FRAC, TRIPOD_GAIT_PERIOD

FIRMWARE = dict(
    REST_Z=-75.0,
    STEP_LENGTH=65.0,
    STEP_HEIGHT=ACTIVE_STEP_HEIGHT,
    GAIT_PERIOD=ACTIVE_GAIT_PERIOD,   # seconds (firmware stores as ms)
    STANCE_FRAC=ACTIVE_STANCE_FRAC,
)
BODY_RADIUS = 92.58     # mm from body centre to each coxa pivot
FRONT_STEP_HEIGHT_MULT = 1.2
DEFAULT_TIBIA_TRIM = 25.0
INVERT_FEMUR = True
INVERT_TIBIA = True

# Direction the swing foot moves, relative to REST_Z.
#   -1.0 -> swing foot is driven DOWN, into the ground
#   +1.0 -> swing foot lifts UP, clear of the ground
#
# SETTLED 2026-08-08 on hardware. This was -1.0 here and in the firmware for
# most of the project, and the robot still walked -- which looked impossible and
# blocked progress for a long time. The explanation was not the sign at all: the
# femur and tibia servos ran BACKWARDS relative to the IK, so a "downward"
# target came out as a physical lift. Two errors cancelled, and this file was
# the only one telling the truth about what the code said while being wrong
# about what the robot did.
#
# The firmware now corrects the joint directions (invertFemur / invertTibia in
# writeLeg()), so +1.0 means what it says everywhere. Change this only together
# with hexapod_mujoco.py and the firmware; check_parity.py fails the build if
# they disagree.
Z_LIFT_SIGN = +1.0
# REST_Z convention: Z=0 at the coxa pivot; negative Z is downward toward the ground.
# REST_Z = -75 → foot rests 75mm below the coxa pivot ≈ body height above ground.
# More negative = foot reaches further below the pivot = body HIGHER off the
# ground. Less negative = body LOWER. This comment previously said the reverse,
# and so did the firmware's U/J keys until the robot proved otherwise.

# ──────────────────────────────────────────────────────────────────────────────
# MATH HELPERS
# ──────────────────────────────────────────────────────────────────────────────

def smooth5(t):
    """
    Quintic smoothstep: maps t in [0,1] → [0,1] with zero first AND second
    derivative at both endpoints.  Used for swing-phase Z profile so the foot
    lifts and lands with no velocity or acceleration discontinuity.
    Formula: 6t⁵ - 15t⁴ + 10t³  (Ken Perlin's "smootherstep")
    """
    t = np.clip(t, 0.0, 1.0)
    return t**3 * (t * (t * 6.0 - 15.0) + 10.0)


def normalize_phase(p):
    """Wrap any phase value into [0, 1)."""
    p = np.mod(p, 1.0)
    if p < 0:
        p += 1.0
    if p >= 1.0:
        p = 0.0
    return p


def ik_teensy(X, Y, Z, Lc, Lf, Lt):
    """
    Inverse kinematics for one leg using the firmware's geometry and angle convention.

    Geometry (in the leg's local frame, X forward, Z up):
      Step 1 — Coxa angle: rotate in the XY plane to point at (X,Y).
               α = atan2(Y, X)
      Step 2 — Radial reach after subtracting the coxa length:
               r = hypot(X,Y) - Lc   (distance from femur pivot to foot, projected to ground)
      Step 3 — Femur+Tibia 2-link chain in the sagittal plane (r, Z):
               D = hypot(r, Z)        (straight-line femur-pivot → foot)
               Law of cosines for knee angle θ_tibia, then femur angle.

    Returns angles in degrees (same convention as firmware: neutral ≈ 0°).
    """
    alpha = np.degrees(np.arctan2(Y, X))
    r = np.hypot(X, Y) - Lc
    if r < 0:
        r = 0.0
    D = np.hypot(r, Z)
    if D < 1e-9:
        return alpha, 0.0, 0.0

    # Tibia angle (knee): law of cosines on the femur–tibia–D triangle
    cT = (Lf**2 + Lt**2 - D**2) / (2.0 * Lf * Lt)
    cT = np.clip(cT, -1.0, 1.0)
    theta_T = 180.0 - np.degrees(np.arccos(cT))   # 0° = fully straight

    # Femur angle: elevation of D from horizontal, plus angular offset for knee config
    cF = (Lf**2 + D**2 - Lt**2) / (2.0 * Lf * D)
    cF = np.clip(cF, -1.0, 1.0)
    theta_F = np.degrees(np.arctan2(Z, r)) + np.degrees(np.arccos(cF))

    return alpha, theta_F, theta_T


def clamp_reach_projected(X, Y, Z, Lc, Lf, Lt):
    """
    If the requested foot position is outside the reachable annulus
    [Dmin, Dmax] in the sagittal plane, project it back to the nearest
    boundary.  Returns the (possibly adjusted) position plus diagnostic flags.

    Reachable annulus:
      Dmin = |Lf - Lt| + ε   (fully folded — singularity avoidance)
      Dmax = Lf + Lt - ε     (fully extended — singularity avoidance)
    """
    alpha = np.arctan2(Y, X)
    rho = np.hypot(X, Y)
    r = rho - Lc
    if r < 0:
        r = 0.0
    D = np.hypot(r, Z)
    Dmin = abs(Lf - Lt) + 0.01
    Dmax = (Lf + Lt) - 0.01
    too_close = D < Dmin
    too_far = D > Dmax
    proj_flag = too_close or too_far
    if proj_flag and D > 1e-9:
        Dcl = np.clip(D, Dmin, Dmax)
        s = Dcl / D
        r *= s
        Z *= s
    rho_new = Lc + r
    Xo = rho_new * np.cos(alpha)
    Yo = rho_new * np.sin(alpha)
    return Xo, Yo, Z, proj_flag, too_close, too_far, D


def foot_path_baseline(lp, P, REST_Z):
    """
    Returns (strideS, Z_mm) for a normalized leg phase lp ∈ [0,1).

    strideS is a dimensionless scalar ∈ [−0.5, +0.5] — matches the firmware's
    strideS convention.  The caller scales it by step_len and the command vector
    to get actual foot displacement in the body frame.

    MUST STAY IDENTICAL to footTrajectory() in the firmware and to
    foot_path_baseline() in hexapod_mujoco.py.  check_parity.py enforces the
    shared constants; the shape of the curve below is on you to keep in step.

    Phase structure:
      [0, swing_frac)  — swing: foot lifts and resets from rear to front,
                         strideS −0.5 → +0.5.
      [swing_frac, 1)  — stance: foot planted, body slides over it,
                         strideS +0.5 → −0.5, LINEAR.

    Stance is linear on purpose.  A planted foot is stuck to the floor, so if
    the body cruises at constant speed the foot must track backward through the
    body at that same constant speed: d(strideS)/d(phase) = −1/stance_frac.
    (This file used to cosine-ease the stance, which implies the whole robot
    surges and stalls once per step.)

    Swing is a cubic that leaves and arrives at exactly that stance rate, so
    the foot touches down already moving backward at ground speed instead of
    landing stopped and scraping until it catches up.  Endpoint slope is
    expressed in swing-local units so it stays correct if stance_frac changes:
        m = −swing_frac / stance_frac          (= −1/3 at the default 0.75)
    Cubic through f(0)=−0.5, f(1)=+0.5, f'(0)=f'(1)=m.

    Z convention: Z=0 at the coxa pivot, negative downward.
    REST_Z < 0 (foot is below pivot).  Z_LIFT_SIGN decides which way the swing
    foot goes; settled on hardware 2026-08-08 as +1 (lift).
    """
    swing_frac = 1.0 - P['stance_frac']

    if lp < swing_frac:
        u = lp / swing_frac                          # 0→1 through swing
        m = -swing_frac / P['stance_frac']           # endpoint slope, swing-local
        a = 2.0 * m - 2.0                            # u^3 coefficient
        b = 3.0 - 3.0 * m                            # u^2 coefficient (= -1.5*a)
        strideS = ((a * u + b) * u + m) * u - 0.5
        bell = smooth5(u) * smooth5(1.0 - u) * 4.0  # peaks at 1 at midpoint
        Z = REST_Z + Z_LIFT_SIGN * P['step_ht'] * bell
    else:
        u = (lp - swing_frac) / P['stance_frac']    # 0→1 through stance
        strideS = 0.5 - u                            # +0.5 → −0.5, constant rate
        Z = REST_Z

    strideS *= P['amp']
    Z = REST_Z + P['amp'] * (Z - REST_Z)
    return strideS, Z


# ──────────────────────────────────────────────────────────────────────────────
# SIMULATION
# ──────────────────────────────────────────────────────────────────────────────

def make_legs(REST_R, REST_Z, Lc, Lf, Lt):
    """
    Build the 6-leg definition list.

    Mount angles (from forward axis, right-hand rule):
      LF=-30°  LM=-90°  LR=-150°   RF=+30°  RM=+90°  RR=+150°

    Legs are uniformly spaced at 60° increments (360° / 6 legs).
    This matches the firmware and the physical hardware.
    Left-side legs have negative mount angles in this convention.
    """
    # Phase offsets match the firmware's initLeg() calls exactly.
    # Tripod A (swing together, phase ≈ 0): LF, LR, RM
    # Tripod B (swing together, phase ≈ 0.5): LM, RF, RR
    # The small ±0.05 offsets stagger the foot-strike timing slightly
    # to improve stability at transitions — the robot never has all three
    # stance feet touching down at the exact same instant.
    #
    # Sign: swing begins at localPhase == 0, and localPhase = phase + offset,
    # so a leg starts its swing at phase == -offset. A LARGER offset therefore
    # means an EARLIER swing. The front legs lead, so LF sits 0.05 above its
    # tripod-mates (0.0) and RF sits 0.05 above its own (0.5).
    # This file previously had -0.05/0.45, which made the front legs swing LATE.
    TRIPOD_PHASE = [
        ("LF", -30.0,   0.05),   # Tripod A — leads (mates at 0.0)
        ("LM", -90.0,   0.5),    # Tripod B
        ("LR", -150.0,  0.0),    # Tripod A
        ("RF",  30.0,   0.55),   # Tripod B — leads (mates at 0.5)
        ("RM",  90.0,   0.0),    # Tripod A
        ("RR",  150.0,  0.5),    # Tripod B
    ]
    # Wave: one leg swings at a time, lift order LR, RR, LM, RM, LF, RF.
    # The k-th leg to lift gets offset (6−k)/6. Measured support margins, CoM at
    # the body origin, feet at 130 mm: 112.6 mm all six down, 65.0 mm one foot up
    # with no stride (the geometric ceiling), 52.9 mm for this order through a
    # cycle, 58.0 mm for up-one-side-down-the-other. Alternating is kept for roll
    # behaviour the static polygon cannot show, not for a margin advantage.
    WAVE_PHASE = [
        ("LF", -30.0,   0.333333),   # 5th to lift
        ("LM", -90.0,   0.666667),   # 3rd
        ("LR", -150.0,  0.0),        # 1st — leads
        ("RF",  30.0,   0.166667),   # 6th
        ("RM",  90.0,   0.5),        # 4th
        ("RR",  150.0,  0.833333),   # 2nd
    ]
    defs = WAVE_PHASE if GAIT == "wave" else TRIPOD_PHASE
    legs = []
    for name, mount_deg, phase_off in defs:
        # The Teensy computes servo-neutral angles once at boot at -75 mm.
        # U/J changes the target height later without redefining joint zero.
        # Recomputing neutral at every trial REST_Z made height sweeps hide the
        # actual servo-angle change and could label an unsafe stance feasible.
        a0, f0, t0 = ik_teensy(
            REST_R, 0.0, FIRMWARE['REST_Z'], Lc, Lf, Lt
        )
        cos_m = np.cos(np.radians(mount_deg))
        sin_m = np.sin(np.radians(mount_deg))
        legs.append({
            "name": name,
            "mount": mount_deg,
            "phase": phase_off,
            "is_left": mount_deg < 0,
            "cos_m": cos_m,
            "sin_m": sin_m,
            "pivot_x": BODY_RADIUS * cos_m,
            "pivot_y": BODY_RADIUS * sin_m,
            # REST_R is measured from the coxa pivot, not the body centre.
            "rest_x": (BODY_RADIUS + REST_R) * cos_m,
            "rest_y": (BODY_RADIUS + REST_R) * sin_m,
            "a0": a0, "f0": f0, "t0": t0,
            "step_height_mult": FRONT_STEP_HEIGHT_MULT if name in ("LF", "RF") else 1.0,
        })
    return legs


def simulate_cycle(phase, legs, P, REST_R, REST_Z, Lc, Lf, Lt):
    """
    Simulate one full gait cycle — matches the firmware's updateLeg() approach.

    The key insight: stride is applied in the BODY frame (not the leg frame).
    cmdX/cmdY are a normalized direction vector in the body XY plane.
    Each leg's foot is placed at  rest_body + strideS * [cmdX, cmdY] * step_len,
    then that body-frame position is rotated into the leg's local frame for IK.

    This produces real forward motion: during stance, strideS goes +0.5→−0.5,
    so the foot steps from (rest + half_stride) ahead to (rest − half_stride)
    behind in body X, pushing the body forward over the planted feet.

    Returns a dict of arrays indexed [phase_step, joint_or_coord, leg]:
      footBody  [N,3,6]   foot position in body frame
      footLeg   [N,3,6]   foot position in leg frame (after body→leg rotation)
      servo     [N,3,6]   servo command angles (degrees, offset from neutral)
      proj      [N,6]     bool — foot clamped to reach boundary
      viol      [N,6]     bool — servo outside [servoMin, servoMax]
      inStance  [N,6]     bool — leg is in stance
      Dmin, Dmax          scalar reach annulus limits
    """
    N = len(phase)
    n_leg = len(legs)
    Dmin = abs(Lf - Lt) + 0.01
    Dmax = (Lf + Lt) - 0.01

    foot_body = np.full((N, 3, n_leg), np.nan)
    foot_leg  = np.full((N, 3, n_leg), np.nan)
    servo     = np.full((N, 3, n_leg), np.nan)
    proj      = np.zeros((N, n_leg), dtype=bool)
    viol      = np.zeros((N, n_leg), dtype=bool)
    in_stance = np.zeros((N, n_leg), dtype=bool)

    swing_frac = 1.0 - P['stance_frac']

    # Walk command vector in body frame.  Normalized to unit length if > 1
    # so that diagonal commands don't exceed the stride budget.
    cmd_x = P.get('cmd_x', 1.0)   # forward (+) / backward (−)
    cmd_y = P.get('cmd_y', 0.0)   # left-strafe (+) / right-strafe (−)
    cmd_w = P.get('cmd_w', 0.0)   # yaw turn rate (CCW +)
    turn_gain = 0.6                # matches TURN_GAIN in firmware

    for i, leg in enumerate(legs):
        cos_m = leg["cos_m"]
        sin_m = leg["sin_m"]

        # Per-leg velocity direction in body frame.
        # Yaw adds a tangential component: rotate the rest position 90° and normalize.
        # This makes the outer legs contribute more to the yaw than the inner ones.
        vx = cmd_x + cmd_w * turn_gain * (-leg['pivot_y'] / BODY_RADIUS)
        vy = cmd_y + cmd_w * turn_gain * ( leg['pivot_x'] / BODY_RADIUS)
        mag = np.hypot(vx, vy)
        if mag > 1.0:
            vx /= mag
            vy /= mag

        for k in range(N):
            lp = normalize_phase(phase[k] + leg["phase"])

            strideS, Z = foot_path_baseline(lp, P, REST_Z)

            in_stance[k, i] = (lp >= swing_frac)

            # Firmware gives both front feet modest extra swing clearance.
            # Apply it after the common trajectory and amplitude scaling, just
            # as updateLeg() does on the Teensy.
            if not in_stance[k, i]:
                Z = REST_Z + (Z - REST_Z) * leg["step_height_mult"]

            # ── Body-frame foot position (mirrors firmware updateLeg()) ──────
            # strideS ∈ [−0.5, +0.5].  Scaled by command vector and step length.
            # During stance: foot slides from +half to −half in the walk direction,
            # which pushes the body forward over the planted feet.
            foot_x_body = leg['rest_x'] + strideS * vx * P['step_len']
            foot_y_body = leg['rest_y'] + strideS * vy * P['step_len']
            foot_z_body = Z

            foot_body[k, :, i] = [foot_x_body, foot_y_body, foot_z_body]

            # ── Rotate into leg frame for IK ─────────────────────────────────
            # The leg frame is rotated by mount_angle relative to the body frame.
            # Body → leg: multiply by transpose of rotation matrix.
            #   X_leg =  X_body * cos_m + Y_body * sin_m
            #   Y_leg = −X_body * sin_m + Y_body * cos_m
            # Translate from body centre to the coxa pivot, then rotate into
            # the leg frame. Omitting this translation shrinks the footprint.
            rel_x = foot_x_body - leg['pivot_x']
            rel_y = foot_y_body - leg['pivot_y']
            foot_x_leg =  rel_x * cos_m + rel_y * sin_m
            foot_y_leg = -rel_x * sin_m + rel_y * cos_m
            foot_z_leg =  foot_z_body

            foot_leg[k, :, i] = [foot_x_leg, foot_y_leg, foot_z_leg]

            fxLp, fyLp, fzLp, pf, _, _, _ = clamp_reach_projected(
                foot_x_leg, foot_y_leg, foot_z_leg, Lc, Lf, Lt)
            proj[k, i] = pf

            a, f, t = ik_teensy(fxLp, fyLp, fzLp, Lc, Lf, Lt)

            # Servo command = deviation from rest neutral (90° center in firmware)
            coxa  = 90.0 + (a - leg["a0"])
            f_dev = f - leg["f0"]
            t_dev = t - leg["t0"]
            femur = 90.0 + (-f_dev if INVERT_FEMUR else f_dev)
            tibia = 90.0 + (-t_dev if INVERT_TIBIA else t_dev) + DEFAULT_TIBIA_TRIM
            servo[k, :, i] = [coxa, femur, tibia]

            if (servo[k, :, i] < P['servo_min']).any() or \
               (servo[k, :, i] > P['servo_max']).any():
                viol[k, i] = True

    return dict(foot_body=foot_body, foot_leg=foot_leg, servo=servo,
                proj=proj, viol=viol, in_stance=in_stance, Dmin=Dmin, Dmax=Dmax)


# ──────────────────────────────────────────────────────────────────────────────
# DYNAMICS
# ──────────────────────────────────────────────────────────────────────────────

def compute_derivatives(servo, d_phi):
    """
    Compute dθ/dφ and d²θ/dφ² using circular central differences.

    We use circular (wrap-around) differences because the gait is periodic:
    the last phase sample connects back to the first.  Standard one-sided
    differences at the boundary would introduce a false velocity spike.

    servo shape: [N, 3, 6]
    Returns dTheta, d2Theta with the same shape.
    """
    N, n_joint, n_leg = servo.shape
    d_theta   = np.zeros_like(servo)
    d2_theta  = np.zeros_like(servo)

    for leg in range(n_leg):
        for jnt in range(n_joint):
            th = servo[:, jnt, leg]
            # Indices with circular wrap
            kp = (np.arange(N) + 1) % N   # k+1
            km = (np.arange(N) - 1) % N   # k-1
            d_theta[:, jnt, leg]  = (th[kp] - th[km]) / (2.0 * d_phi)
            d2_theta[:, jnt, leg] = (th[kp] - 2.0*th + th[km]) / (d_phi**2)

    return d_theta, d2_theta


# ──────────────────────────────────────────────────────────────────────────────
# STABILITY
# ──────────────────────────────────────────────────────────────────────────────

def point_to_segment_distance(pt, p1, p2):
    """Minimum distance from point pt to line segment p1→p2."""
    v = p2 - p1
    w = pt - p1
    c1 = np.dot(w, v)
    if c1 <= 0:
        return np.linalg.norm(pt - p1)
    c2 = np.dot(v, v)
    if c2 <= c1:
        return np.linalg.norm(pt - p2)
    b = c1 / c2
    return np.linalg.norm(pt - (p1 + b * v))


def point_to_polygon_distance(pt, poly):
    """
    Signed distance from pt to convex polygon:
      positive  → pt is inside  (stable)
      negative  → pt is outside (unstable)

    Stability margin = how far the CoM is from tipping over a support edge.
    """
    pt = np.asarray(pt, dtype=float)
    path = MplPath(poly)
    inside = path.contains_point(pt)
    n = len(poly)
    min_dist = np.inf
    for i in range(n):
        j = (i + 1) % n
        d = point_to_segment_distance(pt, poly[i], poly[j])
        min_dist = min(min_dist, d)
    return min_dist if inside else -min_dist


def compute_stability(phase, legs, sim, COM=(0.0, 0.0)):
    """
    Compute stability margin at every phase step.

    Method: at each step, collect the XY positions of all stance feet,
    compute their convex hull (support polygon), then measure the signed
    distance from the CoM (assumed at body origin) to the polygon boundary.

    A positive margin means the CoM projects inside the support polygon —
    the robot is statically stable.  Negative means it would tip.
    """
    N = len(phase)
    n_leg = len(legs)
    margin = np.zeros(N)
    support_poly = [None] * N
    com = np.array(COM, dtype=float)

    for k in range(N):
        stance_idx = np.where(sim['in_stance'][k])[0]
        if len(stance_idx) < 3:
            margin[k] = -np.inf
            continue
        # NO .T here. numpy advanced indexing already returns (n_stance, 2):
        # the integer k and the array stance_idx are separated by the :2 slice,
        # so the indexed axis is moved to the FRONT. Transposing gave (2,
        # n_stance) -- two points in n-dimensional space -- which made
        # ConvexHull raise QhullError on every single phase step. The except
        # branch then quietly set the margin to 0.0, so this function reported
        # "0.0 mm margin" for every gait ever tested, and the speed sweep's
        # `min_margin > 20` gate could never pass.
        feet_xy = sim['foot_body'][k, :2, stance_idx]   # shape (n_stance, 2)
        try:
            hull = ConvexHull(feet_xy)
            hull_pts = feet_xy[hull.vertices]
        except QhullError:
            margin[k] = 0.0
            support_poly[k] = feet_xy
            continue
        support_poly[k] = hull_pts
        margin[k] = point_to_polygon_distance(com, hull_pts)

    min_idx = np.argmin(margin)
    return dict(margin=margin, support_poly=support_poly,
                min_margin=margin[min_idx], min_margin_phase=phase[min_idx],
                min_idx=int(min_idx))


# ──────────────────────────────────────────────────────────────────────────────
# SWEEPS
# ──────────────────────────────────────────────────────────────────────────────

def sweep_step_params(phase, legs, P_base, REST_R, REST_Z, Lc, Lf, Lt,
                      step_len_list, step_ht_list):
    nL, nH = len(step_len_list), len(step_ht_list)
    feasible  = np.zeros((nH, nL), dtype=bool)
    proj_tot  = np.zeros((nH, nL), dtype=int)
    viol_tot  = np.zeros((nH, nL), dtype=int)
    best = dict(step_len=np.nan, step_ht=np.nan, proj_tot=np.inf, viol_tot=np.inf)

    for ai, sLen in enumerate(step_len_list):
        for bi, sHt in enumerate(step_ht_list):
            P2 = dict(P_base)
            P2['step_len'] = sLen
            P2['step_ht']  = sHt
            sim2 = simulate_cycle(phase, legs, P2, REST_R, REST_Z, Lc, Lf, Lt)
            v = int(sim2['viol'].sum())
            p = int(sim2['proj'].sum())
            viol_tot[bi, ai] = v
            proj_tot[bi, ai] = p
            feasible[bi, ai] = (v == 0)
            if v == 0:
                better = (p < best['proj_tot']) or \
                         (p == best['proj_tot'] and sLen > best.get('step_len', -np.inf))
                if better:
                    best = dict(step_len=sLen, step_ht=sHt, proj_tot=p, viol_tot=v)

    return best, dict(feasible=feasible, proj_tot=proj_tot, viol_tot=viol_tot)


def speed_optimization_sweep(phase, d_phi, P_base, REST_R, Lc, Lf, Lt,
                              rest_z_list, step_len_list, step_ht_list,
                              period_list, vel_limit, acc_limit,
                              progress_cb=None):
    """
    Sweep over (REST_Z, stepLen, stepHt, T) looking for the fastest
    servo-safe configuration.

    Feasibility criteria:
      velOK  — max servo velocity ≤ vel_limit (deg/s)
      accOK  — max servo acceleration ≤ acc_limit (deg/s²)
      posOK  — zero servo-limit violations AND zero reach projections
      stabOK — min stability margin > 20 mm
    """
    results = []
    total = len(rest_z_list) * len(step_len_list) * len(step_ht_list) * len(period_list)
    done = 0

    for rZ in rest_z_list:
        legs_temp = make_legs(REST_R, rZ, Lc, Lf, Lt)
        for sLen in step_len_list:
            for sHt in step_ht_list:
                P2 = dict(P_base)
                P2['step_len'] = sLen
                P2['step_ht']  = sHt
                sim2 = simulate_cycle(phase, legs_temp, P2, REST_R, rZ, Lc, Lf, Lt)
                viol_c = int(sim2['viol'].sum())
                proj_c = int(sim2['proj'].sum())
                dT, d2T = compute_derivatives(sim2['servo'], d_phi)
                stab = compute_stability(phase, legs_temp, sim2)

                for T in period_list:
                    done += 1
                    if progress_cb:
                        progress_cb(done / total)

                    theta_dot  = dT  / T
                    theta_ddot = d2T / (T**2)
                    max_vel = float(np.abs(theta_dot).max())
                    max_acc = float(np.abs(theta_ddot).max())
                    walk_speed = sLen / T

                    vel_ok  = max_vel <= vel_limit
                    acc_ok  = max_acc <= acc_limit
                    pos_ok  = (viol_c == 0) and (proj_c == 0)
                    stab_ok = stab['min_margin'] > 20.0
                    feasible = vel_ok and acc_ok and pos_ok and stab_ok

                    results.append(dict(
                        rest_z=rZ, step_len=sLen, step_ht=sHt, period=T,
                        walk_speed=walk_speed, max_vel=max_vel, max_acc=max_acc,
                        min_margin=stab['min_margin'],
                        feasible=feasible, vel_ok=vel_ok, acc_ok=acc_ok,
                        pos_ok=pos_ok, stab_ok=stab_ok,
                    ))

    feasible_results = [r for r in results if r['feasible']]
    feasible_results.sort(key=lambda r: r['walk_speed'], reverse=True)
    return results, feasible_results


# ──────────────────────────────────────────────────────────────────────────────
# GUI
# ──────────────────────────────────────────────────────────────────────────────

LEG_COLORS = plt.cm.tab10(np.linspace(0, 0.9, 6))


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Hexapod Gait Workbench")
        self.geometry("1300x820")
        self.resizable(True, True)

        # Animation state — all None until Run Baseline populates them
        self._anim_playing   = False
        self._anim_frame     = 0
        self._anim_after_id  = None
        self._anim_data      = None    # pre-computed per-frame positions
        self._anim_artists   = {}      # matplotlib artists updated each tick
        self._last           = None    # last baseline simulation result

        self._build_layout()
        self._build_param_panel()
        self._build_tab_area()
        self._build_results_panel()

    # ── Layout skeleton ──────────────────────────────────────────────────────

    def _build_layout(self):
        self.columnconfigure(0, weight=0, minsize=230)
        self.columnconfigure(1, weight=1)
        self.rowconfigure(0, weight=1)
        self.rowconfigure(1, weight=0, minsize=160)

        self.left_frame = ttk.Frame(self, padding=6)
        self.left_frame.grid(row=0, column=0, rowspan=2, sticky="nsew")

        self.right_top = ttk.Frame(self)
        self.right_top.grid(row=0, column=1, sticky="nsew", padx=(0, 4), pady=4)
        self.right_top.rowconfigure(0, weight=1)
        self.right_top.columnconfigure(0, weight=1)

        self.right_bot = ttk.LabelFrame(self, text="Results", padding=4)
        self.right_bot.grid(row=1, column=1, sticky="nsew", padx=(0, 4), pady=(0, 4))
        self.right_bot.rowconfigure(0, weight=1)
        self.right_bot.columnconfigure(0, weight=1)

    # ── Parameter panel ──────────────────────────────────────────────────────

    def _spin(self, parent, label, var, from_, to, inc, fw_val=None):
        """Add a labelled spinbox row. If fw_val is given, show a firmware hint."""
        row = ttk.Frame(parent)
        row.pack(fill="x", pady=1)
        ttk.Label(row, text=label, width=11, anchor="w").pack(side="left")
        sb = ttk.Spinbox(row, textvariable=var, from_=from_, to=to,
                         increment=inc, width=8, format="%.2f")
        sb.pack(side="left")
        if fw_val is not None:
            ttk.Label(row, text=f" fw:{fw_val}", foreground="#e08000",
                      font=("TkDefaultFont", 8)).pack(side="left")
        return sb

    def _build_param_panel(self):
        f = self.left_frame
        ttk.Label(f, text="PARAMETERS", font=("TkDefaultFont", 10, "bold")).pack(anchor="w", pady=(0, 4))

        # Geometry
        geo = ttk.LabelFrame(f, text="Geometry (mm)", padding=4)
        geo.pack(fill="x", pady=2)
        self.v_Lc     = tk.DoubleVar(value=60.0)
        self.v_Lf     = tk.DoubleVar(value=45.5)
        self.v_Lt     = tk.DoubleVar(value=120.68)
        self.v_REST_R = tk.DoubleVar(value=ACTIVE_REST_R)
        self.v_REST_Z = tk.DoubleVar(value=FIRMWARE['REST_Z'])
        self._spin(geo, "L_COXA",  self.v_Lc,     20,  120, 0.5)
        self._spin(geo, "L_FEMUR", self.v_Lf,     10,  100, 0.5)
        self._spin(geo, "L_TIBIA", self.v_Lt,     50,  200, 0.5)
        self._spin(geo, "REST_R",  self.v_REST_R, 80,  250, 1.0)
        self._spin(geo, "REST_Z",  self.v_REST_Z, -110, -55, 1.0,
                   fw_val=f"{FIRMWARE['REST_Z']} (walk -77..-73)")

        # Gait
        gait = ttk.LabelFrame(f, text="Gait", padding=4)
        gait.pack(fill="x", pady=2)
        self.v_step_len   = tk.DoubleVar(value=FIRMWARE['STEP_LENGTH'])
        self.v_step_ht    = tk.DoubleVar(value=FIRMWARE['STEP_HEIGHT'])
        self.v_stance_frac= tk.DoubleVar(value=FIRMWARE['STANCE_FRAC'])
        self.v_period     = tk.DoubleVar(value=FIRMWARE['GAIT_PERIOD'])
        self._spin(gait, "StepLen",  self.v_step_len,    5,  120, 1.0,
                   fw_val=FIRMWARE['STEP_LENGTH'])
        self._spin(gait, "StepHt",   self.v_step_ht,     5,  80,  1.0,
                   fw_val=FIRMWARE['STEP_HEIGHT'])
        self._spin(gait, "StanceFr", self.v_stance_frac, 0.5, 0.9, 0.01)
        self._spin(gait, "Period(s)", self.v_period,     1.0, 5.0, 0.1,
                   fw_val=FIRMWARE['GAIT_PERIOD'])

        # Walk command — direction and rotation in body frame.
        # cmdX/cmdY form a unit vector: (1,0)=forward, (0,1)=left-strafe.
        # cmdW = yaw rate: positive = CCW turn.
        # Values > 1.0 are normalized to unit length in simulate_cycle().
        cmd = ttk.LabelFrame(f, text="Walk Command", padding=4)
        cmd.pack(fill="x", pady=2)
        self.v_cmd_x = tk.DoubleVar(value=1.0)
        self.v_cmd_y = tk.DoubleVar(value=0.0)
        self.v_cmd_w = tk.DoubleVar(value=0.0)
        self._spin(cmd, "cmdX (fwd)", self.v_cmd_x, -1.0, 1.0, 0.1)
        self._spin(cmd, "cmdY (lat)", self.v_cmd_y, -1.0, 1.0, 0.1)
        self._spin(cmd, "cmdW (yaw)", self.v_cmd_w, -1.0, 1.0, 0.1)

        # Servo limits
        srv = ttk.LabelFrame(f, text="Servo Limits", padding=4)
        srv.pack(fill="x", pady=2)
        self.v_srv_min  = tk.DoubleVar(value=20.0)
        self.v_srv_max  = tk.DoubleVar(value=160.0)
        self.v_max_vel  = tk.DoubleVar(value=300.0)
        self.v_max_acc  = tk.DoubleVar(value=2000.0)
        self._spin(srv, "Min(°)",   self.v_srv_min, 0,   30,  1.0)
        self._spin(srv, "Max(°)",   self.v_srv_max, 150, 180, 1.0)
        self._spin(srv, "MaxVel",   self.v_max_vel, 100, 800, 10.0)
        self._spin(srv, "MaxAcc",   self.v_max_acc, 500, 8000, 100.0)

        # Sim resolution
        res = ttk.LabelFrame(f, text="Simulation", padding=4)
        res.pack(fill="x", pady=2)
        self.v_N = tk.IntVar(value=400)
        row = ttk.Frame(res); row.pack(fill="x", pady=1)
        ttk.Label(row, text="N steps", width=11, anchor="w").pack(side="left")
        ttk.Spinbox(row, textvariable=self.v_N, from_=100, to=1000,
                    increment=100, width=8).pack(side="left")

        # Buttons
        btn = ttk.Frame(f)
        btn.pack(fill="x", pady=(8, 2))
        ttk.Button(btn, text="Run Baseline",    command=self.run_baseline).pack(fill="x", pady=2)
        ttk.Button(btn, text="Run Sweep",        command=self.run_sweep).pack(fill="x", pady=2)
        ttk.Button(btn, text="Run Validation",   command=self.run_validation).pack(fill="x", pady=2)
        ttk.Button(btn, text="Export Params",    command=self.export_params).pack(fill="x", pady=2)
        ttk.Separator(btn, orient="horizontal").pack(fill="x", pady=4)
        ttk.Button(btn, text="Launch Physics Sim",
                   command=self._launch_physics).pack(fill="x", pady=2)

    # ── Tab area ─────────────────────────────────────────────────────────────

    def _build_tab_area(self):
        self.notebook = ttk.Notebook(self.right_top)
        self.notebook.grid(row=0, column=0, sticky="nsew")

        self.tab_figs = {}   # tab_name → (fig, canvas)
        tab_specs = [
            ("Walk",         (6, 6)),    # live animation — built specially below
            ("Foot Paths",   (8, 5.5)),
            ("Servo Angles", (8, 5.5)),
            ("Dynamics",     (8, 5.5)),
            ("Stability",    (8, 5.5)),
            ("Sweep",        (8, 5.5)),
            ("Validation",   (10, 6.5)),
        ]
        for name, figsize in tab_specs:
            frame = ttk.Frame(self.notebook)
            self.notebook.add(frame, text=name)
            frame.rowconfigure(0, weight=1)
            frame.rowconfigure(1, weight=0)   # row 1 for optional control strip
            frame.columnconfigure(0, weight=1)
            # Walk tab has a control strip below the canvas so tight_layout would
            # fight for space and emit a warning — use no auto-layout there.
            layout = None if name == "Walk" else "constrained"
            fig = plt.figure(figsize=figsize, layout=layout)
            canvas = FigureCanvasTkAgg(fig, master=frame)
            canvas.get_tk_widget().grid(row=0, column=0, sticky="nsew")
            self.tab_figs[name] = (fig, canvas)

        self._build_walk_tab()

    # ── Walk animation tab ───────────────────────────────────────────────────

    def _build_walk_tab(self):
        """
        Overlay the Walk tab with animation controls below the canvas.
        The matplotlib figure is already created in tab_specs; we just add
        a control strip at the bottom of its parent frame.
        """
        fig, canvas = self.tab_figs["Walk"]
        parent = canvas.get_tk_widget().master   # the ttk.Frame for this tab

        # Control strip
        ctrl = ttk.Frame(parent)
        ctrl.grid(row=1, column=0, sticky="ew", pady=(2, 4))

        self._anim_play_btn = ttk.Button(ctrl, text="▶  Play",
                                          command=self._toggle_anim, width=10)
        self._anim_play_btn.pack(side="left", padx=6)

        ttk.Label(ctrl, text="Speed:").pack(side="left")
        self.v_anim_speed = tk.DoubleVar(value=1.0)
        spd = ttk.Scale(ctrl, from_=0.25, to=4.0, orient="horizontal",
                        variable=self.v_anim_speed, length=140)
        spd.pack(side="left", padx=4)
        ttk.Label(ctrl, textvariable=self.v_anim_speed,
                  width=4).pack(side="left")   # live speed readout

        self._anim_phase_var = tk.StringVar(value="Phase: —")
        ttk.Label(ctrl, textvariable=self._anim_phase_var,
                  width=16).pack(side="left", padx=10)

        ttk.Label(ctrl, text="(Run Baseline to activate)",
                  foreground="gray").pack(side="left")

        # Prepare the axes — drawn once, updated every tick
        ax = fig.add_subplot(111, aspect='equal')
        ax.set_title("Walk — Top-Down View", fontsize=11)
        ax.set_xlabel("X body (mm)")
        ax.set_ylabel("Y body (mm)")
        ax.grid(True, alpha=0.25)
        # Forward arrow
        ax.annotate("", xy=(50, 0), xytext=(0, 0),
                    arrowprops=dict(arrowstyle="->", color="black", lw=1.5))
        ax.text(55, 0, "fwd", fontsize=8, va="center")
        self._walk_ax = ax

    def _start_animation(self):
        """
        Pre-compute all per-frame display positions from the last baseline result
        and (re)initialise the matplotlib artists.  Called at the end of run_baseline().

        Pre-computing means each animation tick is O(1) — just array indexing
        plus set_data() calls, no IK or trigonometry per frame.
        """
        if self._last is None:
            return
        d = self._last
        legs = d['legs']
        sim  = d['sim']
        Lc   = self.v_Lc.get()
        N    = len(d['phase'])
        n_leg = len(legs)

        # Pre-compute coxa-end (femur pivot) positions in body frame.
        # The coxa is Lc mm long.  Its direction in the body frame is:
        #   mount_angle + alpha_in_leg_frame
        # where alpha can be recovered from the servo angle.
        coxa_end = np.zeros((N, 2, n_leg))
        for k in range(N):
            for i, leg in enumerate(legs):
                # Recover absolute coxa angle in leg frame from servo value
                alpha_deg = sim['servo'][k, 0, i] - 90.0 + leg['a0']
                alpha_rad = np.radians(alpha_deg)
                cx_leg = Lc * np.cos(alpha_rad)
                cy_leg = Lc * np.sin(alpha_rad)
                # Rotate into body frame (leg frame X axis is along mount direction)
                coxa_end[k, 0, i] = (leg['pivot_x']
                                     + cx_leg * leg['cos_m']
                                     - cy_leg * leg['sin_m'])
                coxa_end[k, 1, i] = (leg['pivot_y']
                                     + cx_leg * leg['sin_m']
                                     + cy_leg * leg['cos_m'])

        self._anim_data = dict(
            coxa_end=coxa_end,
            foot_xy=sim['foot_body'][:, :2, :],   # [N,2,6]
            in_stance=sim['in_stance'],            # [N,6]
            mount_xy=np.array([[l['pivot_x'], l['pivot_y']] for l in legs]),  # [6,2]
            phase=d['phase'],
            N=N,
        )

        # (Re)build the matplotlib artists on the Walk axes
        ax = self._walk_ax
        ax.cla()
        ax.set_title("Walk — Top-Down View", fontsize=11)
        ax.set_xlabel("X body (mm)")
        ax.set_ylabel("Y body (mm)")
        ax.grid(True, alpha=0.25)
        ax.set_aspect('equal')
        ax.annotate("", xy=(50, 0), xytext=(0, 0),
                    arrowprops=dict(arrowstyle="->", color="black", lw=1.5))
        ax.text(55, 0, "fwd", fontsize=8, va="center")

        # Body polygon: connect mount points in order
        mxy = self._anim_data['mount_xy']
        closed = np.vstack([mxy, mxy[0]])
        ax.plot(closed[:, 0], closed[:, 1], 'k-', linewidth=1, alpha=0.4, zorder=1)
        ax.plot(0, 0, 'k+', markersize=8, markeredgewidth=1.5, zorder=2)

        # Leg names at mount points
        for i, leg in enumerate(legs):
            ax.text(leg['pivot_x'] * 1.18, leg['pivot_y'] * 1.18,
                    leg['name'], fontsize=8, ha='center', va='center', color='#444')

        # Artists that change each frame: 2 line segments + 1 dot per leg
        art = {}
        for i in range(n_leg):
            c = LEG_COLORS[i]
            # Segment 1: mount → coxa-end  (coxa bone)
            seg1, = ax.plot([], [], '-', color=c, linewidth=2.5, zorder=3)
            # Segment 2: coxa-end → foot  (femur+tibia projected to top view)
            seg2, = ax.plot([], [], '-', color=c, linewidth=1.5, alpha=0.7, zorder=3)
            # Foot dot: big = stance (green tint), small = swing (red tint)
            dot,  = ax.plot([], [], 'o', markersize=9, zorder=4)
            art[i] = (seg1, seg2, dot)
        self._anim_artists = art

        # Set axis limits with margin
        r = self.v_REST_R.get()
        step = self.v_step_len.get()
        lim = r + step + 30
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)

        _, canvas = self.tab_figs["Walk"]
        canvas.draw()

        # Reset and auto-play
        self._anim_frame = 0
        if not self._anim_playing:
            self._toggle_anim()   # start playing automatically

    def _toggle_anim(self):
        """Play / Pause the walk animation."""
        if self._anim_data is None:
            return
        self._anim_playing = not self._anim_playing
        self._anim_play_btn.config(
            text="⏸  Pause" if self._anim_playing else "▶  Play"
        )
        if self._anim_playing:
            self._anim_tick()

    def _anim_tick(self):
        """
        One animation frame.  Updates artists with pre-computed data — no math here,
        just array lookups.  Schedules the next tick via after() at ~30fps target.

        Frame advancement: advance by enough frames per tick so real-time speed
        matches the gait period T regardless of fps.
        """
        if not self._anim_playing or self._anim_data is None:
            return

        ad     = self._anim_data
        art    = self._anim_artists
        N      = ad['N']
        k      = self._anim_frame % N
        speed  = max(0.25, self.v_anim_speed.get())

        # Update each leg's artists
        for i in range(len(art)):
            mx, my = ad['mount_xy'][i]
            cx, cy = ad['coxa_end'][k, :, i]
            fx, fy = ad['foot_xy'][k, :, i]
            stance = bool(ad['in_stance'][k, i])

            seg1, seg2, dot = art[i]
            seg1.set_data([mx, cx], [my, cy])
            seg2.set_data([cx, fx], [cy, fy])
            dot.set_data([fx], [fy])
            if stance:
                dot.set_markerfacecolor('green')
                dot.set_markeredgecolor('darkgreen')
                dot.set_markersize(10)
            else:
                dot.set_markerfacecolor('tomato')
                dot.set_markeredgecolor('firebrick')
                dot.set_markersize(7)

        self._anim_phase_var.set(f"Phase: {ad['phase'][k]:.3f}")

        _, canvas = self.tab_figs["Walk"]
        canvas.draw_idle()   # non-blocking redraw — only redraws if idle

        # Advance frame: how many phase steps = 1 tick at target fps?
        # target 30fps → 33ms per tick; gait period = T seconds → T*1000/N ms per step
        T = self._last['T']
        ms_per_step = T * 1000.0 / N
        target_ms   = 33.0 / speed               # wall-clock ms per tick
        steps_per_tick = max(1, round(target_ms / ms_per_step))
        self._anim_frame = (k + steps_per_tick) % N

        self._anim_after_id = self.after(33, self._anim_tick)

    # ── Results panel ────────────────────────────────────────────────────────

    def _build_results_panel(self):
        self.results_text = tk.Text(self.right_bot, height=9, wrap="word",
                                    font=("Courier", 9), state="disabled")
        sb = ttk.Scrollbar(self.right_bot, command=self.results_text.yview)
        self.results_text.configure(yscrollcommand=sb.set)
        self.results_text.grid(row=0, column=0, sticky="nsew")
        sb.grid(row=0, column=1, sticky="ns")

    def _log(self, text, clear=False):
        self.results_text.configure(state="normal")
        if clear:
            self.results_text.delete("1.0", "end")
        self.results_text.insert("end", text + "\n")
        self.results_text.see("end")
        self.results_text.configure(state="disabled")
        self.update_idletasks()

    # ── Helpers ──────────────────────────────────────────────────────────────

    def _get_params(self):
        P = dict(
            step_len=self.v_step_len.get(),
            step_ht=self.v_step_ht.get(),
            stance_frac=self.v_stance_frac.get(),
            amp=1.0,
            servo_min=self.v_srv_min.get(),
            servo_max=self.v_srv_max.get(),
            cmd_x=self.v_cmd_x.get(),
            cmd_y=self.v_cmd_y.get(),
            cmd_w=self.v_cmd_w.get(),
        )
        return P

    def _get_geo(self):
        return (self.v_Lc.get(), self.v_Lf.get(), self.v_Lt.get(),
                self.v_REST_R.get(), self.v_REST_Z.get())

    def _phase_array(self):
        N = self.v_N.get()
        # Phase 1.0 is the same physical state as phase 0.0. Do not include
        # both in a circular derivative, or the duplicated endpoint distorts
        # the velocity and acceleration estimates at the cycle boundary.
        return np.linspace(0.0, 1.0, N, endpoint=False), 1.0 / N

    def _check(self, label, val, limit, high_bad=True):
        ok = val <= limit if high_bad else val >= limit
        mark = "✓" if ok else "✗"
        return f"  {mark} {label}: {val:.1f}  (limit {limit:.0f})"

    # ── Run Baseline ─────────────────────────────────────────────────────────

    def run_baseline(self):
        # Stop any running animation before recomputing
        if self._anim_playing:
            self._toggle_anim()
        if self._anim_after_id is not None:
            self.after_cancel(self._anim_after_id)
            self._anim_after_id = None

        self._log("=== BASELINE RUN ===", clear=True)
        if Z_LIFT_SIGN < 0:
            # Kept as a guard, not as a description of a known bug: the swing
            # direction was settled on hardware 2026-08-08 and +1 is correct.
            # A negative value here now means someone reverted it without also
            # reverting invertFemur/invertTibia in the firmware, which would
            # drive the swing foot into the ground.
            self._log("*** WARNING: Z_LIFT_SIGN = -1 -> the swing foot is driven")
            self._log("*** DOWN into the ground, not lifted clear of it.")
            self._log("*** Hardware settled this as +1 on 2026-08-08. If you")
            self._log("*** changed it, change the firmware's joint directions")
            self._log("*** (invertFemur/invertTibia) to match, or put it back.\n")
        Lc, Lf, Lt, REST_R, REST_Z = self._get_geo()
        P = self._get_params()
        T = self.v_period.get()
        phase, d_phi = self._phase_array()

        legs = make_legs(REST_R, REST_Z, Lc, Lf, Lt)
        sim  = simulate_cycle(phase, legs, P, REST_R, REST_Z, Lc, Lf, Lt)

        # Diagnostics
        for i, leg in enumerate(legs):
            s = sim['servo'][:, :, i]
            self._log(
                f"{leg['name']} | C[{s[:,0].min():.1f}..{s[:,0].max():.1f}] "
                f"F[{s[:,1].min():.1f}..{s[:,1].max():.1f}] "
                f"T[{s[:,2].min():.1f}..{s[:,2].max():.1f}] "
                f"| proj={sim['proj'][:,i].sum()} viol={sim['viol'][:,i].sum()}"
            )
        self._log(f"Reach annulus: Dmin={sim['Dmin']:.2f} mm  Dmax={sim['Dmax']:.2f} mm")

        # Dynamics
        dT, d2T = compute_derivatives(sim['servo'], d_phi)
        theta_dot  = dT  / T
        theta_ddot = d2T / (T**2)
        max_vel = float(np.abs(theta_dot).max())
        max_acc = float(np.abs(theta_ddot).max())
        self._log(f"\nDynamics at T={T:.2f}s:")
        self._log(self._check("Max velocity (deg/s)", max_vel, self.v_max_vel.get()))
        self._log(self._check("Max accel   (deg/s²)", max_acc, self.v_max_acc.get()))

        # Stability
        stab = compute_stability(phase, legs, sim)
        self._log(f"\nStability:")
        self._log(f"  Min margin: {stab['min_margin']:.1f} mm at phase {stab['min_margin_phase']:.3f}")
        self._log(f"  Mean margin: {stab['margin'].mean():.1f} mm")

        walk_speed = P['step_len'] / T
        self._log(f"\nWalk speed: {walk_speed:.1f} mm/s  ({walk_speed*60/1000:.2f} m/min)")

        # Store for plots
        self._last = dict(phase=phase, d_phi=d_phi, legs=legs, sim=sim,
                          dT=dT, d2T=d2T, stab=stab, P=P, T=T,
                          REST_Z=REST_Z, max_vel=max_vel, max_acc=max_acc)

        self._plot_foot_paths(phase, legs, sim)
        self._plot_servo_angles(phase, legs, sim, P)
        self._plot_dynamics(phase, legs, dT, d2T, T)
        self._plot_stability(phase, legs, sim, stab)
        self._start_animation()
        self.notebook.select(0)   # jump to Walk tab

    # ── Run Sweep ────────────────────────────────────────────────────────────

    def run_sweep(self):
        self._log("=== STEP PARAMETER SWEEP ===", clear=True)
        Lc, Lf, Lt, REST_R, REST_Z = self._get_geo()
        P = self._get_params()
        phase, d_phi = self._phase_array()
        legs = make_legs(REST_R, REST_Z, Lc, Lf, Lt)

        step_len_list = np.arange(20, 85, 5)
        step_ht_list  = np.arange(10, 75, 5)

        self._log(f"Sweeping stepLen {step_len_list[0]}–{step_len_list[-1]} mm, "
                  f"stepHt {step_ht_list[0]}–{step_ht_list[-1]} mm …")
        self.update_idletasks()

        best, sweep = sweep_step_params(phase, legs, P, REST_R, REST_Z,
                                        Lc, Lf, Lt, step_len_list, step_ht_list)
        self._log(f"Best: stepLen={best['step_len']:.0f}  stepHt={best['step_ht']:.0f}  "
                  f"proj={best['proj_tot']}  viol={best['viol_tot']}")

        # Speed sweep (constrained)
        self._log("\nRunning speed optimisation sweep …")
        self.update_idletasks()
        T_list = np.arange(1.0, 4.25, 0.25)
        rZ_list = np.arange(-55, -96, -5)   # extended to include firmware's -75
        sL_list = np.arange(60, 105, 10)
        sH_list = np.arange(10, 35, 5)

        _, feasible = speed_optimization_sweep(
            phase, d_phi, P, REST_R, Lc, Lf, Lt,
            rZ_list, sL_list, sH_list, T_list,
            vel_limit=self.v_max_vel.get(),
            acc_limit=self.v_max_acc.get(),
        )

        if feasible:
            hdr = f"{'REST_Z':>7} {'StpLen':>6} {'StpHt':>5} {'T(s)':>5} {'mm/s':>8} {'MaxVel':>8} {'Margin':>7}"
            self._log("\nTop 10 fastest feasible configs:")
            self._log(hdr)
            self._log("-" * len(hdr))
            for r in feasible[:10]:
                self._log(
                    f"{r['rest_z']:>7.0f} {r['step_len']:>6.0f} {r['step_ht']:>5.0f} "
                    f"{r['period']:>5.2f} {r['walk_speed']:>8.1f} "
                    f"{r['max_vel']:>8.1f} {r['min_margin']:>7.1f}"
                )
        else:
            self._log("No feasible configuration found in sweep range.")

        self._plot_sweep(step_len_list, step_ht_list, sweep, P)
        self.notebook.select(4)   # jump to Sweep tab

    # ── Run Validation ───────────────────────────────────────────────────────

    def run_validation(self):
        self._log("=== DETAILED VALIDATION ===", clear=True)
        Lc, Lf, Lt, REST_R, REST_Z = self._get_geo()
        P = self._get_params()
        T = self.v_period.get()
        phase, d_phi = self._phase_array()

        legs = make_legs(REST_R, REST_Z, Lc, Lf, Lt)
        sim  = simulate_cycle(phase, legs, P, REST_R, REST_Z, Lc, Lf, Lt)

        dT, d2T = compute_derivatives(sim['servo'], d_phi)
        theta_dot  = dT  / T
        theta_ddot = d2T / (T**2)
        stab = compute_stability(phase, legs, sim)

        walk_speed = P['step_len'] / T
        self._log(f"Config: REST_Z={REST_Z:.0f}  L={P['step_len']:.0f}  "
                  f"H={P['step_ht']:.0f}  T={T:.2f}s")
        self._log(f"Walk speed: {walk_speed:.1f} mm/s  ({walk_speed/10:.1f} cm/s)")
        self._log(f"Step frequency: {1/T:.2f} Hz")
        self._log(self._check("Max velocity (deg/s)", float(np.abs(theta_dot).max()), self.v_max_vel.get()))
        self._log(self._check("Max accel   (deg/s²)", float(np.abs(theta_ddot).max()), self.v_max_acc.get()))
        self._log(f"Min stability margin: {stab['min_margin']:.1f} mm  "
                  f"at phase {stab['min_margin_phase']:.3f}")

        self._plot_validation(phase, legs, sim, dT, d2T, stab, T, REST_Z, P)
        self.notebook.select(5)   # jump to Validation tab

    # ── Launch Physics Sim ───────────────────────────────────────────────────

    def _launch_physics(self):
        """
        Write current GUI parameters to a temp JSON file and launch
        hexapod_mujoco.py as a subprocess.  The physics sim window opens
        separately and runs independently — the GUI stays responsive.
        """
        import json, tempfile, subprocess
        from pathlib import Path

        params = self._get_params()
        params['REST_Z']  = self.v_REST_Z.get()
        params['REST_R']  = self.v_REST_R.get()
        params['period']  = self.v_period.get()

        tmp = tempfile.NamedTemporaryFile(
            mode='w', suffix='.json', delete=False, encoding='utf-8')
        json.dump(params, tmp)
        tmp.close()

        script = Path(__file__).parent / 'hexapod_mujoco.py'
        if not script.exists():
            self._log("hexapod_mujoco.py not found — expected in the same folder")
            return

        subprocess.Popen(['python', str(script), tmp.name])
        self._log(
            f"Physics sim launched with current params.\n"
            f"  REST_Z={params['REST_Z']:.0f}  StepLen={params['step_len']:.0f}"
            f"  StepHt={params['step_ht']:.0f}  Period={params['period']:.2f}s\n"
            f"  cmdX={params['cmd_x']:.1f}  cmdY={params['cmd_y']:.1f}"
            f"  cmdW={params['cmd_w']:.1f}\n"
            f"  Temp params: {tmp.name}\n"
            f"  (Close the MuJoCo window to stop the simulation)"
        )

    # ── Export Params ────────────────────────────────────────────────────────

    def export_params(self):
        """Write a C++ snippet ready to paste into the firmware."""
        REST_Z   = self.v_REST_Z.get()
        step_len = self.v_step_len.get()
        step_ht  = self.v_step_ht.get()
        period   = self.v_period.get()
        period_ms = round(period * 1000)

        snippet = (
            "\n// ── Exported from hexapod_simulation.py ──────────\n"
            f"float REST_Z                  = {REST_Z:.1f};\n"
            f"const float STEP_LENGTH       = {step_len:.1f};\n"
            f"const float STEP_HEIGHT       = {step_ht:.1f};\n"
            f"unsigned long GAIT_PERIOD_MS  = {period_ms};\n"
            "// ───────────────────────────────────────────────────\n"
        )
        self._log(snippet)

    # ── Plot helpers ─────────────────────────────────────────────────────────

    def _clear_tab(self, name):
        fig, canvas = self.tab_figs[name]
        fig.clf()
        return fig, canvas

    def _redraw(self, name):
        _, canvas = self.tab_figs[name]
        canvas.draw()

    def _plot_foot_paths(self, phase, legs, sim):
        fig, _ = self._clear_tab("Foot Paths")
        ax = fig.add_subplot(111, projection='3d')
        ax.set_title("Foot Paths — Body Frame")
        ax.set_xlabel("X (mm)"); ax.set_ylabel("Y (mm)"); ax.set_zlabel("Z (mm)")
        for i, leg in enumerate(legs):
            pts = sim['foot_body'][:, :, i]
            ax.plot(pts[:, 0], pts[:, 1], pts[:, 2],
                    color=LEG_COLORS[i], linewidth=1.4, label=leg['name'])
        ax.legend(loc='upper right', fontsize=8)
        ax.view_init(elev=20, azim=135)
        self._redraw("Foot Paths")

    def _plot_servo_angles(self, phase, legs, sim, P):
        fig, _ = self._clear_tab("Servo Angles")
        titles = ["Coxa (°)", "Femur (°)", "Tibia (°)"]
        for j in range(3):
            ax = fig.add_subplot(3, 1, j + 1)
            for i, leg in enumerate(legs):
                ax.plot(phase, sim['servo'][:, j, i],
                        color=LEG_COLORS[i], linewidth=1.1,
                        label=leg['name'] if j == 0 else None)
            ax.axhline(P['servo_min'], color='gray', linestyle='--', linewidth=0.8)
            ax.axhline(P['servo_max'], color='gray', linestyle='--', linewidth=0.8)
            ax.set_ylabel(titles[j])
            ax.grid(True, alpha=0.3)
            if j == 0:
                ax.legend(loc='upper right', fontsize=8, ncol=3)
        ax.set_xlabel("Phase")
        self._redraw("Servo Angles")

    def _plot_dynamics(self, phase, legs, dT, d2T, T):
        fig, _ = self._clear_tab("Dynamics")
        max_vel = self.v_max_vel.get()
        max_acc = self.v_max_acc.get()
        theta_dot  = dT  / T
        theta_ddot = d2T / (T**2)
        joint_names = ["Coxa", "Femur", "Tibia"]
        styles = ['-', '--', ':']

        ax1 = fig.add_subplot(2, 1, 1)
        ax1.set_title(f"Joint Velocities  (T={T:.2f}s)")
        ax1.set_ylabel("deg/s"); ax1.grid(True, alpha=0.3)
        for j in range(3):
            for i, leg in enumerate(legs):
                ax1.plot(phase, theta_dot[:, j, i], styles[j],
                         color=LEG_COLORS[i], linewidth=0.9,
                         label=f"{leg['name']}-{joint_names[j]}" if i == 0 else None)
        ax1.axhline( max_vel, color='red', linewidth=1.5, linestyle='--')
        ax1.axhline(-max_vel, color='red', linewidth=1.5, linestyle='--')
        ax1.legend(fontsize=7, ncol=3)

        ax2 = fig.add_subplot(2, 1, 2)
        ax2.set_title(f"Joint Accelerations  (T={T:.2f}s)")
        ax2.set_ylabel("deg/s²"); ax2.set_xlabel("Phase"); ax2.grid(True, alpha=0.3)
        for j in range(3):
            for i, leg in enumerate(legs):
                ax2.plot(phase, theta_ddot[:, j, i], styles[j],
                         color=LEG_COLORS[i], linewidth=0.9)
        ax2.axhline( max_acc, color='red', linewidth=1.5, linestyle='--')
        ax2.axhline(-max_acc, color='red', linewidth=1.5, linestyle='--')
        self._redraw("Dynamics")

    def _plot_stability(self, phase, legs, sim, stab):
        fig, _ = self._clear_tab("Stability")
        ax1 = fig.add_subplot(2, 1, 1)
        ax1.plot(phase, stab['margin'], 'b-', linewidth=2)
        ax1.axhline(0,  color='red',   linestyle='--', linewidth=1.5, label='Unstable boundary')
        ax1.axhline(20, color='green', linestyle='--', linewidth=1.0, label='20 mm safe zone')
        min_idx = stab['min_idx']
        ax1.plot(phase[min_idx], stab['min_margin'], 'ro', markersize=8)
        ax1.set_title("Stability Margin vs Phase  (positive = COM inside support polygon)")
        ax1.set_ylabel("Margin (mm)"); ax1.grid(True, alpha=0.3); ax1.legend(fontsize=8)

        ax2 = fig.add_subplot(2, 1, 2)
        ax2.set_aspect('equal'); ax2.grid(True, alpha=0.3)
        ax2.set_title(f"Support Polygon at Min Margin  (phase={phase[min_idx]:.3f})")
        ax2.set_xlabel("X body (mm)"); ax2.set_ylabel("Y body (mm)")
        for i, leg in enumerate(legs):
            foot = sim['foot_body'][min_idx, :2, i]
            if sim['in_stance'][min_idx, i]:
                ax2.plot(*foot, 'o', color='green', markersize=10)
            else:
                ax2.plot(*foot, 'o', color='red', markersize=7)
            ax2.annotate(leg['name'], foot, fontsize=8, textcoords='offset points', xytext=(5, 5))
        hull = stab['support_poly'][min_idx]
        if hull is not None:
            closed = np.vstack([hull, hull[0]])
            ax2.fill(hull[:, 0], hull[:, 1], alpha=0.15, color='green')
            ax2.plot(closed[:, 0], closed[:, 1], 'g-', linewidth=2)
        ax2.plot(0, 0, 'kx', markersize=12, markeredgewidth=2, label='COM')
        ax2.legend(fontsize=8)
        self._redraw("Stability")

    def _plot_sweep(self, step_len_list, step_ht_list, sweep, P):
        fig, _ = self._clear_tab("Sweep")
        ax = fig.add_subplot(111)
        im = ax.imshow(sweep['feasible'].astype(float),
                       origin='lower', aspect='auto', cmap='RdYlGn',
                       extent=[step_len_list[0]-2.5, step_len_list[-1]+2.5,
                               step_ht_list[0]-2.5,  step_ht_list[-1]+2.5])
        ax.set_xlabel("STEP_LENGTH (mm)"); ax.set_ylabel("STEP_HEIGHT (mm)")
        ax.set_title(f"Feasible Region  (servo in [{P['servo_min']:.0f}°..{P['servo_max']:.0f}°])")
        # Mark current param values
        ax.axvline(P['step_len'], color='blue', linestyle='--', linewidth=1.5, label='Current StepLen')
        ax.axhline(P['step_ht'],  color='cyan', linestyle='--', linewidth=1.5, label='Current StepHt')
        ax.legend(fontsize=8)
        fig.colorbar(im, ax=ax, label="Feasible (1=yes)")
        self._redraw("Sweep")

    def _plot_validation(self, phase, legs, sim, dT, d2T, stab, T, REST_Z, P):
        fig, _ = self._clear_tab("Validation")
        max_vel = self.v_max_vel.get()
        max_acc = self.v_max_acc.get()
        theta_dot  = dT  / T
        theta_ddot = d2T / (T**2)
        min_idx = stab['min_idx']
        styles = ['-', '--', ':']
        joint_names = ["Coxa", "Femur", "Tibia"]

        # 1 — Foot paths top view
        ax1 = fig.add_subplot(2, 3, 1)
        ax1.set_aspect('equal'); ax1.grid(True, alpha=0.3)
        ax1.set_title("Foot Paths — Top View")
        ax1.set_xlabel("X (mm)"); ax1.set_ylabel("Y (mm)")
        for i, leg in enumerate(legs):
            pts = sim['foot_body'][:, :2, i]
            ax1.plot(pts[:, 0], pts[:, 1], color=LEG_COLORS[i], linewidth=1.4, label=leg['name'])
            ax1.plot(pts[0, 0], pts[0, 1], 'o', color=LEG_COLORS[i], markersize=5)
        ax1.plot(0, 0, 'kx', markersize=10, markeredgewidth=2)
        ax1.legend(fontsize=7, ncol=2)

        # 2 — Foot paths side view (leg frame XZ)
        ax2 = fig.add_subplot(2, 3, 2)
        ax2.grid(True, alpha=0.3)
        ax2.set_title("Foot Paths — Side View (leg frame)")
        ax2.set_xlabel("X leg (mm)"); ax2.set_ylabel("Z (mm)")
        for i, leg in enumerate(legs):
            pts = sim['foot_leg'][:, :, i]
            ax2.plot(pts[:, 0], pts[:, 2], color=LEG_COLORS[i], linewidth=1.4)
        ax2.axhline(REST_Z, color='black', linestyle='--', linewidth=1, label=f'REST_Z={REST_Z}')
        ax2.legend(fontsize=7)

        # 3 — Stability margin
        ax3 = fig.add_subplot(2, 3, 3)
        ax3.plot(phase, stab['margin'], 'b-', linewidth=2)
        ax3.axhline(0,  color='red',   linestyle='--', linewidth=1.5)
        ax3.axhline(20, color='green', linestyle='--', linewidth=1.0)
        ax3.plot(phase[min_idx], stab['min_margin'], 'ro', markersize=8)
        ax3.set_title("Stability Margin"); ax3.set_xlabel("Phase")
        ax3.set_ylabel("Margin (mm)"); ax3.grid(True, alpha=0.3)

        # 4 — Joint velocities
        ax4 = fig.add_subplot(2, 3, 4)
        ax4.set_title(f"Joint Velocities  (T={T:.2f}s)")
        ax4.set_xlabel("Phase"); ax4.set_ylabel("deg/s"); ax4.grid(True, alpha=0.3)
        for j in range(3):
            for i, leg in enumerate(legs):
                ax4.plot(phase, theta_dot[:, j, i], styles[j],
                         color=LEG_COLORS[i], linewidth=0.9)
        ax4.axhline( max_vel, color='red', linewidth=1.5, linestyle='--')
        ax4.axhline(-max_vel, color='red', linewidth=1.5, linestyle='--')

        # 5 — Joint accelerations
        ax5 = fig.add_subplot(2, 3, 5)
        ax5.set_title(f"Joint Accelerations  (T={T:.2f}s)")
        ax5.set_xlabel("Phase"); ax5.set_ylabel("deg/s²"); ax5.grid(True, alpha=0.3)
        for j in range(3):
            for i, leg in enumerate(legs):
                ax5.plot(phase, theta_ddot[:, j, i], styles[j],
                         color=LEG_COLORS[i], linewidth=0.9)
        ax5.axhline( max_acc, color='red', linewidth=1.5, linestyle='--')
        ax5.axhline(-max_acc, color='red', linewidth=1.5, linestyle='--')

        # 6 — Support polygon at min margin
        ax6 = fig.add_subplot(2, 3, 6)
        ax6.set_aspect('equal'); ax6.grid(True, alpha=0.3)
        ax6.set_title(f"Support Polygon  (phase={phase[min_idx]:.3f})")
        ax6.set_xlabel("X (mm)"); ax6.set_ylabel("Y (mm)")
        for i, leg in enumerate(legs):
            foot = sim['foot_body'][min_idx, :2, i]
            color = 'green' if sim['in_stance'][min_idx, i] else 'red'
            sz = 10 if sim['in_stance'][min_idx, i] else 7
            ax6.plot(*foot, 'o', color=color, markersize=sz)
            ax6.annotate(leg['name'], foot, fontsize=8,
                         textcoords='offset points', xytext=(5, 5))
        hull = stab['support_poly'][min_idx]
        if hull is not None:
            closed = np.vstack([hull, hull[0]])
            ax6.fill(hull[:, 0], hull[:, 1], alpha=0.15, color='green')
            ax6.plot(closed[:, 0], closed[:, 1], 'g-', linewidth=2)
        ax6.plot(0, 0, 'kx', markersize=12, markeredgewidth=2)

        self._redraw("Validation")


# ──────────────────────────────────────────────────────────────────────────────
# ENTRY POINT
# ──────────────────────────────────────────────────────────────────────────────

if __name__ == "__main__":
    app = App()
    app.mainloop()
