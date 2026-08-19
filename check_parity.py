"""Check that the firmware and both Python tools describe the SAME robot.

Three files independently hardcode the leg geometry and gait numbers:

    firmware/hexapod_gait_controller/hexapod_gait_controller.ino    the Teensy firmware (the real robot)
    simulation/hexapod_simulation.py  the kinematics workbench
    simulation/hexapod_mujoco.py    the MuJoCo physics model

They are supposed to agree. Historically they did not -- the tools modelled a
different tibia length, a different foot radius, a different swing direction,
and different front-leg timing than the robot actually used, while every doc
claimed they were in sync. That is how a simulation quietly stops describing
your hardware.

This script re-reads all three and fails if any shared number has drifted.
PlatformIO runs it before every build (see platformio.ini), so the build stops
rather than silently flashing firmware that the simulations no longer describe.

Run it by hand any time:

    python3 check_parity.py

Values are pulled with regexes rather than by importing the Python tools,
because those need numpy/matplotlib/scipy/mujoco installed and this check must
work anywhere the firmware can be built.
"""

import re
import sys
from pathlib import Path

try:
    PROJECT_DIR = Path(__file__).resolve().parent
except NameError:
    # PlatformIO execs pre-build scripts without defining __file__. The real
    # project directory is taken from the SCons env at the bottom of this file;
    # this fallback only has to be valid enough to get that far.
    PROJECT_DIR = Path.cwd()

FIRMWARE = PROJECT_DIR / "firmware/hexapod_gait_controller/hexapod_gait_controller.ino"
WORKBENCH = PROJECT_DIR / "simulation/hexapod_simulation.py"
PHYSICS = PROJECT_DIR / "simulation/hexapod_mujoco.py"

# Leg order used for every per-leg comparison.
LEGS = ["LF", "LM", "LR", "RF", "RM", "RR"]

# How close two values must be to count as equal. Generous enough to tolerate
# 2.2 vs 2200ms unit conversion rounding, tight enough to catch a real typo.
TOL = 1e-6
FIRMWARE_WORKBENCH_ONLY = {
    "DEFAULT_TIBIA_TRIM",
    "INVERT_FEMUR",
    "INVERT_TIBIA",
}


class Missing:
    """A constant the regex could not locate.

    Treated as a failure, not a skip: if a name moved or was renamed, the
    check has stopped watching that number and would report a false pass.
    """

    def __init__(self, what):
        self.what = what

    def __repr__(self):
        return "NOT FOUND"


def _read(path):
    if not path.exists():
        return None
    return path.read_text(encoding="utf-8", errors="replace")


def _grab(text, pattern, cast=float):
    """Return the first capture group of `pattern`, cast, or a Missing marker."""
    if text is None:
        return Missing("file absent")
    # MULTILINE so a leading ^ anchors to a line start, which is what pins
    # "REST_Z = ..." to a real top-level assignment instead of matching the
    # same name inside a dict, comment, or docstring further down.
    m = re.search(pattern, text, re.MULTILINE)
    if not m:
        return Missing("pattern")
    try:
        return cast(m.group(1))
    except (TypeError, ValueError):
        return Missing("uncastable")


# Leading '+' is allowed: Z_LIFT_SIGN is written as "+1.0" in all three files so
# the intent is explicit at the call site. float() parses "+1.0" fine; the regex
# just has to stop discarding the sign character.
NUM = r"([-+]?\d+(?:\.\d+)?)"


GAITS = ("WAVE", "TRIPOD")


def _block(text, pattern):
    """Return the body of a named block, or None."""
    if text is None:
        return None
    m = re.search(pattern, text, re.DOTALL)
    return m.group(1) if m else None


def _c_phase_table(text, gait):
    """Parse `const float WAVE_PHASE[6] = { a, b, c, d, e, f };` in leg order."""
    body = _block(text, rf"const\s+float\s+{gait}_PHASE\[6\]\s*=\s*\{{([^}}]*)\}}")
    out = {}
    nums = re.findall(NUM, body) if body else []
    for i, leg in enumerate(LEGS):
        out[f"phase_{gait}_{leg}"] = (
            float(nums[i]) if len(nums) == len(LEGS) else Missing(f"{gait}_PHASE")
        )
    return out


def _py_phase_table(text, gait):
    """Parse a `WAVE_PHASE = [("LF", -30.0, 0.33), ...]` list in either tool."""
    body = _block(text, rf"{gait}_PHASE\s*=\s*\[(.*?)\n\s*\]")
    out = {}
    for leg in LEGS:
        m = re.search(rf'\(\s*"{leg}"\s*,\s*{NUM}\s*,\s*{NUM}\s*\)', body or "")
        out[f"phase_{gait}_{leg}"] = float(m.group(2)) if m else Missing(f"{gait}_PHASE")
    return out


def firmware_values(text):
    """Pull the shared constants out of the Teensy sketch."""
    v = {
        "L_COXA":      _grab(text, rf"const\s+float\s+L_COXA\s*=\s*{NUM}"),
        "L_FEMUR":     _grab(text, rf"const\s+float\s+L_FEMUR\s*=\s*{NUM}"),
        "L_TIBIA":     _grab(text, rf"const\s+float\s+L_TIBIA\s*=\s*{NUM}"),
        "BODY_RADIUS": _grab(text, rf"const\s+float\s+BODY_RADIUS\s*=\s*{NUM}"),
        # The servo-centre calibration radius. Deliberately NOT the gait's foot
        # radius -- if these two were ever collapsed back into one number, a
        # gait change would silently move the neutrals with it and the legs
        # would stop actually moving. See REST_Y_MAG in the firmware.
        "CALIB_R":     _grab(text, rf"const\s+float\s+REST_Y_MAG\s*=\s*{NUM}"),
        "REST_Z":      _grab(text, rf"float\s+REST_Z\s*=\s*{NUM}"),
        "STEP_LENGTH": _grab(text, rf"const\s+float\s+STEP_LENGTH\s*=\s*{NUM}"),
        "FRONT_STEP_HEIGHT_MULT": _grab(
            text, rf"const\s+float\s+FRONT_STEP_HEIGHT_MULT\s*=\s*{NUM}"
        ),
        "Z_LIFT_SIGN": _grab(text, rf"const\s+float\s+Z_LIFT_SIGN\s*=\s*{NUM}"),
        "DEFAULT_TIBIA_TRIM": _grab(
            text, rf"const\s+float\s+DEFAULT_TIBIA_TRIM\s*=\s*{NUM}"
        ),
        "INVERT_FEMUR": _grab(
            text, r"leg\.invertFemur\s*=\s*(true|false)",
            cast=lambda s: float(s == "true"),
        ),
        "INVERT_TIBIA": _grab(
            text, r"leg\.invertTibia\s*=\s*(true|false)",
            cast=lambda s: float(s == "true"),
        ),
        # Which gait the robot boots into. If the firmware walks wave while the
        # tools model tripod, every torque and stability number is about a
        # different machine -- exactly the drift this script exists to catch.
        "ACTIVE_GAIT": _grab(
            text, r"GaitType\s+gaitType\s*=\s*GAIT_(WAVE|TRIPOD)\s*;",
            cast=lambda s: float(GAITS.index(s)),
        ),
    }

    for g in GAITS:
        v[f"{g}_STANCE_FRAC"] = _grab(text, rf"const\s+float\s+{g}_STANCE_FRAC\s*=\s*{NUM}")
        v[f"{g}_STEP_HEIGHT"] = _grab(text, rf"const\s+float\s+{g}_STEP_HEIGHT\s*=\s*{NUM}")
        v[f"{g}_REST_R"]      = _grab(text, rf"const\s+float\s+{g}_REST_R\s*=\s*{NUM}")
        # Firmware stores gait period in milliseconds; the tools use seconds.
        ms = _grab(text, rf"const\s+unsigned\s+long\s+{g}_PERIOD_MS\s*=\s*{NUM}")
        v[f"{g}_GAIT_PERIOD"] = ms / 1000.0 if not isinstance(ms, Missing) else ms
        v.update(_c_phase_table(text, g))

    # initLeg(legs[0], true, CH_LF, FRONT, 0.05, -30.0);  -- mount angles only.
    # Phase offsets now come from the gait tables above; initLeg's phase
    # argument is overwritten by applyGait() before the first step.
    for leg in LEGS:
        m = re.search(
            rf"initLeg\([^)]*CH_{leg}\s*,\s*\w+\s*,\s*{NUM}\s*,\s*{NUM}\s*\)",
            text,
        )
        v[f"mount_{leg}"] = float(m.group(2)) if m else Missing("initLeg")
    return v


def _py_gait_values(text):
    """Gait tables and the active-gait selector, identical in both tools."""
    v = {
        "ACTIVE_GAIT": _grab(
            text, r'^GAIT\s*=\s*"(wave|tripod)"',
            cast=lambda s: float(GAITS.index(s.upper())),
        ),
    }
    for g in GAITS:
        v[f"{g}_STANCE_FRAC"] = _grab(text, rf"^{g}_STANCE_FRAC\s*=\s*{NUM}")
        v[f"{g}_STEP_HEIGHT"] = _grab(text, rf"^{g}_STEP_HEIGHT\s*=\s*{NUM}")
        v[f"{g}_REST_R"]      = _grab(text, rf"^{g}_REST_R\s*=\s*{NUM}")
        v[f"{g}_GAIT_PERIOD"] = _grab(text, rf"^{g}_GAIT_PERIOD\s*=\s*{NUM}")
        v.update(_py_phase_table(text, g))
    return v


def workbench_values(text):
    """Pull the shared constants out of the kinematics workbench."""
    # The remaining shared numbers live in the FIRMWARE dict near the top.
    # Scope the search to that block: this file's module docstring also contains
    # the text "REST_Z=-75, STEP_LENGTH=65", and an unscoped search matches the
    # PROSE first. That would leave this checker validating a comment while the
    # real value drifted underneath it.
    block = re.search(r"FIRMWARE\s*=\s*dict\((.*?)\n\)", text, re.DOTALL)
    fw = block.group(1) if block else None

    v = {
        # Geometry lives in the GUI spinbox defaults.
        "L_COXA":      _grab(text, rf"self\.v_Lc\s*=\s*tk\.DoubleVar\(value={NUM}\)"),
        "L_FEMUR":     _grab(text, rf"self\.v_Lf\s*=\s*tk\.DoubleVar\(value={NUM}\)"),
        "L_TIBIA":     _grab(text, rf"self\.v_Lt\s*=\s*tk\.DoubleVar\(value={NUM}\)"),
        "CALIB_R":     _grab(text, rf"^CALIB_R\s*=\s*{NUM}"),
        "BODY_RADIUS": _grab(text, rf"^BODY_RADIUS\s*=\s*{NUM}"),
        "Z_LIFT_SIGN": _grab(text, rf"^Z_LIFT_SIGN\s*=\s*{NUM}"),
        "REST_Z":      _grab(fw, rf"REST_Z\s*=\s*{NUM}"),
        "STEP_LENGTH": _grab(fw, rf"STEP_LENGTH\s*=\s*{NUM}"),
        "FRONT_STEP_HEIGHT_MULT": _grab(text, rf"^FRONT_STEP_HEIGHT_MULT\s*=\s*{NUM}"),
        "DEFAULT_TIBIA_TRIM": _grab(text, rf"^DEFAULT_TIBIA_TRIM\s*=\s*{NUM}"),
        "INVERT_FEMUR": _grab(
            text, r"^INVERT_FEMUR\s*=\s*(True|False)",
            cast=lambda s: float(s == "True"),
        ),
        "INVERT_TIBIA": _grab(
            text, r"^INVERT_TIBIA\s*=\s*(True|False)",
            cast=lambda s: float(s == "True"),
        ),
    }
    v.update(_py_gait_values(text))
    v.update(_mount_angles(text))
    return v


def physics_values(text):
    """Pull the shared constants out of the MuJoCo model."""
    v = {
        "L_COXA":      _grab(text, rf"^Lc\s*=\s*{NUM}"),
        "L_FEMUR":     _grab(text, rf"^Lf\s*=\s*{NUM}"),
        "L_TIBIA":     _grab(text, rf"^Lt\s*=\s*{NUM}"),
        "BODY_RADIUS": _grab(text, rf"^BODY_RADIUS\s*=\s*{NUM}"),
        "CALIB_R":     _grab(text, rf"^CALIB_R\s*=\s*{NUM}"),
        "REST_Z":      _grab(text, rf"^REST_Z\s*=\s*{NUM}"),
        "STEP_LENGTH": _grab(text, rf"^STEP_LENGTH\s*=\s*{NUM}"),
        "FRONT_STEP_HEIGHT_MULT": _grab(text, rf"^FRONT_STEP_HEIGHT_MULT\s*=\s*{NUM}"),
        "Z_LIFT_SIGN": _grab(text, rf"^Z_LIFT_SIGN\s*=\s*{NUM}"),
    }
    v.update(_py_gait_values(text))
    v.update(_mount_angles(text))
    return v


def _mount_angles(text):
    """Mount angles, read from the tripod table (present in both tools)."""
    body = _block(text, r"TRIPOD_PHASE\s*=\s*\[(.*?)\n\s*\]")
    out = {}
    for leg in LEGS:
        m = re.search(rf'\(\s*"{leg}"\s*,\s*{NUM}\s*,\s*{NUM}\s*\)', body or "")
        out[f"mount_{leg}"] = float(m.group(1)) if m else Missing("TRIPOD_PHASE")
    return out


def _fmt(val):
    if isinstance(val, Missing):
        return "NOT FOUND"
    return f"{val:g}"


def check():
    """Compare all three files. Returns (ok, list_of_report_lines)."""
    sources = [
        ("firmware", FIRMWARE, firmware_values),
        ("workbench", WORKBENCH, workbench_values),
        ("physics", PHYSICS, physics_values),
    ]

    values = {}
    lines = []
    for name, path, extractor in sources:
        text = _read(path)
        if text is None:
            lines.append(f"MISSING FILE: {path.name}")
            return False, lines
        values[name] = extractor(text)

    # Every key the firmware knows about is the reference set.
    keys = list(values["firmware"].keys())
    problems = []

    for key in keys:
        row = {name: values[name].get(key, Missing("key")) for name, _, _ in sources}
        compared_sources = ("firmware", "workbench") if key in FIRMWARE_WORKBENCH_ONLY \
                           else ("firmware", "workbench", "physics")
        missing = [n for n in compared_sources if isinstance(row[n], Missing)]
        if missing:
            problems.append((key, row, f"could not be read from: {', '.join(missing)}"))
            continue
        ref = row["firmware"]
        if any(abs(row[n] - ref) > TOL for n in compared_sources):
            problems.append((key, row, "values disagree"))

    if not problems:
        three_way = len(keys) - len(FIRMWARE_WORKBENCH_ONLY)
        lines.append(
            f"check_parity: OK -- {three_way} trajectory/geometry values match "
            f"across all three models (both gaits); {len(FIRMWARE_WORKBENCH_ONLY)} "
            "physical servo-mapping values match firmware and workbench."
        )
        return True, lines

    lines.append("")
    lines.append("=" * 72)
    lines.append("PARITY CHECK FAILED -- the robot and the simulations disagree.")
    lines.append("=" * 72)
    lines.append(f"{'value':<14}{'firmware':>14}{'workbench':>14}{'physics':>14}")
    lines.append("-" * 72)
    for key, row, why in problems:
        lines.append(
            f"{key:<14}{_fmt(row['firmware']):>14}"
            f"{_fmt(row['workbench']):>14}{_fmt(row['physics']):>14}   <- {why}"
        )
    lines.append("-" * 72)
    lines.append("Fix: make the three files agree, then build again.")
    lines.append("The firmware column is the robot -- treat it as the reference")
    lines.append("unless you have a hardware measurement that says otherwise.")
    lines.append("")
    return False, lines


def main():
    ok, lines = check()
    for line in lines:
        print(line)
    return 0 if ok else 1


# PlatformIO imports this file as a pre-build script with an `env` injected.
# Running standalone, that name does not exist -- hence the try/except.
try:
    Import("env")  # noqa: F821 -- injected by PlatformIO's SCons environment
except NameError:
    if __name__ == "__main__":
        sys.exit(main())
else:
    PROJECT_DIR = Path(env.subst("$PROJECT_DIR"))  # noqa: F821
    FIRMWARE = PROJECT_DIR / "firmware/hexapod_gait_controller/hexapod_gait_controller.ino"
    WORKBENCH = PROJECT_DIR / "simulation/hexapod_simulation.py"
    PHYSICS = PROJECT_DIR / "simulation/hexapod_mujoco.py"
    _ok, _lines = check()
    for _line in _lines:
        print(_line)
    if not _ok:
        raise SystemExit("check_parity: refusing to build with mismatched constants")
