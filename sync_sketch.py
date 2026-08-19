"""Put exactly one sketch into src/ before a build.

The Arduino toolchain concatenates every .ino in src/ into a single translation
unit, so two sketches sitting there at once collide on setup()/loop(). This
script therefore CLEARS src/ of generated sketches and writes only the one the
current build target asks for.

Which sketch is chosen by `custom_sketch` in platformio.ini:

    custom_sketch = firmware        -> "firmware/hexapod_gait_controller/hexapod_gait_controller.ino", the real firmware
    custom_sketch = <section name>  -> that section's cpp block in firmware/diagnostics/diagnostics.md

Neither source is duplicated on disk. The firmware of record stays
"firmware/hexapod_gait_controller/hexapod_gait_controller.ino" and the diagnostics stay in firmware/diagnostics/diagnostics.md, exactly as
AGENTS.md describes; src/ is disposable build output. That is deliberate --
the audit's main structural complaint was several copies of the same code
drifting apart.

Replaces the older sync_firmware.py, which only knew how to copy the firmware.
"""

import re
import shutil
from pathlib import Path

Import("env")  # noqa: F821 -- injected by PlatformIO's SCons environment

PROJECT_DIR = Path(env.subst("$PROJECT_DIR"))  # noqa: F821
SRC_DIR = PROJECT_DIR / "src"
FIRMWARE_SRC = PROJECT_DIR / "firmware/hexapod_gait_controller/hexapod_gait_controller.ino"
TESTS_SRC = PROJECT_DIR / "firmware/diagnostics/diagnostics.md"

# The .ino extension is deliberate: Arduino's preprocessor auto-generates
# function prototypes, which several of these sketches rely on.
FIRMWARE_SKETCH = "hexapod_gait.ino"


def extract_section(markdown_path, section_title):
    """Return the first ```cpp block under '## <section_title>'."""
    text = markdown_path.read_text(encoding="utf-8", errors="replace")

    # Find the heading, then take everything up to the next '## ' heading so a
    # sketch can never bleed into the one after it.
    heading = re.search(
        rf"^##\s+{re.escape(section_title)}\s*$", text, re.MULTILINE)
    if not heading:
        titles = re.findall(r"^##\s+(.+)$", text, re.MULTILINE)
        raise SystemExit(
            f"sync_sketch: no section '{section_title}' in {markdown_path.name}.\n"
            f"  available: {', '.join(titles)}")

    after = text[heading.end():]
    nxt = re.search(r"^##\s+", after, re.MULTILINE)
    if nxt:
        after = after[:nxt.start()]

    block = re.search(r"```cpp\n(.*?)```", after, re.DOTALL)
    if not block:
        raise SystemExit(
            f"sync_sketch: section '{section_title}' has no ```cpp block")
    return block.group(1)


def clear_generated_sketches(keep):
    """Remove every .ino in src/ except `keep`, so only one sketch is compiled."""
    if not SRC_DIR.exists():
        return
    for path in SRC_DIR.glob("*.ino"):
        if path.name != keep:
            path.unlink()
            print(f"sync_sketch: removed stale {path.name}")


def write_if_changed(path, content):
    """Avoid rewriting identical content, which would bust the build cache."""
    data = content.encode("utf-8")
    if path.exists() and path.read_bytes() == data:
        return False
    path.write_bytes(data)
    return True


def main():
    choice = env.GetProjectOption("custom_sketch", "firmware")  # noqa: F821
    SRC_DIR.mkdir(parents=True, exist_ok=True)

    if choice == "firmware":
        if not FIRMWARE_SRC.exists():
            raise SystemExit(f"sync_sketch: missing {FIRMWARE_SRC}")
        clear_generated_sketches(keep=FIRMWARE_SKETCH)
        target = SRC_DIR / FIRMWARE_SKETCH
        # Straight byte copy so the firmware is never reformatted in transit.
        new = FIRMWARE_SRC.read_bytes()
        if not target.exists() or target.read_bytes() != new:
            shutil.copyfile(FIRMWARE_SRC, target)
            print(f"sync_sketch: regenerated src/{FIRMWARE_SKETCH}")
        return

    if not TESTS_SRC.exists():
        raise SystemExit(f"sync_sketch: missing {TESTS_SRC}")

    # Filename derived from the section title, so it is obvious in build output
    # which diagnostic is being compiled.
    slug = re.sub(r"[^a-z0-9]+", "_", choice.lower()).strip("_")
    name = f"diag_{slug}.ino"
    clear_generated_sketches(keep=name)
    if write_if_changed(SRC_DIR / name, extract_section(TESTS_SRC, choice)):
        print(f"sync_sketch: extracted '{choice}' -> src/{name}")
    print(f"sync_sketch: building DIAGNOSTIC '{choice}' (not the firmware)")


main()
