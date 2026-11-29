#
# check_bin_size.py: fail the build if the Ender-3 V3 SE (C13) firmware is too big to boot.
#
# The board's bootloader flashes bigger files, but the firmware then hangs at power-on (blue screen,
# nothing on USB). Found on 2026-11-29: builds of 244,968 bytes and smaller boot; 245,152 and bigger
# hang (a bigger file padded with 0xFF boots, so it is real data in the last part that breaks).
# The limit keeps a margin below the largest build seen to boot. An oversized .bin is deleted so
# it cannot be flashed by mistake.
#
Import("env")
from pathlib import Path

MAX_BIN_BYTES = 244500

def check_size(source, target, env):
    build = Path(env.subst("$BUILD_DIR"))
    bins = sorted(build.glob("firmware*.bin"), key=lambda p: p.stat().st_mtime)
    if not bins:
        print("check_bin_size: no firmware*.bin found, size NOT checked")
        env.Exit(1)
    fw = bins[-1]
    size = fw.stat().st_size
    if size > MAX_BIN_BYTES:
        fw.unlink()
        print(f"\n*** FIRMWARE TOO BIG: {fw.name} is {size} bytes, the limit is {MAX_BIN_BYTES}.")
        print("*** It would not boot on the E3V3SE C13 board (blue screen). The .bin was deleted.")
        print("*** Turn off an unused feature in Configuration(_adv).h (see CLAUDE.md).\n")
        env.Exit(1)
    print(f"check_bin_size: {fw.name} {size} bytes, limit {MAX_BIN_BYTES} ({MAX_BIN_BYTES - size} bytes left)")

env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", check_size)
