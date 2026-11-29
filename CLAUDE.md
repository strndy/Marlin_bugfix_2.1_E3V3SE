@AGENTS.E3V3SE.md

## Ender-3 V3 SE (C13, `STM32F103RET6_creality`): hard limits learned on the real printer

- **Firmware .bin must stay at or below 244,500 bytes.** Bigger builds flash fine but hang at
  power-on (blue screen, nothing on USB). Seen: 244,968 bytes boots, 245,152 does not; padding a
  good build with 0xFF to 245,664 still boots, so it is real data in that region that breaks.
  `buildroot/share/e3v3se/check_bin_size.py` fails the build and deletes an oversized .bin.
  When a change goes over: turn off an unused feature (e.g. host/OctoPrint features, debug
  G-codes) rather than raising the limit. Report the size margin with every build.
- **Flashing from a Mac:** SD card FAT32 with **4 KB clusters**
  (`sudo newfs_msdos -F 32 -c 8 -v PRINTER /dev/rdiskNs1`; Disk Utility's default 8 KB is
  skipped by the bootloader). Copy with `cp -X file.bin /Volumes/PRINTER/ && dot_clean -m /Volumes/PRINTER`
  so no `._*.bin` AppleDouble file lands next to it, use a new short file name each flash, and
  eject before pulling the card. A flashed file is renamed by the bootloader; an unrenamed .bin
  was never read.
- Recovery build: navaismo's official Krasnaya 4 release boots on this board.
