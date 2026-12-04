# liba52

The AC-3 (ATSC A/52) decoder from a52dec 0.7.4, by Aaron Holtzman and Michel
Lespinasse. GPL-2.0-or-later; see `COPYING`.

- Source: `a52dec_0.7.4.orig.tar.gz` from Debian's pool
  (`deb.debian.org/debian/pool/main/a/a52dec/`), SHA-256
  `a21d724ab3b3933330194353687df82c475b5dfb997513eef4c25de6c865ec33`.
- Taken: `liba52/*.c`, `liba52/*.h` into `src/`, and `include/a52.h`,
  `attributes.h`, `mm_accel.h` into `include/`. None of them is changed.
- Added: `src/config.h`, in place of the one autoconf generates.

Used only by the ESP-NOW link test (`CONFIG_LINK_TEST`, `main/linktest/`),
which decodes each frame to measure the load and discards the output.
