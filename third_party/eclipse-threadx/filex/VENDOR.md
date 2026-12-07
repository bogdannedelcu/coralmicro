# Vendored: Eclipse ThreadX FileX (used part)

Upstream https://github.com/eclipse-threadx/filex commit bb6e295: the 224 files the board build reads
(libs/filex/CMakeLists.txt globs common/src/fx_*.c and fxe_*.c; headers in common/inc and
ports/cortex_m7/gnu/inc), LICENSE.txt (MIT) and README.md.  Until 2026-12-07 this was a submodule +
patches/filex/; our change is now a commit, marked `sentai`.

## Notes of the former patch

### `0001-fault-tolerant-enable-trust-clean-fsinfo.patch`

**Why (OP-S10-W27-T4, 2026-12-03, EXP-s279):** `_fx_fault_tolerant_enable()` re-reads the whole first
FAT at every mount to recompute the free-cluster count, because FSINFO is only written at flush /
close.  On the 64 GB card that is 7.8 MB per mount (0.5–0.65 s with 128 KB reads, 1.17 s with the old
4 KB sector cache).  The count only feeds free-space reporting and the disk-full decision; file
integrity comes from the journal.

**What:** a global `_fx_user_trust_fsinfo` (default 0 = upstream behaviour) and one extra condition on
the recount block.  `libs/base/fx_user_fs.cc` sets it for the duration of the call when the FAT32
clean-shutdown bit (FAT[1] bit 27) says the volume was dismounted properly and `fx_media_open` accepted
the FSINFO sector.

**Measured:** fault-tolerant enable 2.3 ms on a clean volume, 642 ms after an abrupt reset (58eb,
build 1815).
