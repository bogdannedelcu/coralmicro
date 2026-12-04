# SentAI patches for the `filex` submodule

Applied onto `third_party/eclipse-threadx/filex` (pinned at bb6e295) at CMake configure time by
[`scripts/apply_sdk_patches.sh`](../../scripts/apply_sdk_patches.sh), idempotently, like the SDK and
MicroPython patches.  `git status` therefore shows the submodule as modified.

## Patch index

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
