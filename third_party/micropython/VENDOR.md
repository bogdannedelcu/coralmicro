# Vendored: MicroPython v1.23.0 (part used for the embed package)

Upstream https://github.com/micropython/micropython commit a61c446c0 (v1.23.0): py/, extmod/, shared/,
tools/, ports/embed/ and LICENSE (MIT), the part the embed packaging (ports/embed/embed.mk) reads.  Until
2026-12-07 this was a submodule + patches/micropython/; our changes are now commits, marked `sentai`.

The board build does not compile this tree: it compiles examples/sentai_runtime/micropython_embed/
(tracked), regenerated from here by the /qstr-regen recipe.  `py/makeversionhdr.py` checks for a
local `.git` entry so vendored regeneration falls back cleanly to `mpconfig.h` ("v1.23.0" /
"<no hash>") instead of walking up into the parent coralmicro git repo.

Resolved (2026-12-07): the prior byte-for-byte drift in `qstrdefs.generated.h` was purely sort
order (commit `1d6e1180` had patched 29 QSTRs grouping all `QDEF0` before `QDEF1`, whereas
upstream `makeqstrdata.py` sorts strictly by string value; binary/runtime pools are identical).
Re-regenerated canonically so subsequent `/qstr-regen` runs produce a 0-byte diff.

## Notes of the former patches

### `sentai: py/makeversionhdr.py` (do not walk up to parent git repo)

`get_version_info_from_git()` and `get_hash_from_git()` return `None` when `repo_path/.git` does
not exist, preventing `git describe` / `git rev-parse` from embedding the parent `coralmicro`
commit hash in `micropython_embed/genhdr/mpversion.h`.

### `0001-objint-longlong-from-str-len-honour-len.patch`

`py/objint_longlong.c: mp_obj_new_int_from_str_len()` (used when
`MICROPY_LONGINT_IMPL == LONGLONG`, which SentAI selects) parsed the
literal with `strtoll(*str, ...)` and ignored `len`, assuming the string
is NUL-terminated.  The parser hands it `lex->vstr.buf`, which is **not**
terminated: `strtoll` kept reading the stale tail left in the vstr by a
longer previous token.  Any literal that overflows the 31-bit small int
(e.g. `0x40C04008`, `1086341128`) therefore failed with
`SyntaxError: invalid syntax for integer with base N` whenever an earlier
token on the same line (typically a format string) was longer than the
literal — found while bisecting REPL pastes in EXP-s248 (2026-10-31).

Fix: bounded digit loop honouring `len`, `_` separators accepted,
explicit `OverflowError` instead of silent wrap, and the caller's `neg`
flag applied (strtoll never saw the sign — `int("-1086341128")` returned
a positive value).

Upstream status: the two `TODO`s are still present in MicroPython master;
the unix/stm32 ports use the MPZ long-int implementation and never hit
this path.
