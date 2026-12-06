Scratch outputs for three independent sentai_runtime patches (base: coralmicro
HEAD c72006b7, branch integration/from-180bbb5f).  Nothing here was built in,
written to, or flashed from the main tree; no board access.

Patches (git apply from the repository root; each applies on its own):
  A_memfast.patch            new examples/sentai_runtime/sentai_memfast.c + CMakeLists.txt entry
  B_quant_tail_fix.patch     sentai_runtime.cc, sentai_quant_uint8_to_int8
  C_fastmath_builtins.patch  new sentai_fastmath.h; flow_phase_corr.cc, sentai_geom.cc call sites

Re-run the checks:
  test_A/run.sh <path>/sentai_memfast.c        host test, 4 build configurations
  test_B/run.sh <path>/sentai_runtime.cc       host test (extracts the function from the source)
  test_C/make_bins.py <s280 dir> test_C/bins   replay inputs from the s280 datasets
  test_C/compare.sh                            replay_orig vs replay_new, byte compare
  test_C/test_fastmath_host.cc                 2^32 inputs, wrappers vs host libm (x86 only)
  armcc.sh <c|cxx> <src> <out.o> [-I...]       one-file ARM compile with the real flags
                                               (flags read from the main build's flags.make)
  link_test/relink.py <out.elf> [--replace name.obj=/abs/o] [--add /abs/o]
                                               re-run of the real link line, outputs in scratch.
                                               Replacement objects must keep their CMake file
                                               name (the linker script routes by file name).

arm_obj/       ARM objects and disassembly (*_orig = unmodified source, *_new = patched)
link_test/     base.elf (unmodified relink), onlyA.elf, onlyC.elf, patched.elf (A+B+C) + maps
               NOT flashed, NOT run.

Mechanical part of patch C, if the call sites have moved since:
  sed -i -E 's/\b(sqrtf|fabsf|floorf|roundf)\(/sentai_\1(/g' sentai_geom.cc flow_phase_corr.cc
  then add the #include of sentai_fastmath.h after the existing includes.

Not measured anywhere here: execution time on the board.
