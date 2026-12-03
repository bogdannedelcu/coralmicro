#!/usr/bin/env python3
"""EXP-s279: read SNVS state (read-only)."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 's273_vga_fps_ladder'))
import run_ladder as R
S = 0x40C90000
REGS = {'HPCOMR': 0x04, 'HPSR': 0x14, 'LPCR': 0x38, 'LPSR': 0x4C, 'LPSRTCMR': 0x50, 'LPSRTCLR': 0x54, 'LPTAR': 0x58}
bd = R.Board(open(os.path.join(HERE, 'snvs_read.log'), 'a'))
print(bd.val('sentai.version()')[:70])
for n, o in REGS.items():
    print('%-9s 0x%08X' % (n, int(bd.val('sentai.sys.peek32(0x%X)' % (S + o)))))
bd.close()
