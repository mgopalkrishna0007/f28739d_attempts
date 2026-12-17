#!/usr/bin/env python3
"""
board_preview.py - plots a C-code run the way the CCS graphs on the board
show it: trend_vdc / trend_im / trend_thd (first 3 s, one point per 5 ms)
and log_* (the last two cycles at 10 kHz).

    python3 board_preview.py <c.csv> <title> <out.png>
"""
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

fn, title, out = sys.argv[1:4]
d = np.genfromtxt(fn, delimiter=',', names=True)
n = len(d['t'])
tr = slice(0, min(n, 30000), 50)            # trend: every 50th sample, 3 s
fig = plt.figure(figsize=(12, 9))
gs = fig.add_gridspec(3, 2)
ax = fig.add_subplot(gs[0, 0]); ax.plot(d['t'][tr], d['Vdc'][tr], 'C0'); ax.set_title('trend_vdc  [V]'); ax.grid(alpha=.3)
ax = fig.add_subplot(gs[1, 0]); ax.plot(d['t'][tr], d['Im'][tr], 'C1'); ax.set_title('trend_im  [A]'); ax.grid(alpha=.3)
ax = fig.add_subplot(gs[2, 0]); ax.semilogy(d['t'][tr], np.maximum(d['thd_ig_a'][tr], 0.1), 'C3')
ax.set_title('trend_thd  [%]  (THD of i_grid,a, h<=50)'); ax.set_xlabel('time after (re)start [s]'); ax.grid(alpha=.3, which='both')
s = slice(n - 400, n)
ms = np.arange(400) * 0.1
ax = fig.add_subplot(gs[0, 1]); ax.plot(ms, d['vpcc_a'][s], 'k'); ax.set_title('log_vpcc_a  [V]'); ax.grid(alpha=.3)
ax = fig.add_subplot(gs[1, 1]); ax.plot(ms, d['il_a'][s], 'C2', label='log_il_a (load)')
ax.plot(ms, d['ig_a'][s], 'C0', label='log_ig_a (grid)'); ax.plot(ms, d['istar_a'][s], 'C1--', label='log_istar_a (reference)')
ax.set_title('currents, phase a  [A]'); ax.legend(loc='upper right', fontsize=8); ax.grid(alpha=.3)
ax = fig.add_subplot(gs[2, 1]); ax.plot(ms, d['if_a'][s], 'C4'); ax.set_title('log_if_a  [A]  (PCC -> inverter)')
ax.set_xlabel('ms  (400 samples, 10 kHz)'); ax.grid(alpha=.3)
fig.suptitle(title)
fig.tight_layout()
fig.savefig(out, dpi=110)
print('wrote', out)
