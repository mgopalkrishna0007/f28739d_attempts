"""
slstyle.py - plot style of the Simulink scope figures in the report
(white background, grey grid, phase colours of the SLX scopes) and loaders
for the binary outputs of sapf_sim / reference_switched.py.
"""
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

# colours of the three phases in the report's Simulink figures (Fig. 6.6)
PH = ['#FFFF11', '#D95319', '#EDB120']
PH_NAMES = ['a', 'b', 'c']
BLUE = '#0072BD'


def apply():
    matplotlib.rcParams.update({
        'figure.facecolor': 'white', 'axes.facecolor': 'white', 'savefig.facecolor': 'white',
        'axes.edgecolor': 'black', 'axes.linewidth': 0.7, 'axes.grid': True,
        'grid.color': '#8c8c8c', 'grid.linewidth': 0.45, 'grid.linestyle': '-',
        'axes.titlesize': 9, 'font.size': 8, 'font.family': 'DejaVu Sans',
        'lines.linewidth': 1.3, 'xtick.direction': 'in', 'ytick.direction': 'in',
        'xtick.top': False, 'ytick.right': False, 'legend.fontsize': 7,
        'legend.framealpha': 1.0, 'legend.edgecolor': '0.6', 'axes.xmargin': 0,
    })


def load(prefix, kind='10k'):
    """columns of <prefix>_<kind>.f32 as a dict of float64 arrays"""
    names = open(f'{prefix}_{kind}.txt').read().split()
    a = np.fromfile(f'{prefix}_{kind}.f32', dtype=np.float32)
    a = a.reshape(-1, len(names)).astype(float)
    return {n: a[:, i] for i, n in enumerate(names)}


def window(d, t0, t1):
    s = (d['t'] >= t0 - 1e-9) & (d['t'] < t1 - 1e-9)
    return {k: v[s] for k, v in d.items()}


def three(ax, t, d, base, title, ylabel=None, lw=1.3):
    for i, ph in enumerate(PH_NAMES):
        ax.plot(t, d[f'{base}_{ph}'], color=PH[i], lw=lw, label=f'phase {ph}')
    ax.set_title(title)
    if ylabel:
        ax.set_ylabel(ylabel)


def tag(fig, text):
    fig.text(0.005, 0.995, text, ha='left', va='top', fontsize=6.5, color='0.45')


def save(fig, fn, dpi=200):
    fig.savefig(fn, dpi=dpi)
    plt.close(fig)
    print('  wrote', fn)
