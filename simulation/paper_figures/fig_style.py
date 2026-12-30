"""Figure style of the journal version (v2 figures). One palette with fixed meanings, one type family, no chart junk."""
import os, json, math, csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch, Rectangle, Circle, Polygon, Wedge, FancyArrowPatch, PathPatch, Ellipse
from matplotlib.path import Path
from matplotlib.lines import Line2D

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OUT = os.path.join(HERE, 'figures')
os.makedirs(OUT, exist_ok=True)
_names = {f.name for f in font_manager.fontManager.ttflist}
FONT = 'TeX Gyre Heros' if 'TeX Gyre Heros' in _names else ('Liberation Sans' if 'Liberation Sans' in _names else 'DejaVu Sans')
plt.rcParams.update({
    'font.family': FONT, 'font.size': 7.5, 'axes.labelsize': 8, 'axes.titlesize': 8, 'xtick.labelsize': 7, 'ytick.labelsize': 7,
    'legend.fontsize': 7, 'legend.frameon': False, 'axes.linewidth': 0.6, 'xtick.major.width': 0.6, 'ytick.major.width': 0.6,
    'xtick.major.size': 3, 'ytick.major.size': 3, 'xtick.minor.size': 1.8, 'ytick.minor.size': 1.8, 'xtick.minor.width': 0.4, 'ytick.minor.width': 0.4,
    'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': False, 'lines.linewidth': 1.2, 'lines.solid_capstyle': 'round',
    'savefig.dpi': 600, 'figure.dpi': 150, 'axes.labelpad': 3, 'axes.titlepad': 5,
    'mathtext.fontset': 'custom', 'mathtext.rm': FONT, 'mathtext.it': FONT + ':italic', 'mathtext.bf': FONT + ':bold', 'pdf.fonttype': 42,
})
# palette with fixed meanings
INK = '#1c2331'      # text, axes, leader
MUTE = '#6b7380'     # secondary text
GREY = '#9aa0a6'     # reference variant (fixed gap, no fallback data in grey scale)
LIGHT = '#e4e7ec'    # guides
ADAPT = '#2a9d8f'    # adaptive time gap
PRED = '#e3a13b'     # prediction only
FULL = '#1f4e79'     # full stack (adaptive gap + prediction), fallback present
RISK = '#c8553d'     # collisions, no fallback, contact
LEARN = '#7b4ea3'    # learned policy
SS = '#3a7d44'       # string-stable law
V2V = '#d9822b'      # V2V data path
SENS = '#2a9d8f'     # range sensor path
W = 7.2              # full figure width in inches (MDPI page width between the margins: 18.46 cm)
LINKS = ['baseline', 'moderate', 'degraded', 'severe', 'high-delay']
LTICK = ['L1', 'L2', 'L3', 'L4', 'L5']
AGE = [101, 110, 125, 150, 250]          # nominal mean information age of L1-L5 (ms)


def save(fig, name, pad=0.03):
    p = os.path.join(OUT, name + '.png')
    fig.savefig(p, dpi=620, bbox_inches='tight', pad_inches=pad, facecolor='white')     # >= 600 dpi at the printed width of 7.2 in
    plt.close(fig)
    print('wrote', os.path.basename(p))
    return p


def tag(ax, letter, x=-0.02, y=1.03, **kw):
    ax.text(x, y, f'({letter})', transform=ax.transAxes, fontsize=9, fontweight='bold', va='bottom', ha='right', color=INK, **kw)


def guide(ax, ys=None, xs=None, **kw):
    for y in (ys or []):
        ax.axhline(y, color=LIGHT, lw=0.6, zorder=0, **kw)
    for x in (xs or []):
        ax.axvline(x, color=LIGHT, lw=0.6, zorder=0, **kw)


def rd(f):
    return list(csv.DictReader(open(os.path.join(ROOT, f))))


def col(rows, k, cast=float):
    return np.array([cast(r[k]) for r in rows])


def car_top(ax, x, y, L=4.6, Wd=2.1, body='#c9b88f', edge='#5b513a', z=5, heading=0.0):
    """Top view of a utility vehicle heading to +x (stylised, to scale in metres)."""
    import matplotlib.transforms as mt
    tr = mt.Affine2D().rotate_deg_around(x, y, heading) + ax.transData
    def add(p):
        p.set_transform(tr); ax.add_patch(p); return p
    for sx in (-1, 1):
        for fx in (-0.30, 0.30):
            add(FancyBboxPatch((x + fx * L - 0.42, y + sx * (Wd / 2 - 0.05) - 0.16), 0.84, 0.32, boxstyle='round,pad=0,rounding_size=0.1', fc='#23262b', ec='none', zorder=z))
    add(FancyBboxPatch((x - L / 2, y - Wd / 2 + 0.12), L, Wd - 0.24, boxstyle='round,pad=0,rounding_size=0.32', fc=body, ec=edge, lw=0.6, zorder=z + 1))
    add(Polygon([[x + 0.10 * L, y - Wd * 0.36], [x + 0.24 * L, y - Wd * 0.30], [x + 0.24 * L, y + Wd * 0.30], [x + 0.10 * L, y + Wd * 0.36]], closed=True, fc='#3d4a57', ec=edge, lw=0.4, zorder=z + 2))
    add(FancyBboxPatch((x - 0.36 * L, y - Wd * 0.34), 0.44 * L, Wd * 0.68, boxstyle='round,pad=0,rounding_size=0.18', fc='#b7a67c', ec=edge, lw=0.4, zorder=z + 2))
    add(Polygon([[x - 0.40 * L, y - Wd * 0.30], [x - 0.36 * L, y - Wd * 0.34], [x - 0.36 * L, y + Wd * 0.34], [x - 0.40 * L, y + Wd * 0.30]], closed=True, fc='#3d4a57', ec=edge, lw=0.4, zorder=z + 2))
    for sy in (-1, 1):
        add(Rectangle((x + L / 2 - 0.16, y + sy * Wd * 0.26 - 0.13), 0.12, 0.26, fc='#f4e7a1', ec='none', zorder=z + 3))
    ln = Line2D([x + 0.27 * L, x + 0.46 * L], [y, y], color=edge, lw=0.4, zorder=z + 3)
    ln.set_transform(tr); ax.add_line(ln)


# closed-form expressions of Section 4 (same as fig_common.py)
def gamma_baseline(w, h, tau, kp=0.4, kd=0.7):
    s = 1j * w
    return (s * s + kd * s + kp) / (tau * s ** 3 + s * s + (kp * h + kd) * s + kp)


def hmin_ss_a(tau, kp=0.4, kd=1.5, n=12000):
    w = np.logspace(-3, 2, n)
    s = 1j * w
    K = kp + kd * s
    P = s * s * (tau * s + 1.0)
    R = np.abs(K + s * s) ** 2 / np.abs(K + P) ** 2
    return math.sqrt(max(np.max((R - 1.0) / w ** 2), 0.0))


def law_gap(age_mean, age_peak):
    h = np.clip(0.5 + 7.0 * (age_mean - 0.10), 0.5, 1.2)
    return np.where(age_peak > 0.25, 1.2, h)


def ccp_gap(age_mean, age_peak, age_std, arr_gap):
    pol = json.load(open(os.path.join(ROOT, 'ccp_policy.json')))
    th = np.array(pol['theta'])
    wts = np.log1p(np.exp(th[1:5]))
    f = np.stack([age_mean, age_peak, age_std, arr_gap], -1)
    fn = np.clip((f - np.array(pol['norm_mu'])) / np.array(pol['norm_sd']), -4, 4)
    return pol['h0'] + pol['span'] / (1.0 + np.exp(-(th[0] + fn @ wts)))


# ---------------------------------------------------------------- drawing helpers for the schematic figures
import matplotlib.patheffects as pe
HALO = [pe.Stroke(linewidth=3.2, foreground='white'), pe.Normal()]


def block(ax, x0, y0, w, h, title, lines=(), ec=INK, fc='white', lw=0.8, ts=7.0, ls=6.1, tcol=None, r=0.0, z=5, pitch=None, va_shift=0.0):
    """White block with a bold title and centred text lines. Returns the centre."""
    if r > 0:
        ax.add_patch(FancyBboxPatch((x0 + r, y0 + r), w - 2 * r, h - 2 * r, boxstyle=f'round,pad={r}', fc=fc, ec=ec, lw=lw, zorder=z))
    else:
        ax.add_patch(Rectangle((x0, y0), w, h, fc=fc, ec=ec, lw=lw, zorder=z))
    n = len(lines)
    pitch = pitch or (h / (n + 2.0) if n else 0)
    cy = y0 + h / 2 + va_shift
    ytop = cy + pitch * n / 2.0
    ax.text(x0 + w / 2, ytop, title, ha='center', va='center', fontsize=ts, fontweight='bold', color=tcol or INK, zorder=z + 1)
    for k, s in enumerate(lines):
        ax.text(x0 + w / 2, ytop - pitch * (k + 1), s, ha='center', va='center', fontsize=ls, color=MUTE if tcol is None else MUTE, zorder=z + 1)
    return x0 + w / 2, y0 + h / 2


def wire(ax, pts, color=INK, lw=0.9, head=True, ls='-', z=3, halo=False, ms=6.5):
    """Polyline through pts with an arrow head at the end."""
    xs = [p[0] for p in pts]; ys = [p[1] for p in pts]
    ln, = ax.plot(xs[:-1] + [xs[-1]] if not head else xs, ys, color=color, lw=lw, ls=ls, zorder=z, solid_capstyle='butt', solid_joinstyle='miter')
    if halo:
        ln.set_path_effects(HALO)
    if head:
        ax.annotate('', xy=pts[-1], xytext=pts[-2], arrowprops=dict(arrowstyle='-|>', lw=0, color=color, shrinkA=0, shrinkB=0, mutation_scale=ms), zorder=z + 1)
    return ln


def dot(ax, x, y, color=INK, r=0.45, z=6):
    ax.add_patch(Circle((x, y), r, fc=color, ec='none', zorder=z))


def endlabel(ax, x, y, s, color, dx=0.0, dy=0.0, **kw):
    kw.setdefault('fontsize', 6.6); kw.setdefault('va', 'center'); kw.setdefault('ha', 'left')
    ax.text(x + dx, y + dy, s, color=color, **kw)
