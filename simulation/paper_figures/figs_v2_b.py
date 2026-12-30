"""Journal figures (v2), part B: time-gap policies, ablation, blackout stress, fallback switching.
Every point comes from a project result file. Run:  python3 paper_figures/figs_v2_b.py [gap ablation stress switching]"""
import sys
from fig_style import *
import ledger_env as L

TOPKW = dict(fontsize=6.3, color=MUTE)


def linkaxis(ax, y=1.0, pad=2):
    """Mark the five link conditions above the axis (x axis = nominal mean age in ms)."""
    for x, nm, ha_, dx in zip(AGE, LTICK, ('right', 'left', 'center', 'center', 'center'), (1.5, -1.5, 0, 0, 0)):
        ax.text(x + dx, y + 0.012, nm, transform=ax.get_xaxis_transform(), ha=ha_, va='bottom', fontsize=6.0, color=MUTE)
        ax.plot([x, x], [y - 0.015, y], transform=ax.get_xaxis_transform(), color=MUTE, lw=0.5, clip_on=False)


# ====================================================================== Figure 4: time-gap policies
def fig_gap():
    rows = rd('montecarlo_strategies_summary_ccp_v1.csv')
    g = {(r['strategy'], r['case']): r for r in rows}
    fig = plt.figure(figsize=(W, 2.75))
    gs = fig.add_gridspec(1, 3, wspace=0.42, width_ratios=[1.12, 1.0, 1.0], left=0.066, right=0.988, top=0.875, bottom=0.155)
    # (a) time gap against the mean age
    a = fig.add_subplot(gs[0]); am = np.linspace(0.05, 0.31, 400)
    guide(a, ys=[0.5])
    a.plot(am * 1e3, np.clip(0.5 + 7.0 * (am - 0.10), 0.5, 1.2), color=ADAPT, lw=1.5, zorder=3)
    for rate, al in ((10, 1.0), (50, 0.5)):
        T = 1.0 / rate; th = np.linspace(0.0, 0.31 - T / 2, 300); m_ = th + T / 2
        a.plot(m_ * 1e3, ccp_gap(m_, th + T, np.full_like(th, T / math.sqrt(12)), np.full_like(th, T)), color=LEARN, lw=1.5, alpha=al, zorder=3)
    for strat, c, mk in (('baseline', ADAPT, 'o'), ('ccp', LEARN, 'o')):
        a.plot(AGE, [float(g[(strat, cse)]['h_own_mean']) for cse in LINKS], mk, ms=4.2, mfc='white', mec=c, mew=1.1, zorder=5, ls='')
    a.set_xlim(45, 310); a.set_ylim(0.42, 1.30); a.set_yticks([0.5, 0.75, 1.0, 1.25])
    a.set_xlabel('mean information age $\\bar a$ (ms)'); a.set_ylabel('time gap $h$ (s)')
    a.text(212, 1.13, 'AoI law', fontsize=6.4, color='#1b7d72', ha='left', va='center')
    a.text(305, 0.70, 'learned policy,\n10 Hz link', fontsize=6.4, color=LEARN, ha='right', va='bottom', linespacing=1.05)
    a.text(305, 0.54, '50 Hz link', fontsize=6.4, color=LEARN, alpha=0.75, ha='right', va='top')
    a.plot([58], [1.22], 'o', ms=4.2, mfc='white', mec=INK, mew=1.0); a.text(66, 1.22, 'multibody model,\nlinks L1 to L5', fontsize=6.2, color=INK, ha='left', va='center', linespacing=1.05)
    a.text(53, 1.065, 'lines: steady state of\nEquations (5) and (6)'.replace('Equations (5) and (6)', 'the two policies'), fontsize=6.2, color=MUTE, ha='left', va='center', linespacing=1.05)
    tag(a, 'a', x=-0.13, y=1.04)
    # (b) paired reduction of the spacing error, learned policy against the rule
    b = fig.add_subplot(gs[1]); ys = np.arange(5)[::-1]
    b.axvline(0, color=INK, lw=0.5)
    for y_, cse, lk in zip(ys, LINKS, LTICK):
        r = g[('ccp', cse)]; d = float(r['dRMSown_pct_vs_base']); lo, hi = [float(v) for v in r['dRMSown_ci'].strip('[]').split(',')]
        b.plot([lo, hi], [y_, y_], color=LEARN, lw=1.3, solid_capstyle='butt', zorder=3)
        b.plot([d], [y_], 's', ms=4.4, color=LEARN, zorder=4)
        b.text(32.5, y_, f'{d:.1f}', fontsize=6.4, color=INK, ha='right', va='center')
        b.text(42.0, y_, f"{float(g[('baseline', cse)]['h_own_mean']):.2f}", fontsize=6.4, color='#1b7d72', ha='right', va='center')
        b.text(54.5, y_, f"{float(r['h_own_mean']):.2f}", fontsize=6.4, color=LEARN, ha='right', va='center')
        print('gap(b)', lk, round(d, 1), lo, hi)
    b.text(32.5, 4.62, '%', fontsize=6.2, color=MUTE, ha='right', va='center')
    b.text(54.5, 5.02, 'mean gap kept (s)', fontsize=6.2, color=MUTE, ha='right', va='center')
    b.text(42.5, 4.62, 'AoI law', fontsize=6.2, color='#1b7d72', ha='right', va='center'); b.text(54.5, 4.62, 'learned', fontsize=6.2, color=LEARN, ha='right', va='center')
    b.set_yticks(ys); b.set_yticklabels(LTICK); b.set_ylim(-0.6, 5.3); b.set_xlim(-2, 55); b.set_xticks([0, 10, 20])
    b.spines['bottom'].set_bounds(-2, 26); b.spines['left'].set_bounds(-0.6, 4.4)
    b.set_xlabel('reduction of the RMS error (%)', x=0.25); b.tick_params(axis='y', length=0)
    tag(b, 'b', x=-0.09, y=1.04)
    # (c) error against the gap kept
    c = fig.add_subplot(gs[2])
    guide(c, ys=[1.2, 1.4, 1.6])
    for strat, col_ in (('baseline', ADAPT), ('ccp', LEARN)):
        hx = [float(g[(strat, cse)]['h_own_mean']) for cse in LINKS]; ey = [float(g[(strat, cse)]['rms_own_mean']) for cse in LINKS]
        c.plot(hx, ey, '-', color=col_, lw=1.1, zorder=3); c.plot(hx, ey, 'o', ms=3.8, mfc='white', mec=col_, mew=1.0, zorder=4)
    t2 = g[('marl', 'moderate')]; t3 = g[('marl', 'degraded')]
    c.plot([float(t2['h_own_mean'])], [float(t2['rms_own_mean'])], 's', ms=3.6, mfc='white', mec='#7c8288', mew=1.0, zorder=4)
    c.text(float(t2['h_own_mean']) + 0.022, float(t2['rms_own_mean']), 'table, L2', fontsize=6.1, color='#6b7076', ha='left', va='center')
    c.annotate('', xy=(float(t3['h_own_mean']), 1.775), xytext=(float(t3['h_own_mean']), 1.69), arrowprops=dict(arrowstyle='-|>', lw=0.8, color='#7c8288', mutation_scale=6.5, shrinkA=0, shrinkB=0))
    c.text(float(t3['h_own_mean']) + 0.022, 1.725, 'table, L3: %.1f m\n(gap chatter)' % float(t3['rms_own_mean']), fontsize=6.1, color='#6b7076', ha='left', va='center', linespacing=1.05)
    c.text(0.49, 1.165, 'L1', fontsize=5.9, color=MUTE, ha='center', va='center')
    c.text(1.215, 1.625, 'L5', fontsize=5.9, color='#1b7d72', ha='center', va='center'); c.text(0.648, 1.262, 'L5', fontsize=5.9, color=LEARN, ha='left', va='center')
    c.text(1.17, 1.43, 'AoI law', fontsize=6.3, color='#1b7d72', ha='right', va='center')
    c.text(0.70, 1.215, 'learned policy', fontsize=6.3, color=LEARN, ha='left', va='center')
    c.set_xlim(0.44, 1.28); c.set_ylim(1.12, 1.78); c.set_xticks([0.5, 0.75, 1.0, 1.25]); c.set_yticks([1.2, 1.4, 1.6])
    c.set_xlabel('mean time gap kept (s)'); c.set_ylabel('RMS spacing error (m)')
    tag(c, 'c', x=-0.13, y=1.04)
    print('table L2', t2['h_own_mean'][:5], t2['rms_own_mean'][:5], 'L3', t3['h_own_mean'][:5], t3['rms_own_mean'][:5])
    return save(fig, 'fig04_gap_policies')


# ====================================================================== Figure 6: ablation of prediction and gap adaptation
MODES = [('fixed', 'fixed gap', GREY, '#7c8288'), ('adaptive', 'adaptive gap', ADAPT, '#1b7d72'), ('fixed+dc', 'fixed gap + prediction', PRED, '#b97a17'), ('adaptive+dc', 'adaptive gap + prediction', FULL, FULL)]


def fig_ablation():
    rows = rd('chrono8_montecarlo_summary_v2.csv'); g = {(r['case'], r['mode']): r for r in rows}
    f = lambda m, k: np.array([float(g[(cse, m)][k]) for cse in LINKS])
    fig = plt.figure(figsize=(W, 2.95))
    gs = fig.add_gridspec(1, 3, wspace=0.40, left=0.066, right=0.988, top=0.80, bottom=0.145)
    x = np.array(AGE, float)
    a = fig.add_subplot(gs[0]); guide(a, ys=[1, 2, 3, 4, 5])
    e0 = f('fixed', 'rms_ge3_mean'); sl = (e0[-1] - e0[0]) / (x[-1] - x[0]) * 1e3
    a.plot(x, e0[0] + 0.020 * (x - x[0]), color=INK, lw=0.6, ls=(0, (1.5, 1.5)), zorder=2)
    hs = []
    for m, nm, c, ct in MODES:
        y = f(m, 'rms_ge3_mean'); sd = f(m, 'rms_ge3_std')
        a.fill_between(x, y - sd, y + sd, color=c, alpha=0.18, lw=0, zorder=1)
        hs.append(a.plot(x, y, '-o', color=c, lw=1.3, ms=3.2, mfc='white', mew=1.0, zorder=3, label=nm)[0])
    a.annotate('dotted: slope of 20 m/s,\nthe cruise speed', xy=(205, e0[0] + 0.020 * (205 - x[0])), xytext=(178, 2.9), fontsize=6.1, color=INK, ha='left', va='center', linespacing=1.05, arrowprops=dict(arrowstyle='-', lw=0.4, color=INK, shrinkB=1.5))
    a.text(95, 5.45, 'line: mean; band: ± one SD', fontsize=6.0, color=MUTE, ha='left', va='top')
    a.set_xlim(90, 262); a.set_ylim(0.3, 5.7); a.set_xlabel('nominal mean information age (ms)'); a.set_ylabel('RMS spacing error (m)'); linkaxis(a); tag(a, 'a', x=-0.13, y=1.09)
    print('ablation: slope of the fixed-gap error %.1f m/s' % sl)
    b = fig.add_subplot(gs[1]); guide(b, ys=[15, 20, 25, 30])
    for m, nm, c, ct in MODES:
        y = f(m, 'min_gap_w_mean'); p5 = f(m, 'min_gap_w_p5')
        b.fill_between(x, p5, y, color=c, alpha=0.16, lw=0, zorder=1); b.plot(x, y, '-o', color=c, lw=1.3, ms=3.2, mfc='white', mew=1.0, zorder=3)
    b.text(95, 30.0, 'line: mean; band: down to\nthe 5th percentile', fontsize=6.0, color=MUTE, ha='left', va='top', linespacing=1.05)
    b.set_xlim(90, 262); b.set_ylim(12.5, 30.8); b.set_yticks([15, 20, 25, 30]); b.set_xlabel('nominal mean information age (ms)'); b.set_ylabel('run-minimum gap, centre to centre (m)'); linkaxis(b); tag(b, 'b', x=-0.13, y=1.09)
    c = fig.add_subplot(gs[2]); c.axhline(1, color=INK, lw=0.6); guide(c, ys=[0.8, 0.9])
    for m, nm, col_, ct in MODES:
        y = f(m, 'l2_v32_mean'); mx = f(m, 'l2_v32_max')
        c.plot(x, y, '-o', color=col_, lw=1.3, ms=3.2, mfc='white', mew=1.0, zorder=3); c.plot(x, mx, 'v', color=col_, ms=3.0, mew=0, zorder=4, alpha=0.9)
    c.text(95, 0.765, 'line: mean of 20 seeds; triangles: worst seed', fontsize=6.0, color=MUTE, ha='left', va='center')
    c.set_xlim(90, 262); c.set_ylim(0.74, 1.06); c.set_yticks([0.8, 0.9, 1.0]); c.set_xlabel('nominal mean information age (ms)'); c.set_ylabel('speed-disturbance gain, vehicle 2 to 3'); linkaxis(c); tag(c, 'c', x=-0.13, y=1.09)
    fig.legend(handles=hs, loc='upper center', ncol=4, fontsize=6.9, handlelength=2.2, columnspacing=2.2, bbox_to_anchor=(0.53, 1.005), frameon=False)
    return save(fig, 'fig06_ablation')


# ====================================================================== Figure 7: blackout with hard braking
ARMS = [('adaptive+dc', 'adaptive\nCACC', GREY), ('adaptive+dc+env', '+ envelope', '#c7a45a'), ('adaptive+dc+acc', '+ fallback', '#5b9bc9'), ('adaptive+dc+env+acc', '+ envelope\n+ fallback', FULL)]


def _stress(files):
    out = {}
    for f_ in files:
        for r in L.load(f_):
            arm = r.get('arm') or r['mode']
            out.setdefault(arm, {})[(f_, r['seed'])] = min(float(r['min_gap12']), float(r['min_gap23']))
    return out


def fig_stress():
    from scipy.stats import gaussian_kde
    fresh = _stress(['envelope_study_runs_stress_v3_4arm_seeds301.csv', 'envelope_study_runs_stress-early_v3_4arm_seeds301.csv'])
    held = _stress(['envelope_study_runs_stress_v3_4arm_seeds201.csv', 'envelope_study_runs_stress-early_v3_4arm_seeds201.csv'])
    fig = plt.figure(figsize=(W, 2.95))
    gs = fig.add_gridspec(1, 2, wspace=0.22, width_ratios=[1.5, 1.0], left=0.066, right=0.988, top=0.93, bottom=0.165)
    a = fig.add_subplot(gs[0]); rng = np.random.default_rng(7)
    a.axhspan(0, 4.6, color='#f8e3dc', lw=0, zorder=0); a.axhline(4.6, color=RISK, lw=0.7, zorder=1)
    a.text(3.62, 2.3, 'contact: centre distance\nat or below 4.6 m', fontsize=6.2, color='#a8432f', ha='right', va='center', linespacing=1.05)
    yy = np.linspace(0, 31, 400)
    for k, (arm, nm, c) in enumerate(ARMS):
        for data, side, filled in ((fresh, -1, True), (held, +1, False)):
            v = np.maximum(np.array(list(data[arm].values())), 0.9); x0 = k + side * 0.03
            dens = gaussian_kde(v, bw_method=0.25)(yy); dens = dens / dens.max() * 0.30; dens[(yy < v.min() - 0.8) | (yy > v.max() + 0.8)] = np.nan
            a.fill_betweenx(yy, x0, x0 + side * np.nan_to_num(dens), color=c, alpha=0.30 if filled else 0.0, lw=0, zorder=2)
            a.plot(x0 + side * dens, yy, color=c, lw=0.8, zorder=3)
            xs_ = x0 + side * (0.045 + rng.uniform(0.0, 0.17, len(v)))
            a.scatter(xs_, v, s=5.5, facecolors=c if filled else 'white', edgecolors=c, linewidths=0.5, zorder=4, alpha=0.95)
            hit = v < 4.6
            a.scatter(xs_[hit], v[hit], s=15, facecolors=RISK if filled else 'white', edgecolors=RISK, linewidths=0.9, zorder=6)
            a.plot([x0, x0 + side * 0.30], [np.median(v)] * 2, color=INK, lw=1.0, zorder=5)
            a.text(k + side * 0.19, 30.3, f'{int(hit.sum())}/{len(v)}', fontsize=6.3, color=RISK if hit.sum() else INK, ha='center', va='bottom', fontweight='bold' if hit.sum() else 'normal')
            print('stress', arm, 'fresh' if filled else 'held-out', 'n', len(v), 'collisions', int(hit.sum()), 'median %.2f min %.2f' % (np.median(v), v.min()))
    a.text(3.62, 32.2, 'collisions / runs', fontsize=6.3, color=MUTE, ha='right', va='bottom')
    a.set_xticks(range(4)); a.set_xticklabels([nm for _, nm, _ in ARMS], fontsize=6.8); a.set_xlim(-0.62, 3.66); a.set_ylim(0, 34.5); a.set_yticks([0, 10, 20, 30])
    a.set_ylabel('run-minimum gap, centre to centre (m)'); a.tick_params(axis='x', length=0)
    a.scatter([2.1], [13.6], s=5.5, facecolors=INK, edgecolors=INK, linewidths=0.5); a.text(2.18, 13.6, 'seeds 301–350 (left half)', fontsize=6.2, color=INK, va='center')
    a.scatter([2.1], [11.9], s=5.5, facecolors='white', edgecolors=INK, linewidths=0.5); a.text(2.18, 11.9, 'held-out seeds 201–250 (right half)', fontsize=6.2, color=INK, va='center')
    a.plot([2.05, 2.15], [10.2, 10.2], color=INK, lw=1.0); a.text(2.18, 10.2, 'median', fontsize=6.2, color=INK, va='center')
    a.scatter([2.1], [8.5], s=15, facecolors=RISK, edgecolors=RISK, linewidths=0.9); a.text(2.18, 8.5, 'collision', fontsize=6.2, color=INK, va='center')
    tag(a, 'a', x=-0.085, y=1.0)
    # (b) paired gain of every run against the adaptive CACC of the same seed
    b = fig.add_subplot(gs[1]); b.axhline(0, color=INK, lw=0.5); guide(b, ys=[5, 10, 15, 20])
    base = fresh['adaptive+dc']
    for arm, nm, c in ARMS[1:]:
        d = np.sort(np.array([fresh[arm][k_] - base[k_] for k_ in base]))
        b.step(np.arange(1, len(d) + 1), d, where='mid', color=c, lw=1.3, zorder=3)
        print('stress paired', arm, 'mean %.2f, runs with a larger gap %d/%d, largest %.2f' % (d.mean(), int((d > 0).sum()), len(d), d.max()))
    b.text(50, 1.9, '+ envelope', fontsize=6.4, color='#9a7b33', ha='center', va='bottom')
    b.text(71, 7.4, '+ fallback', fontsize=6.4, color='#3f7fb0', ha='right', va='bottom')
    b.text(57, 11.2, '+ envelope\n+ fallback', fontsize=6.4, color=FULL, ha='right', va='bottom', linespacing=1.05)
    b.annotate('runs that collided\nwithout the fallback', xy=(98.5, 17.2), xytext=(60, 20.3), fontsize=6.2, color=INK, ha='center', va='center', linespacing=1.05, arrowprops=dict(arrowstyle='-', lw=0.5, color=INK, shrinkB=3))
    b.set_xlim(0, 101); b.set_ylim(-3.2, 23); b.set_xlabel('runs of seeds 301–350, sorted by gain'); b.set_ylabel('gain in run-minimum gap (m)'); b.set_xticks([1, 25, 50, 75, 100])
    tag(b, 'b', x=-0.14, y=1.0)
    return save(fig, 'fig07_stress')


# ====================================================================== Figure 8: three generations of the fallback switch
def _camp(camp):
    out = {}
    for ctl, sufs in (('cacc', ('arms-dcacc-dcacc2_upg_v1', 'arms-dcacc3_ref_v1')), ('ccp', ('arms-dcacc-dcacc2_ccp_upg_v1', 'arms-dcacc3_ccp_ref_v1'))):
        for suf in sufs:
            for r in rd(f'envelope_study_runs_{camp}_v3_{suf}_seeds301.csv'):
                out.setdefault((ctl, r['arm']), []).append(r)
    return out


def fig_switching():
    SW = [('adaptive+dc', 'no\nfallback'), ('adaptive+dc+acc', 'switch\nv1'), ('adaptive+dc+acc2', 'switch\nv2'), ('adaptive+dc+acc3', 'switch\nv3')]
    SC = {'adaptive+dc': RISK, 'adaptive+dc+acc': '#9fb7cc', 'adaptive+dc+acc2': '#5b9bc9', 'adaptive+dc+acc3': FULL}
    fig = plt.figure(figsize=(W, 2.75))
    gs = fig.add_gridspec(1, 3, wspace=0.40, left=0.066, right=0.988, top=0.87, bottom=0.17)
    rng = np.random.default_rng(11)

    def strip(ax, data, arms, fn, fmt, ytxt, unit=''):
        for k, (arm, nm) in enumerate(arms):
            for ctl, side, filled in (('cacc', -1, True), ('ccp', +1, False)):
                v = np.array([fn(r) for r in data[(ctl, arm)]]); xs_ = k + side * 0.17 + rng.uniform(-0.085, 0.085, len(v))
                ax.scatter(xs_, v, s=9, facecolors=SC[arm] if filled else 'white', edgecolors=SC[arm], linewidths=0.8, zorder=4)
                ax.plot([k + side * 0.17 - 0.13, k + side * 0.17 + 0.13], [v.mean()] * 2, color=INK, lw=1.0, zorder=5)
            print(ytxt, arm, ' law %s  learned %s' % (fmt % np.mean([fn(r) for r in data[('cacc', arm)]]), fmt % np.mean([fn(r) for r in data[('ccp', arm)]])))
        ax.set_xticks(range(len(arms))); ax.set_xticklabels([nm for _, nm in arms], fontsize=6.6); ax.tick_params(axis='x', length=0); ax.set_xlim(-0.55, len(arms) - 0.45)

    a = fig.add_subplot(gs[0]); d = _camp('slowlink'); guide(a, ys=[20, 40, 60])
    strip(a, d, SW[1:], lambda r: 100 * float(r['frac_fb']), '%.1f', 'slow link, % in ACC')
    a.set_ylim(0, 80); a.set_yticks([0, 20, 40, 60, 80]); a.set_ylabel('share of the run in ACC (%)'); a.set_title('Slow link (L5) with a blackout', fontsize=7.2, loc='left', pad=5, color=INK)
    a.text(0.45, 62, 'never hands back:\nthe age stays above\nthe v1 threshold', fontsize=6.1, color=MUTE, ha='left', va='center', linespacing=1.05)
    tag(a, 'a', x=-0.13, y=1.055)
    b = fig.add_subplot(gs[1]); d = _camp('bursty'); guide(b, ys=[10, 20, 30, 40])
    strip(b, d, SW[1:], lambda r: 100 * float(r['frac_fb']), '%.1f', 'bursty, % in ACC')
    for k, (arm, nm) in enumerate(SW[1:]):
        n_ = np.mean([float(r['fb_switches']) for ctl in ('cacc', 'ccp') for r in d[(ctl, arm)]])
        b.text(k, 3.2, f'{n_:.0f} switches', fontsize=6.1, color=MUTE, ha='center', va='center')
        print('bursty switches', arm, round(n_, 1))
    b.set_ylim(0, 48); b.set_ylabel('share of the run in ACC (%)'); b.set_title('Bursty loss (10 Hz, 30% in bursts)', fontsize=7.2, loc='left', pad=5, color=INK)
    tag(b, 'b', x=-0.13, y=1.055)
    c = fig.add_subplot(gs[2]); d = _camp('gpsjump'); guide(c, ys=[10, 15, 20])
    strip(c, d, SW, lambda r: min(float(r['min_gap12']), float(r['min_gap23'])), '%.2f', 'position fault, min gap')
    for k, (arm, nm) in enumerate(SW):
        tt_ = [min(float(r['min_ttc']) for r in d[(ctl, arm)]) for ctl in ('cacc', 'ccp')]
        c.text(k, 7.1, f'{min(tt_):.1f} s', fontsize=6.1, color=RISK if min(tt_) < 5 else INK, ha='center', va='center')
        print('position fault: smallest gap law %.2f learned %.2f; min TTC %.2f %.2f' % (min(min(float(r['min_gap12']), float(r['min_gap23'])) for r in d[('cacc', arm)]), min(min(float(r['min_gap12']), float(r['min_gap23'])) for r in d[('ccp', arm)]), tt_[0], tt_[1]))
    c.text(-0.5, 8.3, 'smallest time to collision:', fontsize=6.1, color=MUTE, ha='left', va='center')
    c.set_ylim(6.2, 23); c.set_yticks([10, 15, 20]); c.set_ylabel('run-minimum gap, centre to centre (m)'); c.set_title('Position fault of 6 m, then a brake', fontsize=7.2, loc='left', pad=5, color=INK)
    c.scatter([-0.42], [22.2], s=9, facecolors=INK, edgecolors=INK, linewidths=0.8); c.text(-0.28, 22.2, 'AoI law', fontsize=6.1, color=INK, va='center')
    c.scatter([-0.42], [21.0], s=9, facecolors='white', edgecolors=INK, linewidths=0.8); c.text(-0.28, 21.0, 'learned policy', fontsize=6.1, color=INK, va='center')
    c.plot([-0.49, -0.35], [19.8, 19.8], color=INK, lw=1.0); c.text(-0.28, 19.8, 'mean of 10 seeds', fontsize=6.1, color=INK, va='center')
    tag(c, 'c', x=-0.13, y=1.055)
    return save(fig, 'fig08_switching')


FIGS = {k[4:]: v for k, v in list(globals().items()) if k.startswith('fig_') and callable(v)}
if __name__ == '__main__':
    for n in (sys.argv[1:] or list(FIGS)):
        FIGS[n]()
