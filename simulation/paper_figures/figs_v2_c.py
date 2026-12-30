"""Journal figures (v2), part C: curved roads, rare-event study, advisory layer.
Every point comes from a project result file. Run:  python3 paper_figures/figs_v2_c.py [curved rare advisory]"""
import sys
import statistics as st
from fig_style import *
from matplotlib.collections import LineCollection
from matplotlib.colors import Normalize, LogNorm

FOLL = ['#16324f', '#1f5a8a', '#3d86bd', '#79b1da', '#b9d6ec']          # followers 1..5


# ====================================================================== Figure 9: six vehicles on curved roads
def fig_curved():
    fig = plt.figure(figsize=(W, 3.95))
    top = fig.add_gridspec(1, 3, width_ratios=[3.3, 0.8, 1.35], wspace=0.10, left=0.012, right=0.988, top=0.915, bottom=0.545)
    bot = fig.add_gridspec(1, 3, wspace=0.30, left=0.066, right=0.988, top=0.415, bottom=0.115)
    norm = Normalize(0, 18.5); cmap = plt.cm.viridis
    for k, (tag_, ttl, bar, let) in enumerate((('s_curves', 'S-curve road: 1208 m, minimum radius 110 m', 200, 'a'), ('hairpins', 'Hairpin road, 726 m', 50, 'b'))):
        r = rd(f'p2_road_{tag_}.csv'); x = col(r, 'L_x'); y = col(r, 'L_y'); v = col(r, 'L_v')
        a = fig.add_subplot(top[k]); a.set_aspect('equal'); a.axis('off')
        a.plot(x, y, color='#d9dde3', lw=4.2, solid_capstyle='round', zorder=1)
        seg = np.stack([np.column_stack([x[:-1], y[:-1]]), np.column_stack([x[1:], y[1:]])], axis=1)
        lc = LineCollection(seg, cmap=cmap, norm=norm, lw=1.7, zorder=2, capstyle='round'); lc.set_array(0.5 * (v[:-1] + v[1:])); a.add_collection(lc)
        i_ = int(len(r) * 0.56)
        for j, vn in enumerate(('L', 'F1', 'F2', 'F3', 'F4', 'F5')):
            a.plot(float(r[i_][f'{vn}_x']), float(r[i_][f'{vn}_y']), 'o', ms=2.9, mfc='white', mec=INK, mew=0.8, zorder=4)
        a.plot(x[0], y[0], 's', ms=3.4, color=INK, zorder=4)
        if k == 0:
            a.text(x[0] + 8, y[0] + 20, 'start', fontsize=6.2, color=INK, ha='left', va='bottom')
            a.text(float(r[i_]['F2_x']) + 25, float(r[i_]['F2_y']) - 30, f"platoon at {float(r[i_]['t']):.0f} s", fontsize=6.2, color=INK, ha='left', va='top')
            a.plot([840, 840 + bar], [20, 20], color=INK, lw=1.2); a.text(840 + bar / 2, 30, f'{bar} m', fontsize=6.2, color=INK, ha='center', va='bottom')
            a.set_xlim(40, 1090); a.set_ylim(-30, 360)
            cax = a.inset_axes([0.43, 0.10, 0.22, 0.04]); cb = fig.colorbar(lc, cax=cax, orientation='horizontal', ticks=[0, 6, 12, 18])
            cb.ax.tick_params(labelsize=5.8, length=1.6, pad=1); cb.outline.set_linewidth(0.4); a.text(0.54, 0.165, 'speed of the leader (m/s)', transform=a.transAxes, fontsize=6.2, color=INK, ha='center', va='bottom')
            fig.text(0.066, 0.955, '(a)', fontsize=8.5, fontweight='bold', color=INK, ha='left', va='bottom'); fig.text(0.105, 0.957, ttl, fontsize=7.3, color=INK, ha='left', va='bottom')
        else:
            a.plot([-12, -12 + bar], [338, 338], color=INK, lw=1.2); a.text(-12 + bar / 2, 345, f'{bar} m', fontsize=6.2, color=INK, ha='center', va='bottom')
            a.set_xlim(-25, 215); a.set_ylim(-40, 372)
            fig.text(0.560, 0.955, '(b)', fontsize=8.5, fontweight='bold', color=INK, ha='left', va='bottom'); fig.text(0.596, 0.957, ttl, fontsize=7.3, color=INK, ha='left', va='bottom')
        print(tag_, 'snapshot at t = %.1f s' % float(r[i_]['t']))
    # (c) speed-disturbance gains along the string (values of the curved-road table)
    c = fig.add_subplot(top[2]); c.axhline(1, color=INK, lw=0.6); guide(c, ys=[0.8, 0.9, 1.1])
    G = {'S-curves': ([0.863, 0.832, 0.789, 0.734, 0.706], FULL), 'S-curves,\nblackout': ([0.964, 0.942, 0.941, 1.036, 1.097], RISK), 'hairpins': ([0.867, 0.877, 0.843, 0.899, 0.924], '#7c8288')}
    for nm, (gv, cl) in G.items():
        c.plot(range(1, 6), gv, '-o', color=cl, lw=1.2, ms=3.2, mfc='white', mew=1.0)
    c.text(3.9, 0.70, 'S-curves', fontsize=6.2, color=FULL, ha='right', va='center'); c.text(3.55, 1.07, 'S-curves,\nwith blackout', fontsize=6.2, color=RISK, ha='right', va='center', linespacing=1.05); c.text(5.3, 0.875, 'hairpins', fontsize=6.2, color='#6b7076', ha='right', va='top')
    c.set_xticks(range(1, 6)); c.set_xticklabels(['1–2', '2–3', '3–4', '4–5', '5–6']); c.set_xlim(0.6, 5.4); c.set_ylim(0.62, 1.16); c.set_yticks([0.7, 0.8, 0.9, 1.0, 1.1])
    c.set_xlabel('pair of vehicles'); c.set_ylabel('speed-disturbance gain'); c.set_position([0.795, 0.625, 0.193, 0.27])
    fig.text(0.745, 0.955, '(c)', fontsize=8.5, fontweight='bold', color=INK, ha='left', va='bottom')
    # (d-f) the blackout on the S-curve road
    r = rd('p2_road_s_curves_blackout40-3.csv'); t = col(r, 't'); m = (t >= 34) & (t <= 56)
    md = [q['F1_mode'] if float(q['t']) >= 30 else 'x' for q in r]; t_acc = t[md.index('ACC')]; t_bl = t[max(i for i, s_ in enumerate(md) if s_ == 'ACC') + 1]; t_ca = t[max(i for i, s_ in enumerate(md) if s_ == 'BLEND') + 1]
    print('blackout run: ACC from %.1f s, blend from %.1f s, CACC again from %.1f s' % (t_acc, t_bl, t_ca))
    axs = [fig.add_subplot(bot[i]) for i in range(3)]
    for a in axs:
        a.axvspan(40, 43, color='#eceef1', lw=0, zorder=0)
        a.set_xlim(34, 56); a.set_xlabel('time (s)'); a.set_xticks([35, 40, 45, 50, 55])
    d, e, f_ = axs
    d.plot(t[m], col(r, 'L_v')[m], color=INK, lw=1.4, zorder=5)
    for j, vn in enumerate(('F1', 'F2', 'F3', 'F4', 'F5')):
        d.plot(t[m], col(r, f'{vn}_v')[m], color=FOLL[j], lw=1.0)
        e.plot(t[m], col(r, f'{vn}_h')[m], color=FOLL[j], lw=1.0)
        f_.plot(t[m], col(r, f'{vn}_gap')[m], color=FOLL[j], lw=1.0)
    d.set_ylabel('speed (m/s)'); e.set_ylabel('time gap $h$ (s)'); f_.set_ylabel('clear gap (m)')
    yl = d.get_ylim(); d.set_ylim(yl[0], yl[1] + 0.30 * (yl[1] - yl[0]))
    d.text(41.5, d.get_ylim()[1] - 0.03 * (d.get_ylim()[1] - d.get_ylim()[0]), 'blackout', fontsize=6.2, color=MUTE, ha='center', va='top')
    yk = d.get_ylim()[1] - 0.06 * (d.get_ylim()[1] - d.get_ylim()[0]); yk2 = d.get_ylim()[1] - 0.15 * (d.get_ylim()[1] - d.get_ylim()[0])
    d.plot([46.0, 47.4], [yk, yk], color=INK, lw=1.4); d.text(47.8, yk, 'leader', fontsize=6.2, color=INK, va='center')
    for j in range(5):
        d.plot([46.0 + 0.28 * j, 46.28 + 0.28 * j], [yk2, yk2], color=FOLL[j], lw=2.2, solid_capstyle='butt')
    d.text(47.8, yk2, 'followers 1 to 5', fontsize=6.2, color=INK, va='center')
    e.set_ylim(0.55, 1.42); e.set_yticks([0.6, 0.8, 1.0, 1.2]); guide(e, ys=[1.2])
    e.plot([t_acc, t_bl], [1.34, 1.34], color=SENS, lw=3.2, solid_capstyle='butt'); e.plot([t_bl, t_ca], [1.34, 1.34], color='#a9dcd5', lw=3.2, solid_capstyle='butt')
    e.text(t_ca + 0.5, 1.34, 'sensor-based ACC, then blend', fontsize=6.2, color='#1b7d72', ha='left', va='center')
    g_after = min(col(r, f'{vn}_gap')[t >= 40].min() for vn in ('F1', 'F2', 'F3', 'F4', 'F5'))
    f_.axhline(g_after, color=INK, lw=0.5, ls=(0, (2, 2))); f_.text(55.8, g_after - 0.25, f'smallest gap from 40 s: {g_after:.1f} m', fontsize=6.2, color=INK, ha='right', va='top')
    yl = f_.get_ylim(); f_.set_ylim(g_after - 0.16 * (yl[1] - g_after), yl[1])
    for a, let in zip(axs, 'def'):
        a.text(-0.2, 1.05, f'({let})', transform=a.transAxes, fontsize=8.5, fontweight='bold', color=INK, ha='left', va='bottom')
    d.text(-0.045, 1.05, 'S-curve road with a 3 s blackout from 40 s', transform=d.transAxes, fontsize=7.3, color=INK, ha='left', va='bottom')
    return save(fig, 'fig09_curved')


# ====================================================================== Figure 10: rare-event study
def fig_rare():
    import pandas as pd
    fig = plt.figure(figsize=(W, 5.0))
    gs = fig.add_gridspec(2, 2, wspace=0.40, hspace=0.36, left=0.07, right=0.985, top=0.965, bottom=0.085)
    R = os.path.join(ROOT, 'results')
    # (a) where the near misses are: hazard space of the nominal study (rule-based law)
    a = fig.add_subplot(gs[0, 0])
    d = pd.read_csv(os.path.join(R, 'rare_event_twin_acc3_law_nominal.csv'), usecols=['L', 'dV', 'min_clear'])
    xb = np.arange(0, 20.1, 2.0); yb = np.array([0.3, 0.6, 1.0, 1.5, 2.5, 4.0, 6.0, 12.0])
    ix = np.clip(np.digitize(d['dV'].to_numpy(), xb) - 1, 0, len(xb) - 2); iy = np.clip(np.digitize(d['L'].to_numpy(), yb) - 1, 0, len(yb) - 2)
    near = (d['min_clear'].to_numpy() < 8.0)
    cnt = np.zeros((len(yb) - 1, len(xb) - 1)); nn = np.zeros_like(cnt); np.add.at(cnt, (iy, ix), 1); np.add.at(nn, (iy, ix), near)
    share = np.where(nn > 0, nn / cnt, np.nan)
    a.set_facecolor('#eceef1')
    pm = a.pcolormesh(xb, np.arange(len(yb)), share, cmap='YlOrRd', norm=LogNorm(5e-5, 5e-2), shading='flat', edgecolors='white', linewidth=0.6)
    for (i_, j_), n_ in np.ndenumerate(nn):
        if n_ == 0:
            a.text(xb[j_] + 1.0, i_ + 0.5, '0', fontsize=5.8, color=MUTE, ha='center', va='center')
    a.set_yticks(np.arange(len(yb))); a.set_yticklabels(['0.3', '0.6', '1', '1.5', '2.5', '4', '6', '12']); a.set_xticks(xb[::2]); a.set_xlim(0, 20); a.set_ylim(0, len(yb) - 1)
    a.set_xlabel('brake depth of the leader (m/s)'); a.set_ylabel('blackout length (s)'); a.tick_params(length=2)
    for sp in ('top', 'right'):
        a.spines[sp].set_visible(False)
    cax = a.inset_axes([1.03, 0.0, 0.04, 1.0]); cb = fig.colorbar(pm, cax=cax); cb.ax.tick_params(labelsize=6, length=1.8); cb.outline.set_linewidth(0.4)
    cb.set_label('share of exposures below 8 m', fontsize=6.8, labelpad=3)
    tag(a, 'a', x=-0.12, y=1.01)
    nm_ = d[near]
    print('rare(a): N %d, closest %.2f m, below 8 m %d; median dV near misses %.3f vs all %.3f; median L %.2f vs %.2f; share range %.2g-%.2g' % (len(d), d['min_clear'].min(), len(nm_), nm_['dV'].median(), d['dV'].median(), nm_['L'].median(), d['L'].median(), np.nanmin(share), np.nanmax(share)))
    # (b) share of exposures with a minimum clear gap of at most x
    b = fig.add_subplot(gs[0, 1]); b.axvspan(-1, 1.5, color='#f8e3dc', lw=0, zorder=0); b.axvline(1.5, color=RISK, lw=0.7)
    v = np.sort(d['min_clear'].to_numpy()); n = len(v); idx = np.unique(np.concatenate([np.arange(0, 2000), np.geomspace(2000, n - 1, 700).astype(int)]))
    b.step(v[idx], (idx + 1) / n, where='post', color=ADAPT, lw=1.4, zorder=4)
    v2 = np.sort(pd.read_csv(os.path.join(R, 'rare_event_twin_acc3_ccp_nominal.csv'), usecols=['min_clear'])['min_clear'].to_numpy())
    b.step(v2[idx], (idx + 1) / len(v2), where='post', color=LEARN, lw=1.4, zorder=4)
    cmp_ = pd.read_csv(os.path.join(R, 'rare_event_twin_none_law.csv'), usecols=['min_clear', 'w']).sort_values('min_clear')
    cw = np.cumsum(cmp_['w'].to_numpy()) / len(cmp_); xc = cmp_['min_clear'].to_numpy(); kk = np.unique(np.concatenate([np.arange(0, len(xc), 150), [len(xc) - 1]]))
    b.step(np.maximum(xc[kk], -1), cw[kk], where='post', color=RISK, lw=1.3, zorder=3)
    p0 = float(cw[np.searchsorted(xc, 0.0, side='right') - 1])
    b.axhline(1e-6, color=INK, lw=0.5, ls=(0, (2, 2)))
    b.text(24.6, 1.3e-6, 'no exposure below $\\delta$: bound 3/N = 1.0 × 10$^{-6}$', fontsize=6.2, color=INK, ha='right', va='bottom')
    b.text(2.1, 0.16, f'no fallback: collision\nin {100 * p0:.1f}% of exposures', fontsize=6.2, color=RISK, ha='left', va='center', linespacing=1.05)
    b.text(0.25, 3e-5, '$\\delta$', fontsize=7.2, color='#a8432f', ha='center', va='center')
    b.text(7.0, 2.2e-3, 'learned\npolicy', fontsize=6.3, color=LEARN, ha='right', va='center', linespacing=1.05); b.text(9.0, 1.2e-4, 'AoI law', fontsize=6.3, color='#1b7d72', ha='left', va='center')
    b.annotate(f'closest: {v[0]:.2f} m (AoI law), {v2[0]:.2f} m (learned policy)', xy=(v[0] + 0.1, 3.4e-7), xytext=(7.6, 3.9e-7), fontsize=6.2, color=INK, ha='left', va='center', arrowprops=dict(arrowstyle='-', lw=0.5, color=INK, shrinkB=1))
    b.set_yscale('log'); b.set_ylim(2e-7, 1.5); b.set_xlim(-1, 25); b.set_xlabel('minimum clear gap $x$ (m)'); b.set_ylabel('share of exposures with a gap $\\leq x$')
    tag(b, 'b', x=-0.15, y=1.01)
    print('rare(b): comparator P(clear<=0) %.4g; closest law %.2f learned %.2f' % (p0, v[0], v2[0]))
    # (c) replays in the multibody model
    c = fig.add_subplot(gs[1, 0]); xx = np.array([4.2, 9.8])
    c.fill_between(xx, xx, xx + 1.5, color='#f8e3dc', lw=0, zorder=0); c.plot(xx, xx, color=INK, lw=0.6); c.plot(xx, xx + 1.5, color=RISK, lw=0.6, ls=(0, (2, 2)))
    src = [('rare_event_replay_acc3_law_nominal_summary.csv', 'o', ADAPT), ('rare_event_replay_acc3_ccp_nominal_summary.csv', 'o', LEARN), ('rare_event_replay_worst_acc3_law.csv', 's', ADAPT),
           ('rare_event_replay_worst_acc3_ccp.csv', 's', LEARN), ('rare_event_replay_worst_acc3_law_identified.csv', '^', ADAPT), ('rare_event_replay_worst_acc3_ccp_identified.csv', '^', LEARN)]
    allc, allt = [], []
    for fn, mk, cl in src:
        q = list(csv.DictReader(open(os.path.join(R, fn)))); ch = [float(z['chrono_min_clear']) for z in q]; tw = [float(z['twin_identified_min_clear']) for z in q]
        c.scatter(ch, tw, s=13, marker=mk, facecolors=cl if mk != 'o' else 'white', edgecolors=cl, linewidths=0.8, zorder=3); allc += ch; allt += tw
    dd = np.array(allt) - np.array(allc)
    print('rare(c): n %d, multibody min %.2f, surrogate optimistic in %d, max optimism %.2f, mean diff %.2f' % (len(dd), min(allc), int((dd > 0).sum()), dd.max(), dd.mean()))
    c.set_xlim(4.2, 9.8); c.set_ylim(4.2, 9.8); c.set_aspect('equal', adjustable='box'); c.set_anchor('W'); c.set_xticks([5, 6, 7, 8, 9]); c.set_yticks([5, 6, 7, 8, 9])
    c.set_xlabel('minimum clear gap, multibody model (m)'); c.set_ylabel('minimum clear gap, surrogate (m)')
    c.text(9.65, 4.45, 'below the line:\nsurrogate pessimistic', fontsize=6.1, color=MUTE, ha='right', va='bottom', linespacing=1.05)
    kwt = dict(transform=c.transAxes, fontsize=6.1, color=INK, va='center', ha='left', clip_on=False)
    for yy_, mk, lab in ((0.94, 'o', 'closest nominal\nexposures'), (0.80, 's', 'adversarial search,\nplant spread'), (0.66, '^', 'adversarial search,\nidentical vehicles')):
        c.scatter([1.07], [yy_], s=13, marker=mk, facecolors='white' if mk == 'o' else INK, edgecolors=INK, linewidths=0.8, transform=c.transAxes, clip_on=False); c.text(1.12, yy_, lab, linespacing=1.05, **kwt)
    c.scatter([1.07], [0.50], s=13, marker='s', color=ADAPT, transform=c.transAxes, clip_on=False); c.text(1.12, 0.50, 'AoI law', **kwt)
    c.scatter([1.07], [0.41], s=13, marker='s', color=LEARN, transform=c.transAxes, clip_on=False); c.text(1.12, 0.41, 'learned policy', **kwt)
    c.add_patch(Rectangle((1.045, 0.235), 0.05, 0.05, fc='#f8e3dc', ec=RISK, lw=0.5, ls=(0, (2, 2)), transform=c.transAxes, clip_on=False)); c.text(1.12, 0.26, 'surrogate optimistic\nby less than $\\delta$ = 1.5 m', linespacing=1.05, **kwt)
    tag(c, 'c', x=-0.2, y=1.01)
    # (d) what the runs support: bound against the number of runs
    e = fig.add_subplot(gs[1, 1]); S = json.load(open(os.path.join(HERE, 'ledger.json')))['rare_event_sensitivity_recomputed']['rows']
    N = np.geomspace(3e2, 1e7, 50); e.plot(N, 3.0 / N, color=INK, lw=0.7, ls=(0, (2, 2)), zorder=1)
    e.text(1.1e4, 3.9e-4, 'rule of three, 3/N', fontsize=6.2, color=INK, ha='left', va='bottom', rotation=-24, rotation_mode='anchor')
    e.plot([2000], [1.5e-3], 'D', ms=4.6, mfc='white', mec=INK, mew=1.0, zorder=4)
    e.text(2700, 2.4e-3, 'multibody model: 2000 tilted runs\n(bound under the tilted proposal)', fontsize=6.1, color=INK, ha='left', va='center', linespacing=1.05)
    ub = [S[f'acc3_law|{k_}']['upper95'] for k_ in ('1.5/3.0', '3.0/6.0', '5.0/10.0')]
    e.plot([5e5] * 2, ub[1:], 'o', ms=4.2, mfc='white', mec=FULL, mew=1.0, zorder=4); e.plot([5e5], [ub[0]], 'o', ms=4.6, color=FULL, zorder=5)
    e.annotate('surrogate: 5 × 10$^{5}$ tilted runs,\nnominal hazard model', xy=(5e5, ub[0]), xytext=(4.2e2, 3.2e-5), fontsize=6.1, color=FULL, ha='left', va='center', linespacing=1.05, arrowprops=dict(arrowstyle='-', lw=0.5, color=FULL, shrinkB=3))
    e.annotate('the same runs re-weighted\nto the two harsher models', xy=(5e5, math.sqrt(ub[1] * ub[2])), xytext=(4.2e2, 4.0e-6), fontsize=6.1, color=FULL, ha='left', va='center', linespacing=1.05, arrowprops=dict(arrowstyle='-', lw=0.5, color=FULL, shrinkB=4))
    e.plot([3e6], [1.0e-6], 'o', ms=5.2, color=FULL, zorder=5)
    e.annotate('surrogate: 3 × 10$^{6}$ nominal\nexposures, 1.0 × 10$^{-6}$', xy=(3e6, 1.0e-6), xytext=(4.2e2, 5.2e-7), fontsize=6.1, color=FULL, ha='left', va='center', linespacing=1.05, arrowprops=dict(arrowstyle='-', lw=0.5, color=FULL, shrinkB=3.5))
    pc = [S[f'none_law|{k_}']['p_nominal'] for k_ in ('1.5/3.0', '3.0/6.0', '5.0/10.0')]
    for p_, lab, va_, f_ in zip(pc, ('nominal hazard model', 'means of 3 s and 6 m/s', 'means of 5 s and 10 m/s'), ('bottom', 'top', 'bottom'), (1.13, 0.87, 1.13)):
        e.plot([3e2, 1e7], [p_, p_], color=RISK, lw=0.9, zorder=2); e.text(9e6, p_ * f_, lab, fontsize=5.9, color=RISK, ha='right', va=va_)
    e.text(3.6e2, pc[2] * 1.13, 'no fallback: estimated collision probability', fontsize=6.1, color=RISK, ha='left', va='bottom')
    e.set_xscale('log'); e.set_yscale('log'); e.set_xlim(3e2, 1e7); e.set_ylim(2e-7, 1.5)
    e.set_xlabel('runs without a failure, $N$'); e.set_ylabel('95% bound on the failure probability')
    tag(e, 'd', x=-0.15, y=1.01)
    print('rare(d): bounds', ['%.3g' % u for u in ub], 'comparator', ['%.4g' % p_ for p_ in pc])
    return save(fig, 'fig10_rare')


# ====================================================================== Figure 11: advisory layer
def fig_advisory():
    from scipy import stats as ss
    rows = [r for r in rd('harness_logs/trackB2_nemotron_v2_per_scenario.csv') if r['seed'] != '16'] + rd('harness_logs/trackB2_nemotron_v2_s16_per_scenario.csv')
    fig = plt.figure(figsize=(W, 2.55))
    gs = fig.add_gridspec(1, 2, wspace=0.16, width_ratios=[1.0, 2.75], left=0.066, right=0.995, top=0.90, bottom=0.20)
    a = fig.add_subplot(gs[0]); seeds = sorted(set(r['seed'] for r in rows if r['variant'] == 'H3'))
    acc = {v: np.array([st.mean(int(r['diag_ok']) for r in rows if r['variant'] == v and r['seed'] == s) for s in seeds]) for v in ('H3', 'H4', 'P')}
    a.axhline(1.0, color=INK, lw=0.6, ls=(0, (2, 2))); a.text(1.5, 1.012, 'playbook rules alone: 1.00', fontsize=6.1, color=INK, ha='right', va='bottom'); guide(a, ys=[0.7, 0.8, 0.9])
    for s_ in range(len(seeds)):
        a.plot([0, 1], [acc['H3'][s_], acc['H4'][s_]], color=LEARN, lw=0.8, alpha=0.55, zorder=2)
    for k, v in enumerate(('H3', 'H4')):
        a.scatter([k] * len(seeds), acc[v], s=11, facecolors='white', edgecolors=LEARN, linewidths=0.9, zorder=3)
        m_ = acc[v].mean(); hw = ss.t.ppf(0.975, len(seeds) - 1) * acc[v].std(ddof=1) / math.sqrt(len(seeds))
        xo = -0.22 if k == 0 else 1.22
        a.plot([xo, xo], [m_ - hw, min(m_ + hw, 1.0)], color=INK, lw=1.0, zorder=4); a.plot([xo], [m_], 'o', ms=4.2, color=INK, zorder=5)
        a.text(xo, m_ - hw - 0.012, f'{m_:.2f}', fontsize=6.4, color=INK, ha='center', va='top')
        print('advisory', v, 'mean %.3f ± %.3f' % (m_, hw), 'P mean %.3f' % acc['P'].mean())
    dd = acc['H4'] - acc['H3']; print('paired +%.3f ± %.3f; better %d equal %d worse %d' % (dd.mean(), ss.t.ppf(0.975, len(dd) - 1) * dd.std(ddof=1) / math.sqrt(len(dd)), (dd > 1e-9).sum(), (abs(dd) <= 1e-9).sum(), (dd < -1e-9).sum()))
    a.set_xticks([0, 1]); a.set_xticklabels(['plain\nplaybook', 'ranked\nplaybook'], fontsize=6.8); a.set_xlim(-0.5, 1.5); a.set_ylim(0.6, 1.045); a.set_yticks([0.6, 0.7, 0.8, 0.9, 1.0])
    a.set_ylabel('diagnostic accuracy per seed'); a.tick_params(axis='x', length=0)
    a.text(0.5, 0.635, 'dots and lines: ten seeds;\nblack: mean and 95% CI', fontsize=6.0, color=MUTE, ha='center', va='center', linespacing=1.05)
    tag(a, 'a', x=-0.22, y=1.03)
    # (b) per scenario
    b = fig.add_subplot(gs[1]); scen = sorted(set(r['scenario'] for r in rows), key=lambda s: int(s.split('_')[0][1:]))
    M = np.array([[st.mean(int(r['diag_ok']) for r in rows if r['variant'] == v and r['scenario'] == s) for s in scen] for v in ('H3', 'H4')])
    cm = matplotlib.colors.LinearSegmentedColormap.from_list('adv', ['#c8553d', '#f1c9a5', '#f7f4ee', '#b9d9c4', '#2f7a4d'])
    im = b.imshow(M, cmap=cm, vmin=0, vmax=1, aspect='auto')
    for i in range(2):
        for j in range(len(scen)):
            b.text(j, i, ('%.1f' % M[i, j]) if M[i, j] < 0.999 else '1', ha='center', va='center', fontsize=6.3, color='white' if (M[i, j] < 0.25 or M[i, j] > 0.93) else INK, fontweight='bold' if M[i, j] < 0.999 else 'normal')
    names = {'NORMAL': 'nominal', 'DEGRADED': 'degraded link', 'BLACKOUT': 'blackout', 'LIFT_FAULT': 'lift fault', 'SUBFLOOR_GAP': 'gap below floor', 'SLOW_LINK': 'slow link', 'BURSTY_LOSS': 'bursty loss',
             'GPS_POSITION_FAULT': 'position fault', 'V2V_SPEED_FAULT': 'speed fault', 'PREDECESSOR_NOT_TRACKING': 'predecessor not tracking', 'BLACKOUT_CLOSING': 'blackout, gap closing', 'LEADER_LOSS': 'leader loss',
             'EMV_APPROACH': 'emergency vehicle', 'STRING_AMPLIFICATION': 'amplification', 'RANGE_SENSOR_FAULT': 'range-sensor fault', 'BLIND_FOLLOWER': 'no information', 'JITTER': 'jitter', 'NORMAL_ALL_SIGNALS': 'nominal, all signals'}
    b.set_xticks(range(len(scen))); b.set_xticklabels([names[s.split('_', 1)[1]] for s in scen], rotation=38, ha='right', rotation_mode='anchor', fontsize=6.4)
    b.set_yticks([0, 1]); b.set_yticklabels(['plain\nplaybook', 'ranked\nplaybook'], fontsize=6.8); b.tick_params(length=0)
    for sp in b.spines.values():
        sp.set_visible(False)
    b.set_xticks(np.arange(-0.5, len(scen)), minor=True); b.set_yticks([-0.5, 0.5, 1.5], minor=True); b.grid(which='minor', color='white', lw=1.2); b.tick_params(which='minor', length=0)
    for j, s in enumerate(scen):
        b.text(j, -0.56, s.split('_')[0], ha='center', va='bottom', fontsize=6.0, color=MUTE)
    b.set_position([0.405, 0.50, 0.59, 0.24])
    b.text(0.0, 1.30, 'Share of the ten seeds with the correct fault category, per incident scenario', transform=b.transAxes, fontsize=7.0, color=INK, ha='left', va='bottom')
    b.text(-0.105, 1.30, '(b)', transform=b.transAxes, fontsize=8.5, fontweight='bold', color=INK, ha='left', va='bottom')
    print('scenario names ok:', len(scen), 'cells below one:', [(scen[j].split('_')[0], ['H3', 'H4'][i], round(float(M[i, j]), 2)) for i in range(2) for j in range(len(scen)) if M[i, j] < 0.999])
    return save(fig, 'fig11_advisory')


FIGS = {k[4:]: v for k, v in list(globals().items()) if k.startswith('fig_') and callable(v)}
if __name__ == '__main__':
    for n in (sys.argv[1:] or list(FIGS)):
        FIGS[n]()
