"""Journal figures (v2), part A: system overview, follower control loop, recorded traces, string-stability analysis.
Every curve comes from a project result file or from the closed-form expressions of the manuscript.
Run:  python3 paper_figures/figs_v2_a.py [overview loop traces string]"""
import sys
from fig_style import *


# ====================================================================== Figure 1: system overview (layers of authority over a platoon drawn to scale)
def fig_overview():
    X0, X1, Y0, Y1 = -13.0, 52.6, -10.3, 30.6
    fig = plt.figure(figsize=(W, W * (Y1 - Y0) / (X1 - X0)))
    a = fig.add_axes([0, 0, 1, 1]); a.set_xlim(X0, X1); a.set_ylim(Y0, Y1); a.set_aspect('equal'); a.axis('off')
    xs = [6.5, 25.1, 43.7]; yc = -1.75                     # vehicles 3, 2, 1: 14 m clear gap = d0 + h v at 20 m/s and h = 0.5 s
    # ---------------- road and vehicles (metres)
    a.add_patch(Rectangle((-1.8, -3.5), 53.8, 7.0, fc='#474c55', ec='none', zorder=1))
    for yy in (-3.2, 3.2):
        a.plot([-1.8, 52.0], [yy, yy], color='#eef0f3', lw=0.8, zorder=2)
    for x0 in np.arange(-0.9, 51, 4.0):
        a.plot([x0, x0 + 1.8], [0, 0], color='#eef0f3', lw=0.7, zorder=2)
    for x in xs[:2]:
        a.add_patch(Wedge((x + 2.3, yc), 14.0, -5.5, 5.5, fc='#58c7b9', ec='none', alpha=0.42, zorder=3))
    for x in xs:
        car_top(a, x, yc)
    a.annotate('', xy=(51.2, 1.75), xytext=(46.6, 1.75), arrowprops=dict(arrowstyle='-|>', lw=0.8, color='#eef0f3', mutation_scale=7), zorder=4)
    a.text(46.2, 1.75, '20 m/s', color='#eef0f3', fontsize=6.3, ha='right', va='center', zorder=4)
    # V2V arcs
    def arc(x0, x1, rad, ls='-', lw=1.1):
        a.add_patch(FancyArrowPatch((x0, yc + 1.0), (x1, yc + 1.0), connectionstyle=f'arc3,rad={rad}', arrowstyle='-|>', mutation_scale=7.5, lw=lw, color='#f0a04b', ls=ls, zorder=8, shrinkA=0, shrinkB=0))
    arc(xs[2] - 1.5, xs[1] + 1.5, 0.50); arc(xs[1] - 1.5, xs[0] + 1.5, 0.50); arc(xs[2] + 0.7, xs[0] - 0.7, 0.44, ls=(0, (4, 2.4)), lw=0.95)
    # dimensions below the road
    yd = -5.5
    def dim(x0, x1, txt):
        a.annotate('', xy=(x1, yd), xytext=(x0, yd), arrowprops=dict(arrowstyle='<|-|>', lw=0.6, color=INK, shrinkA=0, shrinkB=0, mutation_scale=5.5), zorder=7)
        for xx in (x0, x1):
            a.plot([xx, xx], [yd - 0.5, yc - 1.15], color=INK, lw=0.4, zorder=2.5)
        a.text((x0 + x1) / 2, yd - 0.55, txt, ha='center', va='top', fontsize=6.6, color=INK)
    dim(xs[0] + 2.3, xs[1] - 2.3, 'clear gap $d_3$,  target $d_0 + h_3 v_3$')
    dim(xs[1] + 2.3, xs[2] - 2.3, 'clear gap $d_2$,  target $d_0 + h_2 v_2$')
    a.text(xs[0] + 2.0, yd + 0.05, 'vehicle 3', ha='right', va='center', fontsize=6.8, color=INK, fontweight='bold')
    a.text(xs[1], yd + 0.05, 'vehicle 2', ha='center', va='center', fontsize=6.8, color=INK, fontweight='bold')
    a.text(xs[2] - 2.0, yd + 0.05, 'vehicle 1 (leader)', ha='left', va='center', fontsize=6.8, color=INK, fontweight='bold')
    # legend row
    yl = -9.3
    a.add_patch(FancyArrowPatch((-1.0, yl), (2.6, yl), arrowstyle='-|>', mutation_scale=7, lw=1.1, color='#f0a04b'))
    a.text(3.2, yl, 'V2V broadcast: position, speed,\nacceleration, time stamp', fontsize=6.3, color=INK, va='center', linespacing=1.1)
    a.add_patch(FancyArrowPatch((20.6, yl), (24.2, yl), arrowstyle='-|>', mutation_scale=7, lw=0.95, color='#f0a04b', ls=(0, (4, 2.4))))
    a.text(24.8, yl, 'leader acceleration\n(feed-forward)', fontsize=6.3, color=INK, va='center', linespacing=1.1)
    a.add_patch(Wedge((36.8, yl), 3.6, -9, 9, fc='#58c7b9', ec='none', alpha=0.75))
    a.text(41.0, yl, 'range sensor of a follower\n(15 Hz, 40 m range)', fontsize=6.3, color=INK, va='center', linespacing=1.1)
    # ---------------- control layer: one stack per vehicle
    yb0, yb1 = 11.2, 16.2
    for x, ttl, l1, l2 in ((xs[0], 'Control stack of vehicle 3', 'information age $\\rightarrow$ time gap $\\rightarrow$ prediction', '$\\rightarrow$ follower law $\\rightarrow$ envelope $\\rightarrow$ fallback switch'),
                           (xs[1], 'Control stack of vehicle 2', 'information age $\\rightarrow$ time gap $\\rightarrow$ prediction', '$\\rightarrow$ follower law $\\rightarrow$ envelope $\\rightarrow$ fallback switch'),
                           (xs[2], 'Leader', 'speed profile of the run,', 'speed cap of the envelope')):
        block(a, x - 8.3, yb0, 16.6, yb1 - yb0, ttl, (l1, l2), ec=FULL, lw=1.0, ts=7.0, ls=5.9, r=0.5, pitch=1.35)
        wire(a, [(x - 0.9, yb0), (x - 0.9, 3.75)], color=FULL, lw=0.9, ms=6.5, halo=True, z=9)
        wire(a, [(x + 0.9, 3.75), (x + 0.9, yb0)], color=GREY, lw=0.7, ms=5.5, halo=True, z=9)
    a.text(xs[0] - 1.4, 8.6, 'throttle,\nbrake', fontsize=5.9, color=FULL, ha='right', va='center', linespacing=1.05)
    a.text(xs[0] + 1.4, 8.6, 'states,\nmessages, range', fontsize=5.9, color=MUTE, ha='left', va='center', linespacing=1.05)
    # ---------------- supervisors
    ys0, ys1 = 19.0, 23.4
    a.add_patch(FancyBboxPatch((-1.3, ys0 + 0.5), 52.8, ys1 - ys0 - 1.0, boxstyle='round,pad=0.5', fc='white', ec=SS, lw=1.0, zorder=5))
    for x, ttl, l1 in ((xs[0], 'Fault supervisor', 'lift fault: stop; vehicle behind to ACC'), (xs[1], 'Topology supervisor', 'leader loss: election; re-entry; joins'), (xs[2], 'Emergency-vehicle supervisor', 'yield to the vehicle, then re-form')):
        a.text(x, ys1 - 1.45, ttl, ha='center', va='center', fontsize=7.0, fontweight='bold', color=INK, zorder=6)
        a.text(x, ys0 + 1.45, l1, ha='center', va='center', fontsize=5.9, color=MUTE, zorder=6)
        wire(a, [(x - 0.9, ys0), (x - 0.9, yb1)], color=SS, lw=0.9, ms=6.5)
        wire(a, [(x + 0.9, yb1), (x + 0.9, ys0)], color=GREY, lw=0.7, ms=5.5)
    for x in (15.8, 34.4):
        a.plot([x, x], [ys0 + 0.7, ys1 - 0.7], color=LIGHT, lw=0.6, zorder=6)
    a.text(xs[0] - 1.4, 17.6, 'mode\ncommands', fontsize=5.9, color=SS, ha='right', va='center', linespacing=1.05)
    a.text(xs[0] + 1.4, 17.6, 'telemetry', fontsize=5.9, color=MUTE, ha='left', va='center')
    # ---------------- advisory layer
    ya0, ya1 = 26.0, 30.2
    a.add_patch(FancyBboxPatch((-1.3, ya0 + 0.5), 52.8, ya1 - ya0 - 1.0, boxstyle='round,pad=0.5', fc='white', ec=LEARN, lw=1.0, ls=(0, (5, 2)), zorder=5))
    steps = [('Incident record', 'vehicle states, link metrics, faults'), ('Retrieval', 'recovery playbook, ranked'), ('Language model', 'diagnosis and one action'), ('Validator', 'schema and bounds'), ('Audit log', 'proposal next to decision')]
    sx = np.linspace(4.3, 45.9, 5)
    for k, (x, (ttl, l1)) in enumerate(zip(sx, steps)):
        a.text(x, ya1 - 1.4, ttl, ha='center', va='center', fontsize=7.0, fontweight='bold', color=INK, zorder=6)
        a.text(x, ya0 + 1.4, l1, ha='center', va='center', fontsize=5.9, color=MUTE, zorder=6)
        if k < 4:
            xm = (sx[k] + sx[k + 1]) / 2
            a.annotate('', xy=(xm + 0.75, ya1 - 1.4), xytext=(xm - 0.75, ya1 - 1.4), arrowprops=dict(arrowstyle='-|>', lw=0.8, color=LEARN, mutation_scale=6), zorder=6)
    wire(a, [(sx[0], ys1), (sx[0], ya0)], color=GREY, lw=0.7, ls=(0, (1, 1.5)), ms=5.5)
    a.text(sx[0] + 0.6, (ys1 + ya0) / 2, 'telemetry, on events', fontsize=5.9, color=MUTE, ha='left', va='center')
    wire(a, [(sx[3], ya0), (sx[3], ys1)], color=LEARN, lw=0.9, ls=(0, (4, 2)), ms=6.5)
    a.text(sx[3] + 0.6, (ys1 + ya0) / 2, 'proposal: adjudicated by the supervisors', fontsize=5.9, color=LEARN, ha='left', va='center')
    a.text(sx[3] - 0.6, (ys1 + ya0) / 2, 'no path to the actuators', fontsize=5.9, color=LEARN, ha='right', va='center', style='italic')
    # ---------------- layer names on the left
    for y, nm, sub, c in (((ya0 + ya1) / 2, 'ADVISORY', 'on events,\n20–30 s per reply', LEARN), ((ys0 + ys1) / 2, 'SUPERVISORS', 'deterministic', SS),
                          ((yb0 + yb1) / 2, 'CONTROL', 'deterministic,\nevery 2 ms', FULL), (0.6, 'VEHICLES, LINKS', 'multibody vehicles,\nV2V channel model,\nrange-sensor model', INK)):
        a.text(-2.6, y + 0.55, nm, ha='right', va='bottom', fontsize=6.8, fontweight='bold', color=c)
        a.text(-2.6, y + 0.25, sub, ha='right', va='top', fontsize=5.9, color=MUTE, linespacing=1.1)
    return save(fig, 'fig01_overview', pad=0.02)


# ====================================================================== Figure 2: one follower, signal by signal
def fig_loop():
    Xr, Yr = (-0.5, 100.5), (-3.6, 48.0)
    fig = plt.figure(figsize=(W, W * (Yr[1] - Yr[0]) / (Xr[1] - Xr[0])))
    a = fig.add_axes([0, 0, 1, 1]); a.set_xlim(*Xr); a.set_ylim(*Yr); a.axis('off')
    T0, T1, M0, M1, B0, B1 = 33.0, 42.5, 18.0, 27.5, 3.5, 13.0           # rows
    yt, ym, yb = (T0 + T1) / 2, (M0 + M1) / 2, (B0 + B1) / 2
    OR, TE, BL = '#c97414', '#1f8477', FULL
    kw = dict(ts=7.0, ls=6.0)
    block(a, 1.5, T0, 14.5, T1 - T0, 'V2V link', ('delay, loss, period;', 'newest message held'), **kw)
    block(a, 1.5, M0, 14.5, M1 - M0, 'Age statistics', ('mean $\\bar a$, 1-s peak $\\hat a$,', 'spread, arrival gap'), **kw)
    block(a, 1.5, B0, 14.5, B1 - B0, 'Range sensor', ('15 Hz, noise,', 'missed returns'), **kw)
    block(a, 20.5, T0, 15.5, T1 - T0, 'Prediction', ('$\\tilde x = x + v\\,a + \\frac{1}{2}\\dot v\\,a^2$', '$\\tilde v = v + \\dot v\\,a$'), **kw)
    block(a, 20.5, M0, 15.5, M1 - M0, 'Time-gap policy', ('rule $h(\\bar a, \\hat a)$, or', 'learned and monotone'), **kw)
    block(a, 20.5, B0, 15.5, B1 - B0, 'Range tracker', ('$\\alpha$–$\\beta$ filter: gap $\\hat d$', 'and its rate'), **kw)
    block(a, 40.5, T0, 19.5, T1 - T0, 'Follower law', ('$u = k_p e + k_d(\\tilde v - v_i) + k_f\\,\\dot v_1$', 'or string-stable law'), **kw)
    block(a, 40.5, B0, 19.5, B1 - B0, 'Sensor-based ACC', ('$u_A = K_P(\\hat d - d_0 - h_A v_i) + K_D\\,\\dot{\\hat{d}}$', 'time gap $h_A \\geq h$'), **kw)
    block(a, 64.0, T0, 11.5, T1 - T0, 'Envelope', ('speed cap,', 'acceleration ceiling'), **kw)
    a.add_patch(Rectangle((79.0, B0), 9.5, T1 - B0, fc='white', ec=INK, lw=0.8, zorder=5))
    block(a, 91.5, 14.25, 8.5, 17.0, 'Vehicle', ('pedal map,', 'multibody', 'model'), pitch=2.5, **kw)
    # switch glyph and text
    sxc = 83.75
    a.text(sxc, 40.4, 'Fallback', ha='center', va='center', fontsize=7.0, fontweight='bold', color=INK, zorder=6)
    a.text(sxc, 38.2, 'switch', ha='center', va='center', fontsize=7.0, fontweight='bold', color=INK, zorder=6)
    for yy in (33.0, 27.0):
        a.add_patch(Circle((80.9, yy), 0.42, fc='white', ec=INK, lw=0.8, zorder=7))
    a.add_patch(Circle((86.6, 30.0), 0.42, fc='white', ec=INK, lw=0.8, zorder=7))
    a.plot([81.25, 86.25], [32.9, 30.15], color=INK, lw=1.1, zorder=6)
    a.text(80.2, 34.7, 'CACC', fontsize=5.4, color=MUTE, ha='left', va='center', zorder=6)
    a.text(80.2, 25.3, 'ACC', fontsize=5.4, color=MUTE, ha='left', va='center', zorder=6)
    for k, s in enumerate(('to ACC when', 'the link is dark', 'or V2V and', 'sensor disagree;', 'collision guard', 'on the range')):
        a.text(sxc, 21.2 - 2.15 * k, s, ha='center', va='center', fontsize=5.8, color=MUTE, zorder=6)
    # --- V2V-derived signals
    wire(a, [(8.75, 47.4), (8.75, T1)], color=OR)
    a.text(9.9, 45.3, 'messages of the predecessor and of the leader: $x$, $v$, $\\dot v$, time stamp', fontsize=6.2, color=OR, ha='left', va='center')
    wire(a, [(16.0, yt), (20.5, yt)], color=OR); a.text(18.25, yt + 1.0, '$x, v, \\dot v$', fontsize=6.0, color=OR, ha='center', va='bottom')
    wire(a, [(8.75, T0), (8.75, M1)], color=OR); a.text(7.9, 30.4, '$a$', fontsize=6.4, color=OR, ha='right', va='center')
    dot(a, 8.75, 30.4, OR); wire(a, [(8.75, 30.4), (28.25, 30.4), (28.25, T0)], color=OR)
    a.text(18.5, 29.6, 'age $a = t - t_{\\mathrm{stamp}}$', fontsize=6.0, color=OR, ha='center', va='top')
    wire(a, [(16.0, ym), (20.5, ym)], color=OR)
    wire(a, [(36.0, yt), (40.5, yt)], color=OR); a.text(38.25, yt + 1.0, '$\\tilde x, \\tilde v$', fontsize=6.0, color=OR, ha='center', va='bottom')
    wire(a, [(8.75, M0), (8.75, 15.5), (69.75, 15.5), (69.75, T0)], color=OR, lw=0.8)
    dot(a, 69.75, 15.5, OR); wire(a, [(69.75, 15.5), (79.0, 15.5)], color=OR, lw=0.8)
    a.text(70.6, 24.5, 'link\nstate', fontsize=6.0, color=OR, ha='left', va='center', linespacing=1.05)
    a.text(74.6, 16.3, '$a$', fontsize=6.4, color=OR, ha='center', va='bottom')
    # --- time gap
    wire(a, [(36.0, ym), (45.0, ym), (45.0, T0)], color=BL, halo=True); dot(a, 45.0, ym, BL)
    wire(a, [(45.0, ym), (45.0, B1)], color=BL, halo=True)
    a.text(40.5, ym + 0.9, '$h$', fontsize=6.6, color=BL, ha='center', va='bottom')
    # --- sensor-derived signals
    wire(a, [(16.0, yb), (20.5, yb)], color=TE)
    wire(a, [(36.0, yb), (40.5, yb)], color=TE); a.text(38.25, yb + 1.0, '$\\hat d$', fontsize=6.2, color=TE, ha='center', va='bottom')
    dot(a, 38.25, yb, TE); wire(a, [(38.25, yb), (38.25, 1.0), (83.75, 1.0), (83.75, B0)], color=TE, lw=0.8)
    a.text(69.5, 1.5, 'tracked gap and rate: cross-check, guard', fontsize=6.0, color=TE, ha='center', va='bottom')
    wire(a, [(60.0, yb), (79.0, yb)], color=TE); a.text(69.5, yb + 0.9, '$u_A$', fontsize=6.4, color=TE, ha='center', va='bottom')
    # --- command path
    wire(a, [(60.0, yt), (64.0, yt)], color=BL, lw=1.2); a.text(62.0, yt + 1.0, '$u$', fontsize=6.4, color=BL, ha='center', va='bottom')
    wire(a, [(75.5, yt), (79.0, yt)], color=BL, lw=1.2)
    wire(a, [(88.5, ym), (91.5, ym)], color=BL, lw=1.2)
    a.text(90.0, ym + 1.0, '$u$', fontsize=6.4, color=BL, ha='center', va='bottom')
    # --- own state (feedback)
    G = '#6b7380'
    wire(a, [(95.75, 31.25), (95.75, 45.3), (54.0, 45.3), (54.0, T1)], color=G, lw=0.8)
    a.text(75.0, 45.9, 'own state $x_i, v_i$', fontsize=6.0, color=G, ha='center', va='bottom')
    wire(a, [(95.75, 14.25), (95.75, -2.0), (54.0, -2.0), (54.0, B0)], color=G, lw=0.8, halo=True)
    dot(a, 54.0, -2.0, G); wire(a, [(54.0, -2.0), (8.75, -2.0), (8.75, B0)], color=G, lw=0.8)
    a.text(75.0, -1.4, 'own speed $v_i$', fontsize=6.0, color=G, ha='center', va='bottom')
    a.text(31.0, -1.4, 'true gap to the predecessor $d_i$', fontsize=6.0, color=G, ha='center', va='bottom')
    return save(fig, 'fig02_control_loop', pad=0.02)


# ====================================================================== Figure 3: recorded traces of the multibody model
def _runmean(t, y, tc=1.0):
    out = np.zeros_like(y); out[0] = y[0]
    for i in range(1, len(y)):
        al = min(1.0, (t[i] - t[i - 1]) / tc); out[i] = out[i - 1] + al * (y[i] - out[i - 1])
    return out


def fig_traces():
    Lv, d0 = 4.6, 4.0
    fig = plt.figure(figsize=(W, 4.6))
    gs = fig.add_gridspec(3, 2, hspace=0.21, wspace=0.25, left=0.082, right=0.988, top=0.945, bottom=0.085)
    # ---------------- left: the link degrades while the platoon cruises (scripted degradation scenario)
    r = rd('chrono_a_degradation.csv'); t = col(r, 't'); m = (t >= 8) & (t <= 44.9)
    age = col(r, 'infoage3_ms'); abar = _runmean(t, age)
    h3 = col(r, 'h3'); v3 = col(r, 'v3'); g23 = col(r, 'gap23') - Lv
    hlaw = np.clip(0.5 + 7.0 * (abar / 1e3 - 0.10), 0.5, 1.2)
    a0 = fig.add_subplot(gs[0, 0]); a1 = fig.add_subplot(gs[1, 0], sharex=a0); a2 = fig.add_subplot(gs[2, 0], sharex=a0)
    guide(a0, ys=[100, 200])
    a0.plot(t[m], age[m], color='#eeb679', lw=0.6, zorder=2); a0.plot(t[m], abar[m], color='#9c5a0f', lw=1.4, zorder=3)
    a0.text(8.5, 106, '100 ms', fontsize=6.2, color=MUTE, va='bottom'); a0.text(8.5, 206, '200 ms', fontsize=6.2, color=MUTE, va='bottom')
    a0.text(44.6, 150, 'age of the message held by vehicle 3\n(thin: logged; thick: 1-s running mean)', fontsize=6.3, color='#9c5a0f', ha='right', va='top', linespacing=1.1)
    a0.set_ylabel('information age (ms)'); a0.set_ylim(0, 400); a0.set_yticks([0, 100, 200, 300, 400])
    a0.set_title('Link degrades at cruise (delay 50 to 350 ms, loss 2 to 45%); vehicle 3', fontsize=7.3, color=INK, loc='left', pad=4)
    guide(a1, ys=[0.5, 1.2])
    a1.plot(t[m], hlaw[m], color=GREY, lw=3.0, alpha=0.5, solid_capstyle='butt', zorder=2); a1.plot(t[m], h3[m], color=ADAPT, lw=1.3, zorder=3)
    i1 = int(np.argmax(abar >= 100)); i2 = int(np.argmax(abar >= 200))
    for i_, lab, dx, ha_ in ((i1, '$\\bar a$ = 100 ms', 0.5, 'left'), (i2, '$\\bar a$ = 200 ms', -0.5, 'right')):
        a1.plot([t[i_]], [hlaw[i_]], 'o', ms=3.4, mfc='white', mec=INK, mew=0.8, zorder=5)
    a1.text(t[i1], 0.42, '$\\bar a$ = 100 ms', fontsize=6.2, color=INK, ha='center', va='center')
    a1.text(t[i2], 1.285, '$\\bar a$ = 200 ms', fontsize=6.2, color=INK, ha='center', va='center')
    a1.set_ylabel('time gap $h$ (s)'); a1.set_ylim(0.34, 1.36); a1.set_yticks([0.5, 0.75, 1.0, 1.25])
    a1.text(44.6, 1.06, 'time gap in force, vehicle 3\n(grey: AoI law applied to the running mean)', fontsize=6.3, color='#1b7d72', ha='right', va='top', linespacing=1.1)
    tgt = d0 + h3 * v3; stale = tgt + v3 * abar / 1e3
    guide(a2, ys=[10, 20, 30])
    a2.fill_between(t[m], tgt[m], stale[m], color='#f8e6d1', lw=0, zorder=1)
    a2.plot(t[m], tgt[m], color=GREY, lw=1.0, ls=(0, (4, 2)), zorder=2); a2.plot(t[m], stale[m], color='#9c5a0f', lw=0.9, ls=(0, (1.5, 1.5)), zorder=2)
    a2.plot(t[m], g23[m], color=ADAPT, lw=1.3, zorder=3)
    a2.set_ylabel('clear gap (m)'); a2.set_xlabel('time (s)'); a2.set_ylim(8, 31); a2.set_yticks([10, 20, 30])
    a2.text(44.6, 20.6, 'target $d_0 + h\\,v$', fontsize=6.3, color=MUTE, ha='right', va='top')
    a2.text(27.5, 26.3, 'target + $v\\,\\bar a$', fontsize=6.3, color='#9c5a0f', ha='right', va='bottom')
    a2.text(30.6, 23.9, 'measured', fontsize=6.3, color='#1b7d72', ha='left', va='top')
    a0.set_xlim(8, 45)
    print('degradation run: max dh/dt %.3f s/s; final gap %.2f m, target %.2f, target+v*abar %.2f; knees at %.1f s and %.1f s' % (np.max(np.diff(h3[m]) / np.diff(t[m])), g23[m][-1], tgt[m][-1], stale[m][-1], t[i1], t[i2]))
    # ---------------- right: a leader dip on link L4, three variants, same seed
    fx = rd('chrono6_fixed_100ms_10hz_5pct.csv'); ad = rd('chrono6_adaptive_100ms_10hz_5pct.csv'); dc = rd('chrono6_adaptive_dc_100ms_10hz_5pct.csv')
    tt = col(dc, 't'); k = (tt >= 38) & (tt <= 56)
    b0 = fig.add_subplot(gs[0, 1]); b1 = fig.add_subplot(gs[1, 1], sharex=b0); b2 = fig.add_subplot(gs[2, 1], sharex=b0)
    guide(b0, ys=[15, 20])
    b0.plot(tt[k], col(dc, 'v1')[k], color=INK, lw=1.4, label='vehicle 1 (leader)'); b0.plot(tt[k], col(dc, 'v2')[k], color='#3f7fb5', lw=1.1, label='vehicle 2'); b0.plot(tt[k], col(dc, 'v3')[k], color='#9cc4e4', lw=1.1, label='vehicle 3')
    b0.set_ylabel('speed (m/s)'); b0.set_ylim(12, 21); b0.set_yticks([12, 15, 18, 21])
    b0.legend(loc='lower right', fontsize=6.3, handlelength=1.5, borderaxespad=0.1, labelspacing=0.25)
    b0.set_title('Leader dip on link L4 (10 Hz, 100 ms delay, 5% loss); vehicle 3 in (e,f)', fontsize=7.3, color=INK, loc='left', pad=4)
    guide(b1, ys=[15, 20, 25]); guide(b2, ys=[2.5, 5.0])
    for rr, c, lw_ in ((fx, GREY, 1.1), (ad, ADAPT, 1.1), (dc, FULL, 1.3)):
        b1.plot(tt[k], col(rr, 'gap23')[k] - Lv, color=c, lw=lw_)
        b2.plot(tt[k], col(rr, 'gaperr3')[k], color=c, lw=0.9)
    b1.set_ylabel('clear gap (m)'); b1.set_ylim(12, 26.5); b1.set_yticks([15, 20, 25])
    b1.text(38.3, 13.5, 'fixed gap of 0.5 s', fontsize=6.3, color='#7c8288', ha='left', va='center')
    b1.text(38.3, 25.7, 'adaptive gap', fontsize=6.3, color='#1b7d72', ha='left', va='center')
    b1.text(38.3, 19.7, 'adaptive gap and prediction', fontsize=6.3, color=FULL, ha='left', va='center')
    b2.axhline(0, color=INK, lw=0.5)
    b2.set_ylabel('spacing error (m)'); b2.set_xlabel('time (s)'); b2.set_ylim(-1.7, 8.4); b2.set_yticks([0, 2.5, 5.0, 7.5])
    e0 = float(np.mean(col(fx, 'gaperr3')[(tt >= 38) & (tt <= 39.5)])); e1 = float(np.mean(col(dc, 'gaperr3')[(tt >= 38) & (tt <= 39.5)]))
    b2.annotate('', xy=(38.75, e0), xytext=(38.75, e1), arrowprops=dict(arrowstyle='<|-|>', lw=0.6, color=INK, shrinkA=0, shrinkB=0, mutation_scale=5))
    b2.text(39.0, 1.9, 'offset removed\nby prediction', fontsize=6.3, color=INK, ha='left', va='center', linespacing=1.05)
    b2.text(55.8, 7.5, 'without prediction: fixed and adaptive gap', fontsize=6.3, color=MUTE, ha='right', va='center')
    b2.text(51.6, -1.05, 'with prediction', fontsize=6.3, color=FULL, ha='center', va='center')
    b0.set_xlim(38, 56)
    for ax_ in (a0, a1, b0, b1):
        plt.setp(ax_.get_xticklabels(), visible=False)
    for ax_, l in zip((a0, a1, a2, b0, b1, b2), 'abcdef'):
        ax_.text(-0.118, 1.045, f'({l})', transform=ax_.transAxes, fontsize=8.5, fontweight='bold', va='bottom', ha='left', color=INK)
        ax_.yaxis.set_label_coords(-0.098, 0.5)
    ms_ = tt >= 20
    for nm, rr in (('fixed', fx), ('adaptive', ad), ('adaptive+prediction', dc)):
        e = col(rr, 'gaperr3')[ms_]; print('L4 seed 42', nm, 'RMS error %.2f m, mean h3 %.3f, min clear gap %.2f' % (np.sqrt(np.mean(e ** 2)), col(rr, 'h3')[ms_].mean(), (col(rr, 'gap23')[ms_] - Lv).min()))
    print('offset before the dip: without prediction %.2f m, with prediction %.2f m' % (e0, e1))
    return save(fig, 'fig03_traces')


# ====================================================================== Figure 5: string-stability analysis
def fig_string():
    fig = plt.figure(figsize=(W, 2.7))
    gs = fig.add_gridspec(1, 3, wspace=0.44, width_ratios=[1.2, 1.0, 1.0], left=0.07, right=0.985, top=0.86, bottom=0.16)
    a = fig.add_subplot(gs[0]); w = np.logspace(-1.5, 1.1, 3000); tau = 0.41
    lo, hi = math.sqrt(0.4 * 0.5 / tau), math.sqrt((0.4 * 0.5 + 1.4) / tau)
    a.axvspan(lo, hi, color='#f8e3dc', lw=0, zorder=0); a.axhline(1, color=INK, lw=0.5, zorder=1)
    pk = []
    for h, al in ((1.2, 0.45), (0.8, 0.7), (0.5, 1.0)):
        g = np.abs(gamma_baseline(w, h, tau)); a.plot(w, g, color=RISK, lw=1.4, alpha=al, zorder=3); j = int(np.argmax(g)); pk.append((h, w[j], g[j]))
    a.plot(w, 1.0 / np.sqrt(1.0 + (0.5 * w) ** 2), color=SS, lw=1.6, zorder=4)
    for (h, wj, gj), yy in zip(pk[::-1], (1.33, 1.23, 1.13)):
        a.plot([wj, 3.3], [gj, yy], color=RISK, lw=0.4, zorder=2)
        a.text(3.45, yy, f'$h$ = {h} s:  {gj:.3f}', fontsize=6.2, color=RISK, ha='left', va='center')
    a.text(3.45, 1.43, 'baseline law, peak:', fontsize=6.2, color=RISK, ha='left', va='center')
    a.plot([2.35, 1.25], [0.647, 0.44], color=SS, lw=0.4, zorder=2)
    a.text(1.2, 0.40, 'string-stable law,\n$h$ = 0.5 s', fontsize=6.2, color=SS, ha='right', va='top', linespacing=1.05)
    a.text(math.sqrt(lo * hi), 0.04, 'amplification\nband, $h$ = 0.5 s', fontsize=6.0, color='#a8432f', ha='center', va='bottom', linespacing=1.05)
    a.set_xscale('log'); a.set_xlim(w[0], w[-1]); a.set_ylim(0, 1.5); a.set_yticks([0, 0.5, 1.0, 1.5])
    a.set_xlabel('frequency $\\omega$ (rad/s)'); a.set_ylabel('car-to-car gain $|\\Gamma(j\\omega)|$'); tag(a, 'a', x=-0.13, y=1.04)
    print('baseline peaks', [(h, round(float(g), 3)) for h, _, g in pk], 'band', round(lo, 2), round(hi, 2))
    # (b) smallest string-stable gap of the law with measured-acceleration feed-forward
    b = fig.add_subplot(gs[1]); taus = np.linspace(0.05, 0.6, 36); kds = np.linspace(0.5, 3.0, 36)
    Z = np.array([[hmin_ss_a(tt, kd=kk, n=4000) for tt in taus] for kk in kds])
    cf = b.contourf(taus, kds, Z, levels=np.linspace(0.2, 2.0, 19), cmap='YlGnBu', extend='both')
    cs = b.contour(taus, kds, Z, levels=[0.5, 0.75, 1.0, 1.5], colors='white', linewidths=0.6)
    b.clabel(cs, fmt=lambda v: f'{v:g} s', fontsize=5.8, inline_spacing=2, manual=[(0.27, 2.55), (0.50, 2.55), (0.56, 1.62), (0.57, 0.86)])
    hd, hb = hmin_ss_a(0.41), hmin_ss_a(0.41, kd=0.7)
    b.plot([0.41], [1.5], 'o', ms=4.4, mfc='white', mec=INK, mew=0.9, zorder=5); b.plot([0.41], [0.7], 's', ms=3.8, mfc='white', mec=INK, mew=0.9, zorder=5)
    b.annotate(f'design gain:\n{hd:.3f} s', xy=(0.41, 1.5), xytext=(0.155, 1.72), fontsize=6.2, color=INK, ha='center', va='center', linespacing=1.05, arrowprops=dict(arrowstyle='-', lw=0.5, color=INK, shrinkB=2.5))
    b.annotate(f'baseline gain:\n{hb:.2f} s', xy=(0.41, 0.7), xytext=(0.155, 0.80), fontsize=6.2, color=INK, ha='center', va='center', linespacing=1.05, arrowprops=dict(arrowstyle='-', lw=0.5, color=INK, shrinkB=2.5))
    b.set_xlabel('actuator lag $\\tau$ (s)'); b.set_ylabel('derivative gain $k_d$ (s$^{-1}$)'); b.set_xticks([0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    cax = b.inset_axes([0.42, 1.04, 0.58, 0.035]); cb = fig.colorbar(cf, cax=cax, orientation='horizontal', ticks=[0.5, 1.0, 1.5, 2.0])
    cax.xaxis.set_ticks_position('top'); cb.ax.tick_params(labelsize=5.8, length=1.6, pad=0.8); cb.outline.set_linewidth(0.4)
    b.text(0.39, 1.058, '$h_{\\min}$ (s)', transform=b.transAxes, fontsize=6.4, color=INK, ha='right', va='center')
    tag(b, 'b', x=-0.16, y=1.04)
    print('floors', round(hd, 3), round(hb, 3))
    # (c) certificate for a moving gap
    c = fig.add_subplot(gs[2]); rate = [0, 0.01, 0.02, 0.05, 0.1, 0.2]
    gu = [1.0000, 1.0049, 1.0095, 1.0218, 1.0417, 1.0766]; ga = [1.0006, 1.0049, 1.0086, 1.0194, 1.0360, 1.0553]
    guide(c, ys=[2, 4, 6, 8]); c.axhline(0, color=INK, lw=0.5)
    c.plot(rate, [100 * (g - 1) for g in gu], '-o', color=SS, ms=3.4, mfc='white', mew=1.0, lw=1.3)
    c.plot(rate, [100 * (g - 1) for g in ga], '-s', color='#8fbf84', ms=3.2, mfc='white', mew=1.0, lw=1.3)
    c.text(0.088, 6.6, 'feed-forward of\nthe commanded\nacceleration', fontsize=6.2, color=SS, ha='center', va='center', linespacing=1.05)
    c.text(0.152, 2.5, 'feed-forward of\nthe measured\nacceleration', fontsize=6.2, color='#5f9652', ha='center', va='center', linespacing=1.05)
    c.annotate('0.49% at\n0.01 s/s', xy=(0.01, 0.49), xytext=(0.045, 0.62), fontsize=6.2, color=INK, ha='left', va='center', linespacing=1.05, arrowprops=dict(arrowstyle='-', lw=0.5, color=INK, shrinkB=2.5))
    c.set_xlabel('bound on the gap rate $|\\dot h|$ (s/s)'); c.set_ylabel('certified gain above one (%)'); c.set_ylim(-0.5, 8.5); c.set_xlim(-0.008, 0.21)
    c.set_xticks([0, 0.05, 0.1, 0.15, 0.2]); tag(c, 'c', x=-0.16, y=1.04)
    return save(fig, 'fig05_string')


FIGS = {k[4:]: v for k, v in list(globals().items()) if k.startswith('fig_') and callable(v)}
if __name__ == '__main__':
    for n in (sys.argv[1:] or list(FIGS)):
        FIGS[n]()
