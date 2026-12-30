#!/usr/bin/env python3
"""Verification pass: re-read the numbers printed in the manuscript tables from paper_tables.md and compare them with
values recomputed from the project result files.  Run from the project root:  python3 paper_figures/verify_paper.py"""
import csv, json, os, re, sys, statistics as st
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ledger_env as L

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = L.ROOT
S = open(os.path.join(HERE, 'paper_tables.md'), encoding='utf-8').read()
FAIL = []; NOK = 0


def table(caption_start):
    i = S.index(caption_start)
    j = S.index('\n|', i)
    rows = []
    for line in S[j + 1:].split('\n'):
        if not line.startswith('|'):
            break
        cells = [c.strip() for c in line.strip().strip('|').split('|')]
        if set(''.join(cells)) <= set(':- '):
            continue
        rows.append(cells)
    return rows


def num(x):
    x = x.replace('−', '-').replace(',', '').replace('+', '')
    m = re.findall(r'-?\d+\.?\d*', x)
    return [float(v) for v in m]


def check(label, got, want, tol=0.006):
    global NOK
    ok = len(got) == len(want) and all(abs(a - b) <= tol * max(1.0, 1.0) + 1e-9 for a, b in zip(got, want))
    if ok:
        NOK += 1
    else:
        FAIL.append((label, got, want))


def rd(f):
    return list(csv.DictReader(open(os.path.join(ROOT, f))))


# ---------------- Table 6: ablation
rows = table('**Table 6.**')
v2 = {(r['case'], r['mode']): r for r in rd('chrono8_montecarlo_summary_v2.csv')}
log = open(os.path.join(ROOT, 'mc_logs', 'recheck_20261128_222843.txt')).read()
cases = ['baseline', 'moderate', 'degraded', 'severe', 'high-delay']
blocks = re.split(r'\n  (?=BASELINE|MODERATE|DEGRADED|SEVERE|HIGH-DELAY)', log)[1:]
for r, case, blk in zip(rows[1:], cases, blocks):
    for col, mode in zip((1, 2, 3, 4), ('fixed', 'adaptive', 'fixed+dc', 'adaptive+dc')):
        check(f'T6 {case} {mode}', num(r[col]), [round(float(v2[(case, mode)]['rms_ge3_mean']), 2), round(float(v2[(case, mode)]['rms_ge3_std']), 2)])
    m1 = re.search(r'delay-comp RMS improvement vs fixed: ([\d.]+)% \+/- [\d.]+%  95%CI \[([\d.]+), ([\d.]+)\]', blk)
    m2 = re.search(r'adaptive\+dc vs fixed\+dc\): -([\d.]+)% \+/- [\d.]+%  95%CI \[-([\d.]+), -([\d.]+)\]', blk)
    m3 = re.search(r'min-gap change vs fixed \(whole run\): ([\d.]+)%  95%CI \[([\d.]+), ([\d.]+)\]', blk)
    check(f'T6 {case} dc-impr', num(r[5]), [float(x) for x in m1.groups()], tol=0.051)
    a = [float(x) for x in m2.groups()]
    check(f'T6 {case} adapt-cost', num(r[6]), [a[0], a[2], a[1]], tol=0.051)
    check(f'T6 {case} mingap', num(r[7]), [float(x) for x in m3.groups()], tol=0.051)

# ---------------- Table 8: layers (fresh seeds)
rows = table('**Table 8.**')
files = ['envelope_study_runs_stress_v3_4arm_seeds301.csv', 'envelope_study_runs_stress-early_v3_4arm_seeds301.csv', 'envelope_study_runs_blackout_v3_4arm_seeds301.csv']
arms = ['adaptive+dc', 'adaptive+dc+env', 'adaptive+dc+acc', 'adaptive+dc+env+acc']
k = 1
for f in files:
    summ = L.summarise(f)
    for arm in arms:
        d = summ['all|' + arm]; r = rows[k]; k += 1
        check(f'T8 {f[20:34]} {arm} coll', num(r[2]), [d['coll'], d['n']])
        check(f'T8 {f[20:34]} {arm} mean', num(r[3]), [round(d['gap_mean'], 2)])
        check(f'T8 {f[20:34]} {arm} min', num(r[4]), [round(d['gap_min'], 2)])
        if 'dgap' in d:
            check(f'T8 {f[20:34]} {arm} dgap', num(r[5]), [round(d['dgap'], 2), round(d['dgap_lo'], 2), round(d['dgap_hi'], 2)])
            check(f'T8 {f[20:34]} {arm} better', num(r[6]), [d['better'], d['pairs']])
        check(f'T8 {f[20:34]} {arm} jerk', num(r[7]), [round(d['jerk'], 2)])

# ---------------- Table 9: curved roads
rows = table('**Table 9.**')
for r, tag in zip(rows[1:], ['s_curves', 's_curves_blackout40-3', 'hairpins']):
    s = json.load(open(os.path.join(ROOT, f'p2_road_{tag}_summary.json'))); m = json.load(open(os.path.join(ROOT, f'p2_road_{tag}_ss_monitor.json')))
    rms = [x for x in s['rms_spacing_err_m'] if x is not None]
    hu = lambda x: __import__('math').floor(x * 100 + 0.5) / 100          # round half up, as printed
    check(f'T9 {tag} rms', num(r[1]), [hu(min(rms)), hu(max(rms))])
    check(f'T9 {tag} lat', num(r[2]), [round(max(s['max_lat_err_m']), 2)])
    check(f'T9 {tag} alat', num(r[3]), [round(max(s['max_lat_acc']), 2)])
    check(f'T9 {tag} acc', num(r[4]), [round(max(s['acc_fallback_s']), 2)])
    check(f'T9 {tag} gains', num(r[6]), [p['l2_ratio'] for p in m['pairs']], tol=0.0006)
    log_ = rd(f'p2_road_{tag}.csv')
    g = min(float(q[f'F{j}_gap']) for q in log_ if float(q['t']) >= 15 for j in range(1, 6))
    check(f'T9 {tag} mingap', num(r[5]), [round(g, 1)], tol=0.051)

# ---------------- Table 10: rare events
rows = table('**Table 10.**')
R = os.path.join(ROOT, 'results')
for r, f in zip(rows[1:], ['rare_event_twin_acc3_law_nominal_summary.json', 'rare_event_twin_acc3_ccp_nominal_summary.json', 'rare_event_twin_acc3_law_summary.json',
                           'rare_event_twin_acc3_ccp_summary.json', 'rare_event_twin_none_law_summary.json']):
    d = json.load(open(os.path.join(R, f)))
    check(f'T10 {f[17:30]} N', num(r[2]), [d['N']])
    check(f'T10 {f[17:30]} coll', num(r[3]), [d['collision']['events']])
    check(f'T10 {f[17:30]} below', num(r[4]), [d['min_clear_below_1.5m']['events']])
    if 'none' not in f:
        check(f'T10 {f[17:30]} min', num(r[5]), [round(d['min_clear_min'], 2)])
        check(f'T10 {f[17:30]} <8', num(r[6]), [d['near_miss_counts']['min_clear<8m']])
        ub = d['collision']['upper95_assumption_free']
        got = num(r[7].replace('10^', 'e').replace('^', '').replace(' × ', ''))
        mant = ub / 10 ** int(('%e' % ub).split('e')[1])
        check(f'T10 {f[17:30]} bound', [got[0]], [round(mant, 1)], tol=0.051)
    else:
        p = d['collision']; check('T10 comparator P', [num(r[7])[0], num(r[7])[3], num(r[7])[4]], [round(p['p_nominal'] * 100, 2), round(p['ci95'][0] * 100, 2), round(p['ci95'][1] * 100, 2)])

# ---------------- Table 11: replays
rows = table('**Table 11.**')
for r, f in zip(rows[1:], ['rare_event_replay_acc3_law_nominal_summary.csv', 'rare_event_replay_acc3_ccp_nominal_summary.csv', 'rare_event_replay_worst_acc3_law.csv',
                           'rare_event_replay_worst_acc3_ccp.csv', 'rare_event_replay_worst_acc3_law_identified.csv', 'rare_event_replay_worst_acc3_ccp_identified.csv']):
    q = list(csv.DictReader(open(os.path.join(R, f))))
    c = [float(x['chrono_min_clear']) for x in q]; t = [float(x['twin_identified_min_clear']) for x in q]; d = [a - b for a, b in zip(t, c)]; dv = [float(x['dV']) for x in q]
    check(f'T11 {f[18:40]} dV', num(r[2]), [round(min(dv), 1), round(max(dv), 1)], tol=0.051)
    check(f'T11 {f[18:40]} coll', num(r[3]), [sum(str(x['chrono_collision']) in ('1', 'True', 'true') for x in q)])
    check(f'T11 {f[18:40]} clear', num(r[4]), [round(min(c), 2), round(max(c), 2)])
    check(f'T11 {f[18:40]} diff', num(r[5]), [round(min(d), 2), round(max(d), 2), round(st.mean(d), 2)])
    links = {'moderate': 'L2', 'degraded': 'L3', 'severe': 'L4', 'high-delay': 'L5'}
    want = sorted(links[x['link']] for x in set(tuple(sorted(y.items())) and y['link'] for y in q) and [{'link': l} for l in set(y['link'] for y in q)])
    if sorted(c_.strip() for c_ in r[1].split(',')) != want:
        FAIL.append((f'T11 {f} links', r[1], want))
    else:
        NOK += 1

# ---------------- Table 7: follower laws
rows = table('**Table 7.**')
led = json.load(open(os.path.join(HERE, 'ledger.json')))['follower_laws_common_table']
def rng(s):
    return [float(x) for x in s.split('-')]
for r, key, runs in [(rows[1], 'ss|baseline', 'ss_v2|baseline'), (rows[2], 'ccp|marl', 'ccp_v1|marl'), (rows[3], 'ccp|ccp', 'ccp_v1|ccp'),
                     (rows[8], 'ss|sscacc', 'ss_v2|sscacc'), (rows[9], 'u|sscacc_u', 'sscacc_u_v1|sscacc_u'), (rows[10], 'u2|sscacc_u2', 'sscacc_u2_v1|sscacc_u2')]:
    check(f'T7 {key} h', num(r[1].replace('–', ' ')), rng(led[key]['h']))
    check(f'T7 {key} rms', num(r[2].split('^')[0].replace('–', ' ')), rng(led[key]['rms_own']))
    check(f'T7 {key} sd', num(r[3].replace('–', ' ')), rng(led[key]['sd']))
    check(f'T7 {key} pairs', num(r[4].replace('/', ' ')), led[runs + '|pairs_gt1'][:2])
    check(f'T7 {key} coll', num(r[5].replace('/', ' ')), [led[key]['coll'], led[key]['runs']])
b = rd('montecarlo_strategies_summary.csv')
for r, sname in [(rows[4], 'dmpc'), (rows[5], 'consensus'), (rows[6], 'event'), (rows[7], 'ftc')]:
    v = [float(x['rms_mean']) for x in b if x['strategy'] == sname]
    check(f'T7 {sname} rms', num(r[2].split('^')[0].replace('–', ' ')), [round(min(v), 2), round(max(v), 2)])
    check(f'T7 {sname} coll', num(r[5].replace('/', ' ')), [sum(int(x['collisions']) for x in b if x['strategy'] == sname), sum(int(x['seeds']) for x in b if x['strategy'] == sname)])

print('checks passed:', NOK, '| failed:', len(FAIL))
for f in FAIL:
    print('  FAIL', f)
