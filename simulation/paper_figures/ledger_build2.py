"""Second part of the numbers ledger: everything recomputed from the run files (2026-12-02).
Run from the project root:  python3 paper_figures/ledger_build2.py   (reads only; writes paper_figures/ledger.json)"""
import csv, json, glob, os, sys, statistics as st, re
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ledger_env as L
ROOT=L.ROOT; P=os.path.join(ROOT,'paper_figures','ledger.json')
led=json.load(open(P))
def rnd(d,n=3):
    return {k:(round(v,n) if isinstance(v,float) else v) for k,v in d.items()}
# ---- envelope / fallback campaigns
env={}
for tag,f,bc in [('fresh_stress','envelope_study_runs_stress_v3_4arm_seeds301.csv',False),
                 ('fresh_stress_early','envelope_study_runs_stress-early_v3_4arm_seeds301.csv',False),
                 ('fresh_blackout','envelope_study_runs_blackout_v3_4arm_seeds301.csv',False),
                 ('heldout_stress','envelope_study_runs_stress_v3_4arm_seeds201.csv',False),
                 ('heldout_stress_early','envelope_study_runs_stress-early_v3_4arm_seeds201.csv',False),
                 ('heldout_blackout','envelope_study_runs_blackout_v3_4arm_seeds201.csv',False),
                 ('normal_fresh','envelope_study_runs_normal_v3_arms-dcenvacc_seeds301.csv',True),
                 ('dmpc_stress','envelope_study_runs_stress_v3_4arm_dmpc_seeds301.csv',False),
                 ('dmpc_blackout','envelope_study_runs_blackout_v3_4arm_dmpc_seeds301.csv',False),
                 ('consensus_stress','envelope_study_runs_stress_v3_4arm_consensus_seeds301.csv',False),
                 ('consensus_blackout','envelope_study_runs_blackout_v3_4arm_consensus_seeds301.csv',False),
                 ('jitter_fresh','envelope_study_runs_jitter_v3_4arm_seeds301.csv',True)]:
    env[tag]={'file':f,'arms':{k:rnd(v) for k,v in L.summarise(f,by_case=bc).items()}}
for f in sorted(glob.glob(os.path.join(ROOT,'envelope_study_runs_stress_v3_arms-dcacc-dcenvacc_sens-*_seeds301.csv'))):
    b=os.path.basename(f); env['sensor_'+b.split('sens-')[1].split('_seeds')[0]]={'file':b,'arms':{k:rnd(v) for k,v in L.summarise(b).items()}}
led['envelope_campaigns_recomputed']={'note':'min gap = min(min_gap12,min_gap23) per run, centre-to-centre; collision = centre gap < 4.6 m (flag in the CSV); paired differences vs adaptive+dc by seed, Student-t 95 % CI; p5 by linear interpolation (the project console used another percentile rule, so only means, minima, collisions and paired differences are quoted in the paper)','campaigns':env}
# ---- upgrades / refinements
upg={}
for f in sorted(glob.glob(os.path.join(ROOT,'envelope_study_runs_*_upg_v1_seeds301.csv'))+glob.glob(os.path.join(ROOT,'envelope_study_runs_*_ref_v1_seeds301.csv'))):
    b=os.path.basename(f); rows=L.load(b); camp=b.split('envelope_study_runs_')[1].split('_v3_')[0]; pol='ccp' if '_ccp_' in b else 'law'
    arms={}
    for r in rows: arms.setdefault(r['arm'],[]).append(r)
    for arm,g in arms.items():
        mg=[min(float(r['min_gap12']),float(r['min_gap23'])) for r in g]
        ttc=[float(r['min_ttc']) for r in g if r['collision']!='True']
        d={'n':len(g),'coll':sum(r['collision']=='True' for r in g),'gap_min':round(min(mg),2),'gap_mean':round(st.mean(mg),2),
           'ttc_min':round(min(ttc),2),'acc_share_pct':round(100*st.mean(float(r['frac_fb']) for r in g),1),
           'switches_mean':round(st.mean(float(r['fb_switches']) for r in g),1),'jerk':round(st.mean(float(r['rms_jerk3']) for r in g),2)}
        if 'xc_triggers' in g[0]: d['xcheck_runs']=sum(float(r['xc_triggers'] or 0)>0 for r in g)
        if 'corr_events' in g[0]: d['corrected_runs']=sum(float(r['corr_events'] or 0)>0 for r in g)
        if 'frac_guard' in g[0]: d['guard_runs']=sum(float(r['frac_guard'] or 0)>0 for r in g)
        upg[f"{camp}|{pol}|{arm}"]=d
tot={}
for k,d in upg.items():
    arm=k.split('|')[2]; t=tot.setdefault(arm,[0,0]); t[0]+=d['coll']; t[1]+=d['n']
led['fallback_upgrades_recomputed']={'files':'envelope_study_runs_*_upg_v1_seeds301.csv, *_ref_v1_seeds301.csv (seeds 301-320 / 301-310)','rows':upg,'collisions_over_runs_by_arm':tot}
# ---- rare event
re_={}
for f in sorted(glob.glob(os.path.join(ROOT,'results','rare_event_twin_*summary*.json'))):
    d=json.load(open(f)); b=os.path.basename(f)
    e={k:d.get(k) for k in ['sampling','N','delta_m','nominal_model','w_sup','min_clear_min','min_clear_p001','links','collision','min_clear_below_1.5m','near_miss_counts']}
    if d.get('evt'): e['evt']={k:d['evt'].get(k) for k in ['u','xi','sigma','p','endpoint','p_ci95','xi_ci95','q']}
    if d.get('closest'): e['closest_run']=d['closest'][0]
    re_[b]=e
cal=json.load(open(os.path.join(ROOT,'results','rare_event_twin_calibration.json')))
agree=sum(v['agree'] for k,v in cal.items() if isinstance(v,dict)); n=sum(v['n'] for k,v in cal.items() if isinstance(v,dict))
fb=[v for k,v in cal.items() if isinstance(v,dict) and not k.endswith('/none')]
re_['calibration']={'groups':{k:v for k,v in cal.items() if isinstance(v,dict)},'agree':agree,'n':n,'with_fallback_n':sum(v['n'] for v in fb),
                    'with_fallback_max_diff':max(v['max_diff'] for v in fb),'with_fallback_min_diff':min(v['min_diff'] for v in fb),'delta_m':cal['delta_m']}
rep={}; allp=[]
for f in sorted(glob.glob(os.path.join(ROOT,'results','rare_event_replay_*.csv'))):
    rows=list(csv.DictReader(open(f))); c=[float(r['chrono_min_clear']) for r in rows]; t=[float(r['twin_identified_min_clear']) for r in rows]
    sp=[float(r['twin_spread_min_clear']) for r in rows]; d=[a-b for a,b in zip(t,c)]; dv=[float(r['dV']) for r in rows]; ttc=[float(r['chrono_min_ttc']) for r in rows]
    rep[os.path.basename(f)]={'n':len(rows),'chrono_collisions':sum(str(r['chrono_collision']) in ('1','True','true') for r in rows),
        'chrono_clear':[round(min(c),2),round(max(c),2)],'twin_identified':[round(min(t),2),round(max(t),2)],'twin_spread':[round(min(sp),2),round(max(sp),2)],
        'twin_minus_chrono':[round(min(d),2),round(max(d),2),round(st.mean(d),2)],'dV':[round(min(dv),1),round(max(dv),1)],'chrono_min_ttc':[round(min(ttc),2),round(max(ttc),2)],
        'links':sorted(set(r['link'] for r in rows))}
    allp+=list(zip(t,c))
dd=[a-b for a,b in allp]
rep['ALL']={'n':len(allp),'within_delta':sum(x<=1.5 for x in dd),'max_optimism':round(max(dd),3),'mean_diff':round(st.mean(dd),3),'optimistic':sum(x>0 for x in dd),'closest_chrono':round(min(b for a,b in allp),3)}
re_['replays']=rep
worst={}
for f in sorted(glob.glob(os.path.join(ROOT,'results','rare_event_twin_worst_*.json'))):
    w=json.load(open(f)); cl=w['closest']
    worst[os.path.basename(f)]={'runs':w['runs'],'pop':w['pop'],'iters':w['iters'],'spread':w['spread'],'closest_min_clear':min(float(c['min_clear']) for c in cl),
                                'collisions_in_closest':sum(str(c.get('collision','0')) in ('1','True') for c in cl)}
re_['adversarial_search']=worst
rows=list(csv.DictReader(open(os.path.join(ROOT,'importance_sampling_adaptive+dc+env+acc.csv'))))
re_['chrono_importance_sampling']={'n':len(rows),'collisions':sum(r['collision'] in ('1','True','true') for r in rows),'min_clear':min(float(r['min_clear']) for r in rows),
    'L_max':max(float(r['L']) for r in rows),'dV_max':max(float(r['dV']) for r in rows),'frac_L_gt4':sum(float(r['L'])>4 for r in rows)/len(rows),'frac_dV_gt8':sum(float(r['dV'])>8 for r in rows)/len(rows)}
led['rare_event_recomputed']=re_
# ---- curved roads
p2={}
for tag in ['s_curves','s_curves_blackout40-3','hairpins']:
    s=json.load(open(os.path.join(ROOT,f'p2_road_{tag}_summary.json'))); m=json.load(open(os.path.join(ROOT,f'p2_road_{tag}_ss_monitor.json')))
    p2[tag]={'summary':s,'l2':[p['l2_ratio'] for p in m['pairs']],'t_settle_s':m['t_settle_s']}
led['curved_roads_chrono']=p2
# ---- 2x2 ablation, corrected campaign
rows=list(csv.DictReader(open(os.path.join(ROOT,'chrono8_montecarlo_summary_v2.csv'))))
led['ablation_2x2_v2_400runs']={'file':'chrono8_montecarlo_summary_v2.csv; paired CIs from mc_logs/recheck_20261128_222843.txt','seeds':'301-320',
  'rows':[{k:(round(float(r[k]),3) if k not in ('case','mode') else r[k]) for k in ['case','mode','delay_ms','rate_hz','seeds','rms_ge3_mean','rms_ge3_std','min_gap_w_mean','min_gap_w_p5','min_ttc_w_p5','l2_v21_mean','l2_v21_max','l2_v32_mean','l2_v32_max','h3_mean','collisions']} for r in rows],
  'paired_from_log':{'dc_improvement_pct':{'baseline':[46.2,42.2,50.1],'moderate':[48.5,44.3,52.7],'degraded':[52.4,48.0,56.7],'severe':[57.7,53.5,61.9],'high-delay':[67.7,64.4,71.0]},
                     'adaptation_rms_change_pct':{'baseline':[-2.1,-2.7,-1.5],'moderate':[-5.3,-6.2,-4.3],'degraded':[-11.2,-13.1,-9.3],'severe':[-20.9,-24.0,-17.7],'high-delay':[-38.3,-43.2,-33.4]},
                     'adaptive_min_gap_change_vs_fixed_pct':{'baseline':[0.2,0.1,0.3],'moderate':[5.5,5.2,5.7],'degraded':[14.0,13.6,14.5],'severe':[27.7,26.9,28.5],'high-delay':[49.9,48.6,51.2]}}}
json.dump(led,open(P,'w'),indent=1)
print('ledger keys:',list(led.keys()))
print(json.dumps(led['fallback_upgrades_recomputed']['collisions_over_runs_by_arm']))
print(json.dumps(re_['calibration']['agree']), re_['calibration']['n'], re_['calibration']['with_fallback_n'], round(re_['calibration']['with_fallback_max_diff'],3), round(re_['calibration']['with_fallback_min_diff'],3))
print(json.dumps(rep['ALL'])); print(json.dumps(worst)); print(json.dumps(re_['chrono_importance_sampling']))
print(json.dumps(p2['s_curves']['summary'])[:700])
