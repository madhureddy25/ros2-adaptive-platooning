"""Recompute the envelope / fallback campaign statistics used in the paper from the run CSVs."""
import csv, math, statistics as st, json, sys, os
from scipy import stats as ss
ROOT=os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
def load(f): return list(csv.DictReader(open(os.path.join(ROOT,f))))
def p5(v):
    v=sorted(v); n=len(v)
    if n==0: return float('nan')
    k=(n-1)*0.05; lo=int(math.floor(k)); hi=min(lo+1,n-1); return v[lo]+(v[hi]-v[lo])*(k-lo)
def ci(d):
    n=len(d); m=st.mean(d); s=st.stdev(d) if n>1 else 0.0
    h=ss.t.ppf(0.975,n-1)*s/math.sqrt(n) if n>1 else 0.0
    return m,m-h,m+h
def summarise(f, ref='adaptive+dc', by_case=False):
    rows=load(f); out={}
    A=lambda r: r.get('arm') or r['mode']
    keyf=(lambda r:(r['case'],A(r))) if by_case else (lambda r:('all',A(r)))
    groups={}
    for r in rows: groups.setdefault(keyf(r),[]).append(r)
    for (case,arm),g in groups.items():
        mg=[min(float(r['min_gap12']),float(r['min_gap23'])) for r in g]
        coll=sum(r['collision']=='True' for r in g)
        ttc=[float(r['min_ttc']) for r in g if r['collision']!='True']
        d={'n':len(g),'coll':coll,'gap_mean':st.mean(mg),'gap_p5':p5(mg),'gap_min':min(mg),'ttc_p5':p5(ttc),
           'jerk':st.mean(float(r['rms_jerk3']) for r in g),'v1':st.mean(float(r['mean_v1']) for r in g),
           'fb_pct':100*st.mean(float(r['frac_fb']) for r in g)}
        refg={r['seed']:r for r in groups.get((case,ref),[])}
        if arm!=ref and refg:
            dd=[];better=0
            for r in g:
                if r['seed'] in refg:
                    a=min(float(r['min_gap12']),float(r['min_gap23'])); b=min(float(refg[r['seed']]['min_gap12']),float(refg[r['seed']]['min_gap23']))
                    dd.append(a-b); better+= (a>b)
            m,lo,hi=ci(dd); d.update({'dgap':m,'dgap_lo':lo,'dgap_hi':hi,'better':better,'pairs':len(dd)})
        out[f"{case}|{arm}"]=d
    return out
if __name__=='__main__':
    res={}
    for f in sys.argv[1:]:
        by_case = ('normal' in f) or ('jitter' in f)
        res[f]=summarise(f,by_case=by_case)
        print('==',f)
        for k,d in res[f].items():
            s=f"  {k:38s} n={d['n']:3d} coll={d['coll']} gap_mean={d['gap_mean']:.2f} p5={d['gap_p5']:.2f} min={d['gap_min']:.2f} ttc_p5={d['ttc_p5']:.2f} jerk={d['jerk']:.2f} v1={d['v1']:.2f} fb={d['fb_pct']:.1f}%"
            if 'dgap' in d: s+=f" | dGap={d['dgap']:+.2f} [{d['dgap_lo']:+.2f},{d['dgap_hi']:+.2f}] better {d['better']}/{d['pairs']}"
            print(s)
