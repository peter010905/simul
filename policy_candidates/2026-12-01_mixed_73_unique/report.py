"""Publish separate benchmark and per-version gates from observed score receipts."""
from protocol import all_gates

def summary(jobs, scores):
    replaced={j['replaces'] for j in jobs if 'replaces' in j}
    versions={}
    for v in sorted({j['version'] for j in jobs}):
        counts={}
        qualified=True
        for phase,required in [('development',8),('confirmation',16),('blind',16)]:
            panel=[j for j in jobs if j['phase']==phase and j['version']==v and j['seed'] not in replaced]
            results=[scores[str(j['seed'])] for j in panel if str(j['seed']) in scores]
            valid=[r for r in results if not r.get('infra_error')]
            n=sum(all_gates(r) for r in valid)
            counts[phase]=dict(planned=len(panel),scored=len(valid),strict=sum(bool(r['strict_pass'] and r['raw_strict_pass']) for r in valid),
                               pass_all=n,unadjudicated=len(results)-len(valid))
            qualified &= n==len(panel)==required
        versions[v]=dict(phases=counts,qualified=qualified)
    return versions
