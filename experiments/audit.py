"""Audit all recorded millisecond states without executing or changing the policy."""
import sys,json
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from run import digest,LOCK,verified_env
from lift import support,verdict
def audit(p):
    info=json.loads((p/'run.json').read_text())
    env=verified_env()
    with np.load(p/'trajectory.npz') as f:
        assert digest(LOCK)==info['environment']==f['environment'].item()
        for k in f.files:
            if k!='environment':assert np.isfinite(f[k]).all()
        q,v,c,m,o,u=[f[k] for k in ('qpos','qvel','contacts','metrics','offsets','commands')]
    assert not any(info['warnings']) and info['error'] is None
    assert len(q)==len(v)==len(m)==info['steps']+1 and len(o)==len(q)+1
    assert np.array_equal(q[0],env.data.qpos) and np.array_equal(v[0],env.data.qvel)
    for a in u:env._validate(a)
    assert np.allclose(m[:,0],np.arange(len(m))*.001,atol=1e-9,rtol=0)
    assert np.array_equal(m[:,1],q[:,31]-env.z0)
    assert np.max(abs(np.diff(q[:,29:32],axis=0)-v[1:,28:31]*.001))<1e-9
    pairs=[];passed=[];forces=[]
    for j,row in enumerate(m):
        cs=c[o[j]:o[j+1]]
        f,t=support(cs,55,0)
        assert f==row[2] and t==row[3]
        if verdict(row[1],t,f,j)=='review':passed.append(j)
        pairs.append([int(a+b-55) for a,b in cs[:,:2] if 55 in (a,b) and 0 not in (a,b)])
        forces.append(f)
    assert passed==([len(q)-1] if info['status']=='review' else [])
    k=1+int(np.where(m[:,3])[0][-1])
    report=dict(steps=len(q)-1,first_pass=passed,table_last_ms=k-1,peak_z_m=q[:,31].max(),
        first_contact_ms=next((i for i,x in enumerate(pairs) if x),None),
        air_frames=len(q)-k,air_missing=sum(not x for x in pairs[k:]),
        min_air_fz=min(forces[k:],default=None),air_pairs=sorted(set(tuple(x) for x in pairs[k:])),
        min_air_vz=v[k:,30].min() if k<len(q) else None,peak_vz=v[:,30].max(),
        terminal_pairs=pairs[-1],final_fz=forces[-1],final_z_m=q[-1,31],
        max_depth_mm=-1000*c[:,2].min(initial=0),prior_lift=m[-2,1],final_lift=m[-1,1])
    (p/'audit.json').write_text(json.dumps(report,indent=2)+'\n')
    print(p,report)
if __name__=='__main__':
    for s in sys.argv[1:]:audit(Path(s))
