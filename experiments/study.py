"""Development episodes. One fresh Lift and Policy per trial; append-only ledger."""
import json,sys,time,traceback
from pathlib import Path
E=Path(__file__).resolve().parent
sys.path.insert(0,str(E.parent))
from run import verified_env,Trace,digest,LOCK,load_policy,np,InvalidAction
base=dict(x=0,y=0,z=210,open=.18,squeeze=.04,bias=0,index=0,little=0,fold=.95,
          prep=.32,reach=.7,ramp=.2,delay=.08,close=.3,settle=.1,speed=.32,acc=.16)
def read(name,default=''):
    p=E/name
    return p.read_text() if p.exists() else default
def write(p,x):
    new=p.with_suffix('.tmp')
    new.write_text(json.dumps(x,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    new.replace(p)
def rows():
    return [json.loads(x) for x in read('results.jsonl').splitlines()]
def params(i):
    return json.loads(read(f'{i:03}/params.json'))
def progress(**kwargs):
    meta=json.loads(read('progress.json','{}'))
    meta.update(kwargs)
    write(E/'progress.json',meta)
    return meta
def metrics(out):
    with np.load(out/'trajectory.npz') as f:
        q=f['qpos'];v=f['qvel'];m=f['metrics'];c=f['contacts'];offs=f['offsets']
    hit=((c[:,0]==55)|(c[:,1]==55))&(c[:,0]!=0)&(c[:,1]!=0)
    hands=c[hit]
    counts=np.diff(np.r_[0,hit.astype(int).cumsum()][offs])
    air=np.where(m[:,1]>.001)[0]
    turn=2*np.arccos(np.clip(abs(q[:,32]),0,1))
    return dict(xy=1000*np.linalg.norm(q[:,29:31],axis=1).max(),tilt=np.rad2deg(turn.max()),
        depth=max(0.,-1000*hands[:,2].min(initial=0)),touch=int(np.sum(counts>0)),
        gap=int(np.sum(counts[air]==0)),minF=float(m[air,2].min()) if len(air) else 0.,
        peak=float(np.linalg.norm(hands[:,6:9],axis=1).max(initial=0)),
        vpeak=float(np.linalg.norm(v[:,28:31],axis=1).max()),
        apeak=float(1000*np.linalg.norm(np.diff(v[:,28:31],axis=0),axis=1).max(initial=0)),
        geoms=sorted(set(hands[:,:2].flatten().astype(int).tolist())-{55}),
        desk=int(np.sum((c[:,0]==0)&(c[:,1]!=55))),
        first=int(np.argmax(counts>0)),liftOff=int(air[0]) if len(air) else None)
def trial(out,limit):
    e=verified_env()
    tr=Trace();cmd=[]
    ids=np.flatnonzero((e.model.geom_group==1)|(np.arange(e.model.ngeom)==e.cube))
    start=time.time()
    with (out/'samples.f32').open('wb') as stream:
        def record(env):
            tr.record(env)
            if env.steps%20==0 or env.status!='running' or env.steps==limit*10:
                n=sum(55 in a[:2] and 0 not in a[:2] for a in env.contacts)
                d=env.data
                stream.write(np.r_[d.time,env.z0+env.height,env.max_lift,np.linalg.norm(d.qvel[28:31]),
                    d.qvel[30],n,env.fz,env.on_table,np.c_[d.geom_xpos[ids],d.geom_xmat[ids]].ravel()].astype('<f').tobytes())
                stream.flush()
        record(e)
        error=None
        try:
            phase='policy_error'
            policy=load_policy(out/'policy.py')
            obs=e.observe()
            for _ in range(limit):
                phase='policy_error'
                u=policy.act(obs)
                phase='invalid_action'
                cmd.append(e._validate(u))
                phase='simulation_error'
                obs=e.step(cmd[-1],record)
                if e.status!='running':break
            status='partial' if e.status=='running' else e.status
        except Exception:
            error=traceback.format_exc()
            status=phase
    info=dict(status=status,steps=e.steps,decisions=len(cmd),decision_limit=limit,elapsed_s=time.time()-start,
        z0_m=e.z0,max_lift_m=e.max_lift,final_lift_m=e.height,hand_force_z_N=e.fz,on_table=e.on_table,
        final_contacts=e.contacts.tolist(),warnings=e.data.warning.number.tolist(),error=error,
        environment=digest(LOCK),python=sys.version.split()[0],policy_sha256=digest(out/'policy.py'))
    tr.save(out,cmd)
    write(out/'run.json',info)
    return info
def quality(r):
    if not r['ok']:return (2,-r['h'])
    return (int(r['gap']>0 or r['minF']<=0 or r['desk']>0),
        r['steps']/100+2*r['xy']+.8*r['tilt']+.3*r['peak']+r['apeak']*.1+10*r['depth'])
def batch(group,phase,candidates,limit=220,template='template.py'):
    data=rows()
    for p in candidates:
        t=time.time()
        i=len(data)+1
        meta=json.loads(read('progress.json','{}'))
        start=meta.get('start',t)
        if i>500 or t-start>3590 or meta.get('end'):raise SystemExit('Budget exhausted')
        out=E/f'{i:03}';out.mkdir()
        write(out/'params.json',p)
        (out/'policy.py').write_text(read(template).replace('P = {}  # parameters','P = '+repr(p)))
        progress(start=start,current=i,running=True,phase=group+' · '+phase)
        info=trial(out,limit)
        r=dict(i=i,group=group,h=info['max_lift_m'],steps=info['steps'],ok=info['status']=='review',
            status=info['status'],valid=info['error'] is None,**metrics(out))
        r.update(start=t,finish=time.time(),elapsed=time.time()-t)
        with (E/'results.jsonl').open('a') as f:f.write(json.dumps(r)+'\n')
        data.append(r)
        progress(best=min(data,key=quality)['i'],running=False,**({'end':time.time()} if i==500 else {}))
        print(i,r['status'],r['steps'],round(r['h']*1000,3),*[round(r[k],3) for k in ['xy','tilt','depth','peak','apeak','minF']],r['geoms'],flush=True)
        if not r['valid']:raise RuntimeError(info['error'])
if __name__=='__main__':
    batch('A','食指與小指側夾，折起中指與無名指',[base])
