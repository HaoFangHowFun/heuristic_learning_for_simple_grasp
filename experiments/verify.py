"""Read-only checks of archived trials. Does not run the controller."""
from study import *
def same(a,b):
    with np.load(E/a/'trajectory.npz') as f,np.load(E/b/'trajectory.npz') as g:
        assert f.files==g.files and all(np.array_equal(f[k],g[k]) for k in f.files)
        return f.files
if __name__=='__main__':
    a=rows()
    meta=json.loads(read('progress.json'))
    assert len(a)==500 and meta['end']-meta['start']<3600
    best=min(a,key=quality)['i']
    assert best==meta['best']
    freeze=E.parent/'freeze'
    assert digest(freeze/'nominal/policy.py')==digest(E/f'{best:03}/policy.py')==json.loads((freeze/'manifest.json').read_text())['sha256']
    print('initial equality',same('001','002'))
    print('frozen equality',same(f'{best:03}','final'))
    errors=0
    for i,r in enumerate(a,1):
        p=E/f'{i:03}'
        info=json.loads((p/'run.json').read_text())
        assert i==r['i'] and info['policy_sha256']==digest(p/'policy.py')
        assert info['environment']==digest(LOCK) and info['status']==r['status']
        assert not any(info['warnings']) and info['error'] is None
        with np.load(p/'trajectory.npz') as f:
            q,m,c,o,u=[f[k] for k in ('qpos','metrics','contacts','offsets','commands')]
            assert f['environment'].item()==digest(LOCK)
            assert len(q)==len(m)==r['steps']+1 and len(u)==info['decisions']
            assert np.allclose(m[:,0],np.arange(len(m))*.001,atol=1e-9,rtol=0)
            assert np.array_equal(m[:,1],q[:,31]-.025) and r['h']==m[:,1].max()
            assert all(np.isfinite(f[k]).all() for k in f.files if k!='environment')
            hit=(m[:,1]>=.2)&(m[:,2]>0)&(m[:,3]==0)
            assert not hit[:-1].any() and hit[-1]==r['ok']
            assert len(c)==o[-1] and np.all(np.diff(o)>=0)
            cf=np.where(c[:,0]==55,-c[:,8],c[:,8])*(((c[:,0]==55)|(c[:,1]==55))&(c[:,0]!=0)&(c[:,1]!=0))
            assert np.allclose(m[:,2],np.diff(np.r_[0.,cf.cumsum()][o]),atol=1e-8,rtol=0)
            if r['ok']:
                k=np.flatnonzero(m[:,3])[-1]+1
                if np.min(m[k:,2])<=0:
                    errors+=1
                    print("inspect initial separation", i,k,np.where(m[k:,2]<=0)[0]+k,m[k:,2].min())
            raw=np.fromfile(p/'samples.f32',dtype='<f').reshape(-1,356)
            assert np.array_equal(raw[:,0],m[np.unique(np.r_[0:len(q):20,len(q)-1]),0].astype('f'))
            assert np.allclose(raw[-1,1],q[-1,31])
    print('records',len(a),'review',sum(r['ok'] for r in a),'partial',sum(r['status']=='partial' for r in a))
    print('steps',sum(r['steps'] for r in a),'elapsed',meta['end']-meta['start'])
    print('review with nonpositive support after final table contact',errors)
