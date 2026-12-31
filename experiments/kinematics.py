"""Read-only geometry study, separate kinematic data, no integration."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from run import verified_env,mj,np
e=verified_env()
m=e.model
def inspect(angles,ids):
 d=mj.MjData(m)
 d.qpos[7:29]=angles
 mj.mj_forward(m,d)
 for i in ids:
    k=m.geom_dataid[i]
    v=m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k]+m.mesh_vertnum[k]]
    w=(d.geom_xpos[i]-d.qpos[:3]+v@d.geom_xmat[i].reshape(3,3).T)*1000
    print(i,w.min(0).round(1),w.max(0).round(1))
 print('contacts',d.contact.geom)
if __name__=='__main__':
 for angle in [0,.9,1.3]:
    a=np.zeros(22)
    a[[6,19]]=[-.14,.14]
    a[[9,13]]=angle
    inspect(a,[18,20,22,28,30,32,40,42,50,52,54])
