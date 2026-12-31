from study import *
from itertools import product
def run(g):
    if g=='B':
        batch(g,'調整落點高度與內收量，找出接觸穩定區間',
            [dict(base,z=z,squeeze=s) for z,s in product([204,208,212,216,220,224,228,232],[-.06,-.03,0.,.03,.06,.09])])
    if g=='C':
        batch(g,'調整落點使接觸靠近方塊中線，減少偏轉',
            [dict(base,z=z,squeeze=s,x=x,y=y) for z,s,x,y in
             product([223,225,227],[.005,.02],[-1,0,1],[-1,-.5,0])])
    if g=='D':
        batch(g,'改用食指與無名指側夾，只折起中指',
            [dict(base,z=z,y=y,open=.25,squeeze=s) for z,y,s in
             product([212,219,225,230],[8,10,12],[-.12,-.10,-.08,-.06])],template='ring.py')
    if g=='E':
        batch(g,'縮短接近與夾持時間，測試提前閉指及上提',
            [dict(params(72),prep=.27,reach=.48,ramp=.14,speed=.48,acc=.14,delay=d,close=c,settle=w)
             for d,c,w in product([-.12,-.06,0],[.10,.14,.18,.22,.26],[-.06,-.02,.02,.06])],limit=155)
    if g=='F':
        batch(g,'減小預張角和內收角，讓手指柔和接觸',
            [dict(params(171),open=a,squeeze=s,delay=d,close=c,settle=.01)
             for a,s,(d,c) in product([.065,.09,.115,.14,.165],[-.012,-.006,0,.006],
             [(-.09,.16),(-.13,.23),(-.18,.30)])],limit=150)
    if g=='G':
        batch(g,'利用雙側接觸力決定何時上提，複測 E 的提前起提案例',
            [params(i) for i in range(153,213) if params(i)['settle']<0],limit=155,template='feedback.py')
    if g=='H':
        batch(g,'以中指與無名指外展後內夾，完全省去屈指',
            [dict(params(171),y=0,fold=a,squeeze=s,z=z,delay=0.,close=.18)
             for a,s,z in product([.325,.349], [.18,.22,.26], [225,228,231,234,237])],
             limit=155,template='spread.py')
    if g=='I':
        batch(g,'固定腕速曲線，四個關節完成夾持，簡化時序',
            [dict(open=a,squeeze=s,close=c,lift=l,y=y,z=225)
             for a,s,(c,l),y in product([.12,.15],[-.008,-.006,-.004,-.002,0.],
             [(.26,.53),(.29,.55),(.32,.57)],[-1,-.75])],limit=145,template='simple.py')
    if g=='J':
        batch(g,'延後起提，測試低內收量的穩定夾持時間',
            [dict(open=.14,squeeze=s,close=c,lift=round(.25+c+w,2),y=y,z=225)
             for s,c,w,y in product([-.006,-.004,-.002],[.30,.33,.35],[.02,.04],[-1.,-.85,-.7])],
             limit=145,template='simple.py')
    if g=='K':
        batch(g,'簡化控制器，檢查鄰近手腕落點、閉合量和起提時機',
            [dict(open=.14,squeeze=s,lift=l,y=y,z=z)
             for s,l,y,z in product([-.007,-.006,-.005],[.60,.61],[-1.25,-1.,-.75],[224.5,225.,225.5])],
             limit=150,template='compact.py')
if __name__=='__main__':run(sys.argv[1])
