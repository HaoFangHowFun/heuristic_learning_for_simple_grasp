"""Lateral grasp. Times in s, offsets in mm, targets in rad."""
import numpy as np

P = {}  # parameters


def smooth(s):
    x = min(1., max(0., s))
    return x*x*(3-2*x)


def pulse(t, length, ramp):
    # Trapezoidal speed with unit area.
    return max(0., min(t/ramp, 1., (length-t)/ramp))/(length-ramp)


class Policy:
    trigger = None

    def act(self, obs):
        p = P
        t = round(obs['time'], 3)
        u = np.zeros(28)
        q = u[6:]
        prep = smooth(t/p['prep'])
        close = smooth((t-p['reach']-p['delay'])/p['close'])
        q[[9, 13]] = prep*p['fold']
        q[6] = -p['open']*prep + (p['open']+p['squeeze']+p['bias'])*close
        q[19] = p['open']*prep - (p['open']+p['squeeze']-p['bias'])*close
        q[[5, 18]] = np.array([p['index'], p['little']])*prep
        u[:3] = np.array([120+p['x'], p['y'], p['z']-340])*.001*pulse(t+.005, p['reach'], p['ramp'])
        if self.trigger is None:
            sides = [0., 0.]
            for a,b,_,x,y,z,fx,fy,*_ in obs['contacts']:
                if a == 55 and b != 0:
                    sides[int(y > 0)] += abs(fy)
                elif b == 55 and a != 0:
                    sides[int(y > 0)] += abs(fy)
            if min(sides) >= .8 and t >= p['reach']+p['delay']+p['close']+p['settle']:
                self.trigger = t
        if self.trigger is None:
            return u
        dt = t-self.trigger
        u[2] += p['speed']*min(1., max(0., (dt+.005)/p['acc']), max(0., (p['acc']+.26/p['speed']-dt-.005)/p['acc']))
        return u
