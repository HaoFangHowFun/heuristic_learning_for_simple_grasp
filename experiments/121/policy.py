"""Lateral grasp. Times in s, offsets in mm, targets in rad."""
import numpy as np

P = {'x': 0, 'y': 10, 'z': 219, 'open': 0.25, 'squeeze': -0.12, 'bias': 0, 'index': 0, 'little': 0, 'fold': 0.95, 'prep': 0.32, 'reach': 0.7, 'ramp': 0.2, 'delay': 0.08, 'close': 0.3, 'settle': 0.1, 'speed': 0.32, 'acc': 0.16}


def smooth(s):
    x = min(1., max(0., s))
    return x*x*(3-2*x)


def pulse(t, length, ramp):
    # Trapezoidal speed with unit area.
    return max(0., min(t/ramp, 1., (length-t)/ramp))/(length-ramp)


class Policy:
    def act(self, obs):
        p = P
        t = round(obs['time'], 3)
        u = np.zeros(28)
        q = u[6:]
        prep = smooth(t/p['prep'])
        close = smooth((t-p['reach']-p['delay'])/p['close'])
        q[9] = prep*p['fold']
        q[6] = -p['open']*prep + (p['open']+p['squeeze']+p['bias'])*close
        q[19] = .20*prep
        q[14] = p['open']*prep - (p['open']+p['squeeze']-p['bias'])*close
        q[[5, 13]] = np.array([p['index'], p['little']])*prep
        u[:3] = np.array([120+p['x'], p['y'], p['z']-340])*.001*pulse(t+.005, p['reach'], p['ramp'])
        dt = t-p['reach']-p['delay']-p['close']-p['settle']
        u[2] += p['speed']*min(1., max(0., (dt+.005)/p['acc']), max(0., (p['acc']+.26/p['speed']-dt-.005)/p['acc']))
        return u
