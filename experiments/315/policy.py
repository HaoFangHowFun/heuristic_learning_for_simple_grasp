"""Lateral grasp. Times in s, offsets in mm, targets in rad."""
import numpy as np

P = {'x': 0, 'y': 0, 'z': 231, 'open': 0.18, 'squeeze': 0.26, 'bias': 0, 'index': 0, 'little': 0, 'fold': 0.325, 'prep': 0.27, 'reach': 0.48, 'ramp': 0.14, 'delay': 0.0, 'close': 0.18, 'settle': 0.02, 'speed': 0.48, 'acc': 0.14}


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
        q[10] = -p['fold']*prep + (p['fold']-p['squeeze'])*close
        q[14] = -q[10]
        q[6] = -.20*prep
        q[19] = .20*prep
        q[[5, 18]] = np.array([p['index'], p['little']])*prep
        u[:3] = np.array([120+p['x'], p['y'], p['z']-340])*.001*pulse(t+.005, p['reach'], p['ramp'])
        dt = t-p['reach']-p['delay']-p['close']-p['settle']
        u[2] += p['speed']*min(1., max(0., (dt+.005)/p['acc']), max(0., (p['acc']+.26/p['speed']-dt-.005)/p['acc']))
        return u
