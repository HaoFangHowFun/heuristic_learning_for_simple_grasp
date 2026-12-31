"""Fixed-scene lateral lift. Only the clock and four finger targets are needed."""
import numpy as np

P = {'open': 0.12, 'squeeze': -0.002, 'close': 0.26, 'lift': 0.53, 'y': -0.75, 'z': 225}


def smooth(x):
    x = max(0., min(1., x))
    return x*x*(3-2*x)


class Policy:
    def act(self, obs):
        t = round(obs['time'], 3)
        u = np.zeros(28)
        # Integrate a trapezoid sampled at decision midpoints over 470 ms.
        mid = t + .005
        speed = max(0., min(mid/.13, 1., (.47-mid)/.13))
        u[:3] = np.array([.12, P['y']*.001, P['z']*.001-.34])*(speed/.34)
        dt = mid-P['lift']
        u[2] += .5*max(0., min(dt/.13, 1., (.65-dt)/.13))
        # Fold middle and ring. Spread index and little, then close symmetrically.
        prep = smooth(t/.25)
        u[15] = u[19] = .95*prep
        u[12] = (P['open']+P['squeeze'])*smooth((t-.25)/P['close'])-P['open']*prep
        u[25] = -u[12]
        return u
