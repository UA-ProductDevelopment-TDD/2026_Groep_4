# Crab arm shells v7 (Milan 18 Dec 18:57: "claw is very square"): the claw shell is a true egg.
# Outline and height both follow an ellipse along the claw: fat end at the back (servo), narrow end at the mouth (socks).
import bpy, bmesh, os, math
import numpy as np
D = r"C:/Users/milan/Documents/GitHub/2026_Groep_4/hardware/Crab parts/ARM/blender_v4"
exec(open(os.path.join(D, 'shells_v6.py')).read())
EGG = dict(uc=19.0, back=25.0, front=41.0, W=26.5, H=15.0, p=2.15)     # fattest at uc; half lengths to the back / front tips
def egg_stations():
    e = EGG; rows = []
    us = [e['uc'] - e['back'] * math.sin(t) for t in np.linspace(math.radians(86), 0, 8)] + \
         [e['uc'] + e['front'] * math.sin(t) for t in np.linspace(0, math.radians(82), 10)[1:]]
    for u in us:
        L = e['back'] if u < e['uc'] else e['front']
        k = max(1 - (abs(u - e['uc']) / L) ** e['p'], 0.0) ** (1 / e['p'])
        rows.append((u, max(e['W'] * k, 1.5), max(e['W'] * k, 1.5), max(e['H'] * k, 1.2), max(7.0 * k, 1.0)))
    return rows
CLAW = dict(n=2.2, c0=(-2.6, 8.0), st=egg_stations())
