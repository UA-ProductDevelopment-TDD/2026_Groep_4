"""Arm v7 (Milan 17 Dec, after the first powered test): same parts as arm_v6, elbow moved in.
DX: plate A shorter (elbow toward the body), DY: elbow 30 mm toward the nose along plate B (weight nearer the
shoulder). Crab-stance sweep check (shoulder -18..80, elbow 0..180) vs legs/body: >= 13 mm at DX 22, 17.6 at DX 16."""
import numpy as np
import arm_v4 as A4
DX, DY = 19.0, 30.0
A4.E_REST += np.array([DX, DY, 0.0])       # in place: arm_v6 shares this array
A4.E_GRAB += np.array([DX, DY, 0.0])
import arm_v6 as A
assert A.E_REST is A4.E_REST
plate_a, plate_b, elbow_servo = A.plate_a, A.plate_b, A4.elbow_servo
