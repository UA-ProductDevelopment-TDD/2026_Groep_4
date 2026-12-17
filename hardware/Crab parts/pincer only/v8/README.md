# Crab claw v14 (pincer v8)

As v13, with the servo 2 mm further back from the pivot (v13: pivot/finger hub too close to the servo and its
output shaft, they collided). Fingers, gear, pinion teeth and socks did not move. The pinion hub is 2 mm longer
so the pinion still sits on the full spline. Frame 66.8 x 37.3 x 14.8 mm (+2 mm long).

Gap between moving finger and servo: v13 0.7-0.8 mm, v14 1.6-1.8 mm (closed to 55 deg open).
TPU socks rebuilt as clean, smooth solids: a B-spline outline and real 1 mm round edges on the top and bottom,
with no 0.2 mm layer steps any more, so you can print them in any orientation. A 2 mm round can't follow the grip waves
(crest radius 1.07 mm), which is why the edges are 1 mm. Same size (33.0 x 14.7 x 12.0 mm), same spine cavity, cushion, pin hole and vent. About 16k triangles each, watertight.

No overlaps with the frame, pinion, strap or cap. All parts are single, watertight solids.

- `PLA parts/claw14_pla_plate.3mf`: frame, moving finger, pinion, strap, pivot cap (print orientation).
- `claw14_tpu_socks_plate.3mf`: both TPU socks (2 walls, TPU 95A HF, 220-240 C).
- Pinion: standard / tighter (fit 0.0) / looser (fit 0.1) spline bore, spline side down.
- Source: `../../claw_v14.py` + `../../sock_smooth.py`, built with `../../build_claw_v14.py`.
