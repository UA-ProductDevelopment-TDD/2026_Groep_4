"""
Bittle X crab - belly camera + XIAO ESP32S3 Sense holder (snap-on saddle)
Coordinate frame = Petoi Bittle_BatteryTrack.stl frame:
  x = lateral  (-x = dog's LEFT legs = crab FRONT, camera side)
  y = up       (plate underside y=1.89, plate top y=3.79, battery bottom y=-12.21)
  z = body axis
Units: mm.  Print in PETG, lying on its side (the -z face on the bed).
"""
import math
import cadquery as cq

# ---------------- parameters ----------------
# reference geometry (from Petoi STL)
PLATE_BOT, PLATE_TOP = 1.89, 3.79
TAB_HALF = 2.0            # tab on slot outer edge spans z = +-2.0, x 21.5..24.0
BATT_BOT = -12.21
SLOT_OUT = 24.03          # slot outer edge |x|

# saddle floor
FLOOR_T = 2.0
FLOOR_GAP = 0.3           # under battery
FLOOR_TOP = BATT_BOT - FLOOR_GAP
FLOOR_BOT = FLOOR_TOP - FLOOR_T
FLOOR_X = 23.7            # |x| of floor ends (finger outer face)
FLOOR_Z = 10.5            # floor half width along body

# snap fingers (2 per side, straddling the tab)
FING_X0, FING_X1 = 20.2, 23.7     # |x| range (battery rim at 19.74, slot edge 24.03)
FING_Z0, FING_T = 2.3, 1.8        # inner face |z|, thickness in z
CATCH_Y = PLATE_TOP + 0.3         # barb underside height at the tab edge (z=TAB_HALF)
BARB_TIP_Z = 0.6                  # barb reaches to |z| = 0.6 (1.4 mm over the tab)
CATCH_ANGLE = 45.0                # deg from horizontal: 45 = pull-off release, steeper = stronger
ENTRY_ANGLE = 30.0                # deg from vertical for the lead-in ramp

# camera (OV5640 placeholder - update when datasheet arrives)
CAM_TILT = 25.0           # deg from vertical, tilted toward crab front (-x)
CAM_BLOCK = 7.6           # square lens-holder block (pocket size, incl. clearance)
CAM_DEPTH = 3.5           # block depth along optical axis
CAM_WALL = 1.2
CAM_BACK = 1.2
CAM_C = (-29.2, -3.4)     # block back-face centre (x, y): as high as the body rail allows
CHEEK_T = 1.2

# XIAO ESP32S3 Sense (21 x 17.8, stack ~8 mm without pins)
# Sense board faces UP (toward the saddle), camera connector at the board end facing the camera (-x),
# header pins point down. Board sits under the crab-back half, tilted up toward the outside.
XIAO_L, XIAO_W, XIAO_STACK = 21.0, 17.8, 8.0
XIAO_CLR = 0.25
XIAO_TILT = 7.0           # deg, outer end raised (max that still clears the floor corner)
RIBBON_GAP = 1.5          # gap floor-underside -> top of Sense components (ribbon runs here)
RIBBON_L = 61.0           # free ribbon length camera block -> connector (from your caliper photo)
RIBBON_SLACK = 4.0        # extra ribbon left as slack
CONN_IN = 0.8             # connector entry distance from the board end
XIAO_WALL = 1.35
HOOK_IN, HOOK_T, HOOK_LEN = 0.8, 1.0, 1.4

# ---------------- helpers ----------------
def prism_xy(pts, z0, z1):
    return cq.Workplane("XY", origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0)

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def prism_zy(pts, x0, x1):
    """polygon in (z, y) extruded along x"""
    wp = cq.Workplane("YZ", origin=(x0, 0, 0)).polyline([(y, z) for z, y in pts]).close()
    solid = wp.extrude(x1 - x0)          # YZ plane normal = +x
    return solid

# ---------------- floor ----------------
part = box(-24.1, FLOOR_X, FLOOR_BOT, FLOOR_TOP, -FLOOR_Z, FLOOR_Z)

# ---------------- snap fingers ----------------
dz = FING_Z0 - BARB_TIP_Z
catch_rise = dz * math.tan(math.radians(CATCH_ANGLE))
y0 = CATCH_Y - (FING_Z0 - TAB_HALF) * math.tan(math.radians(CATCH_ANGLE))   # barb starts on finger face
y1 = y0 + catch_rise                                                         # barb tip underside
y2 = y1 + 0.3                                                                 # small flat
y3 = y2 + dz / math.tan(math.radians(ENTRY_ANGLE))                            # lead-in back to finger face
zf1 = FING_Z0 + FING_T
finger_prof = [(FING_Z0, FLOOR_TOP), (zf1, FLOOR_TOP), (zf1, y3), (FING_Z0, y3),
               (BARB_TIP_Z, y2), (BARB_TIP_Z, y1), (FING_Z0, y0)]
for sx in (-1, 1):
    xa, xb = sorted((sx * FING_X0, sx * FING_X1))
    for sz in (-1, 1):
        prof = [(sz * z, y) for z, y in finger_prof]
        part = part.union(prism_zy(prof, xa, xb))

# ---------------- camera tube + cheeks ----------------
a = math.radians(CAM_TILT)
ax_ = (-math.sin(a), -math.cos(a))          # optical axis (down, toward crab front)
e1 = (math.cos(a), -math.sin(a))            # in-plane, toward battery
def cam_pt(s, t):
    return (CAM_C[0] + s * e1[0] + t * ax_[0], CAM_C[1] + s * e1[1] + t * ax_[1])
h = CAM_BLOCK / 2 + CAM_WALL
tf = CAM_DEPTH - 0.3                        # tube front (block sticks out 0.3 so the lens clears)
tube_outline = [cam_pt(-h, -CAM_BACK), cam_pt(h, -CAM_BACK), cam_pt(h, tf), cam_pt(-h, tf)]
tube = prism_xy(tube_outline, -h, h)
pocket = prism_xy([cam_pt(-CAM_BLOCK / 2, 0), cam_pt(CAM_BLOCK / 2, 0),
                   cam_pt(CAM_BLOCK / 2, tf + 1), cam_pt(-CAM_BLOCK / 2, tf + 1)],
                  -CAM_BLOCK / 2, CAM_BLOCK / 2)
fpc_hole = prism_xy([cam_pt(-0.5, -CAM_BACK - 1), cam_pt(CAM_BLOCK / 2, -CAM_BACK - 1),
                     cam_pt(CAM_BLOCK / 2, 0.1), cam_pt(-0.5, 0.1)], -3.0, 3.0)
# cheeks: tube sides down to the floor (outboard of the fingers, x <= -24.1)
cheek_prof = [(-23.9, FLOOR_BOT), (-23.9, cam_pt(h, -CAM_BACK)[1]), cam_pt(h, -CAM_BACK),
              cam_pt(-h, -CAM_BACK), cam_pt(-h, tf), (-26.8, FLOOR_BOT)]
cheeks = prism_xy(cheek_prof, h, h + CHEEK_T).union(prism_xy(cheek_prof, -h - CHEEK_T, -h))
# floor tongue under the cheeks
tongue = box(-26.8, -24.0, FLOOR_BOT, FLOOR_TOP, -h - CHEEK_T, h + CHEEK_T)
part = part.union(tube).union(cheeks).cut(pocket).cut(fpc_hole)

# ---------------- ribbon length -> XIAO position ----------------
def _d(p, q): return math.hypot(p[0] - q[0], p[1] - q[1])
_p0 = cam_pt(1.6, -CAM_BACK - 0.2)                 # leaves the camera back
_p1 = cam_pt(h + 0.3, -CAM_BACK - 0.2)             # round the inner-back corner of the tube
_p2 = cam_pt(h + 0.3, tf)                          # down the inner face of the tube
_w = (-24.1, FLOOR_BOT - 0.3)                      # wrap round the floor edge
CAM_RIBBON = _d(_p0, _p1) + _d(_p1, _p2) + _d(_p2, _w) + 1.5
X_ENTRY = -24.1 + (RIBBON_L - RIBBON_SLACK - CAM_RIBBON)
XIAO_X0 = X_ENTRY - CONN_IN                        # board end at the connector

# ---------------- XIAO cradle (local frame: u along board, d down into the stack) ----------------
th = math.radians(XIAO_TILT)
u_ = (math.cos(th), math.sin(th)); n_ = (math.sin(th), -math.cos(th))
yt = FLOOR_BOT - RIBBON_GAP                        # top of Sense components at the connector end
def xp(u, d): return (XIAO_X0 + u * u_[0] + d * n_[0], yt + u * u_[1] + d * n_[1])
L0, L1 = -XIAO_CLR, XIAO_L + XIAO_CLR
wz0 = XIAO_W / 2 + XIAO_CLR
D_PCB = XIAO_STACK                                 # underside of the XIAO PCB
wall_prof = [xp(L0 - XIAO_WALL, -12), xp(L1, -12), xp(L1, D_PCB + HOOK_T), xp(L0 - XIAO_WALL, D_PCB + HOOK_T)]
for sz in (-1, 1):
    z0, z1 = sorted((sz * wz0, sz * (wz0 + XIAO_WALL)))
    part = part.union(prism_xy(wall_prof, z0, z1))
    hz0, hz1 = sorted((sz * (wz0 - HOOK_IN), sz * (wz0 + 0.01)))
    for ua in (L0, L1 - HOOK_LEN):
        hook = [xp(ua, D_PCB), xp(ua + HOOK_LEN, D_PCB), xp(ua + HOOK_LEN, D_PCB + HOOK_T), xp(ua, D_PCB + HOOK_T)]
        part = part.union(prism_xy(hook, hz0, hz1))
# connector-end stop: below the Sense top so the ribbon passes over it into the connector
stop = [xp(L0 - XIAO_WALL, 2.5), xp(L0, 2.5), xp(L0, D_PCB + HOOK_T), xp(L0 - XIAO_WALL, D_PCB + HOOK_T)]
part = part.union(prism_xy(stop, -wz0 - XIAO_WALL, wz0 + XIAO_WALL))
# trim the cradle walls so nothing rises above the floor top (fingers |z|<4.6 and camera x<-24 untouched)
for sz in (-1, 1):
    z0, z1 = sorted((sz * 4.6, sz * 60))
    part = part.cut(box(-24.0, 60, FLOOR_TOP, 60, z0, z1))

# ribbon straps under the floor (thread the loose connector end through)
for sx in (-20.0, -13.0):
    part = part.union(box(sx, sx + 2.5, FLOOR_BOT - RIBBON_GAP - 1.0, FLOOR_BOT - RIBBON_GAP, -5.6, 5.6))
    for sz in (-1, 1):
        z0, z1 = sorted((sz * 5.6, sz * 6.6))
        part = part.union(box(sx, sx + 2.5, FLOOR_BOT - RIBBON_GAP - 1.0, FLOOR_BOT + 0.01, z0, z1))

# round the floor edge the ribbon wraps around
part = part.edges(cq.selectors.NearestToPointSelector((-24.1, FLOOR_BOT, 0))).fillet(0.9)

if __name__ == "__main__":
    import sys
    out = sys.argv[1] if len(sys.argv) > 1 else "."
    cq.exporters.export(part, f"{out}/Bittle_belly_cam_holder.step")
    cq.exporters.export(part, f"{out}/Bittle_belly_cam_holder.stl", tolerance=0.02, angularTolerance=0.1)
    bb = part.val().BoundingBox()
    print("bbox", round(bb.xmin, 2), round(bb.xmax, 2), round(bb.ymin, 2), round(bb.ymax, 2), round(bb.zmin, 2), round(bb.zmax, 2))
    print("cam ribbon", round(CAM_RIBBON,1), "x_entry", round(X_ENTRY,1), "board x", round(XIAO_X0,1), round(xp(XIAO_L,0)[0],1)); print("volume cm3", round(part.val().Volume() / 1000, 2), "barb y0/y1/y3", round(y0, 2), round(y1, 2), round(y3, 2))
