# Crab arm shells v15: shell 2 as a soft PILLOW. v14's loft closed its sections toward the claw, which left a ridge (keel) on the
# claw-side edge and a squared nose. Here the thickness of the skin depends on the distance to the shell's OUTLINE (seen square on
# plate B), with one rounding radius everywhere, so every edge is equally round. Outline = the first sketch: top edge into a round
# nose toward the claw, hollow waist 2.2 mm outside the claw's swing, round belly below. No cuts, no smoothing tricks.
import bpy, bmesh, os, math
import numpy as np
D = r"C:/Users/milan/Documents/GitHub/2026_Groep_4/hardware/Crab parts/ARM/blender_v4"
exec(open(os.path.join(D, 'shells_v14.py')).read())
NOSE_C, NOSE_R = (36.5, 27.5), 8.5
PIL_R, PIL_UP, PIL_DN, A0_15 = 11.0, 13.5, 5.5, 57.0
def outline15(n=24, passes=60):
    """closed-end outline in plate-B coords (a toward the corner, b up along B), from the corner side over the nose and back along the belly."""
    ctl = [(60, 36.5), (52, 36.6), (44, 36.4)]
    ctl += [(NOSE_C[0] + NOSE_R * math.cos(math.radians(p)), NOSE_C[1] + NOSE_R * math.sin(math.radians(p))) for p in (100, 125, 150, 175, 200, 222)]
    ctl += [(32.9, 16.6), (35.3, 9.5), (36.8, 1.5), (38.9, -6.5), (43, -11), (48, -12.6), (54, -11.8), (60, -9.8)]
    P = [np.array(c, float) for c in ctl]; P = [2 * P[0] - P[1]] + P + [2 * P[-1] - P[-2]]; out = []
    for k in range(1, len(P) - 2):
        for t in np.linspace(0, 1, n, endpoint=False): out.append(cr(P[k - 1], P[k], P[k + 1], P[k + 2], t))
    out.append(P[-2]); Q = np.array(out)
    for _ in range(passes): Q[1:-1] = 0.5 * Q[1:-1] + 0.25 * (Q[:-2] + Q[2:])
    return Q
OUT15 = outline15()
def _branches(Q=None):
    Q = OUT15 if Q is None else Q; i = int(Q[:, 0].argmin()); up = Q[:i + 1][::-1].copy(); lo = Q[i:].copy()
    up[:, 0] = np.maximum.accumulate(up[:, 0]); lo[:, 0] = np.maximum.accumulate(lo[:, 0]); return Q[i], up, lo
def top_low(a):
    tip, up, lo = _branches(); return float(np.interp(a, up[:, 0], up[:, 1])), float(np.interp(a, lo[:, 0], lo[:, 1]))
def dist2d(P, Q):
    A = Q[:-1]; AB = Q[1:] - A; L = (AB ** 2).sum(1) + 1e-12
    t = np.clip(((P[:, None, :] - A[None]) * AB[None]).sum(2) / L[None], 0, 1)
    return np.sqrt(((P[:, None, :] - (A[None] + t[..., None] * AB[None])) ** 2).sum(2)).min(1)
def end15():
    tip = _branches()[0]; out = []; t0, l0 = top_low(A0_15)
    for k in range(14):          # centre line: continues the corner stations' line (17.0 at a 57) and eases to the middle of the outline (no kink in the path)
        s_ = (1 - 0.8 ** k) / (1 - 0.8 ** 14); a = A0_15 + (tip[0] - A0_15) * s_; top, low = top_low(a); bc = (top + low) / 2 + (17.0 - (t0 + l0) / 2) * (1 - s_) ** 2
        out.append((a, bc, 6.4 * (1 - s_) ** 1.6, PIL_UP, PIL_DN, top - bc, bc - low))
    return out
def fore_stations15():
    E, N = E_AX; e1 = np.array((0, 1., 0)); e2 = np.array(B_UP)
    return [list(q) for q in START14] + [list(E + a * e1 + b * e2 + h * N) + [ap, am, bp, bm_] for a, b, h, ap, am, bp, bm_ in end15()]
GRID_A1, GRID_B0, GRID_B1, PIL_GAMMA, BLEND_A = 118.0, -18.0, 42.0, 1.0, (60.0, 46.0)
_UG = {}
def poisson15(W=0.0):
    """soap-film dome over the outline (solve lap(u) = -4, u = 0 on the outline; sqrt(u) is a hemisphere over a circle and an ellipse over a strip).
    Smooth everywhere inside: no ridges where the nearest edge changes. Coarse-to-fine Jacobi."""
    if W in _UG: return _UG[W]
    tip, up, lo = _branches(); a_lo = tip[0] - 1.0; u = None; Q = OUT15
    for h, its in ((1.0, 7000), (0.5, 2500), (0.25, 1200)):
        ga = np.arange(a_lo, GRID_A1 + 1e-6, h); gb = np.arange(GRID_B0, GRID_B1 + 1e-6, h); Ag, Bg = np.meshgrid(ga, gb, indexing='ij')
        top = np.interp(ga, up[:, 0], up[:, 1], left=-99, right=up[-1, 1]); low = np.interp(ga, lo[:, 0], lo[:, 1], left=99, right=lo[-1, 1])
        m = (Bg < top[:, None] - W) & (Bg > low[:, None] + W) & (Ag < GRID_A1 - h)
        if W > 0:
            sel = np.where(m & (Ag < 62))
            P = np.stack([Ag[sel], Bg[sel]], 1); d = np.concatenate([dist2d(P[k:k + 3000], Q) for k in range(0, len(P), 3000)]) if len(P) else np.zeros(0)
            m[sel] = d >= W
        if u is None: u = np.zeros(Ag.shape)
        else:
            u = np.kron(u, np.ones((2, 2)))[:Ag.shape[0], :Ag.shape[1]]
            if u.shape != Ag.shape: u = np.pad(u, ((0, Ag.shape[0] - u.shape[0]), (0, Ag.shape[1] - u.shape[1])))
        u = u * m
        for _ in range(its):
            v = np.zeros_like(u); v[1:-1, 1:-1] = 0.25 * (u[:-2, 1:-1] + u[2:, 1:-1] + u[1:-1, :-2] + u[1:-1, 2:]) + h * h; u = v * m
    _UG[W] = (a_lo, 0.25, u); return _UG[W]
def u_at(W, a, b):
    a_lo, h, u = poisson15(W); x = np.clip((np.asarray(a) - a_lo) / h, 0, u.shape[0] - 1.001); y = np.clip((np.asarray(b) - GRID_B0) / h, 0, u.shape[1] - 1.001)
    i = x.astype(int); j = y.astype(int); fx = x - i; fy = y - j
    return u[i, j] * (1 - fx) * (1 - fy) + u[i + 1, j] * fx * (1 - fy) + u[i, j + 1] * (1 - fx) * fy + u[i + 1, j + 1] * fx * fy
def loft_pillow(name, stations, parent, W=0.0, rings=150, NS=32, mat=True):
    set_pose(); S = [np.array(s, float) for s in stations]; P = [S[0]] + S + [S[-1]]; rows = []; U = []
    for i in range(rings):
        u = i / (rings - 1) * (len(S) - 1); k = min(int(u), len(S) - 2); rows.append(cr(P[k], P[k + 1], P[k + 2], P[k + 3], u - k)); U.append(u)
    rows = np.array(rows); C = rows[:, :3]; T = np.gradient(C, axis=0); up = np.array(B_UP, float)
    w = np.clip((np.array(U) - UP_FROM) / 2.0, 0, 1); w = w * w * (3 - 2 * w); T = T - np.outer((T @ up) * w, up)
    E, N = E_AX; E = np.array(E, float); e1 = np.array((0, 1., 0)); e2 = up; Q = OUT15; nst = len(START14); RP = []
    t0, l0 = top_low(A0_15); norm = math.sqrt(2.0) * ((t0 - l0) / 2 - W)
    for r, t, u in zip(rows, T, U):
        t = t / np.linalg.norm(t); A = np.cross(t, up); A /= np.linalg.norm(A); Bv = np.cross(A, t); Bv /= np.linalg.norm(Bv)
        c = r[:3]; ac, bc = (c - E) @ e1, (c - E) @ e2; bp, bm_ = r[5], r[6]; ap, am = r[3] - W, r[4] - W
        if u >= nst - 1:                      # ease from the corner stations' edges onto the exact outline over one station (no kink)
            top, low = top_low(ac); wb = min(u - (nst - 1), 1.0); wb = wb * wb * (3 - 2 * wb); bp, bm_ = (1 - wb) * bp + wb * (top - bc), (1 - wb) * bm_ + wb * (bc - low)
        b0, b1 = -bm_ + W, bp - W
        if W > 0 and u >= nst - 1 and b1 - b0 > 0.2:
            be = np.linspace(b0, b1, 240); ok = np.where(dist2d(np.stack([ac + be * (Bv @ e1), bc + be * (Bv @ e2)], 1), Q) >= W)[0]
            if len(ok) < 2: RP.append(None); continue
            b0, b1 = be[ok[0]], be[ok[-1]]
        if b1 - b0 < (1.0 if W > 0 else 0.05) or (W > 0 and am < 1.5): RP.append(None); continue
        th = np.pi * np.arange(NS + 1) / NS; bj = (b0 + b1) / 2 - (b1 - b0) / 2 * np.cos(th); f = np.sin(th)          # ellipse section
        wq = float(np.clip((BLEND_A[0] - ac) / (BLEND_A[0] - BLEND_A[1]), 0, 1)) if u >= nst - 1 else 0.0; wq = wq * wq * (3 - 2 * wq)
        if wq > 0:
            fp = np.sqrt(np.clip(u_at(W, ac + bj * (Bv @ e1), bc + bj * (Bv @ e2)), 0, None)) / norm
            f = (1 - wq) * f + wq * np.clip(fp, 0, 1.2) ** PIL_GAMMA
        f[0] = f[-1] = 0
        RP.append([c + bj[j] * Bv + ap * f[j] * A for j in range(NS + 1)] + [c + bj[j] * Bv - am * f[j] * A for j in range(NS - 1, 0, -1)])
    best = (0, 0); i = 0                                   # longest run of valid rings
    while i < rings:
        if RP[i] is None: i += 1; continue
        j = i
        while j < rings and RP[j] is not None: j += 1
        if j - i > best[1] - best[0]: best = (i, j)
        i = j
    RR = RP[best[0]:best[1]]; bm = bmesh.new(); ringsv = [[bm.verts.new(p) for p in ring] for ring in RR]; M = 2 * NS
    for i in range(len(RR) - 1):
        for j in range(M): bm.faces.new((ringsv[i][j], ringsv[i][(j + 1) % M], ringsv[i + 1][(j + 1) % M], ringsv[i + 1][j]))
    tipq = _branches()[0]; c0 = np.mean(RR[0], axis=0); c1 = np.mean(RR[-1], axis=0)
    if W == 0: c0 = C[0] - (C[1] - C[0]) * 0.4; c1 = E + tipq[0] * e1 + tipq[1] * e2
    for vs, cc_ in ((ringsv[0], c0), (ringsv[-1], c1)):
        pv = bm.verts.new(cc_)
        for j in range(M): bm.faces.new((vs[j], vs[(j + 1) % M], pv))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    o = mesh_obj(name, bm, bpy.data.collections.get('crab_covers'), parent, Matrix.Identity(4))
    if mat: o.data.materials.append(bpy.data.materials.get('cover'))
    o.modifiers.new('smooth', 'SUBSURF').levels = 1
    for p in o.data.polygons: p.use_smooth = True
    return o
def make_fore15(r_claw=34.4):
    set_pose(); sh = piv('SHOULDER'); cc = cutters_coll('forearm_cutters'); st = fore_stations15()
    outer = loft_pillow('OUTER forearm', st, sh); res = dict(air_to_claw_swing=swing_clearance(outer, r_claw))
    old = bpy.data.objects.get('SHELL forearm')
    if old: bpy.data.objects.remove(old)
    o = bpy.data.objects.new('SHELL forearm', outer.data.copy()); bpy.data.collections['crab_covers'].objects.link(o)
    o.parent = sh; o.matrix_parent_inverse = Matrix.Identity(4); o.matrix_basis = outer.matrix_basis.copy(); o.modifiers.new('smooth', 'SUBSURF').levels = 1
    inner = loft_pillow('SHELL forearm inner', st, sh, W=WALL, mat=False); cut = [inner]
    for i, S in enumerate(slices(world_pts(bpy.data.objects['arm__Plate_B']), 8, axis=1)): cut.append(world_obj(f'cutF B {i}', prism_dir(S, SLIDE, 60), cc, sh))
    for i, S in enumerate(slices(world_pts(bpy.data.objects['arm__Plate_A']), 6)): cut.append(world_obj(f'cutF A {i}', prism_dir(S, SLIDE, 60), cc, sh))
    res.update(finish(o, cut, outer)); res['vox'] = voxel(o, 0.25); return o, res
def build15():
    outers5(); r = {}
    o, r['claw'] = make_claw11(); r['fore'] = make_fore15()[1]; r['upper'] = make_upper5()[1]
    return r
