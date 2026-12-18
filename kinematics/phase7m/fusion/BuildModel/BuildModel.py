"""BuildModel - builds the 1:5.5 wind-tunnel model (Phase 7m, design from phase7/current_design.json) in a NEW Fusion design.

Reads ../../geometry scripts/fus_data.json (made by export_fus_all.py). Every part is a flat outline extruded along the span (z).
Settings below:
  INCLUDE_FASTENERS  False = no pins, bolt heads, nuts or spacers (holes stay). Good for ANSYS. True = full hardware.
  POSES              None = every pose in the data file (-2, 0, 10, 20, 30 deg), or a list such as [0] or [0, 30].
  VISIBLE_POSE       the pose left switched on; switch others with the eye icons in the browser.
Units in the data: mm (Fusion works in cm internally, converted below).
Run: Shift+S > Scripts and Add-Ins > + > pick this folder > Run.
"""
import os, json, math
import adsk.core, adsk.fusion

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.normpath(os.path.join(HERE, '..', '..', 'geometry scripts', 'fus_data.json'))

INCLUDE_FASTENERS = False
POSES = None
VISIBLE_POSE = 0

# physical material per style (Fusion Material Library names; skipped quietly if a name is not found)
# Fusion has no PLA, TPU 95A or 6082-T6: these are stand-ins. Set the real properties in ANSYS (6082-T6, PLA, TPU 95A E ~30 MPa, latex).
MATERIAL = {'alu': 'Aluminum 6061', 'AB': 'Aluminum 6061', 'L3': 'Aluminum 6061', 'L4': 'Aluminum 6061', 'CD': 'Aluminum 6061',
            'bar': 'Aluminum 6061', 'pla': 'Plastic', 'tpu': 'Rubber', 'rubber': 'Rubber, Natural', 'steel': 'Stainless Steel', 'dark': 'Plastic'}
PART_MATERIAL = {'SPAR-TUBE': 'Aluminum 6061'}   # overrides by part type
LONG_SEG = 4.0      # mm: outline segments longer than this are drawn as straight lines
CORNER_DEG = 25.0   # outline vertices turning more than this stay sharp corners; smoother runs become one fitted spline (fewer faces to mesh)
COLOUR = {'alu': (185, 190, 196), 'AB': (60, 120, 220), 'L3': (230, 140, 40), 'L4': (60, 170, 90), 'CD': (200, 60, 60),
          'bar': (150, 150, 160), 'pla': (235, 235, 228), 'tpu': (45, 45, 50), 'rubber': (120, 30, 30), 'steel': (110, 110, 115), 'dark': (60, 60, 60)}


def _turn(a, b, c):
    import math
    u = (b[0] - a[0], b[1] - a[1]); v = (c[0] - b[0], c[1] - b[1])
    nu, nv = math.hypot(*u), math.hypot(*v)
    if nu < 1e-9 or nv < 1e-9:
        return 0.0
    return math.degrees(math.acos(max(-1.0, min(1.0, (u[0] * v[0] + u[1] * v[1]) / (nu * nv)))))


def _shoelace(pts):
    return abs(sum(pts[i - 1][0] * pts[i][1] - pts[i][0] * pts[i - 1][1] for i in range(len(pts)))) / 2.0


def _area(b):
    a = math.pi * b['oc'][2] ** 2 if 'oc' in b else _shoelace(b['o'])
    for h in b.get('h', []):
        a -= math.pi * h['c'][2] ** 2 if 'c' in h else _shoelace(h['p'])
    return a


def _pose_of(comp_path):
    head = comp_path.split('/')[0]
    return int(head.split()[1]) if head.startswith('Pose ') else None


def _component(root, cache, path):
    comp = root
    for i, name in enumerate(path.split('/')):
        key = '/'.join(path.split('/')[:i + 1])
        if key not in cache:
            occ = comp.occurrences.addNewComponent(adsk.core.Matrix3D.create())
            occ.component.name = name
            cache[key] = occ
        comp = cache[key].component
    return comp


def _sketch_body(comp, b, smooth=True):
    P3 = adsk.core.Point3D.create
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.isComputeDeferred = True
    lines, circles = sk.sketchCurves.sketchLines, sk.sketchCurves.sketchCircles

    splines = sk.sketchCurves.sketchFittedSplines

    def loop(pts):
        """Closed outline: long segments and sharp corners stay straight lines; runs of short segments (arcs, airfoil) become one fitted spline."""
        q = [P3(x / 10.0, y / 10.0, 0) for x, y in pts]
        n = len(q)
        seg_long = [math.dist(pts[i], pts[(i + 1) % n]) > LONG_SEG for i in range(n)]
        brk = [i for i in range(n) if seg_long[i] or seg_long[i - 1]
               or _turn(pts[i - 1], pts[i], pts[(i + 1) % n]) > CORNER_DEG]
        if not smooth:                           # exact polygon: every segment a line
            brk = list(range(n))
        if len(brk) < 2:                         # smooth closed outline: split it in two halves
            brk = sorted(set((brk or [0]) + [((brk or [0])[0] + n // 2) % n]))
        sp = {}                                  # vertex index -> SketchPoint, so the pieces join up
        for a, b in zip(brk, brk[1:] + [brk[0] + n]):
            idx = [k % n for k in range(a, b + 1)]
            e0, e1 = sp.get(idx[0]), sp.get(idx[-1])
            if len(idx) == 2:
                c = lines.addByTwoPoints(e0 or q[idx[0]], e1 or q[idx[-1]])
            else:
                oc = adsk.core.ObjectCollection.create()
                for jj, k in enumerate(idx):
                    oc.add((e0 if jj == 0 else e1 if jj == len(idx) - 1 else None) or q[k])
                c = splines.add(oc)
            sp.setdefault(idx[0], c.startSketchPoint); sp.setdefault(idx[-1], c.endSketchPoint)

    if 'oc' in b:
        x, y, r = b['oc']; circles.addByCenterRadius(P3(x / 10.0, y / 10.0, 0), r / 10.0)
    else:
        loop(b['o'])
    for h in b.get('h', []):
        if 'c' in h:
            x, y, r = h['c']; circles.addByCenterRadius(P3(x / 10.0, y / 10.0, 0), r / 10.0)
        else:
            loop(h['p'])
    sk.isComputeDeferred = False
    prof = max(sk.profiles, key=lambda p: (p.profileLoops.count, p.areaProperties().area))
    ok = prof.profileLoops.count == 1 + len(b.get('h', []))
    z0, z1 = b['z']
    ext = comp.features.extrudeFeatures
    inp = ext.createInput(prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    inp.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(z0 / 10.0))
    inp.setDistanceExtent(False, adsk.core.ValueInput.createByReal((z1 - z0) / 10.0))
    body = ext.add(inp).bodies.item(0)
    body.name = b['n']
    sk.deleteMe()
    want = _area(b) * (z1 - z0) / 1000.0          # cm3 from the data outline
    if abs(body.volume - want) > 0.02 * want:   # >2 % off the data outline = flag it
        ok = False
    return body, ok


def _looks(app, design):
    mats, apps = {}, {}
    mlib = app.materialLibraries.itemByName('Fusion Material Library')
    for style, name in list(MATERIAL.items()) + [('part:' + k, v) for k, v in PART_MATERIAL.items()]:
        m = design.materials.itemByName(name)
        if m is None and mlib is not None:
            m = mlib.materials.itemByName(name)
        mats[style] = m
    alib = app.materialLibraries.itemByName('Fusion Appearance Library')
    base = None
    if alib is not None:
        for nm in ('Paint - Enamel Glossy (White)', 'Plastic - Matte (White)', 'Paint - Metal Flake (White)'):
            base = alib.appearances.itemByName(nm)
            if base: break
    if base is not None:
        for style, rgb in COLOUR.items():
            a = design.appearances.itemByName('MW ' + style) or design.appearances.addByCopy(base, 'MW ' + style)
            for prop in a.appearanceProperties:
                if isinstance(prop, adsk.core.ColorProperty):
                    prop.value = adsk.core.Color.create(rgb[0], rgb[1], rgb[2], 255)
                    break
            apps[style] = a
    return mats, apps


def build(data_path=DATA, include_fasteners=INCLUDE_FASTENERS, poses=POSES, visible_pose=VISIBLE_POSE, new_document=True):
    app = adsk.core.Application.get()
    D = json.load(open(data_path))
    skip = set() if include_fasteners else set(D['meta']['fastener_parts'])
    if new_document:
        app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    design = adsk.fusion.Design.cast(app.activeProduct)
    design.designType = adsk.fusion.DesignTypes.DirectDesignType   # no timeline: fast to build, plain bodies for ANSYS
    root = design.rootComponent
    for o in list(root.occurrences):          # rebuilding into the same design: start clean
        o.deleteMe()
    mats, apps = _looks(app, design)
    cache, n, bad = {}, 0, []
    for b in D['bodies']:
        if b['p'] in skip:
            continue
        pz = _pose_of(b['c'])
        if pz is not None and poses is not None and pz not in poses:
            continue
        comp = _component(root, cache, b['c'])
        body, ok = _sketch_body(comp, b)
        if not ok:                                # splines drifted from the outline: redo this part as an exact polygon
            body.deleteMe()
            body, ok = _sketch_body(comp, b, smooth=False)
        m = mats.get('part:' + b['p']) or mats.get(b['s'])
        if m:
            body.material = m
        if apps.get(b['s']):
            body.appearance = apps[b['s']]
        if not ok:
            bad.append(b['n'])
        n += 1
    for key, occ in cache.items():
        if '/' not in key and key.startswith('Pose '):
            occ.isLightBulbOn = (_pose_of(key) == visible_pose)
    app.activeViewport.fit()
    missing = [s for s, m in mats.items() if m is None]
    return {'bodies': n, 'fasteners': bool(include_fasteners), 'poses': sorted({_pose_of(k) for k in cache if k.startswith('Pose ') and '/' not in k}),
            'profile_warnings': bad, 'materials_not_found': sorted(set(MATERIAL[s] for s in missing))}


def run(context):
    res = build()
    adsk.core.Application.get().userInterface.messageBox(
        'Built %d bodies (fasteners %s), poses %s.\nProfile warnings: %s' % (res['bodies'], 'on' if res['fasteners'] else 'off', res['poses'], res['profile_warnings'] or 'none'))
