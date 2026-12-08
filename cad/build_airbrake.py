import adsk.core, adsk.fusion, math
app = adsk.core.Application.get()
des = adsk.fusion.Design.cast(app.activeProduct)
des.fusionUnitsManager.distanceDisplayUnits = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
root = des.rootComponent
VI = adsk.core.ValueInput
for i in range(root.occurrences.count - 1, -1, -1):
    o = root.occurrences.item(i)
    if o.component.name.split(':')[0] in ('Flap', 'Base Plate', 'Endplate Servo Side', 'Endplate Free Side', 'MG996R Servo', 'Servo Arm', 'Pushrod'):
        o.deleteMe()

def P(x, y):
    return adsk.core.Point3D.create(x / 10.0, y / 10.0, 0)

def new_comp(name):
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ.component

def rect(sk, x0, y0, x1, y1):
    sk.sketchCurves.sketchLines.addTwoPointRectangle(P(x0, y0), P(x1, y1))

def circ(sk, x, y, d):
    sk.sketchCurves.sketchCircles.addByCenterRadius(P(x, y), d / 20.0)

def main_profile(sk):
    best = None
    for pr in sk.profiles:
        if best is None or pr.profileLoops.count > best.profileLoops.count:
            best = pr
    return best

def extrude(comp, prof, z0, dist, op=adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name=None):
    ext = comp.features.extrudeFeatures
    inp = ext.createInput(prof, op)
    if z0 != 0:
        inp.startExtent = adsk.fusion.OffsetStartDefinition.create(VI.createByReal(z0 / 10.0))
    inp.setDistanceExtent(False, VI.createByReal(dist / 10.0))
    f = ext.add(inp)
    if name and f.bodies.count:
        f.bodies.item(0).name = name
    return f

# Key dimensions (mm)
CHORD, T = 60.0, 0.15          # NACA 0015 flap
PIV_X = 0.25 * CHORD            # pivot at quarter chord
ROD = 3.0                       # 3 mm steel pivot rod
SPAN = 150.0                    # flap span (z 0..150)
PL = 3.0                        # plate thickness
GAP = 1.0                       # flap-to-endplate clearance

# ---------- FLAP ----------
flap = new_comp('Flap')
sk = flap.sketches.add(flap.xYConstructionPlane)
sk.name = 'NACA0015 profile'
N = 30
xs = [CHORD * (1 - math.cos(math.pi * i / N)) / 2 for i in range(N + 1)]
def yt(x):
    xc = x / CHORD
    return 5 * T * CHORD * (0.2969 * math.sqrt(xc) - 0.1260 * xc - 0.3516 * xc ** 2 + 0.2843 * xc ** 3 - 0.1036 * xc ** 4)
up = adsk.core.ObjectCollection.create()
for x in xs:
    up.add(P(x, yt(x)))
s1 = sk.sketchCurves.sketchFittedSplines.add(up)
lo = adsk.core.ObjectCollection.create()
lo.add(s1.startSketchPoint)
for x in xs[1:-1]:
    lo.add(P(x, -yt(x)))
lo.add(s1.endSketchPoint)
sk.sketchCurves.sketchFittedSplines.add(lo)
circ(sk, PIV_X, 0, ROD)
extrude(flap, main_profile(sk), 0, SPAN, name='Flap')

# Control horn: 16 mm arm at -30 deg from straight down... (pointing aft-down), pushrod hole 1.6 mm
HORN_R, HORN_A, HORN_Z, HORN_T = 16.0, -30.0, 10.0, 3.0
skh = flap.sketches.add(flap.xYConstructionPlane)
skh.name = 'Control horn'
ca, sa = math.cos(math.radians(HORN_A)), math.sin(math.radians(HORN_A))
def hp(r, w):
    return P(PIV_X + r * ca - w * sa, r * sa + w * ca)
pts = [hp(2.5, -4), hp(20, -4), hp(20, 4), hp(2.5, 4)]
ln = skh.sketchCurves.sketchLines
for i in range(4):
    ln.addByTwoPoints(pts[i], pts[(i + 1) % 4])
circ(skh, PIV_X + HORN_R * ca, HORN_R * sa, 1.6)
extrude(flap, main_profile(skh), HORN_Z, HORN_T, op=adsk.fusion.FeatureOperations.JoinFeatureOperation)

# ---------- BASE PLATE ----------
base = new_comp('Base Plate')
skb = base.sketches.add(base.xYConstructionPlane)
rect(skb, -20, -53, 70, -50)
bf = extrude(base, skb.profiles.item(0), -GAP, SPAN + 2 * GAP, name='Base Plate')
# Pushrod slot
sks = base.sketches.add(base.xYConstructionPlane)
sks.name = 'Pushrod slot'
rect(sks, 26, -55, 44, -48)
cut = base.features.extrudeFeatures.createInput(sks.profiles.item(0), adsk.fusion.FeatureOperations.CutFeatureOperation)
cut.startExtent = adsk.fusion.OffsetStartDefinition.create(VI.createByReal(0.7))
cut.setDistanceExtent(False, VI.createByReal(1.2))
base.features.extrudeFeatures.add(cut)

# ---------- ENDPLATE 1 (with MG996R servo mount) ----------
e1 = new_comp('Endplate Servo Side')
sk1 = e1.sketches.add(e1.xYConstructionPlane)
rect(sk1, -20, -100, 70, 50)
circ(sk1, PIV_X, 0, ROD + 0.2)
SX, SY = PIV_X, -80.0                      # servo body centre
rect(sk1, SX - 20.5, SY - 10, SX + 20.5, SY + 10)   # MG996R body 40.7 x 19.7
for dx in (-24.75, 24.75):                  # tab holes 49.5 x 10 mm
    for dy in (-5, 5):
        circ(sk1, SX + dx, SY + dy, 4.2)
extrude(e1, main_profile(sk1), -(GAP + PL), PL, name='Endplate Servo Side')

# ---------- ENDPLATE 2 ----------
e2 = new_comp('Endplate Free Side')
sk2 = e2.sketches.add(e2.xYConstructionPlane)
rect(sk2, -20, -53, 70, 50)
circ(sk2, PIV_X, 0, ROD + 0.2)
extrude(e2, main_profile(sk2), SPAN + GAP, PL, name='Endplate Free Side')


# ---------- SERVO (MG996R placeholder) ----------
SHAFT = (SX + 20.35 - 10.15, SY)          # output shaft offset towards aft end
sv = new_comp('MG996R Servo')
skv = sv.sketches.add(sv.xYConstructionPlane)
rect(skv, SX - 20.35, SY - 9.85, SX + 20.35, SY + 9.85)
extrude(sv, skv.profiles.item(0), -27.0, 26.0, name='Body lower')      # passes out through the cutout
skv2 = sv.sketches.add(sv.xYConstructionPlane)
rect(skv2, SX - 20.35, SY - 9.85, SX + 20.35, SY + 9.85)
extrude(sv, skv2.profiles.item(0), 1.5, 6.5, name='Body upper')
skf = sv.sketches.add(sv.xYConstructionPlane)
rect(skf, SX - 27.25, SY - 9.85, SX + 27.25, SY + 9.85)
for dx in (-24.75, 24.75):
    for dy in (-5, 5):
        circ(skf, SX + dx, SY + dy, 4.2)
extrude(sv, main_profile(skf), -1.0, 2.5, name='Flange')
sks2 = sv.sketches.add(sv.xYConstructionPlane)
circ(sks2, SHAFT[0], SHAFT[1], 5.8)
extrude(sv, sks2.profiles.item(0), 8.0, 2.0, name='Output spline')

# ---------- SERVO ARM ----------
ARM_R, ARM_A0 = 14.0, -30.0
arm = new_comp('Servo Arm')
ska = arm.sketches.add(arm.xYConstructionPlane)
c2, s2 = math.cos(math.radians(ARM_A0)), math.sin(math.radians(ARM_A0))
def ap(r, w):
    return P(SHAFT[0] + r * c2 - w * s2, SHAFT[1] + r * s2 + w * c2)
pa = [ap(-4, -4), ap(17, -3), ap(17, 3), ap(-4, 4)]
for i in range(4):
    ska.sketchCurves.sketchLines.addByTwoPoints(pa[i], pa[(i + 1) % 4])
circ(ska, SHAFT[0] + ARM_R * c2, SHAFT[1] + ARM_R * s2, 1.6)
extrude(arm, main_profile(ska), 10.0, 2.5, name='Servo Arm')

# ---------- PUSHROD (1.5 mm wire with Z-bends) ----------
A = (SHAFT[0] + ARM_R * c2, SHAFT[1] + ARM_R * s2)
H = (PIV_X + HORN_R * ca, HORN_R * sa)
pr = new_comp('Pushrod')
skp = pr.sketches.add(pr.xYConstructionPlane)
circ(skp, A[0], A[1], 1.5)
circ(skp, H[0], H[1], 1.5)
for i in range(skp.profiles.count):
    extrude(pr, skp.profiles.item(i), 9.0, 6.6)
# straight run at z = 14.8 between the two pins
pl = pr.constructionPlanes.createInput()
pl.setByOffset(pr.xYConstructionPlane, VI.createByReal(1.48))
zp = pr.constructionPlanes.add(pl)
skr = pr.sketches.add(zp)
dx, dy = H[0] - A[0], H[1] - A[1]
Lrod = math.hypot(dx, dy)
ux, uy = dx / Lrod, dy / Lrod
w = 0.75
q = [(A[0] - uy * w, A[1] + ux * w), (H[0] - uy * w, H[1] + ux * w), (H[0] + uy * w, H[1] - ux * w), (A[0] + uy * w, A[1] - ux * w)]
for i in range(4):
    skr.sketchCurves.sketchLines.addByTwoPoints(P(*q[i]), P(*q[(i + 1) % 4]))
ri = pr.features.extrudeFeatures.createInput(skr.profiles.item(0), adsk.fusion.FeatureOperations.JoinFeatureOperation)
ri.setSymmetricExtent(VI.createByReal(0.075), True)
pr.features.extrudeFeatures.add(ri)

# ---------- JOINT + FRAME ----------
def occ(name):
    for o in root.occurrences:
        if o.component.name.split(':')[0] == name:
            return o
fo, e1o, e2o, bo, svo = occ('Flap'), occ('Endplate Servo Side'), occ('Endplate Free Side'), occ('Base Plate'), occ('MG996R Servo')
e1o.isGrounded = True
oc = adsk.core.ObjectCollection.create()
for o in (e1o, e2o, bo, svo):
    oc.add(o)
root.rigidGroups.add(oc, False).name = 'Frame'
edge = None
for b in fo.bRepBodies:
    for e in b.edges:
        g = e.geometry
        if isinstance(g, adsk.core.Circle3D) and abs(g.radius - 0.15) < 1e-4 and abs(g.center.z) < 1e-4:
            edge = e
ji = root.asBuiltJoints.createInput(fo, e1o, adsk.fusion.JointGeometry.createByCurve(edge, adsk.fusion.JointKeyPointTypes.CenterKeyPoint))
ji.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
jt = root.asBuiltJoints.add(ji)
jt.name = 'Flap Pivot'
lim = jt.jointMotion.rotationLimits
lim.isMinimumValueEnabled = True; lim.minimumValue = 0.0
lim.isMaximumValueEnabled = True; lim.maximumValue = math.radians(70)

# ---------- CHECK ----------
ents = adsk.core.ObjectCollection.create()
for o in root.occurrences:
    ents.add(o)
res = des.analyzeInterference(des.createInterferenceInput(ents))
print('BUILT v2 | rod length %.1f mm | interferences: %d %s' % (Lrod, res.count, [r.entityOne.name + ' x ' + r.entityTwo.name for r in res]))
app.activeViewport.fit()
