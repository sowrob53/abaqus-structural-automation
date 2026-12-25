# -*- coding: utf-8 -*-
"""
RC beam-column joint (cruciform) under quasi-static vertical displacement  -  Abaqus/Standard
rebuilt from Job-1_c34c58.inp (model "Model-1")        Units: N, mm, tonne, s
Author: Sowrob

Model:
  * column 350 x 350 x 3520 mm (axis = global Y), two beams 250 x 400 x 1350 mm (axis = global Z)
    on opposite sides of the column at mid height (y = 1560 ... 1960), C3D8R, 50 mm mesh,
    concrete Grade_25 (CDP), 5 mm end strip at the free end of each beam (as in the INP)
  * reinforcement (S355, B31, embedded in the concrete):
        column: 12 x D22 bars (full height) + 36 stirrups D8 @100
        beams : 6 x D18 bars through column and both beams (3 top + 3 bottom) + 14 stirrups D8 @100 per beam
  * beams tied to the column side faces (z = 0 and z = 350)
  * supports (ENCASTRE): column top face, column bottom face, free end face of the +Z beam
  * load: reference point RP at the top of the free end of the -Z beam, kinematically coupled to 12 nodes
    of the top face, vertical displacement U2 = -20 mm (all other DOF of the RP fixed)
  * free end face of the -Z beam is rigidly linked to a second reference point (MPC type BEAM)
  * step: Dynamic Implicit, application QUASI-STATIC, nlgeom ON, 10 s, initial increment 0.05 s
At the end the job is created and the .cae is saved. The job is NOT submitted (SUBMIT_JOB = False):
open the .cae, press 'Data Check' in Job Manager to validate the input, then submit when you want.
"""

from abaqus import *
from abaqusConstants import *
import regionToolset
import mesh
import os

# =========================================================================
# 1. INPUTS
# =========================================================================
# ---- column (mm) ----
COL_W = 350.0                # section 350 x 350 (x and z)
COL_H = 3520.0               # height (y)
# ---- beams ----
BEAM_B = 250.0               # width (x)
BEAM_D = 400.0               # depth (y)
BEAM_L = 1350.0              # length from the column face (z)
BEAM_Y_MID = 1760.0          # height of the beam mid-plane above the column base
END_STRIP = 5.0              # thin end strip at the free end of each beam (partition)

# ---- reinforcement ----
R_COL_BAR = 11.0             # D22
R_BEAM_BAR = 9.0             # D18
R_STIR = 4.0                 # D8
COL_COVER = 20.0             # column bar / stirrup centre line to concrete face
BEAM_COVER = 20.0            # beam bar / stirrup centre line to concrete face
COL_STIR_SPACING = 100.0     # 36 stirrups at y = 20, 120, ... 3520
COL_STIR_FIRST = 20.0
COL_STIR_COUNT = 36
BEAM_STIR_SPACING = 100.0    # 14 per beam
BEAM_STIR_COUNT = 14
BEAM_STIR_A_LAST = 1680.0    # +Z beam: stirrup nearest to the free end (z)
BEAM_STIR_B_FIRST = -1320.0  # -Z beam: stirrup nearest to the free end (z)

# ---- loading ----
LOAD_U2 = -20.0              # mm  (downwards)
LOAD_Z = -1325.0             # z of the load reference point (-Z beam, near its free end)

# ---- mesh ----
CONC_SEED = 50.0
REBAR_SEED = 100.0

# ---- step / output ----
STEP_TIME = 10.0
INITIAL_INC = 0.05
MAX_NUM_INC = 100000
FIELD_INTERVALS = 100        # field-output frames (INP: every increment)
NUM_CPUS = 2                 # must not exceed the CPUs Abaqus can use (this PC: 2)
SUBMIT_JOB = False           # False: only create the job + save .cae (True: submit)
WAIT_FOR_JOB = False         # True: script waits until the job ends (CAE is frozen meanwhile)

MODEL_NAME = 'Joint_Cruciform'
JOB_NAME = 'Joint_Cruciform_Job'
CAE_NAME = 'Joint_Cruciform'

# =========================================================================
# derived quantities
# =========================================================================
CX = COL_W / 2.0                                  # 175  column axis (x and z)
Y_B0 = BEAM_Y_MID - BEAM_D / 2.0                  # 1560 beam bottom
Y_B1 = BEAM_Y_MID + BEAM_D / 2.0                  # 1960 beam top
BEAM_TOT = 2.0 * BEAM_L + COL_W                   # 3050 total length of the beam bars
BAR_COL_POS = [COL_COVER + k * (COL_W - 2.0 * COL_COVER) / 3.0 for k in range(4)]   # 20, 123.3, 226.7, 330
SH = COL_W - 2.0 * COL_COVER                      # 310 stirrup side (column)
SBX = BEAM_B - 2.0 * BEAM_COVER                   # 210 stirrup width (beam)
SBY = BEAM_D - 2.0 * BEAM_COVER                   # 360 stirrup height (beam)

# =========================================================================
# 2. MODEL (new model; only an old copy of MODEL_NAME and an empty 'Model-1' are removed)
# =========================================================================
try:
    session.viewports['Viewport: 1'].setValues(displayedObject=None)
except Exception:
    pass

if MODEL_NAME in mdb.models.keys():
    try:
        del mdb.models[MODEL_NAME]
    except Exception as err:
        n_try = 2
        while '{}_r{}'.format(MODEL_NAME, n_try) in mdb.models.keys():
            n_try += 1
        MODEL_NAME = '{}_r{}'.format(MODEL_NAME, n_try)
        print('Could not delete the old model (%s) -> using new name %s' % (str(err), MODEL_NAME))
model = mdb.Model(name=MODEL_NAME)
if 'Model-1' in mdb.models.keys():
    try:
        if len(mdb.models['Model-1'].parts) == 0:
            del mdb.models['Model-1']
    except Exception:
        pass

# =========================================================================
# 3. PARTS
# =========================================================================
# Column: section 0..350 x 0..350 sketched as (x, -z), extruded along local Z, rotated -90 deg about X -> axis +Y
s = model.ConstrainedSketch(name='S_Column', sheetSize=5000.0)
s.rectangle(point1=(0.0, -COL_W), point2=(COL_W, 0.0))
p_col = model.Part(name='Column', dimensionality=THREE_D, type=DEFORMABLE_BODY)
p_col.BaseSolidExtrude(sketch=s, depth=COL_H)

# Beam: centred section, extruded along +Z from the column face; thin end strip at z = BEAM_L - 5
s = model.ConstrainedSketch(name='S_Beam', sheetSize=2000.0)
s.rectangle(point1=(-BEAM_B / 2.0, -BEAM_D / 2.0), point2=(BEAM_B / 2.0, BEAM_D / 2.0))
p_beam = model.Part(name='Beam', dimensionality=THREE_D, type=DEFORMABLE_BODY)
p_beam.BaseSolidExtrude(sketch=s, depth=BEAM_L)
d = p_beam.DatumPlaneByPrincipalPlane(principalPlane=XYPLANE, offset=BEAM_L - END_STRIP)
p_beam.PartitionCellByDatumPlane(datumPlane=p_beam.datums[d.id], cells=p_beam.cells)


def make_wire(part_name, sketch_name, pts):
    sk = model.ConstrainedSketch(name=sketch_name, sheetSize=10000.0)
    for i in range(len(pts) - 1):
        sk.Line(point1=pts[i], point2=pts[i + 1])
    p = model.Part(name=part_name, dimensionality=THREE_D, type=DEFORMABLE_BODY)
    p.BaseWire(sketch=sk)
    return p


# straight bars along local X
p_cbar = make_wire('Column_Rebar', 'S_CBar', [(0.0, 0.0), (COL_H, 0.0)])
p_bbar = make_wire('Beam_Rebar', 'S_BBar', [(0.0, 0.0), (BEAM_TOT, 0.0)])
# column stirrup: open loop in the XZ plane, sketched as (u, v) = (x, z), rotated +90 deg about X
c0, c1 = COL_COVER, COL_W - COL_COVER
p_cstir = make_wire('Column_Stirrups', 'S_CStir', [
    (c0, c1), (c1, c1), (c1, c0), (c0, c0), (c0, c0 + 2.0 * SH / 3.0)])
# beam stirrup: open loop in the XY plane at z = 0, placed along Z
b0x, b1x = CX - SBX / 2.0, CX + SBX / 2.0
b0y, b1y = BEAM_Y_MID - SBY / 2.0, BEAM_Y_MID + SBY / 2.0
p_bstir = make_wire('Beam_Stirrups', 'S_BStir', [
    (b0x, b1y), (b1x, b1y), (b1x, b0y), (b0x, b0y), (b0x, b1y - 90.0)])

# =========================================================================
# 4. MATERIALS & SECTIONS
# =========================================================================
mat_conc = model.Material(name='Grade_25')
mat_conc.Density(table=((2.4e-09, ),))
mat_conc.Elastic(table=((25253.0, 0.2), ))
mat_conc.ConcreteDamagedPlasticity(table=((30.0, 0.1, 1.16, 0.667, 0.0005), ))
mat_conc.concreteDamagedPlasticity.ConcreteCompressionHardening(table=(
    (7.5, 0.0), (9.57955, 5.657e-06), (11.7252, 1.69399e-05),
    (13.7206, 3.41745e-05), (15.5499, 5.79836e-05), (17.2034, 8.87588e-05),
    (18.6765, 0.000126674), (19.9698, 0.000171711), (21.0878, 0.000223691),
    (22.0381, 0.000282306), (22.831, 0.000347158), (23.4781, 0.000417786),
    (23.9918, 0.000493693), (24.3851, 0.00057437), (24.6706, 0.000659314),
    (24.8606, 0.000748037), (24.9668, 0.000840082), (25.0, 0.000935019),
    (24.9677, 0.0010363), (22.293, 0.00224471), (18.7929, 0.00348581),
    (15.8913, 0.00470322), (13.6399, 0.00589487), (11.893, 0.00706655),
    (10.5161, 0.00822357), (9.41051, 0.00936985), (8.50692, 0.0105081),
    (7.7565, 0.0116403), (7.1244, 0.0127679), (6.58531, 0.0138917),
    (6.12049, 0.0150126), (5.71583, 0.0161312), (5.36053, 0.0172477),
    (5.04619, 0.0183627), (4.76618, 0.0194763), (4.51524, 0.0205887),
    (4.2891, 0.0217002), (4.08428, 0.0228108), (3.89794, 0.0239206),
    (3.72769, 0.0250299), (3.57156, 0.0261386), (3.42786, 0.0272468),
    (3.29518, 0.0283545), (3.17231, 0.0294619), (3.0582, 0.0305689),
    (2.95194, 0.0316756), (2.85277, 0.032782), (2.76, 0.0338882),
))
mat_conc.concreteDamagedPlasticity.ConcreteTensionStiffening(table=(
    (4.0, 0.0), (2.83271, 0.00073212), (2.04335, 0.00146424),
    (1.52699, 0.00219636), (1.19445, 0.00292848), (0.978403, 0.0036606),
    (0.832021, 0.00439272), (0.724891, 0.00512484), (0.638587, 0.00585696),
    (0.562828, 0.00658908), (0.49251, 0.0073212), (0.425588, 0.00805332),
))
mat_conc.concreteDamagedPlasticity.ConcreteCompressionDamage(table=(
    (0.0, 0.0), (0.00129325, 0.0010363), (0.108279, 0.00224471),
    (0.248283, 0.00348581), (0.364348, 0.00470322), (0.454403, 0.00589487),
    (0.52428, 0.00706655), (0.579357, 0.00822357), (0.62358, 0.00936985),
    (0.659723, 0.0105081), (0.68974, 0.0116403), (0.715024, 0.0127679),
    (0.736588, 0.0138917), (0.75518, 0.0150126), (0.771367, 0.0161312),
    (0.785579, 0.0172477), (0.798153, 0.0183627), (0.809353, 0.0194763),
    (0.819391, 0.0205887), (0.828436, 0.0217002), (0.836629, 0.0228108),
    (0.844082, 0.0239206), (0.850892, 0.0250299), (0.857138, 0.0261386),
    (0.862886, 0.0272468), (0.868193, 0.0283545), (0.873108, 0.0294619),
    (0.877672, 0.0305689), (0.881922, 0.0316756), (0.885889, 0.032782),
    (0.8896, 0.0338882),
))
mat_conc.concreteDamagedPlasticity.ConcreteTensionDamage(table=(
    (0.0, 0.0), (0.291824, 0.00073212), (0.489163, 0.00146424),
    (0.618251, 0.00219636), (0.701387, 0.00292848), (0.755399, 0.0036606),
    (0.791995, 0.00439272), (0.818777, 0.00512484), (0.840353, 0.00585696),
    (0.859293, 0.00658908), (0.876873, 0.0073212), (0.893603, 0.00805332),
))

mat_steel = model.Material(name='S355')
mat_steel.Density(table=((7.8e-09, ),))
mat_steel.Elastic(table=((210833.0, 0.3), ))
mat_steel.Plastic(table=(
    (418.382, 0.0), (419.254, 9.9e-05), (419.514, 0.000199),
    (439.149, 0.007653), (459.006, 0.015053), (478.898, 0.022398),
    (498.164, 0.029689), (515.572, 0.036928), (530.053, 0.044114),
    (541.638, 0.051249), (551.174, 0.058334), (559.522, 0.065369),
    (567.242, 0.072355), (574.644, 0.079292), (581.89, 0.086182),
    (589.064, 0.093024), (596.215, 0.09982), (603.366, 0.10657),
    (610.533, 0.113275), (617.726, 0.119935), (624.949, 0.126551),
    (632.205, 0.133123), (639.498, 0.139653), (639.073, 0.139753),
    (641.222, 0.143154), (643.329, 0.146554), (645.395, 0.149955),
    (647.422, 0.153355), (649.41, 0.156756), (651.363, 0.160157),
    (653.281, 0.163557), (655.165, 0.166958), (657.017, 0.170358),
    (658.838, 0.173759), (660.628, 0.17716), (662.39, 0.18056),
    (664.124, 0.183961), (665.831, 0.187361), (667.512, 0.190762),
    (669.167, 0.194162), (670.798, 0.197563), (672.406, 0.200964),
    (673.99, 0.204364), (675.552, 0.207765),
))

model.HomogeneousSolidSection(name='Concrete', material='Grade_25')
model.CircularProfile(name='Prof_D22', r=R_COL_BAR)
model.CircularProfile(name='Prof_D18', r=R_BEAM_BAR)
model.CircularProfile(name='Prof_D8', r=R_STIR)
model.BeamSection(name='Sec_D22', integration=DURING_ANALYSIS, profile='Prof_D22', material='S355', poissonRatio=0.3)
model.BeamSection(name='Sec_D18', integration=DURING_ANALYSIS, profile='Prof_D18', material='S355', poissonRatio=0.3)
model.BeamSection(name='Sec_D8', integration=DURING_ANALYSIS, profile='Prof_D8', material='S355', poissonRatio=0.3)

for p in (p_col, p_beam):
    p.SectionAssignment(region=regionToolset.Region(cells=p.cells), sectionName='Concrete')
for p, sec in [(p_cbar, 'Sec_D22'), (p_bbar, 'Sec_D18'), (p_cstir, 'Sec_D8'), (p_bstir, 'Sec_D8')]:
    p.SectionAssignment(region=regionToolset.Region(edges=p.edges), sectionName=sec)
    p.assignBeamSectionOrientation(region=regionToolset.Region(edges=p.edges),
                                   method=N1_COSINES, n1=(0.0, 0.0, -1.0))

# =========================================================================
# 5. MESH (part level, Standard library)
# =========================================================================
for p in (p_col, p_beam):
    p.setMeshControls(regions=p.cells, elemShape=HEX, technique=STRUCTURED)
    p.setElementType(regions=(p.cells,), elemTypes=(mesh.ElemType(elemCode=C3D8R, elemLibrary=STANDARD),))
    p.seedPart(size=CONC_SEED, deviationFactor=0.1, minSizeFactor=0.1)
for p in (p_cbar, p_bbar, p_cstir, p_bstir):
    p.setElementType(regions=(p.edges,), elemTypes=(mesh.ElemType(elemCode=B31, elemLibrary=STANDARD),))
    p.seedPart(size=REBAR_SEED, deviationFactor=0.1, minSizeFactor=0.1)
for p in (p_col, p_beam, p_cbar, p_bbar, p_cstir, p_bstir):
    p.generateMesh()
    if p.getUnmeshedRegions() is not None:
        print('WARNING: part %s has unmeshed regions!' % p.name)
    print('Mesh %-16s nodes=%6d  elements=%6d' % (p.name, len(p.nodes), len(p.elements)))

# =========================================================================
# 6. ASSEMBLY
# =========================================================================
asm = model.rootAssembly
asm.DatumCsysByDefault(CARTESIAN)
AX_X, AX_Y, AX_Z = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)

inst_col = asm.Instance(name='Column-1', part=p_col, dependent=ON)
asm.rotate(instanceList=('Column-1',), axisPoint=(0.0, 0.0, 0.0), axisDirection=AX_X, angle=-90.0)

# +Z beam: z = 350 ... 1700
inst_bA = asm.Instance(name='Beam-A', part=p_beam, dependent=ON)
asm.translate(instanceList=('Beam-A',), vector=(CX, BEAM_Y_MID, COL_W))
# -Z beam: rotated 180 deg about Y so that its end strip is again at the free end: z = -1350 ... 0
inst_bB = asm.Instance(name='Beam-B', part=p_beam, dependent=ON)
asm.rotate(instanceList=('Beam-B',), axisPoint=(0.0, 0.0, 0.0), axisDirection=AX_Y, angle=180.0)
asm.translate(instanceList=('Beam-B',), vector=(CX, BEAM_Y_MID, 0.0))

rebar_names = []


def add_instances(part, entries, rotation=None):
    for nm, vec in entries:
        asm.Instance(name=nm, part=part, dependent=ON)
        if rotation is not None:
            asm.rotate(instanceList=(nm,), axisPoint=(0.0, 0.0, 0.0), axisDirection=rotation[0], angle=rotation[1])
        asm.translate(instanceList=(nm,), vector=vec)
        rebar_names.append(nm)


# column bars: 12 on the perimeter ring, along Y (rotate +90 deg about Z)
ring = []
for i, xp in enumerate(BAR_COL_POS):
    for j, zp in enumerate(BAR_COL_POS):
        if i in (0, 3) or j in (0, 3):
            ring.append(('ColBar-%d%d' % (i, j), (xp, 0.0, zp)))
add_instances(p_cbar, ring, (AX_Z, 90.0))

# column stirrups: loops in the XZ plane (rotate +90 deg about X), one every 100 mm
add_instances(p_cstir, [('ColStir-%d' % k, (0.0, COL_STIR_FIRST + k * COL_STIR_SPACING, 0.0))
                        for k in range(COL_STIR_COUNT)], (AX_X, 90.0))

# beam bars: 3 top + 3 bottom through the whole joint, along Z (rotate -90 deg about Y)
bb = []
for xp in (CX - SBX / 2.0, CX, CX + SBX / 2.0):
    for yp in (b0y, b1y):
        bb.append(('BeamBar-x%d-y%d' % (int(xp), int(yp)), (xp, yp, -BEAM_L)))
add_instances(p_bbar, bb, (AX_Y, -90.0))

# beam stirrups: 14 per beam. +Z beam: z = 380 ... 1680, -Z beam: z = -1320 ... -20 (as in the INP)
stz = []
for k in range(BEAM_STIR_COUNT):
    stz.append(('BeamStirA-%d' % k, (0.0, 0.0, BEAM_STIR_A_LAST - k * BEAM_STIR_SPACING)))
    stz.append(('BeamStirB-%d' % k, (0.0, 0.0, BEAM_STIR_B_FIRST + k * BEAM_STIR_SPACING)))
add_instances(p_bstir, stz)

asm.regenerate()
print('Instances: column 1, beams 2, reinforcement %d' % len(rebar_names))


def inside_joint(inst, tol=1e-3):
    """every vertex of a bar/stirrup must lie inside the joint (column 0..350 x 0..3520 x 0..350, beams z -1350..1700)"""
    for v in inst.vertices:
        x, y, z = v.pointOn[0]
        if (x < -tol or x > COL_W + tol or y < -tol or y > COL_H + tol
                or z < -BEAM_L - tol or z > COL_W + BEAM_L + tol):
            print('WARNING: %s outside the model (vertex %s)' % (inst.name, str((x, y, z))))
            return False
    return True


ok = True
for nm in rebar_names:
    ok = inside_joint(asm.instances[nm]) and ok
print('Reinforcement placement check: %s' % ('OK' if ok else 'PROBLEM - see warnings'))

# =========================================================================
# 7. CONSTRAINTS
# =========================================================================
def create_tie(name, main_surf, sec_surf):
    kw = dict(name=name, positionToleranceMethod=COMPUTED, adjust=ON, tieRotations=ON, thickness=ON)
    try:                                    # Abaqus 2022+
        return model.Tie(main=main_surf, secondary=sec_surf, **kw)
    except TypeError:
        return model.Tie(master=main_surf, slave=sec_surf, **kw)


# 7a. reinforcement embedded in all concrete
seq = None
for nm in rebar_names:
    arr = asm.instances[nm].edges
    seq = arr if seq is None else seq + arr
rebar_set = asm.Set(name='Rebar_All', edges=seq)
host_cells = inst_col.cells + inst_bA.cells + inst_bB.cells
model.EmbeddedRegion(name='Constraint-Embed', embeddedRegion=rebar_set,
                     hostRegion=regionToolset.Region(cells=host_cells),
                     weightFactorTolerance=1e-06, absoluteTolerance=0.0,
                     fractionalTolerance=0.05, toleranceMethod=BOTH)

# 7b. beams tied to the column side faces (main = column face, secondary = beam end face)
col_faces = {
    'A': inst_col.faces.findAt(((CX, BEAM_Y_MID, COL_W),)),     # column face z = 350
    'B': inst_col.faces.findAt(((CX, BEAM_Y_MID, 0.0),)),       # column face z = 0
}
beam_ends = {
    'A': inst_bA.faces.findAt(((CX, BEAM_Y_MID, COL_W),)),
    'B': inst_bB.faces.findAt(((CX, BEAM_Y_MID, 0.0),)),
}
for tag in ('A', 'B'):
    m_s = asm.Surface(side1Faces=col_faces[tag], name='Surf_Col_%s' % tag)
    s_s = asm.Surface(side1Faces=beam_ends[tag], name='Surf_BeamEnd_%s' % tag)
    create_tie('Tie_Beam_%s' % tag, m_s, s_s)

# 7c. load reference point, kinematically coupled to the top-face nodes next to the free end of beam B
rp1_feat = asm.ReferencePoint(point=(CX, Y_B1, LOAD_Z))
rp1 = asm.referencePoints[rp1_feat.id]
asm.Set(referencePoints=(rp1,), name='Loading')
z_lo, z_hi = -BEAM_L + END_STRIP - 1.0, -BEAM_L + END_STRIP + BEAM_L / 27.0 + 1.0
nd_load = inst_bB.nodes.getByBoundingBox(xMin=CX - BEAM_B / 2.0 - 1.0, xMax=CX + BEAM_B / 2.0 + 1.0,
                                         yMin=Y_B1 - 1.0, yMax=Y_B1 + 1.0, zMin=z_lo, zMax=z_hi)
print('Load patch nodes found: %d (INP: 12)' % len(nd_load))
ok_load = False
if len(nd_load) > 0:
    rp1_region = regionToolset.Region(referencePoints=(rp1,))
    cp_set = asm.Set(nodes=nd_load, name='Load_Patch')
    for label, surf_arg in (('node set', cp_set),
                            ('node region', regionToolset.Region(nodes=nd_load))):
        try:
            model.Coupling(name='Constraint-8', controlPoint=rp1_region, surface=surf_arg,
                           influenceRadius=WHOLE_SURFACE, couplingType=KINEMATIC,
                           u1=ON, u2=ON, u3=ON, ur1=ON, ur2=ON, ur3=ON)
            ok_load = True
            print('Load coupling (Constraint-8) created using a %s' % label)
            break
        except Exception as err:
            print('Load coupling with a %s FAILED: %s' % (label, str(err)))

# 7d. free end face of beam B rigidly linked to a second reference point (MPC type BEAM)
rp2_feat = asm.ReferencePoint(point=(CX, BEAM_Y_MID, -BEAM_L))
rp2 = asm.referencePoints[rp2_feat.id]
end_B = inst_bB.faces.findAt(((CX, BEAM_Y_MID, -BEAM_L),))
# *MPC BEAM needs a node set: take all nodes of the free end face (INP: 54 nodes)
nd_end = inst_bB.nodes.getByBoundingBox(xMin=CX - BEAM_B / 2.0 - 1.0, xMax=CX + BEAM_B / 2.0 + 1.0,
                                        yMin=Y_B0 - 1.0, yMax=Y_B1 + 1.0,
                                        zMin=-BEAM_L - 1.0, zMax=-BEAM_L + 1.0)
print('Free-end face nodes found: %d (INP: 54)' % len(nd_end))
mpc_candidates = []
if len(nd_end) > 0:
    mpc_candidates.append(('node set', asm.Set(nodes=nd_end, name='MPC_EndFace_Nodes')))
mpc_candidates.append(('face region', regionToolset.Region(faces=end_B)))
ok_mpc = False
for label, reg in mpc_candidates:
    try:
        model.MultipointConstraint(name='Constraint-9', controlPoint=regionToolset.Region(referencePoints=(rp2,)),
                                   surface=reg, mpcType=BEAM_MPC, userType=0, userMode=DOF_MODE_MPC, csys=None)
        ok_mpc = True
        print('MPC BEAM (Constraint-9) created using a %s' % label)
        break
    except Exception as err:
        print('MPC with a %s FAILED: %s' % (label, str(err)))

# =========================================================================
# 8. STEP, BOUNDARY CONDITIONS
# =========================================================================
step_kw = dict(name='Step-1', previous='Initial', timePeriod=STEP_TIME, nlgeom=ON,
               maxNumInc=MAX_NUM_INC, initialInc=INITIAL_INC, minInc=1e-15)
step_ok = False
for extra in (dict(application=QUASI_STATIC, initialConditions=OFF, amplitude=RAMP),
              dict(application=QUASI_STATIC, amplitude=RAMP),
              dict(application=QUASI_STATIC)):
    try:
        kw = dict(step_kw)
        kw.update(extra)
        model.ImplicitDynamicsStep(**kw)
        step_ok = True
        print('Implicit dynamic (quasi-static) step created with: %s' % ', '.join(sorted(extra.keys())))
        break
    except Exception as err:
        print('Step with %s FAILED: %s' % (', '.join(sorted(extra.keys())), str(err)))

# supports: column top and bottom faces, free end face of beam A
fixed = []
for nm, inst, pt in [('_fix_top', inst_col, (CX, COL_H, CX)), ('_fix_bottom', inst_col, (CX, 0.0, CX)),
                     ('_fix_beamA', inst_bA, (CX, BEAM_Y_MID, COL_W + BEAM_L))]:
    fixed.append(asm.Set(name=nm, faces=inst.faces.findAt((pt,))))
fix_set = asm.SetByBoolean(name='Set_Supports', sets=tuple(fixed))
model.EncastreBC(name='BC-Supports', createStepName='Initial', region=fix_set)

# load: U2 = -20 mm on the reference point, everything else of the RP fixed
model.DisplacementBC(name='BC-1', createStepName='Step-1', region=asm.sets['Loading'],
                     u1=0.0, u2=LOAD_U2, u3=0.0, ur1=0.0, ur2=0.0, ur3=0.0,
                     amplitude=UNSET, fixed=OFF, distributionType=UNIFORM, fieldName='', localCsys=None)

# =========================================================================
# 9. OUTPUT REQUESTS
# =========================================================================
print('Supports and load BC created')
model.fieldOutputRequests['F-Output-1'].setValues(
    variables=('A', 'CF', 'RF', 'U', 'V', 'DAMAGEC', 'DAMAGET', 'LE', 'PE', 'PEEQ', 'PEMAG',
               'S', 'SDEG', 'STATUS'),
    numIntervals=FIELD_INTERVALS)
model.historyOutputRequests['H-Output-1'].setValues(
    variables=('RF2', 'U2'), region=asm.sets['Loading'], sectionPoints=DEFAULT, rebar=EXCLUDE,
    frequency=1)

# =========================================================================
# 10. JOB, SAVE (submit only if SUBMIT_JOB = True)
# =========================================================================
if JOB_NAME in mdb.jobs.keys():
    del mdb.jobs[JOB_NAME]
job = mdb.Job(name=JOB_NAME, model=MODEL_NAME,
              description='RC beam-column joint, quasi-static displacement (Standard)',
              type=ANALYSIS, numCpus=NUM_CPUS, numDomains=NUM_CPUS, numGPUs=0)
mdb.saveAs(pathName=CAE_NAME)
print('Saved %s.cae in %s' % (CAE_NAME, os.getcwd()))

if not (ok and ok_load and ok_mpc and step_ok):
    print('Job NOT submitted: placement=%s, load coupling=%s, MPC=%s, step=%s - see the messages above.' % (ok, ok_load, ok_mpc, step_ok))
elif SUBMIT_JOB:
    print('Submitting %s ...' % JOB_NAME)
    job.submit(consistencyChecking=OFF)
    if WAIT_FOR_JOB:
        job.waitForCompletion()
        print('Job finished with status: %s' % str(job.status))
    else:
        print('Job submitted. Watch it in Job Manager (Monitor). Results: %s.odb in %s' % (JOB_NAME, os.getcwd()))
else:
    print('SUBMIT_JOB is False: job "%s" created, not submitted.' % JOB_NAME)
