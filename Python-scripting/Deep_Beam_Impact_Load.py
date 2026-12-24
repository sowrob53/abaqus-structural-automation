# -*- coding: utf-8 -*-
"""
Deep RC beam under drop-weight impact (Abaqus/Explicit)   -   rebuilt from Deep_Beam.inp (Job-7, model "B -3")
Units: N, mm, tonne, s   (velocity mm/s, acceleration mm/s^2)
Author: Sowrob

Model:
  * RC deep beam 80 x 500 x 1200 mm (x = width, y = depth, z = length), C3D8R, 10 mm mesh, CDP_25 concrete
  * two support blocks 80 x 50 x 100 mm (z = 50-150 and 1050-1150), tied to the beam, base fixed
  * reinforcement (Q355, B31 beam elements, all embedded in the beam):
        2 x U-bars  D14 (y = 10),  2 x U-bars D14 2nd row (y = 25),
        2 x inverted U-bars D8 (top), 7 stirrups D6 @150, 3 horizontal D6 loops (y = 102.5 / 252.5 / 402.5)
  * rigid impactor (discrete rigid disc D200, point mass 1 t at its reference point),
    initial velocity 3135 mm/s downwards (free fall from 0.5 m), vertical motion only
  * contact pair (kinematic, friction 0.2): impactor = master, beam top face = slave
At the end the job is created and the .cae is saved. The job is NOT submitted
(SUBMIT_JOB = False): open the .cae, check/rename the job in Job Manager and submit it yourself.

Differences from the INP of Job-7 (all on purpose, change the inputs below to go back):
  * IMPACT_GAP = 1 mm instead of 500 mm  -> no 0.16 s of useless free flight (there is no gravity in the model)
  * STEP_TIME = 0.1 s instead of 1.0 s
  * output: field output in FIELD_INTERVALS frames and a dense history (force, velocity, ...) of the
    impactor reference point - the INP only had 20 frames per step and no force history
  * impactor = flat disc (only the contact face is needed, the mass sits at the reference point)
"""

from abaqus import *
from abaqusConstants import *
import regionToolset
import mesh
import os

# =========================================================================
# 1. INPUTS
# =========================================================================
# ---- geometry (mm) ----
BEAM_W = 80.0                # x
BEAM_D = 500.0               # y
BEAM_L = 1200.0              # z
SUP_W, SUP_H, SUP_L = 80.0, 50.0, 100.0
SUP_Z = (50.0, 1050.0)       # start z of the two support blocks
IMP_R = 100.0                # impactor radius
IMP_X, IMP_Z = 40.0, 600.0   # impactor axis (beam centre, midspan)

# ---- reinforcement (bar centre-line coordinates, mm) ----
R_TEN = 7.0                  # D14
R_COMP = 4.0                 # D8
R_STIR = 3.0                 # D6
X_BARS = (10.0, 70.0)        # x of the two bar lines / stirrup legs
STIR_Z = [150.0 * k for k in range(1, 8)]        # 150, 300, ... 1050
LONG_STIR_Y = (102.5, 252.5, 402.5)

# ---- impact ----
IMPACT_MASS = 1.0            # tonne  (rigid body mass at the reference point)
IMPACT_V0 = 3135.0           # mm/s   (downwards)
IMPACT_GAP = 1.0             # mm     clear distance impactor -> beam top  (INP: 500)
MU_FRICTION = 0.2

# ---- mesh ----
BEAM_SEED = 10.0
SUPPORT_SEED = 10.0
REBAR_SEED = 50.0
IMPACTOR_SEED = 20.0

# ---- analysis / output ----
STEP_TIME = 0.1              # s   (INP: 1.0)
FIELD_INTERVALS = 100        # field-output frames in the step
HIST_INTERVALS = 2000        # history-output points in the step
SUPPORT_AS_ELASTIC_STEEL = False   # INP: supports use the concrete material CDP_25
EXPLICIT_PRECISION = SINGLE  # SINGLE or DOUBLE_PLUS_PACK
NUM_CPUS = 2                # must not exceed the CPUs Abaqus can use (this PC: 2)
SUBMIT_JOB = False           # False: only create the job + save .cae (True: submit and wait)

MODEL_NAME = 'Deep_Beam_Impact'
JOB_NAME = 'Deep_Beam_Impact_Job'
CAE_NAME = 'Deep_Beam_Impact'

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
# Beam: built directly in global coordinates (section in XY, extruded along +Z)
s = model.ConstrainedSketch(name='S_Beam', sheetSize=2000.0)
s.rectangle(point1=(0.0, 0.0), point2=(BEAM_W, BEAM_D))
p_beam = model.Part(name='Beam', dimensionality=THREE_D, type=DEFORMABLE_BODY)
p_beam.BaseSolidExtrude(sketch=s, depth=BEAM_L)

# Support block: x 0..80, y -50..0, z 0..100 (placed at z = 50 and 1050)
s = model.ConstrainedSketch(name='S_Support', sheetSize=500.0)
s.rectangle(point1=(0.0, -SUP_H), point2=(SUP_W, 0.0))
p_sup = model.Part(name='Support', dimensionality=THREE_D, type=DEFORMABLE_BODY)
p_sup.BaseSolidExtrude(sketch=s, depth=SUP_L)


def make_wire(part_name, sketch_name, segments):
    """segments: list of ((u1, v1), (u2, v2)) drawn in the part XY plane"""
    sk = model.ConstrainedSketch(name=sketch_name, sheetSize=4000.0)
    for (a, b) in segments:
        sk.Line(point1=a, point2=b)
    p = model.Part(name=part_name, dimensionality=THREE_D, type=DEFORMABLE_BODY)
    p.BaseWire(sketch=sk)
    return p


def polyline(pts):
    return [(pts[i], pts[i + 1]) for i in range(len(pts) - 1)]


# Longitudinal bars lie in a YZ plane: sketched as (u, v) = (z, y), later rotated -90 deg about Y
p_ten1 = make_wire('Rebar_Tension', 'S_Ten1', polyline(
    [(1190.0, 441.0), (1190.0, 10.0), (10.0, 10.0), (10.0, 441.0)]))
p_ten2 = make_wire('Rebar_Tension_2nd', 'S_Ten2', polyline(
    [(1180.0, 441.0), (1180.0, 25.0), (20.0, 25.0), (20.0, 441.0)]))
p_comp = make_wire('Rebar_Compression', 'S_Comp', polyline(
    [(10.0, 59.0), (10.0, 490.0), (1190.0, 490.0), (1190.0, 59.0)]))
# Stirrup (open, as in the INP) in the XY plane at z = 0, placed at z = 150 ... 1050
p_stir = make_wire('Stirrups', 'S_Stir', polyline(
    [(70.0, 490.0), (10.0, 490.0), (10.0, 10.0), (70.0, 10.0), (70.0, 442.0)]))
# Horizontal loops: sketched as (u, v) = (x, z), rotated +90 deg about X into the XZ plane
p_long = make_wire('Long_Stirrups', 'S_Long', polyline(
    [(70.0, 10.0), (70.0, 1190.0), (10.0, 1190.0), (10.0, 10.0), (70.0, 10.0)]))

# Impactor: discrete rigid disc (sketch plane XY, normal +Z) with its reference point at the centre
s = model.ConstrainedSketch(name='S_Impactor', sheetSize=500.0)
s.CircleByCenterPerimeter(center=(0.0, 0.0), point1=(IMP_R, 0.0))
p_imp = model.Part(name='Impactor', dimensionality=THREE_D, type=DISCRETE_RIGID_SURFACE)
p_imp.BaseShell(sketch=s)
p_imp.ReferencePoint(point=(0.0, 0.0, 0.0))

# =========================================================================
# 4. MATERIALS & SECTIONS
# =========================================================================
mat_conc = model.Material(name='CDP_25')
mat_conc.Density(table=((2.4e-09, ),))
mat_conc.Elastic(table=((25253.0, 0.2), ))
mat_conc.ConcreteDamagedPlasticity(table=((30.0, 0.1, 1.16, 0.667, 0.0005), ))
mat_conc.concreteDamagedPlasticity.ConcreteCompressionHardening(table=(
    (7.5, 0.0), (9.57955, 5.66e-06), (11.7252, 1.69e-05),
    (13.7206, 3.42e-05), (15.5499, 5.8e-05), (17.2034, 8.88e-05),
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
    (0.0, 0.0), (0.291824, 0.000526094), (0.489163, 0.00105219),
    (0.618251, 0.00157828), (0.701387, 0.00210438), (0.755399, 0.00263047),
    (0.791995, 0.00315656), (0.818777, 0.00368266), (0.840353, 0.00420875),
    (0.859293, 0.00473485), (0.876873, 0.00526094),
))

mat_steel = model.Material(name='Q355')
mat_steel.Density(table=((7.8e-09, ),))
mat_steel.Elastic(table=((210832.0, 0.3), ))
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
mat_sup = model.Material(name='Steel-Elastic')
mat_sup.Density(table=((7.8e-09, ),))
mat_sup.Elastic(table=((210000.0, 0.3), ))

model.HomogeneousSolidSection(name='Concrete', material='CDP_25')
model.HomogeneousSolidSection(name='Support_Section',
                              material='Steel-Elastic' if SUPPORT_AS_ELASTIC_STEEL else 'CDP_25')

model.CircularProfile(name='Prof_D14', r=R_TEN)
model.CircularProfile(name='Prof_D8', r=R_COMP)
model.CircularProfile(name='Prof_D6', r=R_STIR)
model.BeamSection(name='Sec_D14', integration=DURING_ANALYSIS, profile='Prof_D14',
                  material='Q355', poissonRatio=0.3)
model.BeamSection(name='Sec_D8', integration=DURING_ANALYSIS, profile='Prof_D8',
                  material='Q355', poissonRatio=0.3)
model.BeamSection(name='Sec_D6', integration=DURING_ANALYSIS, profile='Prof_D6',
                  material='Q355', poissonRatio=0.3)

p_beam.SectionAssignment(region=regionToolset.Region(cells=p_beam.cells), sectionName='Concrete')
p_sup.SectionAssignment(region=regionToolset.Region(cells=p_sup.cells), sectionName='Support_Section')
for p, sec in [(p_ten1, 'Sec_D14'), (p_ten2, 'Sec_D14'), (p_comp, 'Sec_D8'),
               (p_stir, 'Sec_D6'), (p_long, 'Sec_D6')]:
    p.SectionAssignment(region=regionToolset.Region(edges=p.edges), sectionName=sec)
    p.assignBeamSectionOrientation(region=regionToolset.Region(edges=p.edges),
                                   method=N1_COSINES, n1=(0.0, 0.0, -1.0))

# =========================================================================
# 5. MESH (part level, Explicit library)
# =========================================================================
for p, size in [(p_beam, BEAM_SEED), (p_sup, SUPPORT_SEED)]:
    p.setMeshControls(regions=p.cells, elemShape=HEX, technique=STRUCTURED)
    p.setElementType(regions=(p.cells,), elemTypes=(mesh.ElemType(elemCode=C3D8R, elemLibrary=EXPLICIT),))
    p.seedPart(size=size, deviationFactor=0.1, minSizeFactor=0.1)

for p in (p_ten1, p_ten2, p_comp, p_stir, p_long):
    p.setElementType(regions=(p.edges,), elemTypes=(mesh.ElemType(elemCode=B31, elemLibrary=EXPLICIT),))
    p.seedPart(size=REBAR_SEED, deviationFactor=0.1, minSizeFactor=0.1)

p_imp.seedPart(size=IMPACTOR_SEED, deviationFactor=0.1, minSizeFactor=0.1)

for p in (p_beam, p_sup, p_ten1, p_ten2, p_comp, p_stir, p_long, p_imp):
    p.generateMesh()
    if p.getUnmeshedRegions() is not None:
        print('WARNING: part %s has unmeshed regions!' % p.name)
    print('Mesh %-18s nodes=%6d  elements=%6d' % (p.name, len(p.nodes), len(p.elements)))

# =========================================================================
# 6. ASSEMBLY
# =========================================================================
asm = model.rootAssembly
asm.DatumCsysByDefault(CARTESIAN)
AX_X, AX_Y = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)

inst_beam = asm.Instance(name='Beam-1', part=p_beam, dependent=ON)

inst_sup = []
for k, z0 in enumerate(SUP_Z, start=1):
    inst = asm.Instance(name='Support-%d' % k, part=p_sup, dependent=ON)
    asm.translate(instanceList=(inst.name,), vector=(0.0, 0.0, z0))
    inst_sup.append(inst)

rebar_names = []


def add_rebars(part, base, entries, rotation=None):
    """entries: [(suffix, (x, y, z)), ...]"""
    names = []
    for suffix, vec in entries:
        nm = '%s-%s' % (base, suffix)
        asm.Instance(name=nm, part=part, dependent=ON)
        names.append(nm)
        if rotation is not None:
            asm.rotate(instanceList=(nm,), axisPoint=(0.0, 0.0, 0.0),
                       axisDirection=rotation[0], angle=rotation[1])
        asm.translate(instanceList=(nm,), vector=vec)
    rebar_names.extend(names)
    return names


bars = [('x%d' % int(x), (x, 0.0, 0.0)) for x in X_BARS]
add_rebars(p_ten1, 'Rebar_Tension', bars, (AX_Y, -90.0))
add_rebars(p_ten2, 'Rebar_Tension_2nd', bars, (AX_Y, -90.0))
add_rebars(p_comp, 'Rebar_Compression', bars, (AX_Y, -90.0))
add_rebars(p_stir, 'Stirrup', [('z%d' % int(z), (0.0, 0.0, z)) for z in STIR_Z])
add_rebars(p_long, 'Long_Stirrup', [('y%d' % int(y * 10), (0.0, y, 0.0)) for y in LONG_STIR_Y],
           (AX_X, 90.0))

# impactor: rotate +90 deg about X -> shell normal points down (-Y); reference point at the disc centre
inst_imp = asm.Instance(name='Impactor-1', part=p_imp, dependent=ON)
asm.rotate(instanceList=(inst_imp.name,), axisPoint=(0.0, 0.0, 0.0), axisDirection=AX_X, angle=90.0)
asm.translate(instanceList=(inst_imp.name,), vector=(IMP_X, BEAM_D + IMPACT_GAP, IMP_Z))
asm.regenerate()


def check_inside_beam(inst, tol=1e-3):
    for v in inst.vertices:
        x, y, z = v.pointOn[0]
        if (x < -tol or x > BEAM_W + tol or y < -tol or y > BEAM_D + tol or z < -tol or z > BEAM_L + tol):
            print('WARNING: %s is outside the beam (vertex %s)' % (inst.name, str((x, y, z))))
            return False
    return True


ok = True
for nm in rebar_names:
    ok = check_inside_beam(asm.instances[nm]) and ok
print('Rebar placement check: %s (%d bar instances)' % ('OK' if ok else 'PROBLEM - see warnings', len(rebar_names)))

# =========================================================================
# 7. CONSTRAINTS
# =========================================================================
# 7a. all reinforcement embedded in the beam
seq = None
for nm in rebar_names:
    arr = asm.instances[nm].edges
    seq = arr if seq is None else seq + arr
rebar_set = asm.Set(name='Rebar_All', edges=seq)
model.EmbeddedRegion(name='Constraint-Embed', embeddedRegion=rebar_set,
                     hostRegion=regionToolset.Region(cells=inst_beam.cells),
                     weightFactorTolerance=1e-06, absoluteTolerance=0.0,
                     fractionalTolerance=0.05, toleranceMethod=BOTH)

# Abaqus 2022+ renamed master/slave -> main/secondary; try the new names first
def create_tie(name, main_surf, sec_surf):
    kw = dict(name=name, positionToleranceMethod=COMPUTED, adjust=ON, tieRotations=ON, thickness=ON)
    try:
        return model.Tie(main=main_surf, secondary=sec_surf, **kw)
    except TypeError:
        return model.Tie(master=main_surf, slave=sec_surf, **kw)


def create_contact_pair(name, main_surf, sec_surf, prop):
    kw = dict(name=name, createStepName='Initial', mechanicalConstraint=KINEMATIC, sliding=FINITE,
              interactionProperty=prop, initialClearance=OMIT, datumAxis=None, clearanceRegion=None)
    try:
        return model.SurfaceToSurfaceContactExp(main=main_surf, secondary=sec_surf, **kw)
    except TypeError:
        return model.SurfaceToSurfaceContactExp(master=main_surf, slave=sec_surf, **kw)


# 7b. supports tied to the beam bottom face (master = beam bottom, slave = support top)
beam_bottom = inst_beam.faces.findAt(((BEAM_W / 2.0, 0.0, BEAM_L / 2.0),))
surf_bottom = asm.Surface(side1Faces=beam_bottom, name='Surf_Beam_Bottom')
for k, (inst, z0) in enumerate(zip(inst_sup, SUP_Z), start=1):
    top = inst.faces.findAt(((SUP_W / 2.0, 0.0, z0 + SUP_L / 2.0),))
    s_top = asm.Surface(side1Faces=top, name='Surf_Support_Top_%d' % k)
    create_tie('Tie_Support_%d' % k, surf_bottom, s_top)

# =========================================================================
# 8. IMPACTOR: reference point, mass, contact surfaces
# =========================================================================
rp_id = list(p_imp.referencePoints.keys())[0]
rp = inst_imp.referencePoints[rp_id]
asm.Set(referencePoints=(rp,), name='RP_Impactor')
rp_region = regionToolset.Region(referencePoints=(rp,))
asm.engineeringFeatures.PointMassInertia(name='Inertia-1', region=rp_region,
                                         mass=IMPACT_MASS, alpha=0.0, composite=0.0)


def impactor_surface():
    """master surface on the disc; the side facing the beam is chosen from the shell normal"""
    fcs = inst_imp.faces
    down = None
    try:
        nrm = fcs[0].getNormal()
        down = nrm[1] < 0.0
    except Exception:
        down = None
    if down is True:
        return asm.Surface(side1Faces=fcs, name='Surf_Impactor')
    if down is False:
        return asm.Surface(side2Faces=fcs, name='Surf_Impactor')
    print('Note: shell normal not readable -> impactor contact surface uses both sides')
    return asm.Surface(side1Faces=fcs, side2Faces=fcs, name='Surf_Impactor')


surf_imp = impactor_surface()
beam_top = inst_beam.faces.findAt(((BEAM_W / 2.0, BEAM_D, BEAM_L / 2.0),))
surf_top = asm.Surface(side1Faces=beam_top, name='Surf_Beam_Top')

# contact property + kinematic contact pair (rigid impactor = master, deformable beam top = slave)
model.ContactProperty('IntProp-1')
model.interactionProperties['IntProp-1'].TangentialBehavior(
    formulation=PENALTY, directionality=ISOTROPIC, slipRateDependency=OFF,
    pressureDependency=OFF, temperatureDependency=OFF, dependencies=0,
    table=((MU_FRICTION,),), shearStressLimit=None, maximumElasticSlip=FRACTION,
    fraction=0.005, elasticSlipStiffness=None)
model.interactionProperties['IntProp-1'].NormalBehavior(
    pressureOverclosure=HARD, allowSeparation=ON, constraintEnforcementMethod=DEFAULT)
create_contact_pair('Int-1', surf_imp, surf_top, 'IntProp-1')

# =========================================================================
# 9. BOUNDARY CONDITIONS, INITIAL VELOCITY, STEP
# =========================================================================
# supports: bottom faces fully fixed
sup_bottom = []
for k, (inst, z0) in enumerate(zip(inst_sup, SUP_Z), start=1):
    sup_bottom.append(asm.Set(name='_supbot_%d' % k,
                              faces=inst.faces.findAt(((SUP_W / 2.0, -SUP_H, z0 + SUP_L / 2.0),))))
base_set = asm.SetByBoolean(name='Set_Support_Base', sets=tuple(sup_bottom))
model.EncastreBC(name='BC-1', createStepName='Initial', region=base_set)

# impactor: only the vertical translation is free
model.DisplacementBC(name='BC-2', createStepName='Initial', region=rp_region,
                     u1=SET, u2=UNSET, u3=SET, ur1=SET, ur2=SET, ur3=SET,
                     amplitude=UNSET, distributionType=UNIFORM, fieldName='', localCsys=None)

model.Velocity(name='Predefined Field-1', region=rp_region, field='', distributionType=MAGNITUDE,
               velocity1=0.0, velocity2=-IMPACT_V0, velocity3=0.0, omega=0.0)

model.ExplicitDynamicsStep(name='Step-1', previous='Initial', timePeriod=STEP_TIME, nlgeom=ON)

# =========================================================================
# 10. OUTPUT REQUESTS
# =========================================================================
model.fieldOutputRequests['F-Output-1'].setValues(
    variables=('A', 'RF', 'U', 'V', 'DAMAGEC', 'DAMAGET', 'PEEQ', 'S', 'STATUS'),
    numIntervals=FIELD_INTERVALS)
model.historyOutputRequests['H-Output-1'].setValues(
    variables=('ALLIE', 'ALLKE', 'ALLAE', 'ETOTAL'), numIntervals=HIST_INTERVALS)
# impact force (RF2 of the rigid body), displacement, velocity, acceleration of the impactor
model.HistoryOutputRequest(name='H-Impactor', createStepName='Step-1',
                           variables=('U2', 'V2', 'A2', 'RF2'),
                           region=asm.sets['RP_Impactor'], numIntervals=HIST_INTERVALS)

# =========================================================================
# 11. JOB, SAVE (submit only if SUBMIT_JOB = True)
# =========================================================================
if JOB_NAME in mdb.jobs.keys():
    del mdb.jobs[JOB_NAME]
job = mdb.Job(name=JOB_NAME, model=MODEL_NAME,
              description='RC deep beam, drop-weight impact (Explicit)',
              type=ANALYSIS, explicitPrecision=EXPLICIT_PRECISION,
              numCpus=NUM_CPUS, numDomains=NUM_CPUS, numGPUs=0)
mdb.saveAs(pathName=CAE_NAME)
print('Saved %s.cae in %s' % (CAE_NAME, os.getcwd()))

if not ok:
    print('Job NOT submitted: some reinforcement lies outside the beam. Check the warnings above.')
elif SUBMIT_JOB:
    print('Submitting %s ...' % JOB_NAME)
    job.submit(consistencyChecking=OFF)
    job.waitForCompletion()
    print('Job finished with status: %s' % str(job.status))
    if str(job.status) != 'COMPLETED':
        print('Check %s.msg / %s.dat / %s.sta in %s' % (JOB_NAME, JOB_NAME, JOB_NAME, os.getcwd()))
else:
    print('SUBMIT_JOB is False: job "%s" created, not submitted.' % JOB_NAME)
