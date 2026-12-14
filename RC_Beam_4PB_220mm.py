# -*- coding: utf-8 -*-
"""
Full Parametric FEA Modeling Script (v2): 4-Point Bending of Reinforced UHPC Beam
Solver: Abaqus/Explicit        Units: N, mm, tonne, s
Author: Sowrob

What this script does:
  builds the complete model (parts, materials, sections, mesh, assembly,
  embedded rebars, roller coupling, contact, explicit step, BCs, outputs),
  CREATES the job but does NOT submit it, and saves the .cae file.
  Afterwards: open the .cae -> Job Manager -> rename / edit -> submit when ready.

Changes from v1 (found by reviewing Job-1.inp):
  * Beam element = C3D8R (Explicit library). C3D8I is Standard-only.
  * All rebars seeded at REBAR_SEED (<= host mesh size) for good embedding.
  * Stirrup size and rebar positions now follow BEAM_WIDTH / BEAM_DEPTH.
  * Smooth-step amplitude instead of a linear ramp.
  * Energy output includes ALLIE (needed for the ALLKE/ALLIE < 5 % check).
  * Reaction/displacement history for BOTH loading rollers + midspan node.
  * Loading-roller reference points: only UR1 (rotation about X) is free.
  * Out-of-plane restraint only on the x=0 node line of the two end faces.
"""

from abaqus import *
from abaqusConstants import *
import regionToolset
import mesh
import os

# =========================================================================
# 1. PARAMETRIC GEOMETRY & ANALYSIS INPUTS (Units: N, mm, tonne, s)
# =========================================================================
BEAM_WIDTH = 150.0          # X: -75 to +75 mm
BEAM_DEPTH = 220.0          # Y: -110 to +110 mm (use 250.0 or 280.0 for parametric runs)
BEAM_LENGTH = 2500.0        # Z: 0 to 2500 mm

SUPPORT_Z1 = 150.0          # Left bottom support center
SUPPORT_Z2 = 2350.0         # Right bottom support center
LOAD_Z1 = 1050.0            # Left top loading roller center
LOAD_Z2 = 1450.0            # Right top loading roller center
ROLLER_RADIUS = 100.0       # Support/Loading semi-cylindrical roller radius

TENSION_BAR_RAD = 7.95      # ~16 mm diameter bar
COMP_BAR_RAD = 4.765        # ~9.5 mm diameter bar
STIRRUP_RAD = 4.765         # ~9.5 mm diameter stirrup (same section as comp. bar)
BAR_OFFSET = 25.0           # distance: bar centre -> concrete face (bars at x=+-50, y=+-85)
STIRRUP_SPACING = 80.0
STIRRUP_Z_START = 50.0
STIRRUP_Z_END = 2450.0      # 31 stirrups from Z=50 to Z=2450 mm

MESH_SIZE = 25.0            # concrete beam seed size (mm)
REBAR_SEED = 25.0           # rebar/stirrup seed size (keep <= MESH_SIZE)
ROLLER_SEED = 20.0          # roller seed size (smaller = smaller stable time step!)

MAX_DEFLECTION = -50.0      # applied displacement U2 at loading rollers (mm)
STEP_TIME = 5.0             # explicit step duration (s)
MU_FRICTION = 0.35          # contact friction (check support reaction RF3 after the run)
NUM_CPUS = 4                # for the job (explicit: domains = CPUs)

SAVE_CAE = True

MODEL_NAME = 'Model_1_{}mm'.format(int(BEAM_DEPTH))
JOB_NAME = 'Job-{}'.format(int(BEAM_DEPTH))
CAE_NAME = 'UHPC_4PB_{}mm'.format(int(BEAM_DEPTH))

# Release the viewport first: deleting a model that is currently displayed can fail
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
        print('Could not delete the old model (%s) -> using new model name %s' % (str(err), MODEL_NAME))
model = mdb.Model(name=MODEL_NAME)
if 'Model-1' in mdb.models.keys():
    try:
        del mdb.models['Model-1']
    except Exception:
        pass

half_w = BEAM_WIDTH / 2.0
half_d = BEAM_DEPTH / 2.0
x_bar = half_w - BAR_OFFSET          # +-50
y_ten = -half_d + BAR_OFFSET         # -85
y_comp = half_d - BAR_OFFSET         # +85
roller_y = half_d + ROLLER_RADIUS    # |y| of roller centre line (210)

# =========================================================================
# 2. CREATE PARTS
# =========================================================================
s_beam = model.ConstrainedSketch(name='BeamSketch', sheetSize=500.0)
s_beam.rectangle(point1=(-half_w, -half_d), point2=(half_w, half_d))
p_beam = model.Part(name='Beam', dimensionality=THREE_D, type=DEFORMABLE_BODY)
p_beam.BaseSolidExtrude(sketch=s_beam, depth=BEAM_LENGTH)

for z_plane in [SUPPORT_Z1, LOAD_Z1, LOAD_Z2, SUPPORT_Z2]:
    datum = p_beam.DatumPlaneByPrincipalPlane(principalPlane=XYPLANE, offset=z_plane)
    p_beam.PartitionCellByDatumPlane(datumPlane=p_beam.datums[datum.id], cells=p_beam.cells)

s_ten = model.ConstrainedSketch(name='TensionSketch', sheetSize=3000.0)
s_ten.Line(point1=(0.0, 0.0), point2=(BEAM_LENGTH, 0.0))
p_ten = model.Part(name='Tension_Rebar', dimensionality=THREE_D, type=DEFORMABLE_BODY)
p_ten.BaseWire(sketch=s_ten)

s_comp = model.ConstrainedSketch(name='CompSketch', sheetSize=3000.0)
s_comp.Line(point1=(0.0, 0.0), point2=(BEAM_LENGTH, 0.0))
p_comp = model.Part(name='Compression_Rebar', dimensionality=THREE_D, type=DEFORMABLE_BODY)
p_comp.BaseWire(sketch=s_comp)

stirrup_w = BEAM_WIDTH - 2.0 * BAR_OFFSET     # 100
stirrup_h = BEAM_DEPTH - 2.0 * BAR_OFFSET     # 170
s_stir = model.ConstrainedSketch(name='StirrupSketch', sheetSize=500.0)
s_stir.rectangle(point1=(-stirrup_w / 2.0, -stirrup_h / 2.0),
                 point2=(stirrup_w / 2.0, stirrup_h / 2.0))
p_stir = model.Part(name='Stirrups', dimensionality=THREE_D, type=DEFORMABLE_BODY)
p_stir.BaseWire(sketch=s_stir)

# Semi-cylindrical roller: curved side toward -Y, flat face at local y = 0, axis along local Z
s_sup = model.ConstrainedSketch(name='SupportSketch', sheetSize=300.0)
s_sup.ArcByCenterEnds(center=(0.0, 0.0), point1=(ROLLER_RADIUS, 0.0),
                      point2=(-ROLLER_RADIUS, 0.0), direction=CLOCKWISE)
s_sup.Line(point1=(-ROLLER_RADIUS, 0.0), point2=(ROLLER_RADIUS, 0.0))
p_sup = model.Part(name='Support', dimensionality=THREE_D, type=DEFORMABLE_BODY)
p_sup.BaseSolidExtrude(sketch=s_sup, depth=BEAM_WIDTH)

# =========================================================================
# 3. MATERIALS & SECTIONS
# =========================================================================
mat_uhpc = model.Material(name='UHPC_NEW')
mat_uhpc.Density(table=((2.4e-09, ), ))
mat_uhpc.Elastic(table=((25253.0, 0.2), ))
mat_uhpc.ConcreteDamagedPlasticity(table=((30.0, 0.1, 1.16, 0.67, 0.0005), ))

mat_uhpc.concreteDamagedPlasticity.ConcreteCompressionHardening(table=(
    (7.5, 0.0), (9.57955, 5.66e-06), (11.7252, 1.69e-05), (13.7206, 3.42e-05),
    (15.5499, 5.8e-05), (17.2034, 8.88e-05), (18.6765, 0.000126674),
    (19.9698, 0.000171711), (21.0878, 0.000223691), (22.0381, 0.000282306),
    (22.831, 0.000347158), (23.4781, 0.000417786), (23.9918, 0.000493693),
    (24.3851, 0.00057437), (24.6706, 0.000659314), (24.8606, 0.000748037),
    (24.9668, 0.000840082), (25.0, 0.000935019), (24.9677, 0.0010363),
    (22.293, 0.00224471), (18.7929, 0.00348581), (15.8913, 0.00470322),
    (13.6399, 0.00589487), (11.893, 0.00706655), (10.5161, 0.00822357),
    (9.41051, 0.00936985), (8.50692, 0.0105081), (7.7565, 0.0116403),
    (7.1244, 0.0127679), (6.58531, 0.0138917), (6.12049, 0.0150126),
    (5.71583, 0.0161312), (5.36053, 0.0172477), (5.04619, 0.0183627),
    (4.76618, 0.0194763), (4.51524, 0.0205887), (4.2891, 0.0217002),
    (4.08428, 0.0228108), (3.89794, 0.0239206), (3.72769, 0.0250299),
    (3.57156, 0.0261386), (3.42786, 0.0272468), (3.29518, 0.0283545),
    (3.17231, 0.0294619), (3.0582, 0.0305689), (2.95194, 0.0316756),
    (2.85277, 0.032782), (2.76, 0.0338882)
))

mat_uhpc.concreteDamagedPlasticity.ConcreteCompressionDamage(table=(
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
    (0.8896, 0.0338882)
))

mat_uhpc.concreteDamagedPlasticity.ConcreteTensionStiffening(table=(
    (4.0, 0.0), (2.83271, 0.00073212), (2.04335, 0.00146424),
    (1.52699, 0.00219636), (1.19445, 0.00292848), (0.978403, 0.0036606),
    (0.832021, 0.00439272), (0.724891, 0.00512484), (0.638587, 0.00585696),
    (0.562828, 0.00658908), (0.49251, 0.0073212), (0.425588, 0.00805332)
))

mat_uhpc.concreteDamagedPlasticity.ConcreteTensionDamage(table=(
    (0.0, 0.0), (0.291824, 0.00073212), (0.489163, 0.00146424),
    (0.618251, 0.00219636), (0.701387, 0.00292848), (0.755399, 0.0036606),
    (0.791995, 0.00439272), (0.818777, 0.00512484), (0.840353, 0.00585696),
    (0.859293, 0.00658908), (0.876873, 0.0073212), (0.893603, 0.00805332)
))

mat_steel = model.Material(name='Steel')
mat_steel.Density(table=((7.8e-09, ), ))
mat_steel.Elastic(table=((200000.0, 0.3), ))
mat_steel.Plastic(table=(
    (418.382, 0.0), (419.254, 9.9e-05), (419.514, 0.000199),
    (439.149, 0.007653), (459.006, 0.015053), (478.898, 0.022398),
    (498.164, 0.029689), (515.572, 0.036928), (530.053, 0.044114),
    (541.638, 0.051249), (551.174, 0.058334), (559.522, 0.065369),
    (567.242, 0.072355), (574.644, 0.079292), (581.89, 0.086182),
    (589.064, 0.093024), (596.215, 0.09982), (603.366, 0.10657),
    (610.533, 0.113275), (617.726, 0.119935), (624.949, 0.126551),
    (632.205, 0.133123), (639.498, 0.139653), (641.222, 0.143154),
    (645.395, 0.149955), (651.363, 0.160157), (657.017, 0.170358),
    (662.39, 0.18056), (667.512, 0.190762), (672.406, 0.200964),
    (675.552, 0.207765)
))

mat_sup = model.Material(name='Steel-Elastic')
mat_sup.Density(table=((7.8e-09, ), ))
mat_sup.Elastic(table=((210000.0, 0.3), ))

model.HomogeneousSolidSection(name='Concrete', material='UHPC_NEW')
model.HomogeneousSolidSection(name='Support_Section', material='Steel-Elastic')

model.CircularProfile(name='Tension_Size', r=TENSION_BAR_RAD)
model.CircularProfile(name='Compression_Transverse_Rebar', r=COMP_BAR_RAD)

model.BeamSection(name='Steel_Tension', integration=DURING_ANALYSIS,
                  profile='Tension_Size', material='Steel', poissonRatio=0.3)
model.BeamSection(name='Steel_Compression_Stirrups', integration=DURING_ANALYSIS,
                  profile='Compression_Transverse_Rebar', material='Steel', poissonRatio=0.3)

p_beam.SectionAssignment(region=regionToolset.Region(cells=p_beam.cells), sectionName='Concrete')
p_sup.SectionAssignment(region=regionToolset.Region(cells=p_sup.cells), sectionName='Support_Section')

for p_wire, sec in [(p_ten, 'Steel_Tension'),
                    (p_comp, 'Steel_Compression_Stirrups'),
                    (p_stir, 'Steel_Compression_Stirrups')]:
    p_wire.SectionAssignment(region=regionToolset.Region(edges=p_wire.edges), sectionName=sec)
    p_wire.assignBeamSectionOrientation(region=regionToolset.Region(edges=p_wire.edges),
                                        method=N1_COSINES, n1=(0.0, 0.0, -1.0))

# =========================================================================
# 4. MESH (part level)   -- Explicit element library only!
# =========================================================================
# Concrete: C3D8R + enhanced hourglass control (C3D8I does NOT exist in Explicit)
p_beam.setMeshControls(regions=p_beam.cells, elemShape=HEX, technique=STRUCTURED)
p_beam.setElementType(regions=(p_beam.cells,), elemTypes=(
    mesh.ElemType(elemCode=C3D8R, elemLibrary=EXPLICIT, hourglassControl=ENHANCED),))
p_beam.seedPart(size=MESH_SIZE, deviationFactor=0.1, minSizeFactor=0.1)

# Rollers: C3D8R, swept hex mesh
try:
    p_sup.setMeshControls(regions=p_sup.cells, elemShape=HEX, technique=SWEEP,
                          algorithm=ADVANCING_FRONT)
except Exception as err:
    print('Note: sweep control for rollers not applied (%s) - using default' % str(err))
p_sup.setElementType(regions=(p_sup.cells,), elemTypes=(
    mesh.ElemType(elemCode=C3D8R, elemLibrary=EXPLICIT, hourglassControl=ENHANCED),))
p_sup.seedPart(size=ROLLER_SEED, deviationFactor=0.1, minSizeFactor=0.1)

# Rebars and stirrups: B31 beam elements
for p_wire in (p_ten, p_comp, p_stir):
    p_wire.setElementType(regions=(p_wire.edges,), elemTypes=(
        mesh.ElemType(elemCode=B31, elemLibrary=EXPLICIT),))
    p_wire.seedPart(size=REBAR_SEED, deviationFactor=0.1, minSizeFactor=0.1)

for p_all in (p_beam, p_sup, p_ten, p_comp, p_stir):
    p_all.generateMesh()
    if p_all.getUnmeshedRegions() is not None:
        print('WARNING: part %s has unmeshed regions!' % p_all.name)
    print('Mesh %-18s nodes=%6d  elements=%6d' % (p_all.name, len(p_all.nodes), len(p_all.elements)))

# =========================================================================
# 5. ASSEMBLY
# =========================================================================
asm = model.rootAssembly
asm.DatumCsysByDefault(CARTESIAN)


def check_inside_beam(inst, tol=1e-3):
    """Warn if any vertex of a rebar/stirrup instance lies outside the concrete block."""
    for v in inst.vertices:
        x, y, z = v.pointOn[0]
        if (abs(x) > half_w + tol or abs(y) > half_d + tol or
                z < -tol or z > BEAM_LENGTH + tol):
            print('WARNING: %s is outside the beam (vertex %s)' % (inst.name, str((x, y, z))))
            return False
    return True


inst_beam = asm.Instance(name='Beam-1', part=p_beam, dependent=ON)

rebar_instances = []

# Tension rebars (2): wire along local X -> rotate -90 deg about Y -> lies along +Z
for idx, x_pos in enumerate([-x_bar, x_bar], start=1):
    inst = asm.Instance(name='Tension_Rebar-{}'.format(idx), part=p_ten, dependent=ON)
    asm.rotate(instanceList=(inst.name,), axisPoint=(0.0, 0.0, 0.0),
               axisDirection=(0.0, 1.0, 0.0), angle=-90.0)
    asm.translate(instanceList=(inst.name,), vector=(x_pos, y_ten, 0.0))
    rebar_instances.append(inst)

# Compression rebars (2)
for idx, x_pos in enumerate([-x_bar, x_bar], start=1):
    inst = asm.Instance(name='Compression_Rebar-{}'.format(idx), part=p_comp, dependent=ON)
    asm.rotate(instanceList=(inst.name,), axisPoint=(0.0, 0.0, 0.0),
               axisDirection=(0.0, 1.0, 0.0), angle=-90.0)
    asm.translate(instanceList=(inst.name,), vector=(x_pos, y_comp, 0.0))
    rebar_instances.append(inst)

# Stirrups (31): closed loop in XY plane, translated along Z
n_stirrups = int(round((STIRRUP_Z_END - STIRRUP_Z_START) / STIRRUP_SPACING)) + 1
for i in range(n_stirrups):
    inst = asm.Instance(name='Stirrups-{}'.format(i + 1), part=p_stir, dependent=ON)
    asm.translate(instanceList=(inst.name,),
                  vector=(0.0, 0.0, STIRRUP_Z_START + i * STIRRUP_SPACING))
    rebar_instances.append(inst)

# Loading rollers (top): curved side down, flat face at y = +roller_y
# rotate +90 deg about Y: local z -> global X, then translate (-half_w, roller_y, z)
load_insts = []
for idx, z_pos in enumerate([LOAD_Z1, LOAD_Z2], start=1):
    inst = asm.Instance(name='Load_Roller-{}'.format(idx), part=p_sup, dependent=ON)
    asm.rotate(instanceList=(inst.name,), axisPoint=(0.0, 0.0, 0.0),
               axisDirection=(0.0, 1.0, 0.0), angle=90.0)
    asm.translate(instanceList=(inst.name,), vector=(-half_w, roller_y, z_pos))
    load_insts.append((inst, z_pos))

# Support rollers (bottom): flip about Z (curved side up), then same as above
sup_insts = []
for idx, z_pos in enumerate([SUPPORT_Z1, SUPPORT_Z2], start=1):
    inst = asm.Instance(name='Support_Roller-{}'.format(idx), part=p_sup, dependent=ON)
    asm.rotate(instanceList=(inst.name,), axisPoint=(0.0, 0.0, 0.0),
               axisDirection=(0.0, 0.0, 1.0), angle=180.0)
    asm.rotate(instanceList=(inst.name,), axisPoint=(0.0, 0.0, 0.0),
               axisDirection=(0.0, 1.0, 0.0), angle=90.0)
    asm.translate(instanceList=(inst.name,), vector=(-half_w, -roller_y, z_pos))
    sup_insts.append((inst, z_pos))

asm.regenerate()

all_ok = True
for inst in rebar_instances:
    all_ok = check_inside_beam(inst) and all_ok
print('Rebar placement check: %s (%d rebar/stirrup instances)' %
      ('OK' if all_ok else 'PROBLEM - see warnings', len(rebar_instances)))

# =========================================================================
# 6. CONSTRAINTS
# =========================================================================
# 6a. Embedded rebars/stirrups in the concrete block
tmp_sets = []
for k, inst in enumerate(rebar_instances):
    nm = '_emb_{}'.format(k)
    tmp_sets.append(asm.Set(edges=inst.edges, name=nm))
rebar_set = asm.SetByBoolean(name='Rebar_Embed', sets=tuple(tmp_sets))
model.EmbeddedRegion(name='Constraint-Embed', embeddedRegion=rebar_set,
                     hostRegion=regionToolset.Region(cells=inst_beam.cells),
                     weightFactorTolerance=1e-06, absoluteTolerance=0.0,
                     fractionalTolerance=0.05, toleranceMethod=BOTH)

# 6b. Loading rollers: reference point at roller top, kinematic coupling to the flat face
rp_sets = []
for inst, z_pos in load_insts:
    rp_feat = asm.ReferencePoint(point=(0.0, roller_y, z_pos))
    rp = asm.referencePoints[rp_feat.id]
    asm.Set(referencePoints=(rp,), name='RP_Load_{}'.format(int(z_pos)))
    rp_sets.append(asm.sets['RP_Load_{}'.format(int(z_pos))])
    flat = inst.faces.findAt(((0.0, roller_y, z_pos),))
    surf = asm.Surface(side1Faces=flat, name='Surf_Load_{}'.format(int(z_pos)))
    model.Coupling(name='Coupling_Load_{}'.format(int(z_pos)),
                   controlPoint=regionToolset.Region(referencePoints=(rp,)),
                   surface=surf, influenceRadius=WHOLE_SURFACE, couplingType=KINEMATIC,
                   u1=ON, u2=ON, u3=ON, ur1=ON, ur2=ON, ur3=ON)
asm.SetByBoolean(name='RP_Load_All', sets=tuple(rp_sets))

# =========================================================================
# 7. CONTACT (general contact, Explicit)
# =========================================================================
model.ContactProperty('IntProp-1')
model.interactionProperties['IntProp-1'].TangentialBehavior(
    formulation=PENALTY, directionality=ISOTROPIC, slipRateDependency=OFF,
    pressureDependency=OFF, temperatureDependency=OFF, dependencies=0,
    table=((MU_FRICTION,),), shearStressLimit=None, maximumElasticSlip=FRACTION,
    fraction=0.005, elasticSlipStiffness=None)
model.interactionProperties['IntProp-1'].NormalBehavior(
    pressureOverclosure=HARD, allowSeparation=ON, constraintEnforcementMethod=DEFAULT)
model.ContactExp(name='Int-1', createStepName='Initial')
model.interactions['Int-1'].includedPairs.setValuesInStep(stepName='Initial', useAllstar=ON)
model.interactions['Int-1'].contactPropertyAssignments.appendInStep(
    stepName='Initial', assignments=((GLOBAL, SELF, 'IntProp-1'),))

# =========================================================================
# 8. STEP, AMPLITUDE, BOUNDARY CONDITIONS
# =========================================================================
model.ExplicitDynamicsStep(name='Step-1', previous='Initial',
                           timePeriod=STEP_TIME, nlgeom=ON)
model.SmoothStepAmplitude(name='Amp-1', timeSpan=STEP,
                          data=((0.0, 0.0), (STEP_TIME, 1.0)))

# Supports: flat bottom face of both support rollers fully pinned
sup_faces = []
for inst, z_pos in sup_insts:
    sup_faces.append(asm.Set(faces=inst.faces.findAt(((0.0, -roller_y, z_pos),)),
                             name='_sup_face_{}'.format(int(z_pos))))
asm.SetByBoolean(name='Set_Support_Faces', sets=tuple(sup_faces))
model.PinnedBC(name='BC-Support', createStepName='Initial',
               region=asm.sets['Set_Support_Faces'], localCsys=None)

# Loading: prescribed U2 (smooth), U1/U3 and UR2/UR3 fixed, UR1 (roller rotation) free
model.DisplacementBC(name='BC-Load', createStepName='Step-1',
                     region=asm.sets['RP_Load_All'],
                     u1=0.0, u2=MAX_DEFLECTION, u3=0.0,
                     ur1=UNSET, ur2=0.0, ur3=0.0,
                     amplitude='Amp-1', fixed=OFF, distributionType=UNIFORM,
                     fieldName='', localCsys=None)

# Out-of-plane (X) restraint: only the x=0 node line on the two end faces
tol_n = 0.3 * MESH_SIZE
oop_sets = []
for z_end in (0.0, BEAM_LENGTH):
    nd = inst_beam.nodes.getByBoundingBox(xMin=-tol_n, xMax=tol_n,
                                          yMin=-half_d - 1.0, yMax=half_d + 1.0,
                                          zMin=z_end - tol_n, zMax=z_end + tol_n)
    if len(nd) > 0:
        oop_sets.append(asm.Set(nodes=nd, name='_oop_{}'.format(int(z_end))))
if oop_sets:
    asm.SetByBoolean(name='Set_OutOfPlane', sets=tuple(oop_sets))
    model.DisplacementBC(name='BC-OutOfPlane', createStepName='Initial',
                         region=asm.sets['Set_OutOfPlane'],
                         u1=SET, u2=UNSET, u3=UNSET, ur1=UNSET, ur2=UNSET, ur3=UNSET,
                         amplitude=UNSET, distributionType=UNIFORM, fieldName='',
                         localCsys=None)
else:
    print('WARNING: no end-face nodes found for the out-of-plane BC')

# =========================================================================
# 9. OUTPUT REQUESTS
# =========================================================================
model.fieldOutputRequests['F-Output-1'].setValues(
    variables=('S', 'PE', 'PEEQ', 'U', 'RF', 'DAMAGEC', 'DAMAGET'), numIntervals=25)

# Whole-model energies: ALLIE is needed for the quasi-static check ALLKE/ALLIE < 5 %
model.historyOutputRequests['H-Output-1'].setValues(
    variables=('ALLIE', 'ALLKE', 'ALLAE', 'ALLWK', 'ETOTAL'), numIntervals=200)

# Load (RF2) and displacement (U2) of each loading roller. Total load = sum of both RF2
for z_pos in (LOAD_Z1, LOAD_Z2):
    model.HistoryOutputRequest(name='H-RP-{}'.format(int(z_pos)), createStepName='Step-1',
                               variables=('U2', 'RF2'),
                               region=asm.sets['RP_Load_{}'.format(int(z_pos))],
                               numIntervals=200)

# Midspan bottom-face deflection
nd_mid = inst_beam.nodes.getByBoundingBox(xMin=-tol_n, xMax=tol_n,
                                          yMin=-half_d - tol_n, yMax=-half_d + tol_n,
                                          zMin=0.5 * BEAM_LENGTH - tol_n,
                                          zMax=0.5 * BEAM_LENGTH + tol_n)
if len(nd_mid) > 0:
    asm.Set(nodes=nd_mid, name='Node_Mid_Bottom')
    model.HistoryOutputRequest(name='H-Midspan', createStepName='Step-1',
                               variables=('U2',), region=asm.sets['Node_Mid_Bottom'],
                               numIntervals=200)
else:
    print('WARNING: no midspan bottom node found - H-Midspan not created')

# =========================================================================
# 10. JOB  (created only - NOT submitted)
# =========================================================================
if JOB_NAME in mdb.jobs.keys():
    del mdb.jobs[JOB_NAME]
job = mdb.Job(name=JOB_NAME, model=MODEL_NAME,
              description='4-point bending, reinforced beam, depth {} mm (Explicit)'.format(int(BEAM_DEPTH)),
              type=ANALYSIS, numCpus=NUM_CPUS, numDomains=NUM_CPUS, numGPUs=0)
# job.writeInput(consistencyChecking=OFF)   # uncomment to only write the .inp file

if SAVE_CAE:
    mdb.saveAs(pathName=CAE_NAME)
    print('Saved: %s.cae in %s' % (CAE_NAME, os.getcwd()))

print('')
print('DONE. Model "%s" built, job "%s" created (not submitted).' % (MODEL_NAME, JOB_NAME))
print('Next: open the .cae, rename/edit the job in Job Manager, then submit.')
