# -*- coding: utf-8 -*-
"""
Thesis model: 5-storey RC frame, vertical mass irregularity, LTHA
Linear time-history analysis by modal superposition (Abaqus/Standard)
  Step "Modal"  : Frequency extraction (Lanczos, 15 modes, mass-normalised)
  Step "Step-2" : Modal Dynamic, base acceleration record in X (Amp-1)
Units: N, mm, tonne, s  (acceleration in mm/s^2)
Author: Sowrob

The model is rebuilt from the INP of the original thesis model (Model-5):
  4 columns 300x300, 4 beams/floor 250x380, slab 125 mm per floor, embedded
  truss rebars (T3D2), tie constraints, one lumped mass per floor on a
  distributing coupling, fixed base, ground-motion record (Amp-1).

The script creates a NEW model (MODEL_NAME). It never touches other models in the
open database, except an empty default 'Model-1' (no parts) which is removed.
At the end the job is created, the .cae is saved and the job is SUBMITTED.
"""

from abaqus import *
from abaqusConstants import *
import regionToolset
import mesh
import os

try:
    import step as _abq_step
except Exception:
    _abq_step = None

# =========================================================================
# 1. INPUTS
# =========================================================================
# ---- geometry (mm) ----
N_STOREY = 5
H_STOREY = 3000.0
BAY = 5000.0                 # column centre to column centre (x and z)
COL = 300.0                  # square column 300 x 300
BEAM_B = 250.0               # beam width
BEAM_H = 380.0               # beam depth (top flush with floor level)
SLAB_T = 125.0               # slab thickness (top flush with floor level)
COVER = 25.0                 # concrete face -> bar centre line

# ---- reinforcement (truss areas in mm^2, as in the thesis model) ----
A_STIRRUP = 78.56            # 10 mm stirrups and 10 mm slab bars
A_BAR16 = 201.1              # 16 mm bars
A_BAR20 = 314.16             # 20 mm bars
COL_STIRR_SPACING = 100.0    # column stirrups: first at y = 35, 150 per column
COL_STIRR_FIRST = 35.0
BEAM_STIRR_SPACING = 150.0   # beam stirrups: 32 per beam
BEAM_STIRR_COUNT = 32
BEAM_STIRR_FIRST_X = 340.0   # absolute x of first stirrup in beams running along X
BEAM_STIRR_FIRST_Z = 310.0   # absolute z of first stirrup in beams running along Z
SLAB_BAR_SPACING = 125.0
SLAB_BAR_COUNT = 38
SLAB_BAR_FIRST_Z = 305.0     # bars running along X are placed at these z
SLAB_BAR_FIRST_X = 370.0     # bars running along Z are placed at these x
SLAB_BAR_DEPTH = 65.0        # bar level below floor top

# ---- lumped floor masses (tonne), floor 1 ... floor 5 (vertical mass irregularity) ----
FLOOR_MASSES = [3.0, 4.5, 6.75, 10.125, 15.188]

# ---- mesh sizes (mm) ----
CONC_SEED = 50.0
SLAB_SEED = 50.0
REBAR_SEED = 200.0

# ---- analysis ----
N_MODES = 15
STEP_TIME = 9.5              # s
TIME_INCREMENT = 0.02        # s  (= record time step)
GM_SCALE = 10000.0           # scale of Amp-1 -> mm/s^2 (as in the thesis INP; 1 g = 9810 mm/s^2)
# Direct modal damping: (first mode, last mode, fraction of critical)
# NOTE: the thesis INP has (1, 1, 0.05) = 5 % in mode 1 ONLY, modes 2-15 undamped.
#       Use (1, N_MODES, 0.05) if you want 5 % in all modes.
MODAL_DAMPING = (1, 1, 0.05)

NUM_CPUS = 4
SUBMIT_JOB = True            # True: submit and wait. False: only create the job + save .cae

MODEL_NAME = 'Frame_5Storey_LTHA'
JOB_NAME = 'Frame_LTHA_Job'
CAE_NAME = 'Frame_5Storey_LTHA'

# ---------------------------------------------------------------------
# ground-motion record (time [s], acceleration factor) from the thesis INP
# ---------------------------------------------------------------------
GROUND_MOTION = (
    (0.0, 0.00178), (0.02, 0.00412), (0.04, -0.0533), (0.06, -0.12),
    (0.08, -0.179), (0.1, -0.175), (0.12, -0.0941), (0.14, -0.0133),
    (0.16, 0.0614), (0.18, 0.104), (0.2, 0.106), (0.22, 0.15),
    (0.24, 0.211), (0.26, 0.251), (0.28, 0.191), (0.3, 0.0717),
    (0.32, -0.0334), (0.34, -0.128), (0.36, -0.138), (0.38, -0.12),
    (0.4, -0.156), (0.42, -0.0813), (0.44, 0.0509), (0.46, 0.17),
    (0.48, 0.251), (0.5, 0.18), (0.52, 0.043), (0.54, -0.0312),
    (0.56, -0.0913), (0.58, -0.163), (0.6, -0.196), (0.62, -0.126),
    (0.64, -0.0474), (0.66, -0.0115), (0.68, -0.00619), (0.7, 0.0672),
    (0.72, 0.166), (0.74, 0.177), (0.76, 0.0548), (0.78, -0.0531),
    (0.8, -0.076), (0.82, -0.0604), (0.84, -0.0573), (0.86, -0.0631),
    (0.88, -0.11), (0.9, -0.155), (0.92, -0.173), (0.94, -0.144),
    (0.96, -0.0764), (0.98, -0.00984), (1.0, 0.0671), (1.02, 0.166),
    (1.04, 0.257), (1.06, 0.26), (1.08, 0.146), (1.1, 0.0367),
    (1.12, -0.0649), (1.14, -0.144), (1.16, -0.182), (1.18, -0.152),
    (1.2, -0.125), (1.22, -0.102), (1.24, -0.0736), (1.26, -0.023),
    (1.28, -0.00161), (1.3, 0.00507), (1.32, 0.0566), (1.34, 0.119),
    (1.36, 0.122), (1.38, 0.0526), (1.4, 0.0169), (1.42, 0.0291),
    (1.44, 0.0311), (1.46, -0.0411), (1.48, -0.139), (1.5, -0.192),
    (1.52, -0.108), (1.54, 0.026), (1.56, 0.123), (1.58, 0.167),
    (1.6, 0.185), (1.62, 0.11), (1.64, -0.0437), (1.66, -0.106),
    (1.68, -0.0487), (1.7, -0.0297), (1.72, -0.0424), (1.74, -0.0553),
    (1.76, -0.0649), (1.78, -0.0445), (1.8, -0.0101), (1.82, 0.0415),
    (1.84, 0.112), (1.86, 0.119), (1.88, 0.0649), (1.9, 0.0156),
    (1.92, -0.0318), (1.94, -0.0476), (1.96, -0.00655), (1.98, 0.0319),
    (2.0, 0.0519), (2.02, 0.0343), (2.04, 0.0133), (2.06, 0.08),
    (2.08, 0.139), (2.1, 0.159), (2.12, 0.112), (2.14, 0.0371),
    (2.16, 0.00219), (2.18, 0.059), (2.2, 0.131), (2.22, 0.113),
    (2.24, -0.0234), (2.26, -0.154), (2.28, -0.208), (2.3, -0.111),
    (2.32, 0.00395), (2.34, 0.108), (2.36, 0.152), (2.38, 0.0607),
    (2.4, -0.056), (2.42, -0.151), (2.44, -0.163), (2.46, -0.0705),
    (2.48, -0.0513), (2.5, -0.0944), (2.52, -0.0783), (2.54, -0.0422),
    (2.56, -0.0887), (2.58, -0.183), (2.6, -0.174), (2.62, -0.00814),
    (2.64, 0.157), (2.66, 0.252), (2.68, 0.154), (2.7, 0.0379),
    (2.72, 0.0179), (2.74, 0.00311), (2.76, -0.0232), (2.78, -0.0506),
    (2.8, -0.0645), (2.82, -0.00776), (2.84, 0.0628), (2.86, 0.104),
    (2.88, 0.0828), (2.9, 0.0336), (2.92, -0.0462), (2.94, -0.124),
    (2.96, -0.143), (2.98, -0.0683), (3.0, -0.0364), (3.02, -0.0584),
    (3.04, -0.0751), (3.06, -0.0842), (3.08, -0.049), (3.1, 0.0138),
    (3.12, 0.0384), (3.14, 0.0102), (3.16, -0.0195), (3.18, -0.00481),
    (3.2, 0.0834), (3.22, 0.151), (3.24, 0.124), (3.26, 0.0657),
    (3.28, 0.0178), (3.3, -0.0176), (3.32, -0.00711), (3.34, 0.00766),
    (3.36, -0.0152), (3.38, -0.0693), (3.4, -0.109), (3.42, -0.0662),
    (3.44, 0.018), (3.46, 0.0622), (3.48, 0.00382), (3.5, -0.0756),
    (3.52, -0.035), (3.54, 0.0453), (3.56, 0.0383), (3.58, -0.0836),
    (3.6, -0.158), (3.62, -0.0457), (3.64, 0.135), (3.66, 0.195),
    (3.68, 0.112), (3.7, 0.0186), (3.72, 0.00094), (3.74, 0.0311),
    (3.76, 0.0572), (3.78, 0.00124), (3.8, -0.083), (3.82, -0.101),
    (3.84, -0.0867), (3.86, -0.046), (3.88, 0.0145), (3.9, 0.00979),
    (3.92, -0.0848), (3.94, -0.094), (3.96, -0.028), (3.98, 0.0261),
    (4.0, 0.0746), (4.02, 0.0876), (4.04, 0.0689), (4.06, 0.0116),
    (4.08, -0.0452), (4.1, -0.0105), (4.12, -0.0109), (4.14, -0.0324),
    (4.16, 0.0355), (4.18, 0.0654), (4.2, 0.0704), (4.22, 0.0729),
    (4.24, 0.0702), (4.26, 0.0273), (4.28, -0.0686), (4.3, -0.133),
    (4.32, -0.176), (4.34, -0.144), (4.36, -0.0238), (4.38, 0.0581),
    (4.4, 0.045), (4.42, -0.00881), (4.44, 0.0251), (4.46, 0.067),
    (4.48, 0.0609), (4.5, 0.0397), (4.52, 0.00838), (4.54, -0.0218),
    (4.56, -0.0136), (4.58, 0.0345), (4.6, 0.0194), (4.62, 0.00725),
    (4.64, 0.0344), (4.66, 0.0392), (4.68, -0.0198), (4.7, -0.0659),
    (4.72, -0.0853), (4.74, -0.0713), (4.76, -0.0519), (4.78, -0.0198),
    (4.8, 0.00947), (4.82, 0.0175), (4.84, 0.0859), (4.86, 0.146),
    (4.88, 0.0969), (4.9, 0.0479), (4.92, 0.00151), (4.94, -0.0796),
    (4.96, -0.106), (4.98, -0.0355), (5.0, 0.0289), (5.02, 0.049),
    (5.04, 0.0649), (5.06, 0.0562), (5.08, 0.00947), (5.1, -0.00653),
    (5.12, 0.0383), (5.14, 0.015), (5.16, -0.0579), (5.18, -0.0999),
    (5.2, -0.0664), (5.22, -0.00067), (5.24, 0.036), (5.26, -0.013),
    (5.28, -0.0754), (5.3, -0.00294), (5.32, 0.0294), (5.34, 0.00621),
    (5.36, 0.0492), (5.38, 0.074), (5.4, 0.0393), (5.42, 0.0474),
    (5.44, 0.0755), (5.46, -0.00642), (5.48, -0.0707), (5.5, 0.00775),
    (5.52, 0.075), (5.54, 0.009), (5.56, -0.0557), (5.58, -0.00977),
    (5.6, 0.0586), (5.62, 0.0558), (5.64, -0.0176), (5.66, -0.0588),
    (5.68, -0.0204), (5.7, 0.0253), (5.72, 0.00691), (5.74, -0.0282),
    (5.76, -0.0412), (5.78, -0.0293), (5.8, 0.0356), (5.82, 0.0657),
    (5.84, 0.0333), (5.86, 0.0429), (5.88, 0.0897), (5.9, 0.0696),
    (5.92, -0.0392), (5.94, -0.126), (5.96, -0.107), (5.98, -0.033),
    (6.0, 0.0149), (6.02, 0.0228), (6.04, 0.00617), (6.06, -0.0117),
    (6.08, -0.0475), (6.1, -0.0497), (6.12, -0.0239), (6.14, -0.0126),
    (6.16, -0.0175), (6.18, -0.0204), (6.2, -0.0105), (6.22, 0.0185),
    (6.24, 0.0455), (6.26, 0.0521), (6.28, 0.00974), (6.3, -0.0168),
    (6.32, -0.0168), (6.34, -0.0237), (6.36, -0.0419), (6.38, -0.0583),
    (6.4, -0.0153), (6.42, 0.035), (6.44, 0.056), (6.46, 0.0615),
    (6.48, 0.0354), (6.5, -0.0356), (6.52, -0.0939), (6.54, -0.0933),
    (6.56, -0.055), (6.58, -0.0448), (6.6, -0.059), (6.62, -0.0459),
    (6.64, 0.0319), (6.66, 0.0855), (6.68, 0.0963), (6.7, 0.0945),
    (6.72, 0.0443), (6.74, 0.024), (6.76, 0.0364), (6.78, 0.0064),
    (6.8, -0.0358), (6.82, -0.0315), (6.84, -0.0131), (6.86, -0.0182),
    (6.88, -0.0297), (6.9, -0.0301), (6.92, -0.021), (6.94, -0.00465),
    (6.96, 0.0172), (6.98, 0.0337), (7.0, 0.017), (7.02, -0.0285),
    (7.04, -0.0222), (7.06, 0.0105), (7.08, 0.00653), (7.1, -0.0151),
    (7.12, -0.0296), (7.14, -0.0237), (7.16, -0.0192), (7.18, -0.0168),
    (7.2, -0.00415), (7.22, 0.00495), (7.24, 0.00229), (7.26, -0.00389),
    (7.28, -0.0246), (7.3, -0.0864), (7.32, -0.106), (7.34, -0.0606),
    (7.36, -0.0316), (7.38, -0.0221), (7.4, -0.0164), (7.42, -0.00729),
    (7.44, 0.0132), (7.46, 0.0504), (7.48, 0.0831), (7.5, 0.081),
    (7.52, 0.0431), (7.54, 0.0349), (7.56, 0.0391), (7.58, -0.0193),
    (7.6, -0.0459), (7.62, -0.0154), (7.64, -0.00358), (7.66, -0.00375),
    (7.68, -0.00785), (7.7, -0.0186), (7.72, -0.00916), (7.74, 0.0317),
    (7.76, 0.0446), (7.78, 0.0175), (7.8, -0.0378), (7.82, -0.0624),
    (7.84, -0.0394), (7.86, -0.0136), (7.88, 0.018), (7.9, 0.0255),
    (7.92, 0.0264), (7.94, 0.0409), (7.96, 0.0618), (7.98, 0.0779),
    (8.0, 0.0847), (8.02, 0.0858), (8.04, 0.0629), (8.06, 0.0159),
    (8.08, -0.0195), (8.1, -0.0243), (8.12, -0.0137), (8.14, -0.00867),
    (8.16, -0.0132), (8.18, -0.0446), (8.2, -0.0476), (8.22, -0.0067),
    (8.24, 0.00762), (8.26, -0.00441), (8.28, -0.0145), (8.3, -0.0195),
    (8.32, 0.00441), (8.34, 0.0496), (8.36, 0.0536), (8.38, 0.0293),
    (8.4, 0.0019), (8.42, -0.0302), (8.44, -0.0512), (8.46, -0.0638),
    (8.48, -0.0736), (8.5, -0.063), (8.52, -0.0379), (8.54, -0.0157),
    (8.56, 0.00539), (8.58, 0.025), (8.6, 0.0448), (8.62, 0.0607),
    (8.64, 0.0573), (8.66, 0.0403), (8.68, 0.0257), (8.7, 0.0105),
    (8.72, -0.00652), (8.74, -0.0259), (8.76, -0.0415), (8.78, -0.0266),
    (8.8, 0.0136), (8.82, 0.0484), (8.84, 0.0522), (8.86, 0.0182),
    (8.88, -0.00687), (8.9, 0.0215), (8.92, 0.0892), (8.94, 0.105),
    (8.96, 0.0396), (8.98, 0.00091), (9.0, -0.0188), (9.02, -0.043),
    (9.04, -0.0562), (9.06, -0.042), (9.08, -0.0195), (9.1, 0.00018),
    (9.12, 0.00722), (9.14, -0.0151), (9.16, -0.0375), (9.18, -0.0136),
    (9.2, 0.0287), (9.22, 0.0339), (9.24, -0.0236), (9.26, -0.0522),
    (9.28, -0.0334), (9.3, -0.0292), (9.32, -0.0396), (9.34, -0.0288),
    (9.36, -0.0405), (9.38, -0.0121), (9.4, 0.028), (9.42, 0.0232),
    (9.44, 8e-05), (9.46, 0.0166), (9.48, 0.0314), (9.5, 0.0405),
)

# =========================================================================
# derived quantities
# =========================================================================
C0 = COL / 2.0                           # 150  first column centre
C1 = C0 + BAY                            # 5150 second column centre
PLAN = BAY + COL                         # 5300 outer plan size
BEAM_L = BAY - COL                       # 4700 beam clear length
SLAB_L = BAY - BEAM_B                    # 4750 slab side
SLAB0 = C0 + BEAM_B / 2.0                # 275  slab start (x and z)
OVERLAP = COL / 2.0 - BEAM_B / 2.0       # 25   slab corner overlapping a column
COLUMN_CENTRES = [('A', C0, C0), ('B', C1, C0), ('C', C0, C1), ('D', C1, C1)]
TOTAL_H = N_STOREY * H_STOREY

# =========================================================================
# 2. MODEL (new model; only empty 'Model-1' and an old copy of MODEL_NAME are removed)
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
# Column: section in XY, axis along local Z (3000)
s = model.ConstrainedSketch(name='S_Col', sheetSize=1000.0)
s.rectangle(point1=(-COL / 2.0, -COL / 2.0), point2=(COL / 2.0, COL / 2.0))
p_col = model.Part(name='Column', dimensionality=THREE_D, type=DEFORMABLE_BODY)
p_col.BaseSolidExtrude(sketch=s, depth=H_STOREY)

# Beam: section in XY, axis along local Z (4700)
s = model.ConstrainedSketch(name='S_Beam', sheetSize=1000.0)
s.rectangle(point1=(-BEAM_B / 2.0, -BEAM_H / 2.0), point2=(BEAM_B / 2.0, BEAM_H / 2.0))
p_beam = model.Part(name='Beam', dimensionality=THREE_D, type=DEFORMABLE_BODY)
p_beam.BaseSolidExtrude(sketch=s, depth=BEAM_L)

# Slab: x 0..4750, y 0..125, z 0..4750; partitioned 25 mm from every edge so that the
# 25 mm corner overlap with the columns and the edge strips facing the beams are separate faces
s = model.ConstrainedSketch(name='S_Slab', sheetSize=10000.0)
s.rectangle(point1=(0.0, 0.0), point2=(SLAB_L, SLAB_T))
p_slab = model.Part(name='Slab', dimensionality=THREE_D, type=DEFORMABLE_BODY)
p_slab.BaseSolidExtrude(sketch=s, depth=SLAB_L)
for pl_name, off in [(YZPLANE, OVERLAP), (YZPLANE, SLAB_L - OVERLAP),
                     (XYPLANE, OVERLAP), (XYPLANE, SLAB_L - OVERLAP)]:
    d = p_slab.DatumPlaneByPrincipalPlane(principalPlane=pl_name, offset=off)
    p_slab.PartitionCellByDatumPlane(datumPlane=p_slab.datums[d.id], cells=p_slab.cells)


def make_wire(part_name, sketch_name, points):
    sk = model.ConstrainedSketch(name=sketch_name, sheetSize=20000.0)
    for (p1, p2) in points:
        sk.Line(point1=p1, point2=p2)
    p = model.Part(name=part_name, dimensionality=THREE_D, type=DEFORMABLE_BODY)
    p.BaseWire(sketch=sk)
    return p


# straight bars along local X, starting at x = 0
L_COLBAR = TOTAL_H - 2.0 * COVER                 # 14950
L_PLANBAR = PLAN - 2.0 * COVER                   # 5250
p_bar16c = make_wire('Bar_Col16', 'S_Bar16c', [((0.0, 0.0), (L_COLBAR, 0.0))])
p_bar20c = make_wire('Bar_Col20', 'S_Bar20c', [((0.0, 0.0), (L_COLBAR, 0.0))])
p_barb = make_wire('Bar_Beam16', 'S_BarB', [((0.0, 0.0), (L_PLANBAR, 0.0))])
p_bars = make_wire('Bar_Slab10', 'S_BarS', [((0.0, 0.0), (L_PLANBAR, 0.0))])

# stirrups (closed rectangles in the local XY plane)
hb_w = BEAM_B / 2.0 - COVER                      # 100
hb_h = BEAM_H / 2.0 - COVER                      # 165
hc = COL / 2.0 - COVER                           # 125
p_stir_b = make_wire('Stirrup_Beam', 'S_StirB', [
    ((-hb_w, -hb_h), (hb_w, -hb_h)), ((hb_w, -hb_h), (hb_w, hb_h)),
    ((hb_w, hb_h), (-hb_w, hb_h)), ((-hb_w, hb_h), (-hb_w, -hb_h))])
p_stir_c = make_wire('Stirrup_Col', 'S_StirC', [
    ((-hc, -hc), (hc, -hc)), ((hc, -hc), (hc, hc)),
    ((hc, hc), (-hc, hc)), ((-hc, hc), (-hc, -hc))])

# =========================================================================
# 4. MATERIALS & SECTIONS
# =========================================================================
# NOTE: the analysis is linear perturbation -> only density, E and nu are used.
#       The CDP / plasticity data are kept so the model equals the thesis model.
mat_conc = model.Material(name='Concrete')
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
    (0.562828, 0.00658908), (0.49251, 0.0073212),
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

mat_steel = model.Material(name='Steel')
mat_steel.Density(table=((7.85e-09, ),))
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
    (673.99, 0.204364),
))

model.HomogeneousSolidSection(name='Concrete', material='Concrete')
model.TrussSection(name='Truss_Stirrup10', material='Steel', area=A_STIRRUP)
model.TrussSection(name='Truss_Bar16', material='Steel', area=A_BAR16)
model.TrussSection(name='Truss_Bar20', material='Steel', area=A_BAR20)

for p in (p_col, p_beam, p_slab):
    p.SectionAssignment(region=regionToolset.Region(cells=p.cells), sectionName='Concrete')
for p, sec in [(p_bar16c, 'Truss_Bar16'), (p_bar20c, 'Truss_Bar20'), (p_barb, 'Truss_Bar16'),
               (p_bars, 'Truss_Stirrup10'), (p_stir_b, 'Truss_Stirrup10'), (p_stir_c, 'Truss_Stirrup10')]:
    p.SectionAssignment(region=regionToolset.Region(edges=p.edges), sectionName=sec)

# =========================================================================
# 5. MESH (part level)
# =========================================================================
hex_type = mesh.ElemType(elemCode=C3D8R, elemLibrary=STANDARD)
truss_type = mesh.ElemType(elemCode=T3D2, elemLibrary=STANDARD)

for p, size in [(p_col, CONC_SEED), (p_beam, CONC_SEED), (p_slab, SLAB_SEED)]:
    p.setMeshControls(regions=p.cells, elemShape=HEX, technique=STRUCTURED)
    p.setElementType(regions=(p.cells,), elemTypes=(hex_type,))
    p.seedPart(size=size, deviationFactor=0.1, minSizeFactor=0.1)

# slab thickness: 3 elements through the 125 mm (all edges parallel to Y)
y_edges = []
for e in p_slab.edges:
    vv = e.getVertices()
    if len(vv) == 2:
        a = p_slab.vertices[vv[0]].pointOn[0]
        b = p_slab.vertices[vv[1]].pointOn[0]
        if abs(a[0] - b[0]) < 1e-6 and abs(a[2] - b[2]) < 1e-6 and abs(a[1] - b[1]) > 1.0:
            y_edges.append(e)
if y_edges:
    p_slab.seedEdgeByNumber(edges=tuple(y_edges), number=3, constraint=FIXED)

for p in (p_bar16c, p_bar20c, p_barb, p_bars, p_stir_b, p_stir_c):
    p.setElementType(regions=(p.edges,), elemTypes=(truss_type,))
    p.seedPart(size=REBAR_SEED, deviationFactor=0.1, minSizeFactor=0.1)

for p in (p_col, p_beam, p_slab, p_bar16c, p_bar20c, p_barb, p_bars, p_stir_b, p_stir_c):
    p.generateMesh()
    if p.getUnmeshedRegions() is not None:
        print('WARNING: part %s has unmeshed regions!' % p.name)
    print('Mesh %-12s nodes=%7d  elements=%7d' % (p.name, len(p.nodes), len(p.elements)))

# =========================================================================
# 6. ASSEMBLY
# =========================================================================
asm = model.rootAssembly
asm.DatumCsysByDefault(CARTESIAN)

AX_X, AX_Y, AX_Z = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)


def add_instances(part, entries, rotations=()):
    """entries: [(instance_name, (x, y, z)), ...]  -> create, rotate all together, translate each"""
    names = []
    for nm, vec in entries:
        asm.Instance(name=nm, part=part, dependent=ON)
        names.append(nm)
    if not names:
        return names
    for axis, ang in rotations:
        asm.rotate(instanceList=tuple(names), axisPoint=(0.0, 0.0, 0.0),
                   axisDirection=axis, angle=ang)
    for nm, vec in entries:
        asm.translate(instanceList=(nm,), vector=vec)
    return names


concrete_names, rebar_names = [], []
cnt = {}

# ---- columns: part axis Z -> rotate -90 about X -> axis +Y ----
col_entries = []
for st in range(1, N_STOREY + 1):
    for tag, cx, cz in COLUMN_CENTRES:
        col_entries.append(('Col-s%d-%s' % (st, tag), (cx, (st - 1) * H_STOREY, cz)))
n = add_instances(p_col, col_entries, [(AX_X, -90.0)])
concrete_names += n; cnt['columns'] = len(n)

# ---- beams: along X (rotate +90 about Y) and along Z ----
bx_entries, bz_entries = [], []
for st in range(1, N_STOREY + 1):
    yf = st * H_STOREY
    for tag, cz in (('z0', C0), ('z1', C1)):
        bx_entries.append(('BeamX-f%d-%s' % (st, tag), (COL, yf - BEAM_H / 2.0, cz)))
    for tag, cx in (('x0', C0), ('x1', C1)):
        bz_entries.append(('BeamZ-f%d-%s' % (st, tag), (cx, yf - BEAM_H / 2.0, COL)))
n = add_instances(p_beam, bx_entries, [(AX_Y, 90.0)])
concrete_names += n; cnt['beams X'] = len(n)
n = add_instances(p_beam, bz_entries)
concrete_names += n; cnt['beams Z'] = len(n)

# ---- slabs ----
sl_entries = [('Slab-f%d' % st, (SLAB0, st * H_STOREY - SLAB_T, SLAB0)) for st in range(1, N_STOREY + 1)]
n = add_instances(p_slab, sl_entries)
concrete_names += n; cnt['slabs'] = len(n)

# ---- column bars (continuous over the full height), rotate +90 about Z -> along +Y ----
c16, c20 = [], []
for tag, cx, cz in COLUMN_CENTRES:
    for k, (dx, dz) in enumerate([(hc, 0.0), (-hc, 0.0), (0.0, hc), (0.0, -hc)]):
        c16.append(('Bar16-%s%d' % (tag, k), (cx + dx, COVER, cz + dz)))
    for k, (dx, dz) in enumerate([(hc, hc), (hc, -hc), (-hc, hc), (-hc, -hc)]):
        c20.append(('Bar20-%s%d' % (tag, k), (cx + dx, COVER, cz + dz)))
n = add_instances(p_bar16c, c16, [(AX_Z, 90.0)]); rebar_names += n; cnt['col bars 16'] = len(n)
n = add_instances(p_bar20c, c20, [(AX_Z, 90.0)]); rebar_names += n; cnt['col bars 20'] = len(n)

# ---- beam bars: per beam 3 top (centre, +-100) + 2 bottom (+-100) ----
bbx, bbz = [], []
for st in range(1, N_STOREY + 1):
    yf = st * H_STOREY
    y_top, y_bot = yf - COVER, yf - BEAM_H + COVER
    for tag, c in (('0', C0), ('1', C1)):
        offs = [(y_top, -hb_w), (y_top, 0.0), (y_top, hb_w), (y_bot, -hb_w), (y_bot, hb_w)]
        for k, (yy, off) in enumerate(offs):
            bbx.append(('BarBX-f%d-%s%d' % (st, tag, k), (COVER, yy, c + off)))   # along X at z = c+off
            bbz.append(('BarBZ-f%d-%s%d' % (st, tag, k), (c + off, yy, COVER)))   # along Z at x = c+off
n = add_instances(p_barb, bbx); rebar_names += n; cnt['beam bars X'] = len(n)
n = add_instances(p_barb, bbz, [(AX_Y, -90.0)]); rebar_names += n; cnt['beam bars Z'] = len(n)

# ---- slab bars ----
sbx, sbz = [], []
for st in range(1, N_STOREY + 1):
    yy = st * H_STOREY - SLAB_BAR_DEPTH
    for k in range(SLAB_BAR_COUNT):
        sbx.append(('BarSX-f%d-%d' % (st, k), (COVER, yy, SLAB_BAR_FIRST_Z + k * SLAB_BAR_SPACING)))
        sbz.append(('BarSZ-f%d-%d' % (st, k), (SLAB_BAR_FIRST_X + k * SLAB_BAR_SPACING, yy, COVER)))
n = add_instances(p_bars, sbx); rebar_names += n; cnt['slab bars X'] = len(n)
n = add_instances(p_bars, sbz, [(AX_Y, -90.0)]); rebar_names += n; cnt['slab bars Z'] = len(n)

# ---- beam stirrups ----
sx, sz = [], []
for st in range(1, N_STOREY + 1):
    yc = st * H_STOREY - BEAM_H / 2.0
    for tag, c in (('0', C0), ('1', C1)):
        for k in range(BEAM_STIRR_COUNT):
            sx.append(('StirBX-f%d-%s-%d' % (st, tag, k),
                       (BEAM_STIRR_FIRST_X + k * BEAM_STIRR_SPACING, yc, c)))
            sz.append(('StirBZ-f%d-%s-%d' % (st, tag, k),
                       (c, yc, BEAM_STIRR_FIRST_Z + k * BEAM_STIRR_SPACING)))
n = add_instances(p_stir_b, sx, [(AX_Y, 90.0)]); rebar_names += n; cnt['beam stirrups X'] = len(n)
n = add_instances(p_stir_b, sz); rebar_names += n; cnt['beam stirrups Z'] = len(n)

# ---- column stirrups: rotate -90 about X -> loop in the XZ plane ----
n_cs = int(round((TOTAL_H - 2.0 * COL_STIRR_FIRST) / COL_STIRR_SPACING)) + 1     # 150
cs = []
for tag, cx, cz in COLUMN_CENTRES:
    for k in range(n_cs):
        cs.append(('StirC-%s-%d' % (tag, k), (cx, COL_STIRR_FIRST + k * COL_STIRR_SPACING, cz)))
n = add_instances(p_stir_c, cs, [(AX_X, -90.0)]); rebar_names += n; cnt['column stirrups'] = len(n)

asm.regenerate()
print('Instances created: %d  (%s)' % (len(concrete_names) + len(rebar_names), str(cnt)))

# =========================================================================
# 7. CONSTRAINTS
# =========================================================================
def union_set(set_name, inst_names, kind, chunk=40):
    """one assembly set holding all <kind> ('edges' or 'cells') of the given instances"""
    parts_ = []
    for k in range(0, len(inst_names), chunk):
        seq = None
        for nm in inst_names[k:k + chunk]:
            arr = getattr(asm.instances[nm], kind)
            seq = arr if seq is None else seq + arr
        nm_set = set_name if len(inst_names) <= chunk else '_%s_%d' % (set_name, k // chunk)
        parts_.append(asm.Set(name=nm_set, **{kind: seq}))
    if len(parts_) == 1:
        return parts_[0]
    return asm.SetByBoolean(name=set_name, sets=tuple(parts_))


# 7a. embedded reinforcement
rebar_set = union_set('Rebar_All', rebar_names, 'edges')
host_set = union_set('Concrete_All', concrete_names, 'cells')
model.EmbeddedRegion(name='Constraint-Embed', embeddedRegion=rebar_set,
                     hostRegion=host_set, weightFactorTolerance=1e-06,
                     absoluteTolerance=0.0, fractionalTolerance=0.05, toleranceMethod=BOTH)
print('Embedded region created')

# 7b. tie constraints (surface-to-surface, adjust ON): master = bigger/lower face, slave = other
tie_failed = []
tie_count = [0]


def tie(name, m_inst, m_pt, s_inst, s_pt):
    try:
        m_faces = asm.instances[m_inst].faces.findAt((m_pt,))
        s_faces = asm.instances[s_inst].faces.findAt((s_pt,))
        m_surf = asm.Surface(side1Faces=m_faces, name='M_' + name)
        s_surf = asm.Surface(side1Faces=s_faces, name='S_' + name)
        model.Tie(name=name, master=m_surf, slave=s_surf, positionToleranceMethod=COMPUTED,
                  adjust=ON, tieRotations=ON, thickness=ON)
        tie_count[0] += 1
    except Exception as err:
        tie_failed.append(name)
        print('TIE FAILED %s : %s' % (name, str(err)))


for st in range(1, N_STOREY + 1):
    yf = st * H_STOREY
    ym = yf - H_STOREY / 2.0          # mid height of storey-st columns
    yb = yf - BEAM_H / 2.0            # mid height of the beams
    ys = yf - SLAB_T / 2.0            # mid thickness of the slab
    col = dict((tag, 'Col-s%d-%s' % (st, tag)) for tag, cx, cz in COLUMN_CENTRES)

    # (1) column storey st (master, top face) <-> column storey st+1 (slave, bottom face)
    if st < N_STOREY:
        for tag, cx, cz in COLUMN_CENTRES:
            tie('T_CC_f%d_%s' % (st, tag), col[tag], (cx, yf, cz),
                'Col-s%d-%s' % (st + 1, tag), (cx, yf, cz))

    # (2) beam ends (slave) <-> column side faces (master)
    #   beams along X: z0 beam between columns A-B, z1 beam between C-D
    #   beams along Z: x0 beam between columns A-C, x1 beam between B-D
    for bname, c_start, c_end, cz, axis in [
            ('BeamX-f%d-z0' % st, 'A', 'B', C0, 'x'), ('BeamX-f%d-z1' % st, 'C', 'D', C1, 'x'),
            ('BeamZ-f%d-x0' % st, 'A', 'C', C0, 'z'), ('BeamZ-f%d-x1' % st, 'B', 'D', C1, 'z')]:
        if axis == 'x':
            tie('T_BC_%s_s' % bname, col[c_start], (COL, ym, cz), bname, (COL, yb, cz))
            tie('T_BC_%s_e' % bname, col[c_end], (C0 + BAY - COL / 2.0, ym, cz), bname,
                (C0 + BAY - COL / 2.0, yb, cz))
        else:
            tie('T_BC_%s_s' % bname, col[c_start], (cz, ym, COL), bname, (cz, yb, COL))
            tie('T_BC_%s_e' % bname, col[c_end], (cz, ym, C0 + BAY - COL / 2.0), bname,
                (cz, yb, C0 + BAY - COL / 2.0))

    # (3) slab corner strips (slave) <-> column side faces (master): 2 per column
    sl = 'Slab-f%d' % st
    xa, xb = SLAB0 + OVERLAP, SLAB0 + SLAB_L - OVERLAP        # 300, 5000  (faces of the columns)
    mid = OVERLAP / 2.0
    # column A (150,150): faces x=300 and z=300
    tie('T_SC_f%d_A_x' % st, col['A'], (xa, ym, C0), sl, (xa, ys, SLAB0 + mid))
    tie('T_SC_f%d_A_z' % st, col['A'], (C0, ym, xa), sl, (SLAB0 + mid, ys, xa))
    # column B (5150,150): faces x=5000 and z=300
    tie('T_SC_f%d_B_x' % st, col['B'], (xb, ym, C0), sl, (xb, ys, SLAB0 + mid))
    tie('T_SC_f%d_B_z' % st, col['B'], (C1, ym, xa), sl, (xb + mid, ys, xa))
    # column C (150,5150): faces x=300 and z=5000
    tie('T_SC_f%d_C_x' % st, col['C'], (xa, ym, C1), sl, (xa, ys, xb + mid))
    tie('T_SC_f%d_C_z' % st, col['C'], (C0, ym, xb), sl, (SLAB0 + mid, ys, xb))
    # column D (5150,5150): faces x=5000 and z=5000
    tie('T_SC_f%d_D_x' % st, col['D'], (xb, ym, C1), sl, (xb, ys, xb + mid))
    tie('T_SC_f%d_D_z' % st, col['D'], (C1, ym, xb), sl, (xb + mid, ys, xb))

    # (4) slab edges (slave) <-> beam inner faces (master)
    xm = SLAB0 + SLAB_L / 2.0
    x_in0, x_in1 = SLAB0, SLAB0 + SLAB_L                      # 275, 5025
    tie('T_SB_f%d_x0' % st, 'BeamZ-f%d-x0' % st, (x_in0, yb, xm), sl, (x_in0, ys, xm))
    tie('T_SB_f%d_x1' % st, 'BeamZ-f%d-x1' % st, (x_in1, yb, xm), sl, (x_in1, ys, xm))
    tie('T_SB_f%d_z0' % st, 'BeamX-f%d-z0' % st, (xm, yb, x_in0), sl, (xm, ys, x_in0))
    tie('T_SB_f%d_z1' % st, 'BeamX-f%d-z1' % st, (xm, yb, x_in1), sl, (xm, ys, x_in1))

print('Ties created: %d (expected 116), failed: %d' % (tie_count[0], len(tie_failed)))

# 7c. lumped floor masses on a distributing coupling (slab top surface <- reference point)
xs_top = (SLAB0 + mid, SLAB0 + SLAB_L / 2.0, SLAB0 + SLAB_L - mid)
for st in range(1, N_STOREY + 1):
    yf = st * H_STOREY
    rp_feat = asm.ReferencePoint(point=(PLAN / 2.0, yf, PLAN / 2.0))
    rp = asm.referencePoints[rp_feat.id]
    asm.Set(referencePoints=(rp,), name='RP_Floor_%d' % st)
    pts = [((x, yf, z),) for x in xs_top for z in xs_top]
    top_faces = asm.instances['Slab-f%d' % st].faces.findAt(*pts)
    surf = asm.Surface(side1Faces=top_faces, name='Surf_Floor_%d' % st)
    model.Coupling(name='Coupling_Floor_%d' % st,
                   controlPoint=regionToolset.Region(referencePoints=(rp,)),
                   surface=surf, influenceRadius=WHOLE_SURFACE, couplingType=DISTRIBUTING,
                   weightingMethod=UNIFORM, localCsys=None,
                   u1=ON, u2=ON, u3=ON, ur1=ON, ur2=ON, ur3=ON)
    asm.engineeringFeatures.PointMassInertia(
        name='Inertia-%d' % st, region=regionToolset.Region(referencePoints=(rp,)),
        mass=FLOOR_MASSES[st - 1], alpha=0.0, composite=0.0)
print('Floor masses and couplings created: %s' % str(FLOOR_MASSES))

# =========================================================================
# 8. BOUNDARY CONDITION (fixed base) + node set for story displacement
# =========================================================================
base_faces = []
for tag, cx, cz in COLUMN_CENTRES:
    base_faces.append(asm.Set(name='_base_%s' % tag,
                              faces=asm.instances['Col-s1-%s' % tag].faces.findAt(((cx, 0.0, cz),))))
base_set = asm.SetByBoolean(name='BASE', sets=tuple(base_faces))
model.EncastreBC(name='BC-1', createStepName='Initial', region=base_set)

story_sets = []
for st in range(1, N_STOREY + 1):
    yf = st * H_STOREY
    nd = asm.instances['Slab-f%d' % st].nodes.getByBoundingBox(
        xMin=PLAN / 2.0 - 5.0, xMax=PLAN / 2.0 + 5.0, yMin=yf - 5.0, yMax=yf + 5.0,
        zMin=PLAN / 2.0 - 5.0, zMax=PLAN / 2.0 + 5.0)
    if len(nd) > 0:
        story_sets.append(asm.Set(name='_story_%d' % st, nodes=nd))
story_set = None
if len(story_sets) >= 2:
    story_set = asm.SetByBoolean(name='ALL_Story_Disp', sets=tuple(story_sets))
elif len(story_sets) == 1:
    story_set = story_sets[0]
else:
    print('Note: no slab-centre nodes found for the story-displacement set')

# =========================================================================
# 9. AMPLITUDE (ground motion) AND STEPS
# =========================================================================
model.TabularAmplitude(name='Amp-1', timeSpan=STEP, smooth=SOLVER_DEFAULT, data=GROUND_MOTION)

model.FrequencyStep(name='Modal', previous='Initial', numEigen=N_MODES,
                    eigensolver=LANCZOS, normalization=MASS)

try:
    model.ModalDynamicsStep(name='Step-2', previous='Modal', timePeriod=STEP_TIME,
                            incSize=TIME_INCREMENT)
except TypeError:
    model.ModalDynamicsStep(name='Step-2', previous='Modal', timePeriod=STEP_TIME,
                            timeIncrement=TIME_INCREMENT)


def set_modal_damping(step_name, first, last, frac):
    """direct modal damping; returns True when it was applied"""
    st = model.steps[step_name]
    DD = getattr(_abq_step, 'DirectDamping', None) if _abq_step else None
    DDC = getattr(_abq_step, 'DirectDampingComponent', None) if _abq_step else None
    if DD is None:
        DD = globals().get('DirectDamping')
    attempts = []
    if DD is not None:
        attempts.append(lambda: st.setValues(directDamping=DD(components=((first, last, frac),))))
        attempts.append(lambda: st.setValues(directDamping=DD(((first, last, frac),))))
        if DDC is not None:
            attempts.append(lambda: st.setValues(
                directDamping=DD(components=(DDC(start=first, end=last, fraction=frac),))))
    for fn in attempts:
        try:
            fn()
            return True
        except Exception:
            continue
    return False


damping_ok = set_modal_damping('Step-2', MODAL_DAMPING[0], MODAL_DAMPING[1], MODAL_DAMPING[2])
if damping_ok:
    print('Direct modal damping set: modes %d-%d, %.3f of critical' % MODAL_DAMPING)
else:
    print('WARNING: could not set modal damping from the script -> set it in Step-2 > Damping tab')

model.AccelerationBaseMotionBC(name='BC-2', createStepName='Step-2', dof=U1,
                               amplitudeScaleFactor=GM_SCALE, amplitude='Amp-1')

# =========================================================================
# 10. OUTPUT REQUESTS
# =========================================================================
def field_req(name, step_name, variables, **kw):
    if name in model.fieldOutputRequests.keys():
        model.fieldOutputRequests[name].setValues(variables=variables, **kw)
    else:
        model.FieldOutputRequest(name=name, createStepName=step_name, variables=variables, **kw)


def hist_req(name, step_name, variables, **kw):
    if name in model.historyOutputRequests.keys():
        model.historyOutputRequests[name].setValues(variables=variables, **kw)
    else:
        model.HistoryOutputRequest(name=name, createStepName=step_name, variables=variables, **kw)


field_req('F-Output-1', 'Modal', ('S', 'U', 'RF'))
hist_req('H-Output-1', 'Modal', ('ALLKE', 'ALLSE'))
field_req('F-Output-2', 'Step-2', ('S', 'MISES', 'U', 'RF'), timeInterval=0.01)
hist_req('H-Output-2', 'Step-2', ('ALLKE', 'ETOTAL'))
if story_set is not None:
    try:
        model.HistoryOutputRequest(name='H-Story-Disp', createStepName='Step-2',
                                   variables=('U1',), region=story_set)
    except Exception as err:
        print('Note: story-displacement history request not created (%s)' % str(err))

# =========================================================================
# 11. JOB, SAVE, SUBMIT
# =========================================================================
if JOB_NAME in mdb.jobs.keys():
    del mdb.jobs[JOB_NAME]
job = mdb.Job(name=JOB_NAME, model=MODEL_NAME,
              description='5-storey frame, vertical mass irregularity, LTHA (modal dynamics)',
              type=ANALYSIS, numCpus=NUM_CPUS, numDomains=NUM_CPUS, numGPUs=0)
mdb.saveAs(pathName=CAE_NAME)
print('Saved %s.cae in %s' % (CAE_NAME, os.getcwd()))

if not damping_ok:
    print('Job NOT submitted: modal damping is missing. Fix Step-2 damping, then submit "%s".' % JOB_NAME)
elif tie_failed:
    print('Job NOT submitted: %d tie(s) failed (%s ...). Check them, then submit.' %
          (len(tie_failed), ', '.join(tie_failed[:3])))
elif SUBMIT_JOB:
    print('Submitting %s (this can take a while: ~350k nodes, 15 modes + modal dynamics) ...' % JOB_NAME)
    job.submit(consistencyChecking=OFF)
    job.waitForCompletion()
    print('Job finished with status: %s' % str(job.status))
    if str(job.status) != 'COMPLETED':
        print('Check %s.msg / %s.dat / %s.sta in %s' % (JOB_NAME, JOB_NAME, JOB_NAME, os.getcwd()))
else:
    print('SUBMIT_JOB is False: job "%s" created, not submitted.' % JOB_NAME)
