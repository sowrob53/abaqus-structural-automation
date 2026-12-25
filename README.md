# Python Scripting for Abaqus (Structural Automation)

Python scripts that build complete Abaqus/CAE finite element models of reinforced concrete (RC) structures, parameterised so that geometry, mesh, loading and analysis settings can be changed in one place. Each script creates the model, assigns materials, sections, mesh, constraints, interactions, boundary conditions, output requests and a job.

All scripts use units of **N, mm, tonne, s** and were written for **Abaqus/CAE 2024**.

| Script | Structure | Analysis |
|---|---|---|
| `Thesis_Frame_LTHA_Full_Model.py` | 5-storey RC frame with vertical mass irregularity | Abaqus/Standard, linear time history (modal dynamics) |
| `RC_Beam.py` | RC beam, 4-point bending | Abaqus/Explicit, quasi-static, displacement control |
| `Deep_Beam_Impact_Load.py` | RC deep beam, drop-weight impact | Abaqus/Explicit, dynamic |
| `Beam_Column_Joint.py` | RC beam-column joint | Abaqus/Standard, quasi-static implicit |

## How to run

1. Open Abaqus/CAE.
2. `File > Run Script...` and select the script (or `abaqus cae script=<file>.py`).
3. Edit the input block at the top of the script first (geometry, mesh size, loading, `NUM_CPUS`, `SUBMIT_JOB`).
4. Watch the Message Area. The scripts print progress messages and warnings (for example, a reinforcement placement check).

`NUM_CPUS` must not exceed the number of CPUs available to Abaqus, otherwise the job aborts at submission. With `SUBMIT_JOB = False` the job is only created and the `.cae` is saved; open the Job Manager and use `Data Check` before submitting. `RC_Beam.py` has no submit switch and never submits.

## Scripts

### Thesis_Frame_LTHA_Full_Model.py - 5-storey frame, linear time history analysis
- Single-bay RC frame (5 x 5 m in plan, storey height 3 m): 4 columns 300 x 300, 4 beams per floor 250 x 380, slab 125 mm.
- Reinforcement modelled as T3D2 truss elements embedded in the concrete; 116 tie constraints connect columns, beams and slabs.
- Vertical mass irregularity: lumped floor masses of 3, 4.5, 6.75, 10.125 and 15.188 t, introduced through distributing couplings on the slab top.
- Fixed base, frequency extraction (15 modes), modal dynamic step driven by a ground-motion record applied as base acceleration in X (record stored in the script).
- The modal damping and the record scale factor are parameters at the top (`MODAL_DAMPING`, `GM_SCALE`).
- Creates `Frame_LTHA_Job` and saves `Frame_5Storey_LTHA.cae`. By default the job is not submitted (`SUBMIT_JOB = False`).

### RC_Beam.py - 4-point bending of an RC beam
- Beam 150 x 220 x 2500 mm; the depth is a parameter (`BEAM_DEPTH`, e.g. 220 / 250 / 280 mm for parametric studies).
- Supports at z = 150 and 2350 mm, loads at z = 1050 and 1450 mm (semi-cylindrical steel rollers).
- Concrete: Concrete Damaged Plasticity (compression and tension damage tables). Steel: elastic-plastic with hardening.
- Reinforcement: 2 tension bars (D16), 2 compression bars (D9.5), stirrups D9.5 at 80 mm; B31 elements embedded in the concrete.
- General contact with friction; displacement of 50 mm applied through the loading rollers with a smooth-step amplitude.
- Output: stress, plastic strain, damage and reactions (field); energies, load-displacement of both rollers and midspan deflection (history).
- Creates `Job-<depth>` and saves `RC_Beam.cae`. The job is not submitted.

### Deep_Beam_Impact_Load.py - drop-weight impact on an RC deep beam
- Beam 80 x 500 x 1200 mm on two support blocks (span-to-depth ratio about 2), C3D8R mesh of 10 mm.
- Reinforcement: U-shaped tension bars in two rows, compression bars, stirrups and horizontal loops, all embedded.
- Rigid impactor (discrete rigid body, mass 1 t) with an initial velocity of 3135 mm/s (free fall from 0.5 m).
- Kinematic contact pair with friction 0.2. The impactor starts 1 mm above the beam (`IMPACT_GAP`) to avoid computing free flight.
- Output: impact force, displacement, velocity and acceleration history of the impactor, plus energies and damage fields.
- Creates `Deep_Beam_Impact_Job` and saves `Deep_Beam_Impact.cae`. The job is not submitted by default.

### Beam_Column_Joint.py - RC beam-column joint
- Column 350 x 350 x 3520 mm with two opposite beams 250 x 400 x 1350 mm at mid height.
- Reinforcement: 12 D22 column bars, 6 D18 beam bars running through the joint, D8 stirrups; all embedded.
- Beams tied to the column; column ends and one beam end fixed; a vertical displacement of 20 mm is applied at the free end of the other beam through a reference point coupled to a patch of nodes. The opposite beam end is linked to a reference point with a beam MPC.
- Dynamic implicit step with the quasi-static application, nonlinear geometry on, 10 s.
- Output: stress, damage, plastic strain and the reaction force / displacement history of the loading point.
- Creates `Beam_Column_Joint` and saves `Beam_Column_Joint.cae`. The job is not submitted by default.
