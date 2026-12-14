# abaqus-structural-automation
Parametric Python scripts for automated finite element modeling, and analysis of structural components in Abaqus/Explicit.
# Abaqus Structural Automation

Parametric Python scripts for automated finite element modeling, explicit dynamic analysis, and post-processing of structural components in **Abaqus/CAE**.

---

## Projects

### 1. Reinforced Concrete Beam under 4-Point Bending (`RC_Beam_4PB_220mm.py`)
A fully parametric scratch-to-finish modeling script for simulating the nonlinear flexural behavior of reinforced concrete / UHPC beams under four-point bending in **Abaqus/Explicit**.

#### Key Features
* **Parametric Geometry:** Automatically generates and partitions the beam (`150 × 220/250/280 × 2500 mm`), reinforcement cover, closed stirrup cage (`31` stirrups at `80 mm` spacing), and semi-cylindrical steel loading/support rollers.
* **Constitutive Modeling:** Implements **Concrete Damaged Plasticity (CDP)** with full compression hardening/damage and tension stiffening/damage curves, paired with elastoplastic steel reinforcement.
* **Meshing & Constraints:** Uses structured `C3D8R` elements (with enhanced hourglass control) for concrete, `B31` beam elements for longitudinal bars and stirrups via `Embedded Region` constraints, and general contact (`μ = 0.35`) at the steel rollers.
* **Quasi-Static Explicit Setup:** Applies smooth-step displacement-controlled loading (`-50 mm`) with `UR1` roller rotation freedom and tracks `ALLIE`/`ALLKE` energy histories to verify quasi-static equilibrium (`ALLKE/ALLIE < 5%`).

#### How to Run
1. Open **Abaqus/CAE** and set your working directory (`File -> Set Work Directory...`).
2. Run the script via `File -> Run Script...` and select `RC_Beam_4PB_220mm.py`.
3. The script builds the complete model, creates the analysis job (`Job-220`), and saves the `.cae` file ready for submission in **Job Manager**.
