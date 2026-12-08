# exudyn.analysis: the analysis methods of a model

The design note of plan step RG13.18 (#3920): the package `exudyn.analysis` - its scope, its structure, its
conventions, and its modules with their functions, arguments, results and tests, followed by the decisions for the
maintainer. The functions are specified down to their arguments and results, so that names, defaults and units can be
checked before anything is implemented.

| part | state | plan |
|---|---|---|
| section 3, `analysis.nonlinear` | exists (RG13.17, renamed from `exudyn.nonlinearDynamics` by RG13.18.1); its methods in [nonlinearDynamicsTools.md](nonlinearDynamicsTools.md) | done |
| section 4, `analysis.modal` | built 2026-12-07 (#3936); taken over from FEMredesign.md L9 | RG13.18.5.1, done; the `FEMmodel` methods with L9 (RG15.7.6) |
| section 5, `analysis.linear` | built 2026-12-08, the first version of 5.1 | RG13.18.3 |
| section 6, `analysis.comfort` | built 2026-12-08 | RG13.18.4 |
| section 7, rotordynamics | 7.1-7.4 built 2026-12-07 (#3936, #3940), the steady motion and decision 8 2026-12-08 (#3942) | RG13.18.5 done |

Checked against the code on 2026-12-07 (1.14.155.dev1), after the kinematic solver (RG13.13, RG13.14): its outputs,
its actuator loads and its evaluation solver are the parts that 5.1 reuses (section 8).

---

## 1. Scope: what goes into the package

`exudyn.analysis` holds the procedures that analyse what a model does in general, rather than compute one motion:
sweeps over a frequency, a speed or a parameter, continuation, periodic solutions, measures derived from the
matrices. Its neighbours:

| place | holds | examples |
|---|---|---|
| `mbs.Compute...` in solver.py | the matrices and numbers of **one** system at **one** state | `ComputeLinearizedSystem`, `ComputeODE2Eigenvalues`, `ComputeLinearizedMotion`, `ComputeSystemDegreeOfFreedom` |
| `exudyn.analysis` | procedures with many evaluations of a model, the measures on matrices, the state space of a model and the comfort measures | the functions of sections 3-7 |
| `exudyn.processing` | repeated runs of a model over parameters, optimization, sensitivities | `ParameterVariation`, `GeneticOptimization`, `Minimize`, `ComputeSensitivities` |
| `exudyn.signalProcessing` | a measured or simulated signal, processed in general | `ComputeFFT`, `FilterSignal`, `ZeroOneTestForChaos` |
| `exudyn.FEM` | the matrices of a mesh and their reduction | `ComputeEigenmodes`, `ComputeHurtyCraigBamptonModes`, `ComputeCampbellDiagram` of the FE mesh |
| `exudyn.plot` | the plots of all of these | `PlotSensor`, `PlotFFT`; `PlotFrequencyResponse` (5.2), `PlotCampbellDiagram` (7.1) |

The rules:
- The existing `mbs.Compute...` functions stay as they are. There is no `mbs.compute` substructure (maintainer,
  2026-12-07), as the prefix already groups them.
- A new function goes into `exudyn.analysis`, also when it returns the matrices of one state, such as
  `ComputeLinearStateSpace` (decision 5). A new function on `mbs` is discussed with the maintainer before it is
  added: whether it belongs to `mbs` at all, and under which name.
- A function that takes only matrices goes into `analysis.modal`, so that `exudyn.FEM` can call it.
- The evaluation of a measured or simulated signal by a standard goes into the package (`analysis.comfort`,
  decision 9); general signal processing stays in signalProcessing.

---

## 2. Structure and conventions

### 2.1 Files

```
python/exudyn/analysis/
    __init__.py         imports the modules and re-exports their __all__
    nonlinear.py        bifurcations, Lyapunov exponents, continuation, periodic solutions, harmonic balance (exists)
    modal.py            MAC, participation factors, effective masses, modal damping, mode tracking (section 4)
    linear.py           state space, frequency response, PSD response (section 5)
    comfort.py          ride comfort by ISO 2631-1 (section 6)
    rotordynamics.py    Campbell diagram, critical speeds, stability threshold, unbalance response (section 7)
```

- `from exudyn.analysis import HarmonicBalance` and `import exudyn.analysis.nonlinear as nl` both work.
- `exudyn.utilities` does not import the package, as it did not import `nonlinearDynamics`.
- **scipy** (maintainer, 2026-12-07): the methods for larger systems (more than about 100 coordinates) require scipy
  right away, as `exudyn.FEM` does (D12 of internals/femPackage.md).
  - `modal.py`, `linear.py` and `rotordynamics.py` import scipy at the top, with a clear `ImportError` that names the
    module. `nonlinear.py` and `comfort.py` stay numpy only.
  - `__init__.py` imports the modules that need scipy lazily (a module `__getattr__`), so that
    `from exudyn.analysis import HarmonicBalance` works without scipy and importing the package stays cheap
    (CLAUDE.md rule 6).
- **Dense and sparse paths:**
  - A function on matrices has a dense path (`numpy.linalg`, `scipy.linalg`). It is the default for small systems
    and the path of the tests, because its results repeat to the last digits.
  - The sparse path (`scipy.sparse.linalg`) is for large systems. Its tests compare it with the dense path within a
    tolerance.
- The documentation has one page per module, generated through the file list of `tools/generators/utilityDocsModel.py`,
  as for `robotics/`.

### 2.2 Conventions

- **Arguments.**
  - `mbs` is the first argument.
  - A parameter of a sweep is set by a function `SetParameter(mbs, value)`, as in `nonlinear.py`. It changes the model
    and its initial state; the speed of a rotor is set by `SetSpeed(mbs, speed)`.
  - `simulationSettings=None` uses `exu.SimulationSettings()`.
  - The initial state of `mbs` is restored at the end, as in `ComputeLinearizedSystem`.
- **Inputs and outputs of a linear model** (sections 5 and 7):
  - Each input is a **load**. Its load vector at the time of the call gives the direction and the unit of the input,
    usually a unit load.
  - Each output is a **sensor** or a **marker with an output variable type**. Marker outputs are the measured
    quantities of the kinematic solver (O3 in [kinematicsInverseDynamics.md](kinematicsInverseDynamics.md)).
  - An entry of `inputs` or `outputs` is a dict, or a bare item number as a shortcut (decision 4):

    | key | meaning | default |
    |---|---|---|
    | `'load'` | load number (inputs) | - |
    | `'sensor'` | sensor number (outputs); or: | - |
    | `'marker'`, `'variableType'` | marker number and `exu.OutputVariableType` (outputs) | - |
    | `'components'` | list of the components of the output vector | all |
    | `'derivative'` | 0 the value, 1 its first and 2 its second time derivative (outputs) | 0 |
    | `'name'` | the name of the channel | item name, component (`'sensorTip.y'`) |

    A bare load number in `inputs` is `{'load': n}`, and a bare sensor number in `outputs` is `{'sensor': n}`.
  - The outputs exist in this form in `mbs.SolveKinematic(outputs=...)`, with the keys `'sensor'`, `'marker'`,
    `'variableType'`, `'components'` and `'name'`; its parser `_KinematicOutputChannels` of solver.py is extended by
    `'derivative'` and shared, so that one output list works in both. The inputs are the loads of the actuators of
    `mbs.ComputeActuatorLoads`, which take bare load numbers only; the dict form `{'load': n}` is added to both.
  - `'derivative'` is exact in the linear model: $\dot{\mathbf{y}} = \mathbf{C}_p \dot{\mathbf{z}}$ and
    $\ddot{\mathbf{y}} = \mathbf{C}_p \ddot{\mathbf{z}}$. It gives the velocity or acceleration of any position
    output, which sensors cannot give in general.
- **Results:** a `dict` of numpy arrays with fixed keys, documented in the docstring (decision 2).
- **Units** (decision 3):
  - Frequencies of spectra, frequency responses and Campbell diagrams are in **Hz**, as in `ComputeFFT` and
    `ComputeODE2Eigenvalues(convert2Frequencies=True)`. The name says so: `frequenciesHz`, `eigenFrequenciesHz`, for
    arguments and for the keys of results (maintainer, 2026-12-07).
  - The speed of a rotor is an angular velocity in **rad/s**, as it is set in the model.
  - `nonlinear.py` keeps its angular frequency `frequency` (rad/s), which is the $\omega$ of its equations.
- **Errors:** `ValueError('FunctionName: ...')` for wrong arguments, as in `nonlinear.py`.
- **Names:** `Compute...` for the new functions, as in solver.py and signalProcessing (decision 1). Plots are
  `Plot...` functions in `exudyn.plot`.

---

## 3. analysis.nonlinear (exists)

Implemented in RG13.17, documented in `docs/generated/pythonUtilities/analysis.nonlinear.md`; the methods and their decisions are in
[nonlinearDynamicsTools.md](nonlinearDynamicsTools.md).

| function | result |
|---|---|
| `BifurcationDiagram(mbs, SetParameter, values, sensorNumber, tTransient, tRecord, stepSize, ...)` | Poincaré section values over a parameter, by simulation; a tuple `(parameterValues, sectionValues)` |
| `LargestLyapunovExponent(CreateModel, tEnd, interval, stepSize, ...)` | the exponent with its history; a tuple |
| `ContinuationOfEquilibria(mbs, SetParameter, parameterStart, parameterEnd, stepSize, ...)` | branch of equilibria with stability, folds and Hopf points; a dict |
| `FirstLyapunovCoefficient(mbs, coordinates=None)` | super- or subcritical Hopf point; a dict |
| `PeriodicSolution(mbs, period, ...)` | periodic solution by shooting, Floquet multipliers; a dict |
| `ContinuationOfPeriodicSolutions(mbs, SetParameter, ...)` | branch of periodic solutions with their bifurcations; a dict |
| `HarmonicBalance(mbs, frequency, numberOfHarmonics=5, ...)` | Fourier coefficients of a periodic solution, stability; a dict |
| `ContinuationOfHarmonicBalance(mbs, SetParameter, ...)` | frequency response curves of nonlinear oscillators, also the unstable branches; a dict |

---

## 4. analysis.modal: modal tools on matrices

Taken over from FEMredesign.md L9: these tools take matrices only, so that `exudyn.FEM` (reduced bodies), the
rotordynamics of section 7 and users with the matrices of `ComputeLinearizedSystem` share one implementation.
The `FEMmodel` methods of L9 call these functions with the matrices of the mesh. What stays in L9 are those
methods, the static check of a reduced model, the test of `FEMmodel.ComputeCampbellDiagram` and the sparse
`GetGyroscopicMatrix`. numpy and scipy (2.1).

$\mathbf{M}$, $\mathbf{K}$ are dense or scipy sparse ($n \times n$); modes are the columns of
$\boldsymbol{\Phi}$ ($n \times m$), real or complex.

### 4.1 `ComputeMAC`

```python
def ComputeMAC(modesA, modesB=None, massMatrix=None):
    """modal assurance criterion between the columns of modesA and modesB; mass-weighted with massMatrix"""
```

| argument | meaning |
|---|---|
| `modesA`, `modesB` | arrays $n \times m_A$, $n \times m_B$; `modesB=None` gives the auto-MAC of `modesA` |
| `massMatrix` | weight $\mathbf{W}$; `None` = identity |

$\mathrm{MAC}_{ij} = |\mathbf{a}_i^H \mathbf{W} \mathbf{b}_j|^2 / ((\mathbf{a}_i^H \mathbf{W} \mathbf{a}_i)(\mathbf{b}_j^H \mathbf{W} \mathbf{b}_j))$.

**Returns** the array $m_A \times m_B$ (a matrix, not a dict, since it is one quantity).

### 4.2 `ComputeModalMasses`

```python
def ComputeModalMasses(massMatrix, modes, directions):
    """participation factors, effective modal masses and their ratios for given rigid-body directions"""
```

| argument | meaning |
|---|---|
| `modes` | $n \times m$, any normalization |
| `directions` | $n \times d$, the coordinate vectors $\mathbf{r}_k$ of unit rigid-body motions (translation in x, y, z, small rotations); `FEMmodel` builds them from the node positions |

With the generalized masses $\mu_i = \boldsymbol{\phi}_i^T \mathbf{M} \boldsymbol{\phi}_i$:
participation factors $\Gamma_{ik} = \boldsymbol{\phi}_i^T \mathbf{M} \mathbf{r}_k / \mu_i$,
effective masses $m_{\mathrm{eff},ik} = (\boldsymbol{\phi}_i^T \mathbf{M} \mathbf{r}_k)^2 / \mu_i$,
reference masses $m_k = \mathbf{r}_k^T \mathbf{M} \mathbf{r}_k$.

**Returns** dict: `'generalizedMasses'` $[m]$, `'participationFactors'` $[m, d]$, `'effectiveMasses'` $[m, d]$,
`'effectiveMassRatios'` $[m, d]$ (cumulative over the modes, divided by $m_k$; 1 for a complete basis).

### 4.3 `CheckMassOrthogonality`

```python
def CheckMassOrthogonality(massMatrix, modes, tolerance=1e-8):
    """largest normalized off-diagonal entry of the modal mass matrix"""
```

**Returns** dict: `'maxOffDiagonal'` = $\max_{i \neq j} |\mu_{ij}| / \sqrt{\mu_{ii} \mu_{jj}}$, `'pair'` $(i, j)$ of it,
`'orthogonal'` = `maxOffDiagonal <= tolerance`.

### 4.4 `ComputeModalDampingMatrix`

```python
def ComputeModalDampingMatrix(massMatrix, stiffnessMatrix, dampingRatios, modes=None, eigenFrequencies=None):
    """damping matrix with the damping ratio dampingRatios[i] in mode i"""
```

| argument | meaning |
|---|---|
| `dampingRatios` | one float for all modes, or a list with one value per mode |
| `modes`, `eigenFrequenciesHz` | the modes and their eigenfrequencies in Hz; `None`: all modes of the dense problem, by Cholesky of $\mathbf{M}$ and `numpy.linalg.eigh` |

$\mathbf{D} = \mathbf{M} \boldsymbol{\Phi}\, \mathrm{diag}(2 \zeta_i \omega_i / \mu_i)\, \boldsymbol{\Phi}^T \mathbf{M}$.
With all $n$ modes every mode has its ratio. With $m < n$ modes only these are damped and the others stay undamped.
Rigid-body modes ($\omega_i = 0$) get no damping.

**Returns** the matrix $\mathbf{D}$ ($n \times n$, dense). `FEMmodel.ComputeModalDampingMatrix(dampingRatios)`
calls it with the reduced matrices and stores `dampingMatrixReduced`.

### 4.5 `TrackModes`

```python
def TrackModes(previousModes, modes, massMatrix=None, minimumMAC=0.5):
    """the order of the columns of modes that continues previousModes, by the largest MAC"""
```

- The pairs are assigned greedily by the largest remaining MAC, numpy only.
- A mode with MAC < `minimumMAC` to every remaining previous mode is reported as unmatched, i.e. veering or a mode
  that enters the range.
- Used between the speeds of a Campbell diagram (7.1), by `FEMmodel.ComputeCampbellDiagram` and the reduced Campbell
  diagram R5, and between the parameter values of a sweep.

**Returns** dict: `'order'` $[m]$ (index into `modes` per previous mode, $-1$ if unmatched), `'MAC'` $[m]$ of the
assigned pairs, `'unmatched'` (indices of `modes` not assigned).

### 4.6 Tests

Built 2026-12-07 (#3936): the five functions in `exudyn/analysis/modal.py`, tested by pytest `test_analysisModal.py`
(the 3-mass chain, the permuted and sign-flipped basis, the modal damping); `ComputeModalDampingMatrix` takes
`eigenFrequenciesHz`, else the Rayleigh quotients of the given modes. The `FEMmodel` methods came with RG15.7.6
(#3941), tested by femModalToolsTest.py on a clamped beam: the effective masses of all modes, the modal damping of the
reduced body from the eigenvalues of `ComputeLinearizedMotion`. With RG15.7.17 (#3964) came `PairModes(eigenFrequenciesHz,
measuredFrequenciesHz, modes, measuredModes, minimumMAC, frequencyTolerance)`, the pairs of computed and measured
modes by `TrackModes` on the measured coordinates (rows with nan left out) or greedily by the smallest relative
frequency deviation, used by `FEMmodel.ComputeFreeFreeDampingRatios`.

- `python/testing/` (pytest, these are helpers): an orthogonal basis (MAC = identity); a permuted and sign-flipped
  basis (`TrackModes` recovers the order); a 3-mass chain with analytic modes for the effective masses (sum = total
  mass for the complete basis); a modal damping matrix whose modal projection gives $2 \zeta_i \omega_i$.
- A test model in `python/TestModels/`: the effective masses and a modal damping matrix of a small model from
  `ComputeLinearizedSystem`, applied by an `ObjectGenericODE2`.

---

## 5. Linear analysis (RG13.18.3)

Frequency response and response to random excitation, of the model linearized at its initial state or at its static
equilibrium.

Built 2026-12-08: `exudyn/analysis/linear.py` and `exudyn.plot.PlotFrequencyResponse`, the first version of 5.1 as
specified, with three differences: the inputs are set to zero for the linearization (also for the static equilibrium,
which their unit loads would shift) and restored; `'derivative'` is taken from the outputs in `linear.py` before
`_KinematicOutputChannels`, so `SolveKinematic` is unchanged; the key of the modal frequencies is
`'eigenFrequenciesHz'` (decision 3). An output of the velocities gets $\mathbf{C}_0 \mathbf{A}$ for `'derivative': 1`
and refuses `'derivative': 2`. `ComputeActuatorLoads` takes `{'load': n}`. Tested by linearStateSpaceTest.py (the
oscillator, two masses full and modal, the pendulum at its static equilibrium) and pytest `test_analysisLinear.py`;
the slider-crank with two bases is not built. The linear unbalance response of 7.4 needs the second version of 5.1.

### 5.1 `ComputeLinearStateSpace` (analysis.linear)

```python
def ComputeLinearStateSpace(mbs, inputs, outputs,
                            simulationSettings=None,
                            computeAtStaticEquilibrium=False,
                            numberOfModes=0, modalDampingRatios=None,
                            singularValuesTolerance=1e-12,
                            relativeEpsilon=1e-7,
                            autoAssemble=True) -> dict:
    """the linear state-space model x_t = A x + B u, y = C x + D u of mbs, from loads (inputs) to sensors or marker outputs (outputs)"""
```

| argument | type | meaning |
|---|---|---|
| `inputs` | list | load numbers or dicts (2.2); each is one input channel |
| `outputs` | list | sensor numbers or dicts (2.2); each selected component is one output channel |
| `simulationSettings` | SimulationSettings | passed to `ComputeLinearizedSystem` |
| `computeAtStaticEquilibrium` | bool | linearize at the static equilibrium, with the stiffness of all loads and reaction forces (as `ComputeLinearizedSystem`) |
| `numberOfModes` | int | 0: the states are the (projected) coordinates; $m > 0$: the $m$ lowest undamped modes, mass-normalized |
| `modalDampingRatios` | float, list or None | with `numberOfModes > 0`: damping ratio per mode, replacing the projected damping matrix |
| `singularValuesTolerance` | float | passed to `ComputeLinearizedSystem` |
| `relativeEpsilon` | float | step of the differences of the outputs |
| `autoAssemble` | bool | as in solver.py |

**What it does:**
1. Linearize with `ComputeLinearizedSystem(..., projectIntoConstraintNullspace=True,
   returnConstraintNullspace=True)`, which gives $\mathbf{M}_z, \mathbf{K}_z, \mathbf{D}_z$ and the null space
   $\mathbf{N}$ with $\mathbf{q} = \mathbf{q}_0 + \mathbf{N}^T \mathbf{z}$; without constraints $\mathbf{N} = \mathbf{I}$.
   The basis $\mathbf{N}$ is not unique, but $\mathbf{A}, \mathbf{B}, \mathbf{C}, \mathbf{D}$ are unique up to a
   similarity transformation, so the transfer functions are.
2. **Input matrix:** per load the generalized force $\mathbf{b}_q$ is the difference of
   `ComputeODE2RHS` with the load and with its load vector set to zero. This works for every marker type without its
   own Jacobian, and the load vector is restored afterwards. Projected: $\mathbf{B}_z = \mathbf{N} \mathbf{B}_q$.
3. **Output matrices:**
   - Central differences of `mbs.GetSensorValues` or `mbs.GetMarkerOutput` in the `Current` configuration give
     $\mathbf{C}_p$, the derivative by $\mathbf{z}$ (the coordinates perturbed along the rows of $\mathbf{N}$), and
     $\mathbf{C}_v$, the derivative by $\dot{\mathbf{z}}$ (the velocities perturbed).
   - Only velocity-type outputs have $\mathbf{C}_v \neq 0$. The state is restored afterwards.
4. **State space** with $\mathbf{x} = [\mathbf{z}, \dot{\mathbf{z}}]$:

   $$
   \mathbf{A} = \begin{bmatrix} \mathbf{0} & \mathbf{I} \\ -\mathbf{M}_z^{-1}\mathbf{K}_z & -\mathbf{M}_z^{-1}\mathbf{D}_z \end{bmatrix}, \quad
   \mathbf{B} = \begin{bmatrix} \mathbf{0} \\ \mathbf{M}_z^{-1}\mathbf{B}_z \end{bmatrix}, \quad
   \mathbf{C} = [\mathbf{C}_p,\ \mathbf{C}_v], \quad \mathbf{D} = \mathbf{0}
   $$

   - An output with `'derivative': 1` has the row $[\mathbf{0}, \mathbf{C}_p]$.
   - An output with `'derivative': 2` has the row $\mathbf{C}_p$ times the lower block row of $\mathbf{A}$, and the
     feedthrough $\mathbf{C}_p \mathbf{M}_z^{-1} \mathbf{B}_z$ in $\mathbf{D}$.
5. **Modal:**
   - The eigenproblem $\mathbf{K}_z \boldsymbol{\Phi} = \mathbf{M}_z \boldsymbol{\Phi} \boldsymbol{\Lambda}$ is solved,
     and the $m$ lowest modes are kept.
   - The states are $[\boldsymbol{\eta}, \dot{\boldsymbol{\eta}}]$, with $\mathbf{z} = \boldsymbol{\Phi} \boldsymbol{\eta}$.
   - The damping is $\mathrm{diag}(2 \zeta_i \omega_i)$ with `modalDampingRatios`, otherwise
     $\boldsymbol{\Phi}^T \mathbf{D}_z \boldsymbol{\Phi}$.

**Returns** dict:
- the state-space matrices: `'A'`, `'B'`, `'C'`, `'D'`;
- the second-order form: `'massMatrix'`, `'stiffnessMatrix'`, `'dampingMatrix'`, `'inputMatrix'` ($\mathbf{B}_z$) and
  `'outputMatrices'` ($[\mathbf{C}_p, \mathbf{C}_v]$), projected or modal;
- `'outputDerivatives'`, one per output channel;
- `'transformation'`, $\mathbf{T}$ with $\mathbf{q} = \mathbf{q}_0 + \mathbf{T}\mathbf{z}$: $\mathbf{N}^T$, or
  $\mathbf{N}^T \boldsymbol{\Phi}$ in the modal case;
- `'referenceCoordinates'`, $\mathbf{q}_0$;
- `'inputNames'`, `'outputNames'`;
- `'eigenFrequencies'` in Hz, modal only.

**Limits of the first version:**
- Only ODE2 coordinates, and only position-level constraints, as in `ComputeLinearizedSystem`. A second version
  adds the following:
  - ODE1 coordinates, e.g. of hydraulics and controllers;
  - prescribed motions as inputs (base excitation), whose column follows from the constraint;
  - the linearization about a steady motion by `ComputeLinearizedMotion`, also with velocity-level constraints and
    gyroscopic terms. The unbalance response of 7.4 needs this.
- Dense matrices.

**Tests:**
- a single-mass oscillator, with analytic $\mathbf{A}, \mathbf{B}, \mathbf{C}$;
- a two-mass oscillator, full and modal;
- a pendulum on a revolute joint with `computeAtStaticEquilibrium=True`, eigenvalue $\pm i\sqrt{g/L}$, with a
  marker output of the tip position and its acceleration (`'derivative': 2`);
- a slider-crank, whose transfer function does not depend on the null-space basis (two bases compared).

### 5.2 `ComputeFrequencyResponse` and `PlotFrequencyResponse`

```python
def ComputeFrequencyResponse(stateSpace, frequenciesHz):
    """complex frequency response H(f) from the inputs to the outputs of a state-space model of ComputeLinearStateSpace"""
```

| argument | meaning |
|---|---|
| `stateSpace` | the dict of 5.1 |
| `frequenciesHz` | 1D array in Hz |

**What it does:**
- $\mathbf{H}(f) = \mathbf{C}(j\omega\mathbf{I} - \mathbf{A})^{-1}\mathbf{B} + \mathbf{D}$ with $\omega = 2\pi f$.
- It is computed in the second-order form, which needs one solve of size $n_z$ per frequency:
  $(-\omega^2 \mathbf{M}_z + j\omega \mathbf{D}_z + \mathbf{K}_z)\,\mathbf{Z} = \mathbf{B}_z$, then
  $\mathbf{Y} = (j\omega)^{d} (\mathbf{C}_p + j\omega \mathbf{C}_v)\,\mathbf{Z}$ for each output with derivative $d$.
- In the modal case the system is diagonal.

**Returns** dict: `'frequenciesHz'` $[n_F]$, `'H'` (complex, $[n_F, n_\mathrm{out}, n_\mathrm{in}]$), `'magnitude'`,
`'phaseDeg'`, `'inputNames'`, `'outputNames'`.

```python
def PlotFrequencyResponse(frequencyResponse, outputIndex=0, inputIndex=0, dB=False, logFrequency=True,
                          showPhase=True, **kwargs):
    """Bode plot of one transfer function of ComputeFrequencyResponse; in exudyn.plot, next to PlotFFT"""
```

- Magnitude over the frequency, and the phase below it with `showPhase`.
- `outputIndex` and `inputIndex` may be lists, giving one curve per pair.
- `**kwargs` as `PlotSensor`: `figureName`, `colors`, `fileName`, `closeAll`.
- The return value is that of the other plot functions.

**Tests:** the single-mass oscillator against
$H(f) = 1/(k - \omega^2 m + j\omega d)$ (magnitude and phase), the two-mass oscillator full against modal, and the
plot as an image in `python/testing/`.

### 5.3 `ComputePSDResponse`

```python
def ComputePSDResponse(frequencyResponse, inputPSD, frequencyRange=None):
    """output power spectral densities and RMS values for stationary random inputs"""
```

| argument | meaning |
|---|---|
| `frequencyResponse` | the dict of 5.2 |
| `inputPSD` | (a) array $[n_F]$: the same uncorrelated one-sided PSD for every input; (b) $[n_F, n_\mathrm{in}]$: uncorrelated, one per input; (c) $[n_F, n_\mathrm{in}, n_\mathrm{in}]$: the full cross-spectral matrix; (d) a function $f \mapsto$ one of (a)-(c) |
| `frequencyRange` | $[f_\mathrm{min}, f_\mathrm{max}]$ of the RMS integration; `None`: all frequencies |

**What it does:** $\mathbf{S}_{yy}(f) = \mathbf{H}(f)\,\mathbf{S}_{uu}(f)\,\mathbf{H}(f)^H$; the RMS value per output
is $\sqrt{\int S_{yy,ii}\,df}$, by the trapezoidal rule over the one-sided PSD.

**Returns** dict: `'frequenciesHz'`, `'Syy'` ($[n_F, n_\mathrm{out}, n_\mathrm{out}]$, complex), `'autoPSD'`
($[n_F, n_\mathrm{out}]$, real), `'rms'` ($[n_\mathrm{out}]$), `'outputNames'`.

**Road excitation** (decision 10: not planned now):
- `RoadPSD_ISO8608(roadClass, velocity, frequencies, waviness=2.)` gives the temporal PSD of the road height,
  $G(f) = G_d(n_0)\,(n/n_0)^{-w} / v$ with $n = f/v$ and $n_0 = 0.1$ cycles/m.
- The class values $G_d(n_0)$ are typed in from ISO 8608 and cited.

**Tests:**
- a single-mass oscillator under white noise against the analytic RMS
  $\sigma_x^2 = \pi f_0 S_0 / (4 \zeta k^2)$ (one-sided $S_0$ in force²/Hz, $f_0$ in Hz);
- two correlated inputs (c) against two uncorrelated ones (b).

---

## 6. Ride comfort by ISO 2631-1 (RG13.18.4)

Built 2026-12-08: `exudyn/analysis/comfort.py`, numpy only, as specified, with two differences: `frequencyRange=None`
applies the weighting filters only, whose band-limiting high-pass and low-pass are the band of the standard, and a
given range sets the weighting to zero outside in addition; the result has `'crestFactorAbove9'` and `'directions'`.
The parameters of Table A.1 are typed in from the standard as recalled, not checked against a copy of it; the test
with the tabulated values of 6.3 is left out until they are (iso2631ComfortTest.py tests the sine, the health and
motion sickness, and the time signal against the PSD).

### 6.1 `ComputeISO2631Comfort`

```python
def ComputeISO2631Comfort(acceleration, timeStep=None, directions=None, evaluation='comfort',
                          weightings=None, frequencyRange=None):
    """frequency-weighted RMS acceleration, VDV, MTVV and crest factor of a whole-body vibration after ISO 2631-1"""
```

| argument | meaning |
|---|---|
| `acceleration` | array $[n]$ or $[n, k]$ in m/s², or sensor data $[n, 1+k]$ with the time in the first column as for `PlotSensor`; equidistant times |
| `timeStep` | the time step; `None` with sensor data (from the time column; an error if the steps are not constant) |
| `directions` | one letter per column, `'x'`, `'y'`, `'z'`, for the seated person (x back-to-chest, y right-to-left, z buttocks-to-head); `None`: `'z'` for one column, `'xyz'` for three |
| `evaluation` | `'health'`, `'comfort'` or `'motionSickness'`; chooses the weightings, the factors $k$ and the band |
| `weightings` | a weighting name per column (`'Wk'`, `'Wd'`, `'Wf'`, `'Wc'`, `'We'`, `'Wj'`) instead of those of `evaluation` |
| `frequencyRange` | band of the weighting; `None`: that of the standard for `evaluation` (0.5-80 Hz, motion sickness 0.1-0.5 Hz) |

**What it does:**
- Each column is weighted in the frequency domain: the FFT of the zero-padded signal times $W(f)$, and the inverse
  FFT. numpy only, and no time-domain filter design.
- $W(f)$ is the product of the four analogue transfer functions of ISO 2631-1 Annex A (band-limiting high-pass and
  low-pass, acceleration-velocity transition, upward step). Their parameters $f_1 \ldots f_6$ and $Q_1 \ldots Q_6$
  are typed in from the standard and cited, as numbers only.
- From the weighted signal $a_w(t)$:
  - $a_w$ is its RMS value;
  - $a_v = \sqrt{\sum_i (k_i a_{w,i})^2}$ is the total value, with the factors $k_i$ of the standard for
    `evaluation`;
  - $\mathrm{VDV} = (\int a_w^4\,dt)^{1/4}$;
  - MTVV is the largest running RMS with the integration time $\tau = 1$ s;
  - the crest factor is $\max|a_w| / a_w$. Above 9, the standard asks for VDV or MTVV in addition, and the result
    says so.

**Returns** dict: `'aw'` $[k]$, `'av'`, `'VDV'` $[k]$, `'MTVV'` $[k]$, `'crestFactor'` $[k]$, `'weightedSignal'`
$[n, k]$, `'weightings'` (the names used), `'factors'` ($k_i$).

### 6.2 `ISO2631Weighting`

```python
def ISO2631Weighting(frequenciesHz, weighting='Wk'):
    """complex frequency weighting W(f) of ISO 2631-1 at the frequencies in Hz"""
```

Applied to the result of 5.3, it gives the weighted RMS of a random response without a time signal:
$a_w = \sqrt{\int |W(f)|^2 S_{yy}(f)\,df}$. **Returns** a complex array.

### 6.3 Tests

- The weightings against the values tabulated in the standard at the third-octave frequencies.
- A sine with amplitude $a$ and frequency $f$, sampled over full periods, against the analytic values:
  $a_w = |W(f)|\,a/\sqrt{2}$; $\mathrm{VDV} = |W(f)|\,a\,(3T/8)^{1/4}$ over the duration $T$; crest factor $\sqrt{2}$.
- A quarter-car under a road PSD: 6.2 applied to 5.3, against 6.1 applied to a simulated random road.

---

## 7. Rotordynamics (RG13.18.5)

The analyses of any rotor modelled in an `mbs` (rigid bodies, beams, reduced FFRF bodies, on joints, bearings or
spring-dampers). Rotor models themselves (shafts, disks, bearings) are no analysis and stay outside the package
(decision 8).

**What the eigenvalues of a rotating rotor need:**
- The linearization is about the steady rotation, by `ComputeLinearizedMotion` (gyroscopic terms; the rotation angle
  is a cyclic coordinate, left out).
- That function needs rotations parametrized by Tait-Bryan angles (`NodeRigidBodyRxyz`) or rotation vectors, not
  Euler parameters.
- Whether a reduced FFRF body can use such a node is checked first in RG13.18.5. Otherwise `ComputeLinearizedSystem`
  of a model in a co-rotating frame is the way.

Built 2026-12-07 (#3936), 7.1-7.3: `exudyn/analysis/rotordynamics.py` and `exudyn.plot.PlotCampbellDiagram`; the modes
of each speed are the eigenvectors of `ComputeLinearizedMotion(computeEigenvectors=True)`, an argument added for this.
The whirl is +1 when the orbit of `whirlOutput` turns positively about `rotationAxis` ($\mathrm{Im}(\bar{\hat{x}}\hat{y}) < 0$
for $e^{\lambda t}$, $\mathrm{Im}\,\lambda > 0$); double modes (speed 0) give 0. The check of the reduced FFRF body found
two things (RG13.18.5.4): its undeformed spinning state is no steady motion (centrifugal loads), and
`ComputeLinearizedMotion` failed for it on a `GenericJoint` (#3937, fixed: the ranks on the matrices scaled by blocks).

Built 2026-12-08 (#3942): `ComputeSteadyMotion(mbs)`, Newton on the matrices of `ComputeLinearizedMotion` (the
residual F - C^T lambda0 and the constraints as vectors in its data) in the coordinates without the cyclic ones,
and `ComputeCampbellDiagram(..., steadyMotion=True)`. Decision 8: `ComputeCampbellDiagramFromMatrices(M, K, G, speeds,
...)` for M q'' + (D + Omega G) q' + K q = 0, dense (standard eigenproblem of E^-1 A) or sparse (shift-invert on the
negative real axis), each eigenvalue refined by the quadratic Rayleigh quotient of its vector so that the zeros of
rigid body motions are left out, the whirl from the orbits of given coordinates summed; `FEMmodel.ComputeCampbellDiagram`
calls it.

### 7.1 `ComputeCampbellDiagram` and `PlotCampbellDiagram`

```python
def ComputeCampbellDiagram(mbs, SetSpeed, speeds, numberOfModes=10, trackModes=True,
                           whirlOutput=None, rotationAxis=2, simulationSettings=None):
    """eigenfrequencies and damping ratios of the steadily rotating mbs over the speed, with mode tracking"""
```

| argument | meaning |
|---|---|
| `SetSpeed(mbs, speed)` | sets the speed in rad/s: the initial angular velocity of the rotor and of everything that moves with it, a prescribed drive speed |
| `speeds` | 1D array, rad/s |
| `numberOfModes` | the lowest modes by frequency (positive imaginary part) |
| `trackModes` | order the modes by `TrackModes` (4.5) between neighbouring speeds instead of by frequency |
| `whirlOutput` | a marker on the rotor axis (e.g. of a disk); its complex orbit in the plane normal to the axis gives the whirl direction |
| `rotationAxis` | the axis of the rotor in global coordinates, 0, 1 or 2 |

**Returns** dict: `'speeds'` $[n_S]$, `'eigenvalues'` complex $[n_S, m]$, `'frequenciesHz'`
$= |\mathrm{Im}\,\lambda| / 2\pi$, `'dampingRatios'` $= -\mathrm{Re}\,\lambda / |\lambda|$, `'whirl'` $[n_S, m]$
(+1 forward, -1 backward, 0 not given or undecided, by the sign of $\mathrm{Im}(\bar{\hat{x}}\hat{y})$ of the
orbit), `'MAC'` $[n_S - 1, m]$ of the tracking.

```python
def PlotCampbellDiagram(campbellDiagram, orders=[1], speedUnit='rpm', showDamping=False, **kwargs):
    """Campbell diagram with the order lines; in exudyn.plot"""
```

- The frequency over the speed, with the order lines $f = k\,\Omega/2\pi$.
- The forward whirl is drawn solid and the backward whirl dashed.
- `showDamping=True` adds a second panel with the damping ratios.
- `speedUnit` is `'rpm'`, `'Hz'` or `'rad/s'`.

### 7.2 `ComputeCriticalSpeeds`

```python
def ComputeCriticalSpeeds(campbellDiagram, orders=[1], whirl='forward'):
    """speeds at which an eigenfrequency crosses an order line"""
```

- Finds the crossings of $f_i(\Omega)$ with $k\,\Omega/2\pi$, by linear interpolation between the speeds of the
  diagram.
- `whirl` is `'forward'`, `'backward'` or `'all'`. The unbalance excites the forward whirl of order 1.

**Returns** dict: `'speeds'` (rad/s), `'frequenciesHz'`, `'modeIndices'`, `'orders'`, one entry per crossing.

### 7.3 `ComputeStabilityThreshold`

```python
def ComputeStabilityThreshold(mbs, SetSpeed, speedStart, speedEnd, numberOfSteps=20, tolerance=1e-6,
                              simulationSettings=None):
    """the lowest speed at which the steady rotation becomes unstable (internal damping, fluid bearings)"""
```

- Scans the largest real part of the eigenvalues over `numberOfSteps` speeds.
- The first sign change is refined by the secant method to `tolerance` (relative to the speed).
- Returns `None` for `'speed'` if no sign change occurs in the range.
- At the threshold a complex pair crosses the imaginary axis, which is a Hopf bifurcation. For a model whose steady
  rotation is an equilibrium (a co-rotating formulation), `analysis.nonlinear.FirstLyapunovCoefficient` tells
  whether it is super- or subcritical.

**Returns** dict: `'speed'`, `'frequency'` (Hz), `'eigenvalue'`, `'scan'` (`speeds`, `maxRealPart`).

### 7.4 `ComputeUnbalanceResponse`

```python
def ComputeUnbalanceResponse(mbs, SetSpeed, speeds, unbalances, outputs, method='linear',
                             numberOfHarmonics=3, simulationSettings=None):
    """amplitude of the outputs over the speed for given unbalances"""
```

| argument | meaning |
|---|---|
| `unbalances` | list of dicts `{'marker': m, 'massEccentricity': me, 'phase': 0.}`: a rigid-body marker of a disk, the product of unbalance mass and eccentricity in kg m, the angle in the plane normal to the axis |
| `outputs` | as in 2.2 |
| `method` | `'linear'`: the state space at each speed (5.1, second version: steady motion), evaluated at $\omega = \Omega$; `'harmonicBalance'`: `ContinuationOfHarmonicBalance` over the speed, also for nonlinear bearings and stops |

- The unbalance is a `LoadForceVector` with `bodyFixed=True` and the magnitude $m e \Omega^2$, which turns with the
  disk. The function adds it for the run and removes it afterwards.
- With `'harmonicBalance'` the frequency is the speed.

**Built** 2026-12-07 (#3940) by harmonic balance only, without `method`: the coordinates must be periodic over a
turn, so the rotor is modelled without its angle of rotation and the unbalance is a force turning with the speed (a
load user function), not a body-fixed load; `rotationAxis` gives its plane, `coordinateScale` and `maxSteps` go to the
continuation, and the result has `'peaks'`, `'stable'` and `'specialPoints'` (the folds) besides the amplitudes of the
first harmonic. `'linear'` needs the state space of 5.1 (RG13.18.3, not planned).

**Returns** dict: `'speeds'`, `'amplitudes'` $[n_S, n_\mathrm{out}]$ (complex for `'linear'`; the amplitude of
the first harmonic and the harmonic coefficients for `'harmonicBalance'`), `'outputNames'`.

### 7.5 Tests

- **Laval (Jeffcott) rotor:** a rigid disk in the middle of a massless shaft of stiffness $k$, with external damping
  $c_e$ and internal (rotating) damping $c_i$.
  - Critical speed $\Omega_c = \sqrt{k/m}$, without gyroscopic splitting.
  - Stability threshold $\Omega_s = \Omega_c\,(1 + c_e/c_i)$.
  - Unbalance amplitude $r = e\,\Omega^2 / \sqrt{(\Omega_c^2 - \Omega^2)^2 + (c_e \Omega / m)^2}$.
- **Rigid rotor with gyroscopic splitting:** a disk with polar inertia $J_p$ and transverse inertia $J_t$ on a
  rotational spring $k_\theta$. The whirl frequencies are the roots of
  $\omega^2 \mp (J_p/J_t)\,\Omega\,\omega - k_\theta/J_t = 0$, forward and backward.
- **Nonlinear bearing:** the unbalance response with a cubic bearing spring by `'harmonicBalance'`, against
  `HarmonicBalance` at single speeds.

---

## 8. What exists and is reused

| what | where | used in |
|---|---|---|
| `ComputeLinearizedSystem` (null space, static equilibrium, sparse) | solver.py | 5.1, 4 |
| `ComputeODE2Eigenvalues` (also complex) | solver.py | 7 (co-rotating models) |
| `ComputeLinearizedMotion` (steady motion, velocity-level constraints, gyroscopic terms) | solver.py | 7.1-7.3; 5.1 second version |
| `ComputeODE2RHS` of the solvers, `GetSensorValues`, `GetMarkerOutput` in the `Current` configuration | C++ interface | 5.1 |
| `HarmonicBalance`, `ContinuationOfHarmonicBalance`, `FirstLyapunovCoefficient` | analysis.nonlinear | 7.3, 7.4 |
| `ComputeFFT`, `PlotFFT` | signalProcessing, plot | 6 (FFT weighting), 5.2 (plot style) |
| `FEMmodel.ComputeCampbellDiagram`, `GetGyroscopicMatrix` | FEM/CMS.py | calls `TrackModes`; R5 of FEMredesign.md |
| `LoadForceVector(bodyFixed=True)` | item | 7.4 |
| `_KinematicOutputChannels`: the output channels of `SolveKinematic` (sensors, marker outputs, components, names, which are velocities) | solver.py | 2.2, 5.1 step 3 |
| `_ActuatorLoads`: the generalized force of each load as the difference of `ComputeODE2RHS` with its load vector and with zero, the load restored; loads with a user function (`loadVector[0]` times a direction) included | solver.py | 5.1 step 2 |
| `_EvaluationSolver`: a static solver initialized only to evaluate, the state, time and accelerations restored, no files or messages | solver.py | 5.1, 7 |

---

## 9. What is not proposed

- A second way to treat constraints in 5.1, such as removing only fixed coordinates in the style of
  `constrainedCoordinates`: the null space covers it.
- Sparse frequency responses of large models in the first version: the modal option serves them.
- Estimating transfer functions from simulated time signals: that is signal processing.
- A symbolic linearization: the differences of the residuals serve every item, and the symbolic system gives exact
  derivatives only where `nonlinear.py` needs them (Hopf points).

---

## 10. Decisions

Decided by the maintainer on 2026-12-07; the last column is the decision.

| # | question | options | decision |
|---|---|---|---|
| 1 | names of the new functions | (a) `Compute...`, as solver.py, signalProcessing and the names proposed so far; (b) nouns, as `nonlinear.py` (`FrequencyResponse`, `CampbellDiagram`); (c) (a) and `nonlinear.py` renamed to `Compute...` before the release, while it is unreleased | **(a)**; the nonlinear names name what is found (a diagram, a solution) and stay |
| 2 | results | (a) dicts with fixed keys; (b) lists, as `ComputeLinearizedSystem`; (c) (a), and the two tuples of `nonlinear.py` changed to dicts before the release | **(a)**; the tuples stay (unpacked in two names) |
| 3 | units | (a) Hz for `frequencies`, rad/s for speeds and for $\omega$ of `nonlinear.py`, the unit in the name or docstring; (b) rad/s everywhere | **(a)**, with the unit in the name: `frequenciesHz` |
| 4 | inputs and outputs | (a) list of dicts with a bare item number as shortcut (2.2); (b) parallel lists (`inputLoads`, `outputSensors`, `outputComponents`, `outputDerivative`) | **(a)** |
| 5 | place of `ComputeLinearStateSpace` | (a) `mbs.ComputeLinearStateSpace` in solver.py; (b) `analysis.linear` | **(b)** `analysis.linear`, for now |
| 6 | arguments of `ComputeFrequencyResponse` | (a) the state space only; (b) also `mbs` with the arguments of 5.1 | **(a)** |
| 7 | the modal tools (section 4) | (a) `analysis.modal`, implemented with L9 or RG13.18.5, whichever is first; (b) in FEM/CMS.py, as L9 had it | **(a)**; numpy and scipy where useful |
| 8 | `rotordynamics.py` against D8 of internals/femPackage.md ("no rotordynamics.py, the Campbell diagram stays in CMS.py") | (a) D8 stays for `exudyn.FEM`; `analysis.rotordynamics` is for any `mbs`; the FE Campbell diagram keeps its sparse eigensolver and uses `TrackModes`; (b) the FE Campbell diagram moves into `analysis.rotordynamics` | `analysis.rotordynamics` for any `mbs`, and the Campbell diagram of a `FEMmodel` there too, where users find it: `FEMmodel.ComputeCampbellDiagram` calls it (with L9 or R5); `exudyn.FEM` keeps the gyroscopic matrix |
| 9 | place of the comfort functions | (a) `signalProcessing`, as their input is a signal; (b) `analysis.comfort` | **(b)** `analysis.comfort` |
| 10 | `RoadPSD_ISO8608` | (a) with the road models of the vehicle features, later; (b) with 5.3 | not planned now; 5.3 takes any PSD |
| 11 | order in RG13.18.5 | (a) Campbell diagram, critical speeds, threshold first (no state space needed), the unbalance response by harmonic balance, the linear one after RG13.18.3; (b) wait for RG13.18.3 | **(a)** |

---

## 11. Steps

- **RG13.18.1** - the rename, done 2026-12-06.
- **RG13.18.2** - this note; closed with the decisions of section 10 (2026-12-07).
- **Modal tools** (section 4) - RG15.7.6, with L9, unless RG13.18.5 comes first (decision 7).
- **RG13.18.3, RG13.18.4** - designed here, not planned; started only when the maintainer decides.
- **RG13.18.5** - rotordynamics, in the order of decision 11: RG13.18.5.1 the modal tools and RG13.18.5.2 the
  Campbell diagram, critical speeds and threshold done 2026-12-07; RG13.18.5.3 the unbalance response by harmonic
  balance; RG13.18.5.4 reduced flexible rotors.
