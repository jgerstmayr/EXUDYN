# exudyn.analysis inside

The package of the analysis methods of a model: its scope against its neighbours, its files and imports, the
conventions of its functions, what it reuses from the solvers, and the decisions behind them. What each function
does and returns is in its docstring (the generated pages `analysis.*.md`) and in the chapter *System, Solvers and
Analysis* of the manual ([solver.md](../../manual/solver.md)); the methods of `analysis.nonlinear` are in
the design note `docs/dev/design/nonlinearDynamicsTools.md`. What is not built is in
`docs/dev/design/analysisMethods.md`.

## 1. Scope

`exudyn.analysis` holds the procedures that analyse what a model does in general, rather than compute one motion:
sweeps over a frequency, a speed or a parameter, continuation, periodic solutions, measures derived from the
matrices. Its neighbours:

| place | holds | examples |
|---|---|---|
| `mbs.Compute...` in solver.py | the matrices and numbers of **one** system at **one** state | `ComputeLinearizedSystem`, `ComputeODE2Eigenvalues`, `ComputeLinearizedMotion`, `ComputeSystemDegreeOfFreedom` |
| `exudyn.analysis` | procedures with many evaluations of a model, the measures on matrices, the state space of a model, the comfort measures | `HarmonicBalance`, `ComputeLinearStateSpace`, `ComputeCampbellDiagram`, `ComputeMAC` |
| `exudyn.processing` | repeated runs of a model over parameters, optimization, sensitivities | `ParameterVariation`, `GeneticOptimization`, `Minimize`, `ComputeSensitivities` |
| `exudyn.signalProcessing` | a measured or simulated signal, processed in general | `ComputeFFT`, `FilterSignal`, `ZeroOneTestForChaos` |
| `exudyn.FEM` | the matrices of a mesh and their reduction | `ComputeEigenmodes`, `ComputeHurtyCraigBamptonModes`, `FEMmodel.ComputeCampbellDiagram` |
| `exudyn.plot` | the plots of all of these | `PlotFrequencyResponse`, `PlotCampbellDiagram` |

- The `mbs.Compute...` functions stay where they are; there is no `mbs.compute` substructure, the prefix groups them.
- A new function goes into `exudyn.analysis`, also when it returns the matrices of one state
  (`ComputeLinearStateSpace`). A new function on `mbs` is discussed with the maintainer first: whether it belongs to
  `mbs` at all, and its name.
- A function that takes only matrices goes into `analysis.modal`, so that `exudyn.FEM` calls it
  (`FEMmodel.ComputeCampbellDiagram` calls `ComputeCampbellDiagramFromMatrices`, the modal tools of `FEMmodel` call
  `analysis.modal`).
- The evaluation of a signal by a standard goes into the package (`analysis.comfort`); general signal processing stays
  in `signalProcessing`.

## 2. Files and imports

```
python/exudyn/analysis/
    __init__.py         imports the modules and re-exports their __all__; the scipy modules lazily
    nonlinear.py        bifurcations, Lyapunov exponents, continuation, periodic solutions, harmonic balance
    modal.py            MAC, modal masses, mass orthogonality, modal damping, mode tracking, pairing with measurements
    linear.py           state space, frequency response, PSD response
    comfort.py          ride comfort by ISO 2631-1
    rotordynamics.py    Campbell diagram, critical speeds, stability threshold, unbalance response
```

- `from exudyn.analysis import HarmonicBalance` and `import exudyn.analysis.nonlinear as nl` both work;
  `exudyn.utilities` does not import the package.
- **scipy**: `modal.py`, `linear.py` and `rotordynamics.py` import scipy at the top, with an `ImportError` that names the
  module; `nonlinear.py` and `comfort.py` are numpy only. `__init__.py` imports the scipy modules through a module
  `__getattr__`, so that the package imports without scipy and stays cheap.
- **Dense and sparse paths**: a function on matrices has a dense path (`numpy.linalg`, `scipy.linalg`), the default
  for small systems and the path of the tests, whose results repeat to the last digits; the sparse path
  (`scipy.sparse.linalg`) is for large systems, tested against the dense one within a tolerance.
- One generated documentation page per module, through the file list of `tools/generators/utilityDocsModel.py`.

## 3. Conventions

- **Arguments.** `mbs` first. A parameter of a sweep is set by a function `SetParameter(mbs, value)` that changes the
  model and its initial state (the speed of a rotor by `SetSpeed(mbs, speed)`). `simulationSettings=None` uses
  `exu.SimulationSettings()`. The initial state of `mbs` is restored at the end.
- **Inputs and outputs of a linear model** (`analysis.linear`, `analysis.rotordynamics`): each input is a **load**,
  whose load vector at the call gives the direction and unit of the input (usually a unit load); each output is a
  **sensor** or a **marker with an output variable type**. An entry is a dict or a bare item number:

  | key | meaning | default |
  |---|---|---|
  | `'load'` | load number (inputs) | - |
  | `'sensor'` | sensor number (outputs); or: | - |
  | `'marker'`, `'variableType'` | marker number and `exu.OutputVariableType` (outputs) | - |
  | `'components'` | list of the components of the output vector | all |
  | `'derivative'` | 0 the value, 1 its first and 2 its second time derivative (outputs) | 0 |
  | `'name'` | the name of the channel | item name and component (`'sensorTip.y'`) |

  The same output list works in `mbs.SolveKinematic(outputs=...)`: both use the parser `_KinematicOutputChannels` of
  solver.py. `'derivative'` is exact in the linear model ($\dot{\mathbf{y}} = \mathbf{C}_p \dot{\mathbf{z}}$), so it
  gives velocities and accelerations that sensors cannot give in general.
- **Results**: a dict of numpy arrays with fixed keys, documented in the docstring. The two tuples of
  `nonlinear.py` (`BifurcationDiagram`, `LargestLyapunovExponent`) stay, unpacked in two names.
- **Units**: frequencies of spectra, frequency responses and Campbell diagrams in **Hz**, with the unit in the name
  (`frequenciesHz`, `eigenFrequenciesHz`), for arguments and keys; the speed of a rotor in **rad/s**, as set in the
  model; `nonlinear.py` keeps its angular frequency `frequency` (rad/s), the $\omega$ of its equations.
- **Names**: `Compute...` for the functions, `Plot...` in `exudyn.plot`; the functions of `nonlinear.py` name what
  they find (`BifurcationDiagram`, `PeriodicSolution`) and keep their names.
- **Errors**: `ValueError('FunctionName: ...')` for wrong arguments.

## 4. What the modules reuse

| what | where | used by |
|---|---|---|
| `ComputeLinearizedSystem` (null space, static equilibrium, sparse) | solver.py | linear, modal |
| `ComputeLinearizedMotion` (steady motion, velocity-level constraints, gyroscopic terms; `computeEigenvectors`) | solver.py | rotordynamics, also in its `ComputeSteadyMotion` (Newton on these matrices without the cyclic coordinates) |
| `HarmonicBalance`, `ContinuationOfHarmonicBalance` | analysis.nonlinear | `ComputeUnbalanceResponse` |
| `_KinematicOutputChannels`: the output channels of `SolveKinematic` | solver.py | linear, rotordynamics |
| `_ActuatorLoads`: the generalized force of each load as the difference of `ComputeODE2RHS` with its load vector and with zero | solver.py | linear |
| `_EvaluationSolver`: a static solver initialized only to evaluate, state, time and accelerations restored, no files | solver.py | linear |

## 5. How the modules work, where it is not evident from the docstrings

- **linear**: the inputs are set to zero for the linearization (also for the static equilibrium, which their unit
  loads would shift) and restored; the state space is built in the coordinates of the null space of the
  position-level constraints; ODE2 coordinates only, dense matrices.
- **modal**: `ComputeModalDampingMatrix` gives Rayleigh damping corrected in the given modes,
  $\mathbf{D} = \alpha \mathbf{M} + \beta \mathbf{K} + \sum_i (2\zeta_i\omega_i - \alpha - \beta\omega_i^2)/\mu_i\,
  \mathbf{M}\boldsymbol{\phi}_i\boldsymbol{\phi}_i^T\mathbf{M}$, rigid-body modes not corrected; `PairModes` pairs
  computed with measured modes by `TrackModes` on the measured coordinates (rows with nan left out), or greedily by
  the smallest relative frequency deviation.
- **comfort**: `frequencyRange=None` applies the weighting filters only, whose band-limiting high-pass and low-pass
  are the band of the standard; a given range sets the weighting to zero outside in addition.
- **rotordynamics**: the whirl is +1 when the orbit of `whirlOutput` turns positively about `rotationAxis`; double
  modes (speed 0) give 0. `ComputeCampbellDiagramFromMatrices` solves $\mathbf{M}\ddot{\mathbf{q}} + (\mathbf{D} +
  \Omega\mathbf{G})\dot{\mathbf{q}} + \mathbf{K}\mathbf{q} = 0$ dense (the standard eigenproblem) or sparse
  (shift-invert on the negative real axis by the sparse LU of the n x n pencil
  $\mathbf{K} + \sigma(\mathbf{D} + \Omega\mathbf{G}) + \sigma^2\mathbf{M}$, which solves the first-order shift-invert
  of size 2n, and an ARPACK basis of 2k + 20 vectors for the Jordan blocks of free motions at standstill), each
  eigenvalue refined by the quadratic Rayleigh quotient of its vector
  so that the zeros of rigid-body motions are left out. The circumferential harmonics of the modes of a mesh of
  revolution (`_CircumferentialHarmonics`) and the mapping from the turning to the fixed frame (`_FixedFrameModes`)
  are shared by `ComputeCampbellDiagram(rotatingFrameBody=...)` and `FEMmodel.ComputeCampbellDiagram`, whose
  `GetCircumferentialHarmonics` calls the first. `ComputeUnbalanceResponse` uses harmonic balance: the
  coordinates must be periodic over a turn, so the rotor is modelled without its angle of rotation and the unbalance
  is a force turning with the speed.

## 6. Decisions

Decided by the maintainer on 2026-12-07 and 2026-12-08.

| # | question | decision |
|---|---|---|
| 1 | names | `Compute...`, as solver.py and signalProcessing; the nonlinear names stay |
| 2 | results | dicts with fixed keys; the two tuples of `nonlinear.py` stay |
| 3 | units | Hz with the unit in the name (`frequenciesHz`); rad/s for speeds and the $\omega$ of `nonlinear.py` |
| 4 | inputs and outputs | lists of dicts with a bare item number as shortcut (section 3) |
| 5 | place of `ComputeLinearStateSpace` | `analysis.linear`, for now |
| 6 | arguments of `ComputeFrequencyResponse` | the state space only |
| 7 | the modal tools | `analysis.modal`, numpy and scipy where useful; `FEMmodel` calls them |
| 8 | rotordynamics and `exudyn.FEM` | `analysis.rotordynamics` for any `mbs`, the Campbell diagram of a `FEMmodel` there too (`FEMmodel.ComputeCampbellDiagram` calls it); `exudyn.FEM` keeps the gyroscopic matrix |
| 9 | place of the comfort functions | `analysis.comfort` |
| 10 | `RoadPSD_ISO8608` | not planned; `ComputePSDResponse` takes any PSD |
| 11 | scipy | required right away for the methods of larger systems, imported lazily by the package |
