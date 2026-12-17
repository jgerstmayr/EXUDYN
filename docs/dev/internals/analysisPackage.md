# exudyn.analysis inside

The package of the analysis methods of a model: its scope against its neighbours, its files and imports, the
conventions of its functions, what it reuses from the solvers, and the decisions behind them. What each function
does and returns is in its docstring (the generated pages `analysis.*.md`) and in the chapter *System, Solvers and
Analysis* of the manual ([solver.md](../../manual/solver.md)). What is not built, and what was not proposed, is in
section 7.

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
- **nonlinear**, all in Python on the solver functions of `MainSolverStatic` (`ComputeNewtonResidual`,
  `ComputeNewtonJacobian`, `ComputeJacobianODE2RHS`, `ComputeJacobianAE`, `ComputeMassMatrix`); `cos`, `sin`, `norm`
  and `log` come from `exudyn.cMath`, so that the results have the same bits on every platform:
  - *One continuation for three systems.* `_ArcLength` follows the solutions of $\mathbf{R}(\mathbf{x}, p) = 0$ of a
    system object: `_StaticSystem` (equilibria, $\mathbf{x}$ = ODE2, ODE1 and algebraic coordinates),
    `_ShootingSystem` (the state at $t = 0$, and the period if autonomous) and `_HarmonicSystem` (the Fourier
    coefficients, and $\omega$ if autonomous). Each provides `InitialGuess`, `Residual`, `Jacobian` (returning
    $\mathbf{R}_x$ and $\mathbf{R}_p$, the latter by a difference), `Stability` (the number of unstable directions and
    a sorted indicator that changes sign with it), `SpecialType`, `PointAccepted` and a `metric`, the unknowns that
    count in the arc length (not the Lagrange multipliers); the metric is scaled by `coordinateScale`, by default the
    norm of $\mathrm{d}\mathbf{x}/\mathrm{d}p$ at the start. The predictor is the tangent, the corrector Newton on the
    residual and the arc-length condition; a failed corrector halves the step down to `minStepSize`, an accepted
    one scales it to aim at 4 iterations. A special point lies between two points whose count differs (or whose
    $\mathrm{d}p/\mathrm{d}s$ changes sign, a limit point); it is located by the Illinois regula falsi on the arc
    length on $\mathrm{d}p/\mathrm{d}s$ (limit) or on the indicator that changes (branch), and classified by
    `SpecialType`: a Hopf point where a complex pair of the linearized motion crosses the axis; for periodic
    solutions by the angle of the multiplier on the unit circle: +1 branch, -1 period doubling, else Neimark-Sacker.
  - *Equilibria.* `_StaticSettings` switches off the load factor and the stabilizer, does not scale the constraints
    (the algebraic rows of the Jacobian as those of the residual) and includes the derivative of the reaction forces,
    and sets them back. The static stability counts the negative eigenvalues of the stiffness matrix in the null space
    of the constraint Jacobian (by SVD); `dynamicStability` uses the eigenvalues of the first-order system with
    $\mathbf{M}$ and $\mathbf{D} = -\partial\mathbf{f}/\partial\dot{\mathbf{q}}$ in the same null space. At a Hopf
    point the first Lyapunov coefficient (formula of Kuznetsov) needs the second and third derivatives, which
    `SymbolicSystem` gives exactly: the forces are written as expressions of $\mathbf{q}_0 + \sum_i s_i\mathbf{U}_i$,
    differentiated by $s_0, s_1, s_2$ with `esym.Jacobian`, the complex multilinear forms assembled from real and
    imaginary parts; a model that `SymbolicSystem` cannot write gives a warning and no coefficient. The amplitude of
    the cycle near the point is $2\sqrt{|\mu'/(l_1\omega)|}\,|\mathbf{q}|$, with $\mu'$ the slope of the real part of
    the pair over the parameter, taken from two points near the Hopf point.
  - *Lyapunov exponent.* The two trajectories are two `MainSystem`s of one `SystemContainer`, built by `CreateModel`;
    the first direction is random with a fixed seed, for repeatable results. The constraint Jacobians for the
    consistent neighbour come from `ComputeJacobianAE` with the factors of the coordinates and of the velocities;
    a constraint row with a velocity part counts as a velocity-level constraint.
  - *Shooting.* $\Phi_T$ is a simulation with constant steps (`automaticStepSize` off, so that $\Phi_T$ is a smooth
    map) and the sensors at every step; the monodromy matrix by central differences, two simulations per state; for
    an autonomous system one state component is held (the phase condition), the column of $T$ by a difference, and
    the multiplier at 1 of the shift along the orbit is removed before the stability is judged. Models with
    constraints are not supported.
  - *Harmonic balance (AFT).* The matrices $\boldsymbol{\Gamma}$, $\boldsymbol{\Gamma}'$, $\boldsymbol{\Gamma}''$
    ($N \times (2H+1)$) give the values and the derivatives by $\theta = \omega t$ of the series at the $N$ samples,
    so $\mathbf{Q} = \boldsymbol{\Gamma}\mathbf{Y}$, $\mathbf{V} = \omega\boldsymbol{\Gamma}'\mathbf{Y}$,
    $\mathbf{A} = \omega^2\boldsymbol{\Gamma}''\mathbf{Y}$, with $\mathbf{Y}$ the coefficients of the ODE2 and
    algebraic coordinates. At each sample the coordinates, velocities and the time $\theta_j/\omega$ are set, and the
    residual is the static residual plus $\mathbf{M}\mathbf{A}_j$; the projection is
    $\boldsymbol{\Gamma}^T\mathbf{R}/N$. The Jacobian by the coefficients is
    $\frac{1}{N}\sum_j \boldsymbol{\Gamma}_j^T(\mathbf{K}_j\boldsymbol{\Gamma}_j + \omega\mathbf{D}_j\boldsymbol{\Gamma}'_j +
    \omega^2\mathbf{M}_j\boldsymbol{\Gamma}''_j)$, dense, with $\mathbf{K}_j$ the Newton Jacobian,
    $\mathbf{D}_j$ from `ComputeJacobianODE2RHS` and the velocity-level rows of `ComputeJacobianAE`, without the
    derivative of the mass matrix; the columns of $\omega$ and $p$ by central differences. An autonomous system adds
    the row $b_1 = 0$ of `phaseCoordinate`. The stability uses a `_ShootingSystem` over one period from the state of
    the series at $t = 0$, so it is not available with constraints.

## 6. Decisions

Decided by the maintainer.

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
| 12 | the methods of `analysis.nonlinear` | in Python on the static solver functions; an arc-length option of `SolveStatic` in C++ only if large models need it; the AFT evaluation in Python |
| 13 | the neighbour of the Lyapunov exponent | a second `mbs` in the same `SystemContainer` |
| 14 | shooting or harmonic balance | shooting first, as the simpler method; harmonic balance takes its stability from the Floquet multipliers of shooting |
| 15 | the 0-1 test for chaos | in `exudyn.signalProcessing`: it needs only a signal |
| 16 | the symbolic system in `analysis.nonlinear` | only where it goes beyond finite differences: the first Lyapunov coefficient at Hopf points; the first derivatives come from the solver (exact static Jacobian; the monodromy matrix by central differences to about 1e-9) |

## 7. Not built

**The second version of the linear state space.** `ComputeLinearStateSpace` linearizes ODE2 coordinates with
position-level constraints, dense. A second version adds ODE1 coordinates (hydraulics, controllers); prescribed
motions as inputs (base excitation), whose column follows from the constraint; and the linearization about a steady
motion by `ComputeLinearizedMotion`, with velocity-level constraints and gyroscopic terms. With the latter comes
`method='linear'` of `ComputeUnbalanceResponse`: the state space at each speed, evaluated at $\omega = \Omega$, with
the unbalance as a `LoadForceVector` with `bodyFixed=True` and the magnitude $m e \Omega^2$ (the unbalance response is
by harmonic balance only). Sparse frequency responses of large models are served by a modal option, not by a sparse
path. Its test: the slider-crank linearized with two bases of the null space, the frequency responses equal.

**Ride comfort.** The parameters of the frequency weightings are checked against the table of the standard as
reproduced in the literature (f5, f6 of Wk 2.37 and 3.35 Hz, of Wj 3.75 and 5.32 Hz; the tables round them to 3.3 and
5.3 Hz), and `iso2631ComfortTest.py` compares the factors of Wk and Wd with those tabulated at third-octave
frequencies. Open: the quarter-car under a road PSD (`ISO2631Weighting` applied to `ComputePSDResponse`, against
`ComputeISO2631Comfort` of a simulated random road); Wb of BS 6841 and Wm of ISO 2631-2 (buildings) are not included.

**Nonlinear dynamics.** Not built, each for when a case asks for it:
- the stability of harmonic balance by Hill's method (the eigenvalues of the harmonic Jacobian, without a simulation;
  the physical ones must be sorted out of $n(2H+1)$), for large models; a block-sparse harmonic Jacobian;
- harmonic balance of rotating coordinates, expanded as $\Omega t$ plus harmonics; of ODE1 coordinates; shooting
  and the Floquet multipliers with constraints;
- with the second derivatives of the symbolic system: the switch to the branch that starts at a branch point or a
  period doubling; the continuation of folds and Hopf points in two parameters (the stability boundary); normal forms
  and the backbone curves of nonlinear modes; polynomial nonlinearities balanced analytically;
- the periodic solution written as a solution file for the sensors and the solution viewer (the results give
  `TimeHistory`).

**Not proposed.**
- A second way to treat constraints in the linear state space, such as removing only fixed coordinates in the style
  of `constrainedCoordinates`: the null space covers it.
- Estimating transfer functions from simulated time signals: that is signal processing.
- A symbolic linearization: the differences of the residuals serve every item.
- `RoadPSD_ISO8608(roadClass, velocity, frequencies, waviness=2.)`, the temporal PSD of the road height
  $G(f) = G_d(n_0)\,(n/n_0)^{-w} / v$ with $n = f/v$, $n_0 = 0.1$ cycles/m: with the road models of the vehicle
  features, if they come; `ComputePSDResponse` takes any PSD.
- An interface to external continuation packages (AUTO, MatCont, COCO): they need the vector field as a function of
  their own, which a multibody system with constraints and switching items is not.
- Quasi-periodic solutions by harmonic balance with several base frequencies: a torus of unknowns; the bifurcation
  diagram shows such motions.
- The full Lyapunov spectrum: it needs the variational equations or $n$ neighbours, and the largest exponent answers
  whether a motion is chaotic.
