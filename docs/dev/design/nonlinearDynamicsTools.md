# Bifurcations, continuation and chaos

A design note, proposed 2026-11-29: what Exudyn could offer for the analysis of nonlinear dynamics - bifurcation
diagrams, the continuation of equilibria and periodic solutions with their stability - by shooting and by harmonic
balance -, and a numerical measure of chaos. Decided by the maintainer 2026-12-05 (section 6), step RG13.17 of the
plan 1.15. The linearization about a steady motion is `mbs.ComputeLinearizedMotion` (#3811); this note builds on it
but does not need it. The package `exudyn.analysis`, of which this is the module `nonlinear`, is described in
[internals/analysisPackage.md](../internals/analysisPackage.md).

## 1. What exists

- `mbs.ComputeLinearizedSystem`, `mbs.ComputeODE2Eigenvalues`: $M$, $K$, $D$ at the initial state or at a static
  equilibrium, the eigenvalues with constraints eliminated by the null space (python/exudyn/solver.py).
- `mbs.ComputeLinearizedMotion`: the eigenvalues about a steady motion, also with constraints on velocity level,
  without the cyclic coordinates and the neighbouring steady motions (python/exudyn/solver.py).
- `SolveStatic` with load steps: equilibria as the load grows, which stops at a limit point (snap-through).
- `exudyn.processing.ParameterVariation`, also with multiprocessing: a function of a parameter set, evaluated over a
  grid.
- `exudyn.signalProcessing.ComputeFFT`, sensors with `storeInternal`, `mbs.systemData.SetSystemState` and
  `GetSystemState` to run a simulation from a stored state.

There is no continuation (arc length), no periodic solution as an unknown (neither in time nor in the frequency
domain), no frequency response of a nonlinear system other than by simulating every frequency into its steady state,
no Floquet multipliers and no measure of chaos.

## 2. What the user has and wants

The models are mechanical: friction oscillators (LuGre, stick-slip on a belt), rotors, vehicles, pendulums with
impacts, buckling structures. The questions are of three kinds:

1. **How does the long-time behaviour change with a parameter?** A bifurcation diagram: for each value of the
   parameter $\lambda$ (belt speed, friction coefficient, excitation frequency) the values of a sensor in a Poincare
   section or at its maxima after the transient. This is what the "maps" of friction oscillators are.
2. **Where are the equilibria and periodic solutions, and when do they lose stability?** Continuation: the branch
   followed through limit points, the stability along it, the points where it changes.
3. **Is the motion chaotic?** A number that says so: the largest Lyapunov exponent, or a test on one signal.
4. **What is the steady-state response to a periodic excitation, over the excitation frequency?** The nonlinear
   frequency response curve with its folds and jumps - rotors with nonlinear bearings, friction dampers, gears,
   joints with clearance, Duffing-type structures -, and the backbone curve of the free vibration. A time simulation
   per frequency pays for the transient at every point and misses the unstable branch between the folds.

## 3. Proposal, in the order of use and effort

### A. Bifurcation diagram by simulation (brute force)

For $\lambda$ on a grid: simulate, skip the transient $t < t_\mathrm{trans}$, collect the sensor values at the
Poincare section (a time period $T$ of the excitation, or the crossings of a sensor through a value in one
direction) or at the local maxima. Optionally continue each simulation from the end state of the previous $\lambda$
(the branch is followed as the parameter rises and falls, so hysteresis shows). Built on `ParameterVariation`
(parallel when the states are not carried over) and on sensors; works with every item, also with nonsmooth friction
and impacts, which is the usual case and where continuation methods have the most trouble.

Function: `exudyn.analysis.nonlinear.BifurcationDiagram(mbs, SetParameter, values, sensor, tTransient, tRecord,
section=...)`, returning the points $(\lambda, y)$ and a plot. Checked with the Duffing oscillator
$\ddot{x} + d\dot{x} + x + x^3 = F \cos \omega t$ (period doubling into chaos, known from the literature) and a
LuGre belt oscillator.

### B. Largest Lyapunov exponent and the 0-1 test

- **Lyapunov exponent by two trajectories** (Benettin): the reference and a neighbour at distance $\delta_0$ in the
  state space $x = (q, \dot{q})$, simulated in intervals $\Delta t$; after each interval the distance $\delta_i$ is
  measured, the neighbour set back to distance $\delta_0$ along the separation, and
  $\lambda_1 = \frac{1}{N \Delta t} \sum_i \ln(\delta_i / \delta_0)$. $\lambda_1 > 0$: chaotic, $= 0$: periodic or
  quasi-periodic, $< 0$: a stable equilibrium. Needs only two systems (or one system with stored states) and
  `SetSystemState`; the distance is scaled per coordinate (positions and velocities have different units), and
  constrained systems measure it in the coordinates, which the constraints keep consistent for small $\delta_0$.
- **0-1 test for chaos** (Gottwald and Melbourne 2004) on one sensor signal $\phi(t_j)$: the translation variables
  $p_c(n) = \sum_{j \le n} \phi_j \cos(jc)$, $q_c(n) = \sum_{j \le n} \phi_j \sin(jc)$, their mean square
  displacement $M_c(n)$, and $K_c$ the correlation of $M_c(n)$ with $n$; the median over random $c$ is near 1 for
  chaos and near 0 for regular motion. Needs only a stored signal and numpy, so it goes into
  `exudyn.signalProcessing` beside `ComputeFFT`.

Checked with the Lorenz system (ODE1, $\lambda_1 \approx 0.906$), the double pendulum (chaotic at large energy,
regular at small) and the Duffing oscillator of A.

### C. Continuation of equilibria (pseudo arc length)

The static residual $R(q, \lambda) = 0$, with $\lambda$ the load factor or a parameter set by a user function. The
predictor is the tangent of the branch, the corrector Newton on $R = 0$ and the arc-length condition; $R_q$ is the
static Jacobian, which the static solver has, $R_\lambda$ is taken by finite differences. Along the branch: the sign of
$\det R_q$ and the eigenvalues of `ComputeODE2Eigenvalues` (stability), limit points where an eigenvalue of $R_q$
passes zero, branch points where in addition $R_\lambda$ is in the range of $R_q$. Checked with the snap-through of
a shallow arch of ANCF cable elements and the Euler buckling load $\pi^2 E I / (4 L^2)$ of a cantilever.

Python first, in `exudyn.analysis.nonlinear`, on the existing static solver; an arc-length option of `SolveStatic` in
C++ only if it is needed for large models.

### D. Periodic solutions: shooting, Floquet multipliers, continuation

The unknowns are the initial state $x_0$ and, for an autonomous system, the period $T$, with
$\Phi_T(x_0) - x_0 = 0$, $\Phi_T$ the simulation over one period and a phase condition for autonomous systems. The
Jacobian $\partial \Phi_T / \partial x_0$ (the monodromy matrix) by finite differences costs one simulation per state;
its eigenvalues are the Floquet multipliers: stable if all lie inside the unit circle; a fold at $+1$, a period doubling at
$-1$, a Neimark-Sacker bifurcation at a complex pair on the circle. With the predictor of C the periodic solution is
followed over $\lambda$. Feasible for small systems (up to some tens of states); nonsmooth systems need care at the
switching points. Checked with the van der Pol oscillator and the forced Duffing oscillator (the frequency response
with its fold points).

### E. Periodic solutions by harmonic balance

The standard method for the frequency response of nonlinear mechanical systems: the periodic solution is sought
directly as a truncated Fourier series, so there is no transient and no time integration. For the excitation frequency
$\omega$ and $H$ harmonics

$$q(t) = a_0 + \sum_{k=1}^{H} \left( a_k \cos k\omega t + b_k \sin k\omega t \right),$$

with $n(2H+1)$ unknowns $\hat{q} = (a_0, a_1, b_1, \dots)$ for $n$ coordinates. The residual of the equations of
motion $r(q, \dot{q}, \ddot{q}, t) = M(q)\ddot{q} - f(q, \dot{q}, t)$ is projected onto the same harmonics (Galerkin),
$R(\hat{q}, \omega) = 0$.

**Alternating frequency-time (AFT) - how it fits Exudyn.** The nonlinear forces are not expanded analytically:
$\hat{q}$ gives $q, \dot{q}, \ddot{q}$ at $N \ge 2H+1$ equidistant times of one period (typically $N = 4H$ against
aliasing), the system residual is evaluated at each sample, and a discrete Fourier transform takes it back to the
harmonics. The system is a black box at given $(q, \dot{q}, \ddot{q}, t)$, which is what Exudyn has: the coordinates
are set in `mbs.systemData`, and the right-hand side and the mass matrix come from the solver functions that
`ComputeLinearizedSystem` uses (`ComputeODE2RHS`, `ComputeMassMatrix`). So every item works, including user
functions, connectors with nonlinear characteristics, FFRF and reduced-order bodies; the excitation is a load with a
user function of $t$, and $\omega$ is set by the same `SetParameter(mbs, value)` as the parameter of A.

**Jacobian.** Analytic from the time-domain tangents, no finite differences: with $\Gamma$ the matrix of the
inverse DFT,
$\partial R / \partial \hat{q} = \sum_j \Gamma_j^T \left( K_j \Gamma_j + \omega D_j \Gamma_j' + \omega^2 M_j \Gamma_j'' \right)$,
where $K_j$, $D_j$, $M_j$ are the stiffness, damping and mass matrices at the sample $j$ (`ComputeJacobianODE2RHS`
with its factors, `ComputeMassMatrix`) - the same quantities as the Newton iteration of the implicit solver.
$\partial R / \partial \omega$ follows from the derivatives of $\Gamma'$ and $\Gamma''$ and, for the excitation, by a
difference. The system has $n(2H+1)$ equations, dense for small $n$, block-sparse (scipy.sparse) for larger.

**Continuation and stability.** The predictor and arc-length corrector of C follow $\hat{q}(\omega)$ through the
folds of the frequency response; the same machinery gives the backbone curve (unforced, conservative, with $\omega$ an
unknown and a phase condition as in D). The stability of a solution: Floquet multipliers by the monodromy matrix of D,
started from $q(0)$ of the series (one period simulated per state, robust), or Hill's method from the eigenvalues of
the harmonic Jacobian (no simulation, but the physical eigenvalues must be sorted out of $n(2H+1)$ ones) - Floquet
first, Hill for larger systems.

**What needs care in a multibody system.**
- *Constraints*: the algebraic equations $g(q) = 0$ are balanced like the residual, the Lagrange multipliers are
  expanded in harmonics too (the index of the DAE does not matter, nothing is integrated); for small models
  alternatively the null-space elimination of `ComputeODE2Eigenvalues`.
- *Rotating coordinates*: the angle of a rotor at speed $\Omega$ is not periodic; it is expanded as
  $\Omega t + $ harmonics, with $\Omega$ given (forced) or an unknown.
- *Nonsmooth forces* (impacts, stick-slip, clearance): AFT handles them, but the series converges slowly (Gibbs);
  many harmonics or a regularized characteristic. Shooting (D) is the better method there.
- *The number of harmonics*: checked by the energy in the highest harmonics, or by comparing $H$ and $2H$.

**Shooting or harmonic balance.** Shooting (D) is exact in time and suits nonsmooth and strongly nonlinear systems,
but costs one simulation per state for the Jacobian. Harmonic balance suits smooth, weakly to moderately nonlinear
systems with many coordinates and the sweep over frequency - the usual case of rotors and structures - and is much
cheaper per point. Both share the continuation of C and the Floquet multipliers of D.

**Output.** The coefficients, the amplitude of every coordinate and harmonic over $\omega$, and the periodic solution
as a time history of one period. It is written as a solution file, so that the sensors, the plots and the solution
viewer show the periodic motion. Function: `exudyn.analysis.nonlinear.HarmonicBalance(mbs, SetParameter, omega,
nHarmonics, ...)` for one point, and the continuation through `Continuation(...)` of C. Checked with the forced
Duffing oscillator against shooting (D) and the time integration into the steady state, a Jeffcott rotor with a
nonlinear bearing, and a constrained model (a crank mechanism with a nonlinear spring).

### F. Models given as a symbolic system

A model written with the symbolic system has its equations as expressions, and their exact derivatives of any order
come from `esym.Jacobian` (docs/dev/internals/symbolicSystem.md). The first derivatives are no gain for the small
models of these tools: the static Jacobian is exact already, and central differences give the monodromy matrix to
1e-9. The symbolic system is used where finite differences fail - for the second and third derivatives:
- **Hopf points and the first Lyapunov coefficient** (RG13.17.7): `ContinuationOfEquilibria` with the eigenvalues of
  the linearized motion (damping included) finds where a complex pair crosses the imaginary axis; there the
  coefficient of Kuznetsov from the third derivatives along the critical eigenvector tells whether the self-excited
  oscillation starts gently (supercritical, a stable cycle growing with the square root of the distance) or jumps
  (subcritical, hysteresis) - flutter, shimmy, friction-induced vibration - with the amplitude of the cycle near the
  point;
- later, not planned yet: the switch to the branch that starts at a branch point or a period doubling (second
  derivatives along the null vector); the continuation of folds and Hopf points in two parameters, the stability
  boundary (the extended systems need second derivatives); the full Lyapunov spectrum by the variational equations;
  polynomial nonlinearities balanced analytically in E; normal forms and backbone curves of nonlinear modes.

## 4. What is not proposed

- An interface to external continuation packages (AUTO, MatCont, COCO): they need the vector field as a function of
  their own, which a multibody system with constraints and switching items is not; a dependency and its maintenance
  for few users.
- Quasi-periodic solutions by harmonic balance with several base frequencies (two incommensurate excitations, a rotor
  with its own speed and an external one): a torus of unknowns, for later if a case asks for it; the bifurcation
  diagram of A shows such motions.
- The full Lyapunov spectrum: needs the variational equations or $n$ neighbours, and the largest exponent answers the
  question "chaotic or not".

## 5. Steps

Step RG13.17 of the plan 1.15 (#3918), with sub-steps in the order of the decisions (section 6): A (RG13.17.1) and B
(RG13.17.2) first - small, Python, every model -, then C (RG13.17.3), then D (RG13.17.4) and E (RG13.17.5), which share
the continuation of C and the Floquet multipliers of D. Each with its test model.

**A realistic example** (RG13.17.6), beside the Duffing oscillator of the tests: a model of engineering size that shows
what the tools are for. Proposed: a rotor in two bearings with radial clearance (or a nonlinear bearing
characteristic), excited by its unbalance - the frequency response with its jumps by harmonic balance, checked by
shooting at a few points and by a run-up simulation; or a friction oscillator on a belt with LuGre friction - the
bifurcation diagram over the belt speed and the Lyapunov exponent along it. One of them as an example in
python/Examples, with a test model.

**The symbolic system** (RG13.17.7, section 3 F).

## 6. Decisions of the maintainer (2026-12-05)

1. Done, all of A to E, as a step of RG13.
2. The module is `exudyn.analysis.nonlinear` (RG13.18.1; optional: numpy, scipy where it is there).
3. For B, the neighbour is a second `mbs` in the same SystemContainer.
4. The simpler method first: shooting (D) before harmonic balance (E); E takes its stability from the Floquet
   multipliers of D, Hill's method later if a large model needs it.
5. The AFT evaluation of E stays in Python for now.
6. A realistic example beside the Duffing oscillator, and the use of the symbolic system, each in a sub-step of its own.
7. (2026-12-06) The symbolic system only where it goes beyond finite differences: RG13.17.7 is the Hopf points with
   the first Lyapunov coefficient, as a function if it can be general enough, at least as an example (section 3 F).
