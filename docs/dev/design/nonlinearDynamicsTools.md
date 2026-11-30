# Bifurcations, continuation and chaos

A design note, proposed 2026-11-29: what Exudyn could offer for the analysis of nonlinear dynamics - bifurcation
diagrams, the continuation of equilibria and periodic solutions with their stability, and a numerical measure of
chaos. It is removed if the maintainer decides not to do it. The linearization about a steady motion is
`mbs.ComputeLinearizedMotion` (#3811); this note builds on it but does not need it.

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

There is no continuation (arc length), no periodic solution as an unknown, no Floquet multipliers and no measure of
chaos.

## 2. What the user has and wants

The models are mechanical: friction oscillators (LuGre, stick-slip on a belt), rotors, vehicles, pendulums with
impacts, buckling structures. The questions are of three kinds:

1. **How does the long-time behaviour change with a parameter?** A bifurcation diagram: for each value of the
   parameter $\lambda$ (belt speed, friction coefficient, excitation frequency) the values of a sensor in a Poincare
   section or at its maxima after the transient. This is what the "maps" of friction oscillators are.
2. **Where are the equilibria and periodic solutions, and when do they lose stability?** Continuation: the branch
   followed through limit points, the stability along it, the points where it changes.
3. **Is the motion chaotic?** A number that says so: the largest Lyapunov exponent, or a test on one signal.

## 3. Proposal, in the order of use and effort

### A. Bifurcation diagram by simulation (brute force)

For $\lambda$ on a grid: simulate, skip the transient $t < t_\mathrm{trans}$, collect the sensor values at the
Poincare section (a time period $T$ of the excitation, or the crossings of a sensor through a value in one
direction) or at the local maxima. Optionally continue each simulation from the end state of the previous $\lambda$
(the branch is followed as the parameter rises and falls, so hysteresis shows). Built on `ParameterVariation`
(parallel when the states are not carried over) and on sensors; works with every item, also with nonsmooth friction
and impacts, which is the usual case and where continuation methods have the most trouble.

Function: `exudyn.nonlinearDynamics.BifurcationDiagram(mbs, SetParameter, values, sensor, tTransient, tRecord,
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

Python first, in `exudyn.nonlinearDynamics`, on the existing static solver; an arc-length option of `SolveStatic` in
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

## 4. What is not proposed

- An interface to external continuation packages (AUTO, MatCont, COCO): they need the vector field as a function of
  their own, which a multibody system with constraints and switching items is not; a dependency and its maintenance
  for few users.
- The full Lyapunov spectrum: needs the variational equations or $n$ neighbours, and the largest exponent answers the
  question "chaotic or not".

## 5. Proposed steps

A new step RG13.16 *Nonlinear dynamics: bifurcation diagrams, the largest Lyapunov exponent, continuation*, with
sub-steps in the order of section 3: A and B first (small, Python, every model), then C, then D. Each with its test
model and an example; the module `exudyn.nonlinearDynamics` is optional (numpy only; scipy where it is there).

## 6. Open decisions of the maintainer

1. Whether to do it, and which of A to D.
2. The name and place of the module (`exudyn.nonlinearDynamics`, or in `exudyn.processing` and
   `exudyn.signalProcessing`).
3. For B, whether the neighbour is a second `mbs` in the same SystemContainer (simple, twice the memory) or one system
   switched between two stored states (half the memory, the states set every interval).
