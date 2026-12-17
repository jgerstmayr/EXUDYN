# Advanced solvers: what is open (revision1.15 group RG13)

A design note of the open revision1.15 step RG13.11, the adjoint sensitivities, and of the candidates not planned. The solvers built
in revision2026c group RG20 - TrapezoidalGGL, the implicit Runge-Kutta solvers in Python and C++, the output within the step, the explicit
solvers with constraints, the common step size controller - are described in the manual (*Solvers and system
equations*) and in [internals/solvers.md](../internals/solvers.md), sections 4, 5, 7 and 8.

The maintainer's request (2026-11-04): an adjoint solver for optimization, designed for the symbolic system; first the
choice of the basic solver (generalized-alpha or TrapezoidalGGL, not adaptive); it takes a subset of the parameters of
the symbolic system and gives the gradient, an optimizer on top performs the optimization with a symbolic objective
function. Lowest priority: the step exists, but it is not proposed to be done (revision1.15 step RG13.11.1, no issue); the ultimate test
of the symbolic sensitivities by symbolic parameters.

## 1. Adjoint sensitivities (revision1.15 step RG13.11; the analysis revision2026c step RG20.3.1 done)

Notation: n coordinates q, velocities v = q_t, accelerations a = q_tt, m constraints c(q, t) = 0 with C_q = dc/dq,
multipliers z; M a = f(q, v, t) - C_q^T z.

- **Basic solver**: the discrete adjoint of a one-step method is simplest for the trapezoidal rule (GGL, constant
  step): the step map depends only on (q_n, v_n) and (q_{n+1}, v_{n+1}), the adjoint system is the transposed Newton
  matrix of the step, which the symbolic system has exactly. Generalized-alpha carries the acceleration-like variable
  a as a state, so its adjoint has more states and its initialization (consistent accelerations) enters; recommended:
  TrapezoidalGGL with constant step.
- **What it needs**: the forward solution stored (or checkpointed); per step the derivatives dr/dq, dr/dv (the Newton
  matrix) and dr/dp - `ODE2RHSParameterJacobian`, `MassMatrixParameterJacobian` (#3159) - and of the constraints by p,
  which do not exist yet (the algebraic equations have no derivative by p); the objective
  J = Phi(q_N) + sum_n h L(q_n, v_n, p) as a symbolic function, its derivatives by `esym.Jacobian`.
- **Examples of optimizations**: minimum deformation or maximum stiffness of a mechanism (spring and inertia
  parameters, p of the user items); the tracking of a given trajectory, sum of squares (smooth) - min(max(deviation))
  needs a reformulation (epigraph or p-norms) for gradient methods; the identification of parameters from measured
  sensor data; optimal control with the control as parameters of a spline in time (the coefficients as p); minimum
  time to a goal by scaling the time (t = p_T s) with the end condition as constraint; minimum energy of a motion.
- **Optimizer on top**: scipy.optimize (L-BFGS-B, SLSQP) with the adjoint gradient - an optional dependency, as the
  project rules allow.

### 1.1 Findings of the prototype in scripts

- **The step as one residual**: per step the unknowns w = (q, v, a, z, mu) and R_q = q1 - q0 - h/2 (v0 + v1) +
  C_q(q1)^T mu, R_v = v1 - v0 - h/2 (a0 + a1), R_a = M a1 - f + C_q^T z1 - B u(t1), R_c = c(q1), R_g = C_q v1. The
  adjoint runs backward with A_n^T lambda_n = -dJ/dw_n - B_{n+1}^T lambda_{n+1}, A_n = dR_n/dw_n. B_{n+1} =
  dR_{n+1}/dw_n is constant and touches only q, v and a. Then dJ/dp = dJ/dp|explicit + sum lambda_n^T dR_n/dp +
  lambda_1^T B_1 dw_0/dp. The consistent initial accelerations enter through da_0/dp, by implicit differentiation of
  [M C_q^T; C_q 0] [a_0; z_0] = [f; -(C_q v)_q v].
- **Exactness**: the adjoint needs the exact matrix of the converged step. The Newton matrix of `SolveTrapezoidalGGL`
  is not exact: (C_q v)_q is a central difference, C_q^T mu is taken at the previous iterate, and the initial
  accelerations use a second difference of c. The exact Hessians come from `SystemJacobian` with unit multipliers:
  d(C_q^T e_i)/dq, m + 1 calls.
- **Results** (model A: a mass point on a distance constraint of symbolic length L, a second mass on a spring-damper
  k, d; parameters m, k, d, L; 100 steps):
  - The forward run equals `SolveTrapezoidalGGL` with constant steps to 6e-12 in q.
  - The adjoint gradient equals the forward sensitivities to 1e-13 and central differences to their truncation error
    (1.6e-6 at a relative step of 1e-4, 1.6e-8 at 1e-5).
  - The backward sweep costs about 2 ms against 0.14 s for the forward run. The derivatives dR/dp cost more than the
    sweep while the constraint derivatives are differences.
  - The identification of m, k, d, L from measured positions with L-BFGS-B takes 41 evaluations (8e-8 error), against
    230 with gradients by differences.
  - A rest-to-rest cart with a 12-coefficient spline force reaches the known minimum energy to the penalty, and a
    crane (cart plus pendulum, 3 constraints) moves without residual swing.
- **Missing in the library, worked around in the prototype**:
  - the derivatives of the constraint terms by p, c_p, (C_q^T z)_p and (C_q v)_p: central differences with
    `SetParameterValues`, once per parameter. Without them dJ/dL is 0;
  - exact (C_q v)_q: through the unit multipliers, as above;
  - inputs u(t, p) as part of the system: B u added to the residual by the script;
  - an initial state that depends on p: q_0 and v_0 kept fixed;
  - the parameters in `SystemVariables`: the objectives are written in q and v;
  - the storage of mu and of the step matrices: a forward solver of its own, on the same scheme.

### 1.2 API proposal

A module `exudyn.symbolics.adjoint` (scipy optional, as advancedSolvers):

```python
variables = SystemVariables(system)            #with p and u in its VariableSet
objective = Objective(variables, terminal=100*esym.NormL2(variables.MarkerPosition(mTip) - target)**2,
                      running=variables.u[0]**2, data=None)   #J = Phi(q_N, v_N, p) + sum w_n L(q_n, v_n, t_n, p, u_n, r_n)
inputs = SplineInput(B, numberOfInputs=1, coefficients=12, degree=3)          #u(t) = Theta basis(t), forces B u
adjoint = AdjointTrapezoidalGGL(system, simulationSettings, parameters=['k', 'd'], inputs=inputs, objective=objective,
                                storage='all')                 #'all' | 'states' | number of checkpoints
(J, dJdp) = adjoint.Gradient(P)                                #P = [the parameters, the input coefficients]
result = Optimize(adjoint, P0, method='L-BFGS-B', bounds=bounds, constraints=endConditions)   #scipy.optimize
```

- **One code path**: the constant-step `SolveTrapezoidalGGL` gets the exact step matrix and a flag to store w_n and
  its factorization. With q and v condensed, the adjoint system is the transpose of the (n + 2m) Newton matrix.
- **Several functions** (objective and the end conditions of SLSQP) share the forward run, with one backward sweep
  each.
- **Storage**: 'all' stores the factorizations; 'states' rebuilds A_n in the backward sweep, about one Newton
  iteration per step; checkpoints recompute segments for long horizons.
- **Required of the symbolic system**:
  1. the derivative of the joint functions by p (`AlgebraicEquationsParameterJacobian`; (C_q^T z)_p and (C_q v)_p
     as products);
  2. exact (C_q v)_q, also for TrapezoidalGGL and `_InitialAccelerations`;
  3. inputs as parameters of a load or user force recording;
  4. the initial state as a function of p, or a documented restriction.
- **Not at first**: automatic step size, data coordinates and PostNewton (contact), ODE1 coordinates and Lie group
  nodes.

### 1.3 Suggested test cases

Each case checks the gradient at a random design against central differences (relative step 1e-5, agreement 1e-6 or
better, and about 100 times better at 1e-4 than at 1e-3, the truncation error of the differences) and against forward
sensitivities (1e-11), then the optimum.

| case | model, design p | objective | expected result, check |
|---|---|---|---|
| gradient of all kinds of parameters | mass point on a distance constraint (length L), second mass on a spring-damper; m, k, d, L | end deviation and velocity of mass 2, running deviation, a term in k and d | adjoint = forward sensitivities to 1e-12; L only through the constraint derivatives (0 without them) |
| rest to rest, known optimum | cart on two coordinate constraints, force a cubic spline of 12 coefficients | int u^2 dt; end x = D, v = 0 (SLSQP, or penalty) | u = m D (6/T^2 - 12 t/T^3), energy 12 m^2 D^2/T^3 to 1e-6 with end constraints; the spline holds the linear u exactly |
| minimum-energy point-to-point motion | planar 2-link arm, rigid bodies on revolute joints, two joint torques as splines of 10 coefficients, no gravity | int (tau_1^2 + tau_2^2) dt; from rest at the start pose to rest at the end pose in T | end pose to 1e-8 (SLSQP); the same optimum from two starts to 1e-6; the energy changes by O(h^2) when N doubles |
| parameter identification from sensor data | slider-crank of rigid bodies (crank and rod density, a spring-damper at the slider: k, d) | sum h \|sensor - measured\|^2, the slider position from true parameters, plus noise in a second run | without noise the true parameters to 1e-6 from a start 30 % off, in fewer evaluations than with gradients by differences; with noise within 3 sigma of the linearized covariance |
| stiffness and damping design (minimum vibration) | main mass on k1 under F sin(omega t), omega = sqrt(k1/m1), an absorber mass m2 on k2, d2; masses on coordinate constraints; design k2, d2 | int x_1^2 dt over the last periods | k2 -> m2 omega^2 within 1 %, d2 -> lower bound (the undamped absorber cancels x_1 at its frequency); J falls by orders against the start |
| minimum time by time scaling | cart, force a spline with bounded coefficients \|theta\| <= u_max (so \|u\| <= u_max); t = p_T s, s in [0, 1], the forces scaled by p_T^2 | J = p_T; end x = D, v = 0 as constraints (SLSQP) | T >= T* = 2 sqrt(m D/u_max) (bang-bang) and within a few % for 20 coefficients, approaching T* with more; dJ/dp_T against differences |

## 2. Candidates, not planned

- A BDF method (variable order, as for stiff DAEs) - not needed while generalized-alpha serves.
- Energy-momentum conserving schemes for long-time simulations of free rigid bodies - niche.
- Sensitivities of static solutions (the derivative of the static equilibrium by p) - simple with the Jacobians by p,
  and a first use of the derivatives of the constraints by p that the adjoint needs.
