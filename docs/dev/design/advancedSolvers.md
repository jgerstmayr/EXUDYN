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

## 2. Candidates, not planned

- A BDF method (variable order, as for stiff DAEs) - not needed while generalized-alpha serves.
- Energy-momentum conserving schemes for long-time simulations of free rigid bodies - niche.
- Sensitivities of static solutions (the derivative of the static equilibrium by p) - simple with the Jacobians by p,
  and a first use of the derivatives of the constraints by p that the adjoint needs.
