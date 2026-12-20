# Modified Newton in the local frame (revision1.15 group RG29, #2110): what remains open

The modified Newton with the Jacobian kept in a frame that turns with the nodes (`newton.modifiedNewtonLocalFrame`) is
built: how it works inside is docs/dev/internals/solvers.md, section 10; what it does for the user, the items it acts
on and the measured gains are in the user manual, solver.md (the Newton iteration, item 6, and the implicit
Runge-Kutta solvers). The measurements of the evaluation and of the steps RG29.1-RG29.9 are in the log of
revision1.15 (anchors rg29-1 to rg29-9 and rg29-design-note).

This note keeps only what is open.

## 1. The default

`modifiedNewtonLocalFrame` is False. In the dynamic cases measured (rigid chains and robots, ANCF cables, beams and
plates, geometrically exact beams, ObjectSolidFEM, spring-dampers) it was neutral or better, apart from parts of the
Jacobian fixed in space that are comparable to the mass term at large steps (slightly more Jacobians). Two questions
before a default True:

- **The rule of the switch.** True switches modified Newton on by itself, whatever `useModifiedNewton` says (decided
  2026-12-17). As a default it would override every `useModifiedNewton = False`. The rule would become "the local
  frame acts where modified Newton is used"; `timeIntegration.newton.useModifiedNewton` is True by default,
  `staticSolver.newton.useModifiedNewton` False.
- **The cost of the change.** The iterations change, so the results move within the Newton tolerance (about 1e-10):
  the reference values of many test models; the implicit Runge-Kutta solvers would keep their stage Jacobian over the
  steps, a larger change of their behaviour.

Recommended: the rule changed first; a default True for generalized-alpha only, decided after the release 1.15. The
static solver keeps False (slender beams bent over load steps gain nothing in either frame).

## 2. Not covered

- **ObjectSolidTetrahedron and ObjectSolidElement** (one element per object) give no frames; they could use
  `CObject::GetLocalNewtonFrameNodes` with the rule that the first object wins.
- **Contact** stays out (maintainer 2026-12-20): difficult for the Newton iteration anyway.
- **The implicit Runge-Kutta solvers with joints on ObjectSolidFEM**: Radau5 keeps 164 Jacobians for the Hex8 rotor
  held by a joint, generalized-alpha 1.
- **Not measured**: index-2 constraints (TrapezoidalIndex2), ODE1 coordinates and data coordinates together with the
  local frame.
