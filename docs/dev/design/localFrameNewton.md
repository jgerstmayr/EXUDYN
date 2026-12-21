# Modified Newton in the local frame (revision1.15 group RG29, #2110): what remains open

The modified Newton with the Jacobian kept in a frame that turns with the nodes (`newton.modifiedNewtonInLocalFrame`) is
built: how it works inside is docs/dev/internals/solvers.md, section 10; what it does for the user, the items it acts
on and the measured gains are in the user manual, solver.md (the Newton iteration, item 6, and the implicit
Runge-Kutta solvers). The measurements of the evaluation and of the steps RG29.1-RG29.9 are in the log of
revision1.15 (anchors rg29-1 to rg29-9 and rg29-design-note).

This note keeps only what is open.

## 1. The default

`modifiedNewtonInLocalFrame` is True; it acts only where modified Newton is used (`useModifiedNewton`; True by default
for `timeIntegration.newton`, False for `staticSolver.newton`), so full Newton and the static solver by default are
not affected (#4305). The nodes of rolling discs and journal bearings get no frame
(`CObjectConnector::NodesWithoutLocalNewtonFrame`, internals/solvers.md section 10). The measurement of the default on
the test suites is in the log of revision1.15, anchors rg29-11 and rg29-11b.

## 2. Not covered

- **ObjectSolidTetrahedron and ObjectSolidElement** (one element per object) give no frames; they could use
  `CObject::GetLocalNewtonFrameNodes` with the rule that the first object wins.
- **Contact** stays out (maintainer 2026-12-20): difficult for the Newton iteration anyway.
- **The implicit Runge-Kutta solvers with joints on ObjectSolidFEM**: Radau5 keeps 164 Jacobians for the Hex8 rotor
  held by a joint, generalized-alpha 1.
- **Joints that turn by large angles**: a joint takes one rotation for its equations, the average of its markers, so
  the coupling of its two bodies turns by about half the angle of the joint against the kept Jacobian; not seen to
  cost Jacobians in the suites (bricardMechanism.py: 6, as in the global frame).
- **Not measured**: index-2 constraints (TrapezoidalIndex2), ODE1 coordinates and data coordinates together with the
  local frame.
