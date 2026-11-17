# The reaction forces of the constraints and joints: meaning, sign and frame

A design note for #3553 to #3558 (revision2026c step RG4.41) and #3552 (RG4.40). It records, for each constraint and
joint object, what its output variables `Force`, `Torque`, `ForceLocal` and `TorqueLocal` give: which quantity (the
Lagrange multiplier, the force on marker $m0$ or on marker $m1$), in which frame, with which sign, and whether the
static and the dynamic solvers agree. After the evaluation the results go into the item descriptions (#3558); this
note keeps only what is internal.

## 1. The questions per object

1. **Quantity**: the multiplier $\lambda$ itself, or a force or torque derived from it; the factors (scaling of the
   constraint equation, the index 2 / velocity level form, `factorValue1`, ...).
2. **Acting on**: marker $m0$ or marker $m1$ (the force on the other is the negative, for a torque only without a lever
   arm).
3. **Frame**: global, the joint frame $J0$ of marker $m0$, the joint frame $J1$ of marker $m1$, or mixed - for a
   torque given by multipliers of constraints written in different frames (GenericJoint with free rotations).
4. **Sign**: the force a user expects, e.g. a body hanging on the joint against gravity $g$ in $-y$: the force on the
   body is $+m g$ in $y$.
5. **Solvers**: the same value after `SolveStatic`, after `SolveDynamic` (generalized-alpha, the explicit solvers with
   constraints), and with `offsetUserFunction` or `activeConnector=False`.

## 2. The output variables today

From the generated reference pages (2026-11-17):

| object | force output | torque output | described as |
|---|---|---|---|
| CoordinateConstraint | Force $\lambda_0$ | - | the scalar multiplier |
| CoordinateVectorConstraint | Force $\tlambda$ | - | the vector of multipliers |
| DistanceConstraint | Force $\lambda_0$ | - | the scalar multiplier |
| SphericalJoint | Force, global | - | the joint force |
| RevoluteJoint2D | Force $[\lambda_0,\lambda_1,0]$, global | - | the force on marker $m0$ |
| GenericJoint | ForceLocal, $J0$ | TorqueLocal, $J0$ | "depending on the configuration, may not be the torque vector" |
| RevoluteJointZ | ForceLocal, $J0$ | TorqueLocal, $J0$ | torque about $z$ is zero |
| PrismaticJointX | ForceLocal, $J0$ | TorqueLocal, $J0$ | as GenericJoint |
| HelicalJointZ | ForceLocal, $J0$ | TorqueLocal, $J0$ | the axial force and its thread torque |
| JointUser | Force $\tlambda$ | - | the multipliers |
| PrismaticJoint2D | ForceLocal, $J0$ | - | the force on marker $m0$ normal to the axis; the torque $\lambda_1$ not included |
| JointSliding2D, JointSliding, JointALEMoving2D | Force (3D) | - | not specified |
| JointRollingDisc | ForceLocal, $J1$ | - | the contact forces on the disc |

## 3. Findings

### 3.1 CoordinateConstraint, CoordinateVectorConstraint (RG4.41.1, #3553)

- #3552: at the same equilibrium (a NodePoint held by a CoordinateConstraint against a spring) `Force` is $+10$ after
  `SolveStatic` and $-10$ after `SolveDynamic`.

Open.

### 3.2 DistanceConstraint, SphericalJoint, RevoluteJoint2D (RG4.41.2, #3554)

Open.

### 3.3 GenericJoint, RevoluteJointZ, PrismaticJointX, HelicalJointZ, JointUser (RG4.41.3, #3555)

Open.

### 3.4 PrismaticJoint2D, JointSliding2D, JointSliding, JointALEMoving2D (RG4.41.4, #3556)

Open.

### 3.5 JointRollingDisc (RG4.41.5, #3557)

Open.

## 4. For the item descriptions (#3558)

A general section on the constraints (the multipliers, the reaction forces, the sign convention, the solvers) in the
kind definitions of the objects, and per object one paragraph *Reaction forces* in its detailed description.
