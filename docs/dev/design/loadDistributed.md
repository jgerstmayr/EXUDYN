# Distributed loads of the position

A design note of revision2026c step RG22.4 (#3600): a load `LoadDistributed` whose field depends on the reference or
the current position, the velocity and the density - a centrifugal field, a magnetic field, any field in space -,
evaluated by the body at points it chooses. The concept was written for RG22.1.23 and decided by the maintainer on
2026-11-19 (Section 7); this note is what the implementation follows.

## 1. Why a new load

A load acts on a marker as one vector, which the system multiplies with the Jacobian of the marker.
`LoadMassProportional` on `MarkerBodyMass` uses the constant mass-weighted Jacobian $\int_{V_0}\rho\,\mathbf{N}\,dV$,
which is exact for a constant acceleration field (gravity) and for nothing else. A field of the position has no single
vector: its generalized force is an integral over the body,

$$
  \mathbf{Q} = \int_{V_0} \mathbf{N}^{\mathrm{T}}\,\mathbf{b}(t, \mathbf{x}, \mathbf{X}, \dot{\mathbf{x}}, \rho)\,dV_0 ,
  \qquad
  \frac{\partial\mathbf{Q}}{\partial\mathbf{q}} = \int_{V_0} \mathbf{N}^{\mathrm{T}}\,\frac{\partial\mathbf{b}}{\partial\mathbf{x}}\,\mathbf{N}\,dV_0 ,
  \qquad
  \frac{\partial\mathbf{Q}}{\partial\dot{\mathbf{q}}} = \int_{V_0} \mathbf{N}^{\mathrm{T}}\,\frac{\partial\mathbf{b}}{\partial\dot{\mathbf{x}}}\,\mathbf{N}\,dV_0 ,
$$

with $\mathbf{b}$ the force per reference volume, $\mathbf{x}$ and $\mathbf{X}$ the current and the reference position
of a point, $\dot{\mathbf{x}}$ its velocity, $\rho$ the density. Only the body knows its points, its shape functions and
its density, so the body evaluates the field.

## 2. The item

`LoadDistributed` with

| parameter | meaning |
|---|---|
| `markerNumber` | a `MarkerBodyMass` (the whole body) or a `MarkerNodePosition` (one node, Section 4) |
| `distributedLoadType` | `DistributedLoadType.Acceleration`, `.Centrifugal` or `.UserFunction` |
| `parameters` | a vector: the acceleration $\mathbf{a}$; $[\mathbf{x}_A, \mathbf{e}, \omega]$ of the centrifugal field; free for the user function |
| `loadUserFunction` | `(mbs, t, itemNumber, position, referencePosition, velocity, density, parameters)` returning a 3-vector |
| `loadJacobianUserFunction` | optional: the derivatives of $\mathbf{b}$ by the position and the velocity, two 3 x 3 matrices |
| `densityWeighted` | True: the user function returns an acceleration, the body multiplies by $\rho$ |
| `nodeMass` | the mass of the point of a `MarkerNodePosition` (Section 4) |

The fields:

- `Acceleration`: $\mathbf{b} = \rho\,\mathbf{a}$ - the case of `LoadMassProportional`, for completeness;
- `Centrifugal`: $\mathbf{b} = \rho\,\omega^2\,\mathbf{P}(\mathbf{x} - \mathbf{x}_A)$, $\mathbf{P} = \mathbf{I} -
  \mathbf{e}\mathbf{e}^{\mathrm{T}}$ with the unit axis $\mathbf{e}$ through $\mathbf{x}_A$, the analytic derivative
  $\rho\,\omega^2\mathbf{P}$ (the spin softening);
- `UserFunction`: $\mathbf{b}$ of the function, a force per reference volume, or with `densityWeighted` an acceleration.

The static solver scales the load with its load factor, as every load. The Euler and Coriolis forces of a rotating
frame are not part of `Centrifugal`; they are decided later (maintainer 2026-11-19).

## 3. The interface between load and body

- A new access function type `DistributedLoad`: the marker requests it, the body provides it; a body without it is
  refused at `Assemble` by the rule of the requested and provided access types (`CSystem.cpp`).
- The body function `ComputeDistributedLoad(field, Q, jacobianX, jacobianV)`: the body loops over its points, asks the
  field for $\mathbf{b}$ (and its derivatives if a Jacobian is wanted) and integrates; the field is a small C++ object
  of the load, which evaluates the built-in formula, the symbolic or the Python function at one point.
- `CSystem::ComputeODE2SingleLoad` adds $\mathbf{Q}$ at the coordinates of the body, instead of a vector times a
  Jacobian; `JacobianODE2Loads` takes the triplets of the body for this load instead of differentiating it - the
  numerical path differentiates every load by the coordinates of its marker, one evaluation of the whole body per
  coordinate, which a mesh cannot afford.
- The Jacobian of a field: built in, analytic; symbolic, from `EvaluateJacobian` of the recording (exact, one pass);
  Python, `loadJacobianUserFunction` or central differences per point (6 calls).

## 4. Points and bodies

- **The solids first** (maintainer 2026-11-19): `ObjectSolidFEM` and `ObjectSolidTetrahedron` at the points of the
  mass rule (4 for TET4, 14 for TET10), so that the fields linear in $\mathbf{x}$ - acceleration, centrifugal - are
  integrated exactly.
- **`MarkerNodePosition`** (maintainer 2026-11-19): the field acts at the node only, a point of weight 1 and of density
  `nodeMass`: $\mathbf{Q} = \mathbf{b}(t, \mathbf{x}, \mathbf{X}, \dot{\mathbf{x}}, m)$ at the node, so that
  `Centrifugal` gives $m\,\omega^2\mathbf{P}(\mathbf{x} - \mathbf{x}_A)$ and a user function a force. This covers every
  node of a position - mass points, rigid bodies at their reference point, beam nodes - at discrete points, which the
  description says.
- Later: the rigid body with points and weights given by the user (the body has no extension); the beams at their
  axial integration points with $\rho A$; the meshes of nodes (`ObjectGenericODE2`, `ObjectFFRF`,
  `ObjectFFRFreducedOrder`) with lumped masses, the reduced model projected by the modes.

## 5. Parameters of a user function

- the item's `parameters`, passed at each call: part of the model, stored with it, changed in time by
  `mbs.SetLoadParameter(load, 'parameters', ...)` in a `preStepUserFunction`; several loads share one function;
- the named symbolic variables of the model (`esym.Real('omega', 10., scope=mbs)`, #3208), which a symbolic user
  function reads at its evaluation, for a value several items share, such as the angular velocity of a rotor that
  also drives a joint.

A constant written into the Python function is recorded as a number into a symbolic function and cannot be changed
afterwards. Fields that are not built in (a dipole, a coil) can be offered by `exudyn.physics` as functions returning
a recorded user function for given names of parameters.

## 6. Magnetic and other fields

A force on a magnetized body is $\mathbf{b} = (\mathbf{M}\cdot\nabla)\mathbf{B}$, on a conductor moving in a field
$\mathbf{b} = \sigma(\dot{\mathbf{x}}\times\mathbf{B})\times\mathbf{B}$ (eddy-current braking): force densities of the
position and the velocity, which the interface carries; the constants come with `parameters`. A field the bodies
change (a coupled electromagnetic field) is not a load but a field formulation of its own.

## 7. Decisions (maintainer 2026-11-19)

1. One item `LoadDistributed` with a `DistributedLoadType` (Acceleration, Centrifugal, UserFunction).
2. The force per reference volume as the result of the user function, `densityWeighted` for an acceleration.
3. The velocity as an argument from the start.
4. The rigid body: points given by the user, as the body has no extension; not in the first implementation.
5. The Euler and Coriolis forces of a rotating frame: decided later, not in the plan.
6. The solids first; `MarkerNodePosition` as well, the field at the node only.
7. The item's `parameters` and the named symbolic variables pass the parameters.

Open, with a recommendation: the density of a node, `nodeMass` of the load (recommended: the node has no mass of its
own, and one load per node keeps the meaning plain) or the mass of the object the node belongs to.

## 8. Sub-steps

1. The item, `DistributedLoadType`, the field object, the access type, the system branches of the residual and the
   Jacobian.
2. `ObjectSolidTetrahedron` and `ObjectSolidFEM`: the integration at the mass points, the analytic Jacobian.
3. `MarkerNodePosition`.
4. The symbolic user function and its Jacobian; the Python function with differences.
5. Tests: the centrifugal field on a rotating disc against the analytic radial stress, the Acceleration type against
   `LoadMassProportional`, the Jacobian against differences, the static ramp; the description and an example (a
   rotor under spin, with the stress stiffening of #3597 and the spin softening).
