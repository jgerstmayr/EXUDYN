# A future contact module

A design note for a contact module that replaces GeneralContact for new models: many bodies and many contacts,
primitives, convex bodies, meshes and flexible bodies, on the CPU in parallel and on the GPU. It is independent of
GeneralContact and not compatible with it; GeneralContact stays as it is, without further extensions, and its open
ideas are collected here (section 9 lists the issues). The contact laws of the single contact objects and their
extensions (rolling and drilling resistance, the bristle stiffness) are in
[internals/contactFriction.md](../internals/contactFriction.md); the new module uses the same laws.

## 1. What exists: GeneralContact

`GeneralContact` (`src/System/CContact.h`, `CContact.cpp`, Python `PyGeneralContact.h`, about 4200 lines) holds
three kinds of contact items in one list each:

- `ContactSpheresMarkerBased`: spheres (circles in 2D) on any position or rigid marker;
- `ContactTriangleRigidBodyBased`: triangles of a rigid body (`ContactRigidBodyMarkerBased`), static or moving;
- `ContactANCFCable2D`: 2D ANCF cable elements against circles.

The pairs computed are sphere-sphere, sphere-triangle and cable-circle. A uniform grid (`SearchTree`, optionally a
static and a dynamic one) over axis-aligned bounding boxes is the broad phase, rebuilt every
`resetSearchTreeInterval` updates; the bounding boxes, the search and the forces run in parallel (the task splits of
`GeneralContactSettings`). The normal force is a linear penalty with damping per item; friction is a regularized
Coulomb law (`frictionProportionalZone`, global) with a coefficient from `frictionPairings` of the material indices,
and `sphereSphereFrictionRecycle` keeps the static friction force of the last post-Newton step. The active contacts
and their friction vectors are stored between post-Newton steps; the Jacobian is numerical per contact pair or
analytic for the sphere-sphere case.

Its limits, which motivate a new module rather than more extensions:

- **Kinds hard-coded**: each new geometry pair is code in several places (bounding boxes, search, the contact list,
  forces, Jacobians, visualization). Cylinders, cones, convex bodies and 3D beams are not in it (#836); the
  distance kernels of the contact objects (revision2026c step RG9.12, revision2026c step RG9.13) are not used.
- **One contact law**: linear penalty only; Hertz, restitution, dissipative laws are missing (#834, #835, #911);
  rolling and pivoting friction missing (#833); the friction regularization global.
- **State between steps** only partly: the active set and friction vectors, but no stored state at the start of a
  step to restore after a rejected step (#909), no step size recommendation (#910, #608), no accurate switching
  (#737, #1008).
- **Data layout**: arrays of structures with pointers (`ResizableArray<ArrayIndex*>`), per-thread temporary lists;
  not suited for the GPU and allocation-heavy (revision2026c step RG5.12).
- **No serialization** (#1764): a model with GeneralContact cannot be pickled or copied.
- **Search tree**: a uniform grid with a size chosen from the bounding boxes at the start; poor for mixed sizes,
  rebuilt fully; no reuse for slow or resting objects (#1894, #1896); the split into regions for threads not done
  (#859).
- **Documentation and signs**: the sign of $\Delta \vv$ in the ANCF and triangle contacts differs from the
  documentation (#867).

## 2. Goals

1. Many contacts fast on the CPU (all threads) and on the GPU, with the same results to a tolerance.
2. Geometry kinds added in one place: a shape type with its bounding box and its support or distance function, and
   a pair table of narrow-phase kernels.
3. Contact laws chosen per material pair, the same as for the contact objects.
4. Implicit and explicit integration, with the state of a step stored and restored, and a step size recommendation.
5. Deterministic results independent of the number of threads (summation order fixed).
6. Serializable: the module can be pickled with the system, and copied.
7. Visualization of the contact points, normals and forces; output of the contact forces for sensors.

Not a goal: compatibility with GeneralContact's interface or results.

## 3. Geometry

| shape | parameters | narrow phase |
|---|---|---|
| sphere | radius | analytic against all |
| capsule, cylinder, cone | radii, length | the kernels of revision2026c step RG9.12 (`ContactPrimitivePoints.h`) |
| box, convex polytope | points, (faces) | GJK/EPA or the convex kernels of revision2026c step RG9.13 |
| triangle mesh | points, triangles, optional normals per vertex | per triangle against primitives; mesh-mesh by its triangles or by a convex decomposition |
| height field, plane | grid, normal | analytic per cell |
| signed distance field | a grid of distances | sample points of the other body against the field; good for complex static geometry and the GPU |
| flexible bodies | the surface of a beam (circle or polygon section, #836), a cable 2D, a FEM surface (triangles moving with the nodes) | segments or triangles updated every step |

Each shape is attached to a marker (a rigid frame, a node, or the surface of a flexible body) with an offset, and
carries a material index and a collision group and mask (which groups may touch).

## 4. Broad phase

- **Bounding volumes**: axis-aligned boxes, inflated by $n\,\lvert\vv\rvert_{max}\,\Delta t$ (#1894), so that a box
  needs no update for several steps and the candidate pairs remain valid until an object has moved more than the
  margin. Each object records the position at the last update and is updated when it moved beyond the margin.
- **Structures**:
  - uniform grid (as today), good for spheres of similar size, simple on the GPU (spatial hashing with a sort by
    cell, as in particle codes);
  - sweep and prune on one axis with sorted endpoints, cheap for coherent motion;
  - a bounding volume hierarchy (LBVH by Morton codes) for meshes and mixed sizes, built in parallel on CPU and GPU
    and refitted instead of rebuilt.
  Proposal: LBVH as the default (works for all sizes, standard on GPU), a uniform grid as an option for granular
  media of one size.
- **Static and dynamic** parts apart: the static geometry (ground, walls) in its own tree built once; only the
  dynamic tree is refitted.
- **Sleeping** (#1896): islands of bodies whose velocities stay below a threshold for some steps are frozen; their
  boxes and pairs are kept, they are not integrated or not evaluated until a neighbor beyond the threshold touches
  their boundary. This changes the solution slightly and is an option.
- **Regions for threads** (#859): with LBVH or sorted cells the work is split by contiguous ranges, which serves the
  same purpose.

## 5. Narrow phase and contact points

- Per pair kind one kernel returning a small fixed number of contact points with gap, normal, the points on both
  surfaces and the local radii of curvature (for Hertz). The kernels of the contact objects (`ContactPrimitivePoints.h`)
  are reused and made templated on the real type and free of allocations.
- Persistent contacts: a contact is identified by the pair and a feature id (vertex, edge, face), so that its state
  (friction bristle, impact velocity, plastic overlap) carries over between steps and its warm start.
- Duplicate contacts at shared edges and vertices of meshes are removed by the feature ids (today
  `excludeDuplicatedTrigSphereContactPoints`).

## 6. Contact laws

The laws are those of the contact objects, in one shared code (`ContactPrimitiveForce`, and the torque law of
[internals/contactFriction.md](../internals/contactFriction.md)), chosen per pair of materials in a table (as `frictionPairings`,
but with all parameters):

- normal: linear penalty, Hertz ($f = k\,\delta^{3/2}$, the stiffness from Young's moduli and the radii, #834),
  Hunt-Crossley and other dissipative laws by a coefficient of restitution (#835, #911), adhesion and plasticity as
  in ContactSphereSphere;
- friction: regularized Coulomb, Coulomb with the bristle stiffness (Cundall-Strack, breaking tangential springs,
  #841), static and dynamic coefficients;
- rolling and drilling resistance (#833);
- a user law in C++ or symbolic, evaluated per contact point (vectorized over all points of a kind).

The material table gives the parameters per pair; defaults from the two materials (e.g. the effective modulus).
Materials as items (`docs/dev/internals/materials.md`) may give the elastic constants.

## 7. Time integration

- **Implicit** (generalized-alpha, trapezoidal, the implicit Runge-Kutta solvers): as today, the active set and the
  friction regimes are fixed during the Newton iteration and updated in the post-Newton step, with the error of the
  active set as the discontinuous iteration error. A second mode computes the error from the forces of the assumed
  conditions (#912). The contact Jacobian per contact point is analytic or by automatic differentiation of the law
  (templated `TReal`), assembled sparsely; a contact between two flexible bodies couples their coordinates.
- **Explicit** (the explicit RK, symplectic Euler, velocity Verlet): the forces are smooth with the regularization;
  no post-Newton state; the step size bound from the penalty stiffness and the masses ($\Delta t < 2/\omega_{max}$),
  given as a recommendation.
- **Step size** (#910, #608, #1415): each contact gives a recommended step size from its stiffness and the impact
  velocity, and from the time to the next switching (gap over closing velocity); the adaptive solvers take the
  minimum, with a lower bound to avoid tiny steps.
- **Switching** (#737, #1008): an event close to the end of a step is moved to the end of the step and the error set
  small, without step reduction; optionally the switching point is resolved by the step size control, or the
  integration of the discontinuous force is corrected (the integral of the force over the step with the switching
  time inside).
- **State of a step** (#909): all contact state (active set, bristles, impact velocities) at the start of the step
  is stored and restored when a step is rejected, as the data coordinates of the system are.
- The ANCF cable variant of #927 (three tangential velocities of a 3-point Lobatto integration) becomes a question
  of the contact points of a flexible surface: several points per segment, each with its own state.

## 8. Parallel CPU and GPU

- **Structure of arrays**: positions, radii, boxes, materials and contact states in flat arrays per shape kind
  and per contact kind; no pointers, no allocation per step (capacity grows rarely, by doubling).
- **Pipeline** per evaluation: update shapes from markers (gather of the marker kinematics) → refit/rebuild broad
  phase → candidate pairs (count, prefix sum, write) → narrow phase per pair kind → contact law per point → scatter
  the forces to the generalized coordinates (with the Jacobians of the markers) → optionally the local Jacobians.
  Every stage is one parallel loop over a flat array, which is the same on the CPU (`ParallelFor`) and the GPU
  (one kernel per stage), and fits the levels of the uniform evaluation (`uniformEvaluation.md`, `cudaRoadmap.md`).
- **Determinism**: the scatter of forces as a sort by coordinate and a segmented sum, or per-body lists in a fixed
  order, instead of atomic adds; the results do not depend on the number of threads (needed for the tests and for
  reproducible runs).
- **GPU**: the module keeps its data on the device for an explicit solver running on the GPU (revision1.15 group RG14); for the CPU
  solvers the GPU computes the forces and copies them back - useful only for many contacts (to be measured).
- **Precision**: double by default; float for the broad phase on the GPU with the margins of the bounding boxes.

## 9. The issues of GeneralContact taken over

The issues of GeneralContact are closed as not done in GeneralContact, and their ideas are kept here; #1008 is
closed as well. #608 and #737 concern the contact objects and stay open; #1415 is resolved: the limit stops of
CoordinateSpringDamperExt recommend the step to the switch, as the contact objects do, under the one setting
`useRecommendedStepSize`.

| issue | idea | where here |
|---|---|---|
| #833 | rolling and pivoting friction of spheres and triangles | 6, [internals/contactFriction.md](../internals/contactFriction.md) |
| #834 | Hertzian contact laws | 6 |
| #835 | dissipative laws, coefficient of restitution | 6 |
| #836 | cones and cylinders for 3D cables | 3 |
| #841 | regularized friction in integrated form, Cundall-Strack, breaking tangential springs | 6 |
| #859 | the search tree split into regions per thread | 4, 8 |
| #867 | the signs of $\Delta\vv$ consistent with the documentation | 1, 5 (one convention for all kernels) |
| #907 | implicit triangle-sphere contact | 7 (the Jacobians of all kinds) |
| #909 | store and restore the contact state of the start of a step | 7 |
| #910 | recommended step size with an error bound and a minimum | 7 |
| #911 | contact laws | 6 |
| #912 | the active-set error from the forces of the assumed conditions | 7 |
| #927 | three tangential velocities of the 3-point Lobatto integration of the ANCF contact | 7 |
| #937 | draw the contact forces | 10 |
| #1764 | pickle | 10 |
| #1894 | bounding boxes inflated by the velocity times the step size, updated less often | 4 |
| #1896 | freeze the bins of resting objects, reactivate at the boundary | 4 |
| #608 | recommended step size of ObjectContactCoordinate | 7 |
| #737 | switching close to the end of a step without step reduction | 7 |
| #1008 | resolution of switching, correction of the integral of discontinuous forces | 7 |
| #1415 | a flag for the step size recommendation of a spring-damper: off, automatic, a value | resolved without a flag: the step to the switch, under `useRecommendedStepSize` |

## 10. Interface, output, serialization

```python
cm = mbs.AddContactModule(settings=exu.ContactModuleSettings(broadPhase='LBVH', threads=0))   #sketch
steel = cm.AddMaterialPair(0, 0, law='Hertz', youngsModulus=2e11, poissonsRatio=0.3,
                           restitution=0.8, friction=0.3, frictionStiffness=1e6)
cm.AddSpheres(markers, radii, material=0, group=1)              #arrays: one call for many shapes
cm.AddMesh(marker, points, triangles, material=0, static=True)
cm.AddConvex(marker, points, material=0)
cm.AddBeamSurface(objects, sectionGeometry, material=0)
...
cm.GetContacts()            #numpy arrays: pairs, points, normals, gaps, forces
mbs.AddSensor(SensorContact(contactModule=0, outputVariableType=exu.OutputVariableType.Force, filter=...))
```

- Arrays in, arrays out: adding many shapes is one call with numpy arrays; the contacts come back as arrays.
- Contact forces summed per body and per pair group as sensor outputs.
- Visualization: contact points, normals and force arrows scaled by `contact.contactForcesFactor` (#937), bounding
  boxes and the tree for debugging.
- Serialization: the module's input (shapes, materials, settings) as a dict for pickling and copying of the system
  (#1764); the state (active contacts, bristles) as arrays, stored with the solver state, so a run can be continued.

## 11. Tests and benchmarks

- The contact pairs against the contact objects (the same law and geometry give the same force, to round-off).
- The analytic tests of [internals/contactFriction.md](../internals/contactFriction.md) with the module.
- Granular benchmarks: the model of `generalContactSpheresPerf.py` (spheres in a box) with 1, 4, 8 threads and on the
  GPU, compared with GeneralContact for time and result statistics (not trajectories, which are chaotic); a
  mesh-heavy one (spheres in a drum of triangles); a stack of boxes at rest (sleeping, the bristle stiffness).
- Determinism: the same result for 1 and 8 threads, bitwise.
- Restart: a rejected step restores the state exactly.

## 12. Roadmap

1. The design decided (this note, the open questions below).
2. Shapes and broad phase in structure of arrays, CPU parallel: spheres and static meshes; LBVH and grid; the
   benchmark against GeneralContact (search only).
3. Narrow phase and laws for spheres and triangles, explicit integration; determinism.
4. Implicit integration: post-Newton state, Jacobians, state of a step, step size recommendation.
5. More shapes: the primitives and convex bodies of revision2026c step RG9.12/RG9.13, then beam surfaces and flexible meshes.
6. The laws of [internals/contactFriction.md](../internals/contactFriction.md): Hertz, restitution, bristles, rolling and drilling.
7. Serialization, sensors, visualization.
8. GPU kernels of the stages, with the explicit solver of revision1.15 group RG14 on the GPU.
9. Sleeping and the other optimizations, measured.

## 13. Open questions

1. A module per system (`mbs.AddContactModule`) as GeneralContact, or contact items of a new category that the
   system collects?
2. LBVH as the default broad phase, the grid as option - or the other way round for granular media, the main use?
3. Mesh-mesh contact: by triangles (simple, many points), by convex decomposition, or by signed distance fields?
4. Does the GPU path compute only the forces for a CPU solver, or only run with a GPU solver (revision1.15 group RG14)?
5. Bitwise determinism across thread counts as a requirement (costs a sort), or only to a tolerance?
6. How long does GeneralContact stay - frozen until the new module covers its cases, then deprecated?
