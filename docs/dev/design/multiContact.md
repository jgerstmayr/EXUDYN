# MultiContact: the future contact and accelerator module

A design note for a module that replaces GeneralContact for new models: many bodies and many contacts, primitives,
convex bodies, meshes and flexible bodies, particles, terrain, and every other tool that needs a spatial search, on the
CPU in parallel and on the GPU. It is a complete redesign, independent of GeneralContact and not compatible with it;
GeneralContact stays as it is, without further extensions, and its open ideas are collected here (section 15 lists the
issues). The contact laws of the single contact objects and their extensions (rolling and drilling resistance, the
bristle stiffness) are in [internals/contactFriction.md](../internals/contactFriction.md); the module uses the same laws.
Plan group RG18; the other feature notes are listed in [featurePlan1.16.md](featurePlan1.16.md).

*Sources: the former design note futureContactModule.md (its content is kept here), the maintainer's list of 2026-12-21 (the
accelerator scope, GPU, octree, contact laws per pairing, boundaries, rigid bodies on the GPU, adhesion, soil and
snow), T1-T5 of ExudynFeatureSpecs_AnalysisAndObjects_revised.md (terrain, section 12).*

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

Besides GeneralContact: the single contact objects of primitives, curves, surfaces and meshes (RG9.12, RG9.13, RG17),
`ObjectContactSphereSphere` with the adhesive elasto-plastic (Edinburgh) model for cohesive soils,
`exudyn.particles.CreateParticlesInBox`, clusters of spheres on rigid bodies.

Its limits, which motivate a new module rather than more extensions:

- **Kinds hard-coded**: each new geometry pair is code in several places (bounding boxes, search, the contact list,
  forces, Jacobians, visualization). Cylinders, cones, convex bodies and 3D beams are not in it (#836); the
  distance kernels of the contact objects (revision2026c steps RG9.12, RG9.13) are not used.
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

## 2. Goals and scope

1. Many contacts fast on the CPU (all threads) and on the GPU, with the same results to a tolerance. Not the
   ultimate performance of a specialized DEM code, but very good: **memory bandwidth is the limit** on CPU and GPU,
   so the data footprint per object and per contact is kept small; extra arithmetic is cheap and is preferred over
   stored intermediate data (recompute rather than store).
2. **One home for everything that needs a spatial search or many objects of one kind**: contact, particles (DEM),
   SPH, ray casting (lidar, distance sensors), proximity queries, and the many same-type bodies (rigid particles,
   mass points) whose equations of motion are computed in bulk (section 10).
3. Geometry kinds added in one place: a shape type with its bounding box and its support or distance function, and a
   pair table of narrow-phase kernels; every formulation is first a **contact primitive**, a single C++ function
   checked alone against analytic results (an SDF mesh-mesh contact needs an SDF contact primitive first).
4. Contact laws chosen per material pair, the same as for the contact objects.
5. Implicit and explicit integration, with the state of a step stored and restored, and a step size recommendation.
6. Deterministic results independent of the number of threads (summation order fixed).
7. Serializable: the module can be pickled with the system, and copied.
8. Visualization of the contact points, normals and forces; output of the contact forces for sensors.
9. Later in the same structure: deformable terrain (section 12), the tetrahedral mesh and a finite-volume fluid on the
   GPU (section 11, [advancedFeatures.md](advancedFeatures.md)).

Not a goal: compatibility with GeneralContact's interface or results.

## 3. Geometry

| shape | parameters | narrow phase |
|---|---|---|
| sphere | radius | analytic against all |
| capsule, cylinder, cone | radii, length | the kernels of revision2026c step RG9.12 (`ContactPrimitivePoints.h`) |
| box, convex polytope | points, (faces) | GJK/EPA or the convex kernels of revision2026c step RG9.13 |
| triangle mesh | points, triangles, optional normals per vertex | per triangle against primitives; mesh-mesh by its triangles, by a convex decomposition or by an SDF |
| height field, plane | grid, normal | analytic per cell; the terrain of section 12 is a height field with a soil law |
| signed distance field (SDF) | a grid of distances (sparse, narrow band), or an analytic SDF | sample points of the other body against the field; good for complex static geometry and the GPU |
| point cloud / particle | position, radius (implicit sphere) | the particle kinds of section 10 |
| flexible bodies | the surface of a beam (circle or polygon section, #836), a cable 2D, a FEM surface (triangles moving with the nodes) | segments or triangles updated every step |

Each shape is attached to a marker (a rigid frame, a node, or the surface of a flexible body) with an offset, or to an
entry of a particle array (section 10), and carries a material index and a collision group and mask (which groups may
touch).

**Contact primitives first.** Every pair kind is a free function `ContactPrimitive<A,B>(shapeA, poseA, shapeB, poseB,
contactPoints&)`, templated on the real type, without allocation, returning a small fixed number of points (section
5). Each gets a unit test against an analytic or a brute-force reference (the pattern of `ContactPrimitivePoints.h`
and its tests) before the module uses it. The same functions serve the single contact objects, so that an object and
the module give the same force for the same pair (test of section 14).

**SDF.** An SDF primitive (sphere, point set, triangle against an SDF) with trilinear or tricubic interpolation of the
distance and its gradient. Built from a mesh in Python (closed meshes; the winding number for the sign) or given
analytically (a user SDF as a symbolic expression, later); stored sparse (a narrow band of a few cells around the
surface, bricks of 8x8x8) to keep the footprint small. Mesh-mesh contact by SDF: the vertices (and edge samples) of the
finer mesh against the SDF of the coarser, both ways for two moving meshes.

## 4. Broad phase

- **Bounding volumes**: axis-aligned boxes, inflated by $n\,\lvert\vv\rvert_{max}\,\Delta t$ (#1894), so that a box
  needs no update for several steps and the candidate pairs remain valid until an object has moved more than the
  margin. Each object records the position at the last update and is updated when it moved beyond the margin.
- **One Morton-code pipeline, two structures**: the centres are quantized and sorted by their Morton (Z-order) codes
  (a radix sort, the same on CPU and GPU); from the sorted codes follow
  - a **linear hierarchical octree** (a loose octree: each object in the level whose cell size fits its box, so mixed
    sizes are handled without the long lists of a uniform grid), the replacement of `SearchTree`; the default for
    particles, SPH and terrain queries, and the structure of neighbour search at a fixed radius;
  - a **bounding volume hierarchy (LBVH)** built from the same sorted codes (Karras 2012), refitted instead of
    rebuilt; the default for meshes, mixed shapes and ray casting.
  Both from one sort keeps the code small; which one serves a query is chosen per shape kind (open question 2).
- **Static and dynamic** parts apart: the static geometry (ground, walls, terrain) in its own tree built once; only
  the dynamic tree is refitted or rebuilt; the rebuild interval adaptive (rebuild when the refitted tree's quality,
  the sum of node surface areas, has grown by a factor).
- **Sleeping** (#1896): islands of bodies whose velocities stay below a threshold for some steps are frozen; their
  boxes and pairs are kept, they are not integrated or not evaluated until a neighbour beyond the threshold touches
  their boundary. This changes the solution slightly and is an option.
- **Regions for threads** (#859): with sorted codes the work is split by contiguous ranges, which serves the same
  purpose and gives memory locality (objects near in space are near in memory after the sort; the particle arrays are
  reordered by the sort every few rebuilds).

## 5. Narrow phase and contact points

- Per pair kind one kernel (the contact primitive of section 3) returning a small fixed number of contact points with
  gap, normal, the points on both surfaces and the local radii of curvature (for Hertz).
- Persistent contacts: a contact is identified by the pair and a feature id (vertex, edge, face), so that its state
  (friction bristle, impact velocity, plastic overlap, bond) carries over between steps and its warm start. The
  contact list is a hash map keyed by (pair, feature), rebuilt per broad-phase update; the states are moved to the new
  list by a sorted merge, not by pointers.
- Duplicate contacts at shared edges and vertices of meshes are removed by the feature ids (today
  `excludeDuplicatedTrigSphereContactPoints`).

## 6. Contact laws per material pair

The laws are those of the contact objects, in one shared code (`ContactPrimitiveForce`, and the torque law of
[internals/contactFriction.md](../internals/contactFriction.md)), chosen per pair of materials in a table (as
`frictionPairings`, but with all parameters). A **contact law** is a small struct of parameters plus a law id; the
table holds one per pair of material indices, filled from the two materials by default rules (effective modulus, mean
friction, the minimum restitution) and overridden per pair.

What is common in DEM and multibody contact, and is proposed for the table:

| part | laws | parameters |
|---|---|---|
| normal, elastic | linear penalty; Hertz $f = \tfrac43 E^*\sqrt{R^*}\,\delta^{3/2}$ (#834) | $k$ or $E$, $\nu$ per material, $R^*$ from the curvatures |
| normal, dissipation | viscous; Hunt-Crossley $d\,\delta^n\dot\delta$; restitution-based (Tsuji, Lankarani-Nikravesh, Flores) (#835, #911) | $d$ or $e$ |
| normal, plasticity | elasto-plastic with unloading stiffness (Walton-Braun, Thornton); the Edinburgh EEPA model of `ObjectContactSphereSphere` | yield, unloading ratio |
| adhesion | JKR, DMT, linear cohesion (EEPA), liquid bridge (capillary force with a rupture distance) for wet soil | surface energy, bridge volume, rupture distance |
| bonds | bonded-particle model (Potyondy-Cundall): a beam between two particles that breaks at a strength - for snow (sintering), cemented soil, breakable aggregates | bond radius, normal and shear stiffness and strength; sintering rate (snow) |
| tangential | regularized Coulomb; Coulomb with the bristle stiffness (Cundall-Strack, Mindlin-Deresiewicz, #841); static and dynamic coefficients | $\mu_s$, $\mu_d$, $k_t$ |
| rolling, drilling | constant torque (type A), elastic-plastic spring-dashpot (type C) (#833) | $\mu_r$, $k_r$ |
| user | a user law in C++ or symbolic, evaluated per contact point, vectorized over all points of a kind (cartilage, biomechanics C3) | - |

Materials as items (`docs/dev/internals/materials.md`) may give the elastic constants.

## 7. Time integration

- **Implicit** (generalized-alpha, trapezoidal, the implicit Runge-Kutta solvers): as today, the active set and the
  friction regimes are fixed during the Newton iteration and updated in the post-Newton step, with the error of the
  active set as the discontinuous iteration error. A second mode computes the error from the forces of the assumed
  conditions (#912). The contact Jacobian per contact point is analytic or by automatic differentiation of the law
  (templated `TReal`), assembled sparsely; a contact between two flexible bodies couples their coordinates.
- **Explicit** (the explicit RK, symplectic Euler, velocity Verlet): the forces are smooth with the regularization;
  no post-Newton state; the step size bound from the penalty stiffness and the masses ($\Delta t < 2/\omega_{max}$),
  given as a recommendation. Explicit is the main mode for particles and the GPU.
- **Step size** (#910, #608, #1415): each contact gives a recommended step size from its stiffness and the impact
  velocity, and from the time to the next switching (gap over closing velocity); the adaptive solvers take the
  minimum, with a lower bound to avoid tiny steps.
- **Switching** (#737, #1008): an event close to the end of a step is moved to the end of the step and the error set
  small, without step reduction; optionally the switching point is resolved by the step size control, or the
  integration of the discontinuous force is corrected (the integral of the force over the step with the switching
  time inside).
- **State of a step** (#909): all contact state (active set, bristles, impact velocities, bonds) at the start of the
  step is stored and restored when a step is rejected, as the data coordinates of the system are.
- **Sub-stepping** (multi-rate): the particle subsystem of section 10 may take $n$ explicit sub-steps per step of the
  multibody solver, with the forces on the regular bodies averaged over the sub-steps.
- The ANCF cable variant of #927 (three tangential velocities of a 3-point Lobatto integration) becomes a question
  of the contact points of a flexible surface: several points per segment, each with its own state.

## 8. Parallel CPU and GPU

- **Structure of arrays**: positions, radii, boxes, materials and contact states in flat arrays per shape kind
  and per contact kind; no pointers, no allocation per step (capacity grows rarely, by doubling). Small types where
  they suffice: 32-bit indices, float for the broad phase, packed material and group ids.
- **Pipeline** per evaluation: update shapes from markers (gather of the marker kinematics) → refit/rebuild broad
  phase → candidate pairs (count, prefix sum, write) → narrow phase per pair kind → contact law per point → scatter
  the forces to the generalized coordinates (with the Jacobians of the markers) → optionally the local Jacobians.
  Every stage is one parallel loop over a flat array, which is the same on the CPU (`ParallelFor`) and the GPU
  (one kernel per stage), and fits the levels of the uniform evaluation (`uniformEvaluation.md`, `cudaRoadmap.md`).
- **Determinism**: the scatter of forces as a sort by coordinate and a segmented sum, or per-body lists in a fixed
  order, instead of atomic adds; the results do not depend on the number of threads (needed for the tests and for
  reproducible runs).
- **GPU residency**: the module keeps its data on the device for an explicit solver running on the GPU (group RG14,
  and the particle integrator of section 10, which needs no RG14); for the CPU solvers the GPU computes the forces
  and copies them back - useful only for many contacts (to be measured). The GPU path covers the narrow phase and
  most of the broad phase (sort, tree build, refit, traversal); only the rare reallocation and the Python-side setup
  stay on the host.
- **Precision**: double by default; float for the broad phase on the GPU with the margins of the bounding boxes; the
  narrow phase and the laws in double where the GPU has double throughput, else in float with positions relative to a
  local origin (per cell or per body) to keep the precision.

### 8.1 GPU backend

| option | platforms | for | against |
|---|---|---|---|
| **CUDA** | NVIDIA | best tools (Nsight, CUB/Thrust for sort and scan), double precision on data-centre GPUs; Paradyn already has a CUDA backend (`cudaRoadmap.md`) | NVIDIA only; the toolkit as a build dependency of the GPU wheel |
| **HIP** | AMD (and NVIDIA) | the CUDA source almost unchanged (`hipify`), so CUDA + HIP from one source | ROCm on Windows limited |
| **SYCL** (oneAPI DPC++, AdaptiveCpp) | Intel, NVIDIA, AMD, CPUs | one C++ source for all; also a CPU backend | a heavy toolchain; contrary to "no heavy C++ dependencies" |
| **Kokkos** | all | portable, mature in HPC | a large C++ dependency and its build system |
| **OpenCL** | wide, also older GPUs | portable, runtime compilation | stagnating; deprecated on macOS; no C++ in kernels (OpenCL C) |
| **Vulkan compute / Metal / WebGPU** | all incl. macOS (MoltenVK, Metal) | the graphics APIs the renderer (RG28) uses anyway | no or poor double precision (Metal and WebGPU none); shader languages; verbose |

**Proposal**: kernels written once as plain C++ functions over flat arrays in a header of the module (a small macro
layer for `__host__ __device__`, the loop index and the launch), compiled (a) for the CPU with `ParallelFor` - the
reference, always built - and (b) as CUDA, with HIP from the same source later. No portability framework as a
dependency. The GPU module is an optional, separately built extension (as `exudynCPPfast`), so the main wheel keeps its
one-minute build. Metal and Vulkan are not targeted for the contact forces (no double); the renderer may use the
device data of the particles directly for drawing later (RG28).

## 9. Special boundaries and fields

Particles and SPH need boundaries that are not bodies; each is a light object of the module, evaluated in the same
pipeline:

| boundary | what | use |
|---|---|---|
| periodic | a pair of planes (or a box): particles leaving one side enter at the other, contacts across the boundary by shifted images | shear cells, long chutes, representative volumes |
| inflow / outflow plane | coupled planes: particles crossing the outflow are re-inserted at the inflow with the same or a prescribed velocity | conveyors, continuous mills |
| tangentially moving wall | a static shape whose surface has a prescribed tangential velocity (the friction sees it, the geometry does not move) | conveyor belts, rollers, rotating drums without moving geometry |
| kinematic (prescribed) body | geometry moved by a function of time, not integrated | mixers, drums, tools of a test rig |
| source | creates particles at a rate in a region, with distributions of size, velocity and material; from a pool of inactive particles | filling, hoppers, snowfall |
| sink | removes (deactivates) particles in a region; counts the mass | discharge, cleanup of escaped particles |
| counter / flow sensor | a plane or volume counting mass and momentum flow | throughput of a conveyor or a hopper |
| servo wall | a wall moved to keep a prescribed pressure or force | triaxial and oedometer tests for calibration |
| damping and field zones | a region with extra damping, a drag field of a fluid velocity, a body force (buoyancy, magnetic) | settling, simple fluid coupling |
| wear surface | accumulates the Archard wear $\Delta h = k\,p\,s/H$ per triangle | liners, buckets, chutes |

**The particle count of a system is fixed** (the coordinates of an Exudyn system do not change during a run), so
sources and sinks work on a pool: all particles of a kind exist from the start, inactive ones parked outside and
neither integrated nor searched; the module keeps the active list. Open question 7.

## 10. Particles and many rigid bodies: arrays, virtual nodes, bulk equations of motion

Many same-type bodies (spheres, clumps, rigid particles of convex shape, mass points, SPH particles) are not created
as thousands of Exudyn nodes and objects, but as **one array object** of the module:

```python
pp = cm.AddRigidParticles(positions, rotations, velocities, angularVelocities,      #numpy arrays [n,3], [n,4] ...
                          masses, inertias, shapes=shapeIndices, materials=matIndices)
pp.nodeNumbers            #a range of virtual node numbers: regular NodeRigidBody... of the system
mbs.AddSensor(SensorNode(nodeNumber=pp.nodeNumbers[17], outputVariableType=exu.OutputVariableType.Position))
```

- **Storage**: the coordinates live in the module's arrays (on the device for the GPU path). For the system they are
  ODE2 coordinates of nodes that exist as regular nodes (so that markers, sensors, joints, loads and the solution
  file work as for any node), accessed through a **virtual inactive body** - the pattern of `ObjectSolidFEM`, which
  owns its nodes' evaluation while the nodes stay visible.
- **Equations of motion in bulk**: for free particles with gravity, contact forces and drag the mass matrix is block
  diagonal and constant (mass points, spheres) or the rotational part is computed per particle (rigid particles);
  the module computes $\ddot\qv$ directly (explicit) for all particles in one kernel, with the rotation as a
  quaternion or a Lie group update (the integrators of `lieGroupIntegration`). The multibody solver sees the particle
  coordinates as one block that it does not assemble: for explicit solvers the module advances the block itself
  (sub-stepping, section 7); for implicit solvers of a coupled model the particles are integrated explicitly inside the
  step, staggered with the implicit part (open question 4).
- **Coupling to regular bodies**: a particle may be joined to a regular body (a marker on its virtual node); contacts
  between particles and regular bodies scatter the forces to the body's coordinates in the regular system.
- **Kinds**: mass point (3 coordinates), sphere (6, rotation for friction and rolling), clump of spheres (6, one
  rigid body with several spheres), convex rigid particle (6, a polytope or superquadric shape), SPH particle (3 plus
  density and pressure, section 11).

## 11. Further tools on the search structures

The octree and the LBVH are the infrastructure; besides contact they serve:

- **SPH** (weakly compressible SPH, later DFSPH or IISPH): neighbour lists at the smoothing length from the octree,
  density and pressure, viscosity, boundary particles or SDF boundaries; coupling to rigid bodies by the boundary
  forces. Uses: sloshing, splashing, water on soil (simple). A first version explicit only.
- **Ray casting**: rays against the LBVH of all shapes - a **lidar sensor** (`SensorLidar`: a pattern of rays from a
  marker, returning distances and hit points as an array), distance sensors, line-of-sight checks; the raytracer of the
  renderer (`internals/raytracer.md`) may use the same BVH later.
- **Proximity queries**: closest points and distances between sets (clearance checks of a mechanism, collision
  detection of robot planning, `internals/robotPlanning.md`).
- **Tetrahedral meshes on the GPU** (explicit FEM of `ObjectSolidFEM` elements, with the module's array layout) and a
  **finite-volume fluid**: later, in [advancedFeatures.md](advancedFeatures.md); they share the array layout and the device residency,
  not the search.

## 12. Terrain, soil, snow and material transport

Off-road vehicles, earth moving and bulk material handling need ground that deforms; two complementary models, both
inside the module:

### 12.1 Continuum terrain on a height field (T1)

The standard of multibody codes for off-road vehicles (Chrono SCM, Adams, Recurdyn): a terrain height field that is
permanently deformed by the contact of wheels, tracks and blades; much cheaper than DEM. In the module it is a
**height-field shape with a soil law** (the static tree), in contact with the shapes of the bodies (cylinders for
wheels, meshes for tracks, blades and buckets). The grid is the same implementation as the road grid of
[tireRoad.md](tireRoad.md) (B1-Road).

Per step and grid node under a body (vertical ray from the node to the body's surface):

1. Sinkage $z = z_{ij} - z_\mathrm{body}$ (> 0 in contact).
2. **Normal pressure** (Bekker): $\sigma = (k_c/b + k_\varphi)\,z^n$, $b$ the contact width (from the contact
   patch), with unloading/reloading along a stiff line $k_e$ (elastic rebound) - the plastic part stays in the grid.
3. **Shear** (Janosi-Hanamoto): $\tau = (c + \sigma\tan\varphi)(1 - e^{-j/K})$, $j$ the accumulated shear
   displacement of the node under the body (a node state), along the slip velocity.
4. Force and torque on the body: sum of $\sigma A\,\nv + \tau A\,\tv$ over the nodes; the reaction to ground.
5. **Update of the grid** at the end of the step (post-Newton / post-step): the plastic sinkage lowers $z_{ij}$;
   optionally bulldozing (the displaced volume moved to the rim of the patch) and erosion of slopes steeper than the
   angle of repose.

Parameters: grid (size, origin, spacing, initial heights or a function); $k_c$, $k_\varphi$, $n$; $c$, $\varphi$,
$K$; $k_e$, damping; bulldozing. States: the grid heights and per node the shear displacement and the sinkage history
- discrete data, updated between steps (as data nodes are), not ODE coordinates; serializable. Implicit integration
with the grid fixed during a step; the force on a body depends only on its own pose then, so the Jacobian is local.
Soil parameter sets of the literature (dry sand, sandy loam, clay; Wong's tables) as a dict in Python.

Also: `RigidWheelOnSoil` (Wong-Reece), the normal and shear stresses of a rigid wheel integrated over the contact
angle in closed form - a fast single-wheel law without a grid, as a tire model option of [tireRoad.md](tireRoad.md).

Tests: static sinkage of a plate against $W/A = (k_c/b + k_\varphi) z^n$; a rigid wheel with prescribed slip: drawbar
pull and sinkage against the Wong-Reece integrals; rut depth after one and two passes; one DEM comparison (12.2).

### 12.2 Discrete soil and snow (DEM)

Particles (section 10) with the laws of section 6: rolling resistance for the angle of repose, cohesion (EEPA) and
liquid bridges for moist soil, bonds for cemented soil and **snow** (bonds that form by sintering over time and break
under load; compaction by the plastic normal law). Calibration by the servo wall boundary (triaxial, oedometer) and the
angle of repose, as Python helpers. Coarse graining (particles larger than the grains, with scaled laws) keeps the
count manageable. Particles with **adhesion** to tools (the adhesion law per pair soil-steel) give the carry-back of
buckets and belts.

### 12.3 Soil cutting force on tools (T3)

The force on a bucket or a blade moving through soil, without resolving the soil: the **fundamental earthmoving
equation** (Reece 1964; McKyes 1985): $F = (\gamma g d^2 N_\gamma + c\,d\,N_c + q\,d\,N_q + c_a d\,N_a)\,w$, $d$ the
cutting depth, $w$ the tool width, $\gamma$ the density, $c$ cohesion, $c_a$ adhesion, $q$ the surcharge, the factors
$N$ from the rake angle and the friction angles (the failure-wedge solution); plus the weight and inertia of the soil
gathered in the bucket.

- **Phase 1 (Python, no module needed)**: `exudyn.terrain.SoilCuttingForce(toolMarker, terrain, soilParameters,
  toolGeometry)` as a `LoadForceVector`/`LoadTorqueVector` with a user function: the depth from the tool's tip and the
  terrain height (a plane or the 12.1 grid), the force by the equation, the gathered mass (swept volume times density,
  limited by the bucket volume) added as $m_s(\gv - \av)$ at the bucket's centre.
- **Phase 2**: the same law as a tool kind of the height field, with the soil moved into the bucket and dumped.
- Tests: horizontal blade at constant depth and speed against the formula; bucket filling against the swept volume.

### 12.4 Material transport

- **Discrete**: particles on belts (the tangentially moving wall of section 9), in chutes, hoppers and drums, with
  sources, sinks and flow counters.
- **Continuum on a belt or a heap**: the height field transported along the belt (advection of the heights by the belt
  velocity) with the angle-of-repose erosion - a cheap model for throughput and heap shapes; the load on the belt
  rollers from the heights.
- Coupling: the bucket of 12.3 dumps its gathered volume as particles (a source) or as heights onto the field.

### 12.5 Tracks and the excavator (T4, T5)

- **Tracks** (`exudyn.terrain.CreateTrack`): the links as rigid bodies joined by revolute joints with bushing
  stiffness (or the roller-chain machinery of `machines`, `RollerChain`, `RollerChainSprocket`), link-sprocket and
  link-roller contacts as there, and link-ground contact on a rigid ground or on the 12.1 terrain (each link a plate);
  or a continuous band - the ground pressure under the track integrated (Wong's track model) as a force on the hull.
  Tests: straight run on rigid ground (link speed = vehicle speed), tractive force on soil against Wong's formulas.
- **Excavator example** (`Examples/excavator.py` and a reduced test model): chassis on tracks or fixed, swing drive
  (revolute joint with a `JointAxisFeatures` servo), boom, stick and bucket with three hydraulic cylinders
  ([hydraulicsAndRopes.md](hydraulicsAndRopes.md)), a digging cycle by cylinder position controllers, and the soil by
  12.3 on a plane or the 12.1 grid, or by DEM particles in a pit (12.2). Tests: the static pressures of a held pose
  against the moment balance; the bucket force at a cutting depth against 12.3.

## 13. Interface, output, serialization

```python
cm = mbs.AddContactModule(settings=exu.ContactModuleSettings(broadPhase='auto', threads=0, device='cpu'))  #sketch
steel = cm.AddMaterial(youngsModulus=2e11, poissonsRatio=0.3, density=7850)
cm.SetContactLaw(steel, steel, normal='Hertz', damping='HuntCrossley', restitution=0.8,
                 friction=0.3, frictionStiffness=1e6, rolling=0.01)
cm.AddSpheres(markers, radii, material=steel, group=1)          #arrays: one call for many shapes
cm.AddMesh(marker, points, triangles, material=steel, static=True)
cm.AddConvex(marker, points, material=steel)
cm.AddSDF(marker, sdfGrid, material=steel)
cm.AddBeamSurface(objects, sectionGeometry, material=steel)
pp = cm.AddRigidParticles(...)                                  #section 10
cm.AddBoundary('periodic', ...); cm.AddSource(region, rate, sizeDistribution, ...)   #section 9
terrain = cm.AddTerrain(grid, origin, spacing, soil=exu.terrain.SoilParameters('drySand'))   #section 12
cm.GetContacts()            #numpy arrays: pairs, points, normals, gaps, forces
mbs.AddSensor(SensorContact(contactModule=0, outputVariableType=exu.OutputVariableType.Force, filter=...))
mbs.AddSensor(SensorLidar(contactModule=0, marker=m, rays=rayDirections))
```

- Arrays in, arrays out: adding many shapes is one call with numpy arrays; the contacts come back as arrays.
- Contact forces summed per body and per pair group as sensor outputs.
- Visualization: contact points, normals and force arrows scaled by `contact.forcesFactor` (#937), bounding
  boxes and the tree for debugging; particles drawn as instanced spheres by the renderer (RG28).
- Serialization: the module's input (shapes, materials, settings) as a dict for pickling and copying of the system
  (#1764); the state (active contacts, bristles, bonds, terrain heights) as arrays, stored with the solver state, so a
  run can be continued.
- Python side: the module's settings and helpers in a Python module `exudyn.contact` (materials, laws, shape
  builders, SDF from a mesh, particle generation that today is `exudyn.particles`), `exudyn.terrain` for the soil
  parameters, the cutting force, tracks.

## 14. Tests and benchmarks

- The contact primitives alone, against analytic or brute-force references (section 3).
- The contact pairs against the contact objects (the same law and geometry give the same force, to round-off).
- The analytic tests of [internals/contactFriction.md](../internals/contactFriction.md) with the module.
- Granular benchmarks: the model of `generalContactSpheresPerf.py` (spheres in a box) with 1, 4, 8 threads and on the
  GPU, compared with GeneralContact for time and result statistics (not trajectories, which are chaotic); a
  mesh-heavy one (spheres in a drum of triangles); a stack of boxes at rest (sleeping, the bristle stiffness); an
  angle-of-repose test; a periodic shear cell.
- Memory: bytes per particle and per contact reported by the benchmark, as a quantity to keep small.
- Determinism: the same result for 1 and 8 threads, bitwise.
- Restart: a rejected step restores the state exactly.
- SPH: a dam break against the published front position; lidar: rays against analytic distances.
- Terrain: the tests of 12.1 and 12.3.

## 15. The issues of GeneralContact taken over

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
| #937 | draw the contact forces | 13 |
| #1764 | pickle | 13 |
| #1894 | bounding boxes inflated by the velocity times the step size, updated less often | 4 |
| #1896 | freeze the bins of resting objects, reactivate at the boundary | 4 |
| #608 | recommended step size of ObjectContactCoordinate | 7 |
| #737 | switching close to the end of a step without step reduction | 7 |
| #1008 | resolution of switching, correction of the integral of discontinuous forces | 7 |
| #1415 | a flag for the step size recommendation of a spring-damper: off, automatic, a value | resolved without a flag: the step to the switch, under `useRecommendedStepSize` |

## 16. Roadmap

1. The design decided (this note, the open questions below) - RG18.3.
2. Contact primitives: the existing kernels made templated and allocation-free, the sphere, capsule, convex and
   triangle pairs with their unit tests; the SDF primitive.
3. Shapes and broad phase in structure of arrays, CPU parallel: spheres and static meshes; the Morton sort, the
   linear octree and the LBVH; the benchmark against GeneralContact (search only).
4. Narrow phase and the laws for spheres and triangles, explicit integration; determinism; the particle arrays with
   virtual nodes (section 10) for mass points and spheres.
5. Implicit integration: post-Newton state, Jacobians, state of a step, step size recommendation.
6. More shapes: the primitives and convex bodies of RG9.12/RG9.13, SDF, then beam surfaces and flexible meshes.
7. The laws of section 6: Hertz, restitution, bristles, rolling and drilling, adhesion, bonds.
8. Serialization, sensors, visualization.
9. Boundaries (section 9): periodic, moving walls, sources and sinks, counters.
10. GPU kernels of the stages (CUDA), the particle integrator on the device, with the explicit solver of RG14 later.
11. Terrain: the height field with the Bekker-Wong law (12.1), the cutting force (12.3, phase 1 may come first, it is
    Python only), material transport (12.4); tracks and the excavator (12.5).
12. SPH and ray casting (section 11).
13. Sleeping and the other optimizations, measured.

## 17. Open questions

1. A module per system (`mbs.AddContactModule`) as GeneralContact, or contact items of a new category that the
   system collects?
2. The linear octree as the default broad phase for particles and the LBVH for meshes, both from one Morton sort - or
   one structure for all?
3. Mesh-mesh contact: by triangles (simple, many points), by convex decomposition, or by signed distance fields?
4. Does the GPU path compute only the forces for a CPU solver, or only run with a GPU solver (RG14) or the module's
   own particle integrator? With an implicit solver of the regular bodies: the particles staggered (explicit inside
   the step) or part of the implicit system?
5. Bitwise determinism across thread counts as a requirement (costs a sort), or only to a tolerance?
6. How long does GeneralContact stay - frozen until the new module covers its cases, then deprecated?
7. Particle pools for sources and sinks (a fixed maximum count, inactive particles parked), or a system whose
   coordinate count may change between steps (a larger change of the solvers)?
8. GPU backend: CUDA first with HIP from the same source, as proposed in 8.1, or a portable layer (SYCL, Kokkos) at
   the cost of a heavy dependency?
9. The GPU extension as a separate optional wheel (`exudyn-gpu`) or a build flag of the main wheel?
10. Terrain: the height field of 12.1 only inside the module, or also usable alone (a vehicle on soil without the
    rest of the module)? The road grid of tireRoad.md and this grid as one implementation (proposed: yes).
11. Python modules: `exudyn.contact` (replacing `exudyn.particles`) and `exudyn.terrain`, or one module?
