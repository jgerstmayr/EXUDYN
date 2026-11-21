# MarkerSuperElementRigid on large rotations

A design note of revision2026c step RG22.2 (#3451): the rotation and the rotation Jacobian of `MarkerSuperElementRigid`,
studied on the nonlinear tetrahedra (`ObjectSolidFEM`), which have no reference frame, so that the whole rotation of an
interface goes through the marker. The study script is `tools/benchmarks/markerSuperElementRigidStudy.py`.

## 1. The question of #3451

The Jacobian of the rotation leaves out the tangent operator `TexpSO3` with `useAlternativeApproach = False`, while the
angular velocity applies it (`GetAccessFunctionSuperElement` in `CObjectBody.cpp` and `CObjectFFRFreducedOrder.cpp`
applies `rotTangentCorrection` only with `useAlternativeApproach`). On `ObjectFFRFreducedOrder` the marker rotation is
relative to the floating frame and small, so `TexpSO3` is close to the identity; on a superelement without a frame the
marker rotation is the whole rotation of the interface. The maintainer (2026-11-12) deferred the analysis until the
tetrahedra exist, to compare a fully nonlinear model; on 2026-11-19 asked to check the approach of ABAQUS.

## 2. What the marker computes

With the weights $w_i$, the reference positions $\mathbf{X}_i$ of the mesh nodes relative to their weighted mean and
the displacements $\mathbf{u}_i$:

- standard approach: $\boldsymbol{\theta}_m = \sum_i w_i \mathbf{X}_i \times \mathbf{u}_i / \sum_i w_i |\mathbf{X}_i|^2$;
- alternative approach (the default): $\boldsymbol{\theta}_m = \mathbf{W}^{-1} \sum_i w_i \mathbf{X}_i \times \mathbf{u}_i$,
  $\mathbf{W} = -\sum_i w_i \tilde{\mathbf{X}}_i \tilde{\mathbf{X}}_i$, and the angular velocity and the rotation
  Jacobian the same with the velocities;
- the rotation matrix $\exp(\boldsymbol{\theta}_m)$, the angular velocity with $\mathbf{T}_{\exp}$ for
  `rotationsExponentialMap = 2`.

Both are linearizations about the reference configuration: the positions $\mathbf{X}_i$ and the weighting matrix are
those of the reference geometry, at every rotation.

## 3. Measured: a cantilever with an end moment

`ObjectSolidFEM`, TET10, $L = 1$, square $0.05 \times 0.05$, 40 x 2 x 2 cells, $E = 10^7$, $\nu = 0$, clamped at
$x = 0$; the marker on the nodes of the end face (weights by area), `LoadTorqueVector` $M = \varphi E I / L$, which bends
the beam into a circular arc with the end rotation $\varphi$ (elastica). The rotation of the end face is the best-fit
rotation of its nodes; 20 static load steps.

| $\varphi$ | end face, alternative | of $\varphi$ | marker rotation | end face, standard | of $\varphi$ |
|---|---|---|---|---|---|
| 0.1 | 0.1015 | 1.015 | 0.1013 | 0.0509 | 0.509 |
| 0.5 | 0.4607 | 0.921 | 0.4486 | 0.2476 | 0.495 |
| 1.0 | 0.7595 | 0.760 | 0.7078 | 0.4602 | 0.460 |
| $\pi/2$ | 0.9619 | 0.612 | 0.8622 | 0.6490 | 0.413 |
| 2.5 | 1.1441 | 0.458 | 0.9892 | 0.8604 | 0.344 |

- **Alternative approach**: right for small rotations; beyond, the moment loses its effect - the end face reaches 92
  percent of the elastica at 0.5 rad, 61 percent at $\pi/2$ -, and the rotation of the marker lags behind that of the
  face it is attached to (0.86 against 0.96 at $\pi/2$). The moment acts through the rotation Jacobian of the
  reference geometry, which for a turned interface is the angular velocity of a node set that is not there; roughly,
  the moment is scaled by $\cos\varphi$.
- **Standard approach**: half the rotation already at 0.1 rad. $\sum w_i |\mathbf{X}_i|^2$ is the polar moment of the
  node set; for the bending of a plane face the moment of inertia about the bending axis is half of it. The standard
  approach is right only for a node set of isotropic inertia (and for the rotation about the normal of a plane face).
- `rotationsExponentialMap` 0 and 2 give the same face rotation; the Newton steps rise from 3 to 5 per load step.

So the tangent operator of #3451 is not what limits the marker on large rotations: it is the reference geometry in the
rotation and in the Jacobian.

## 4. ABAQUS

The distributing coupling of ABAQUS (`*COUPLING`, `*DISTRIBUTING`, the RBE3 of NASTRAN; Theory Guide, *Distributing
coupling constraints*) has the reference node with displacements and rotations, the coupling nodes with displacements
only, and weight factors of which only the ratios matter; the forces are distributed so that the reference node moves
as a rigid body with the weights as masses - the alternative approach of Exudyn. For finite rotations it measures the
rotation of the coupling nodes incrementally: from the mid-increment positions and the mid-increment inertia tensor a
spin of the increment, turned into an incremental finite rotation by the formula of Hughes and Winget, accumulated over
the increments. The stiffness is the linearization for infinitesimal increments.

This makes sense: the inertia tensor and the positions are those of the current geometry, so a rigid rotation of any
size is reproduced and the moment is work-conjugate to it. The price is a rotation that depends on the path (a stored
rotation per marker, updated at each converged step, and a dependence on the step size for a deforming node set).

## 5. A path-independent equivalent: the best-fit rotation

The rotation $\mathbf{R}$ of the polar decomposition $\mathbf{H} = \mathbf{R}\mathbf{S}$ of
$\mathbf{H} = \sum_i w_i (\mathbf{x}_i - \bar{\mathbf{x}}) \mathbf{X}_i^{\mathrm{T}}$ (the best fit of a rotation to the
nodes in the weighted least-squares sense, Kabsch) has the exact rate

$$
  \boldsymbol{\omega} = \left(\mathrm{tr}(\mathbf{S})\,\mathbf{I} - \mathbf{R}\mathbf{S}\mathbf{R}^{\mathrm{T}}\right)^{-1}
  \sum_i w_i\, (\mathbf{R}\mathbf{X}_i) \times (\dot{\mathbf{x}}_i - \dot{\bar{\mathbf{x}}}) ,
$$

checked against differences of $\mathbf{R}$ for a rotation of 2.2 rad and a deformation, to 6e-11 (study, part 2). It
follows from the skew part of $\dot{\mathbf{H}}\mathbf{R}^{\mathrm{T}} = \tilde{\boldsymbol{\omega}}\mathbf{R}\mathbf{S}
\mathbf{R}^{\mathrm{T}} + \mathbf{R}\dot{\mathbf{S}}\mathbf{R}^{\mathrm{T}}$. In the reference configuration
$\mathbf{R} = \mathbf{I}$ and $\mathbf{S} = \sum_i w_i \mathbf{X}_i\mathbf{X}_i^{\mathrm{T}}$, and the formula is the
alternative approach: the best-fit rotation is its generalization to finite rotations, with the reference positions
turned by $\mathbf{R}$ and the weighting matrix of the stretched node set.

- the rotation matrix of the marker is $\mathbf{R}$, its angular velocity $\boldsymbol{\omega}$, its rotation Jacobian
  $\left(\mathrm{tr}(\mathbf{S})\mathbf{I} - \mathbf{R}\mathbf{S}\mathbf{R}^{\mathrm{T}}\right)^{-1}\sum_i w_i
  \widetilde{\mathbf{R}\mathbf{X}_i}\,(\mathbf{J}_i - \bar{\mathbf{J}})$ - the angular velocity is the rate of the
  rotation, exactly, so joints and loads on the marker are consistent;
- no history, no dependence on the path; one 3 x 3 polar decomposition per evaluation (an SVD or the iteration of
  Higham), with a sign for a reflection; the same quantities as ABAQUS for a rigid node set;
- on `ObjectFFRFreducedOrder` and `ObjectFFRF` the same formulas in the floating frame, where $\mathbf{R}$ is close
  to the identity; for the precomputed modes (`precomputeMarkerModes`) $\mathbf{H}$ is a weighted sum of the modes as
  well, so the cost stays independent of the number of mesh nodes;
- the derivative of the rotation Jacobian (for the joints, `JacobianDerivative` types) changes with it; analytic later,
  numerical first;
- the tangent operator question of #3451 disappears: there is no rotation vector to which $\mathbf{T}_{\exp}$ applies.

## 6. Questions to the maintainer, with recommendations

1. The best-fit rotation as a new mode of the marker: replace the two approaches by a parameter
   `rotationMode` (`Standard`, `Alternative`, `BestFit`), default `BestFit` - recommended, the alternative approach
   being its small-rotation limit - or keep `useAlternativeApproach` and add a flag?
2. `useAlternativeApproach` and `rotationsExponentialMap`, public since long before 1.11: deprecated with a period
   (recommended) or kept as they are?
3. The standard approach: kept, with its limit stated in the description (half the rotation of a bent plane face), or
   deprecated? Recommended: deprecated with the parameters of question 2; it is wrong for most node sets.
4. A best-fit `MarkerSuperElementRigid` for large rotations is also the interface of a frame-less superelement to
   joints and contact - should RG22.2 include a test against the elastica and against a rigid rotation of any size
   (recommended), and the comparison with `ObjectFFRFreducedOrder` under a large rigid rotation of the frame?

## 7. Sub-steps, after the decision

1. The best-fit rotation in `CObjectSuperElement` (the base-class sums over the mesh nodes) and in
   `ObjectFFRFreducedOrder` (the modal sums): rotation, angular velocity, position and rotation Jacobians.
2. The marker parameter and the description; the deprecation of question 2.
3. Tests: the elastica of Section 3 within the discretization error for rotations up to $\pi$; a rigid rotation of a
   node set of any size reproduced exactly; the Jacobian against differences; the existing tests of the marker
   unchanged within the small-rotation difference.

## 8. Measured: the experimental mode on beams of ObjectFFRFreducedOrder (#3606, RG22.2.1)

The best-fit rotation is built as `useAlternativeApproach = 2` (an index now; 0 and 1 as before). It is computed from
the sums over the mesh nodes - in `CObjectSuperElement`, and in `ObjectFFRFreducedOrder` without the precomputed marker
modes, since the rotation is not linear in the modal coordinates. The polar decomposition takes the eigenvectors of
$\mathbf{H}^{\mathrm{T}}\mathbf{H}$ by Jacobi rotations (only square roots, portable), so a plane node set (rank 2)
works. The angular velocity and the rotation Jacobian are those of Section 5; the local angular velocity of the marker
is turned by $\mathbf{R}^{\mathrm{T}}$.

- The cantilever of Section 3 with the moment on the end face: the end face reaches 1.020 of the elastica at 0.5
  rad, 1.021 at 1 rad, 1.023 at $\pi/2$, 1.028 at 2.5 rad, 1.032 at 3 rad (the alternative approach: 0.92, 0.76,
  0.61, 0.46), 3 to 5 Newton steps per load step - the Jacobian is consistent.
- The test model `python/TestModels/markerSuperElementRigidBeamTest.py`: boxes of $0.2 \times 0.2$ (TET10, cells of
  0.1), $E = 10^7$, $\nu = 0.3$, $\rho = 1000$, each box an `ObjectFFRFreducedOrder` with RBE3 Hurty-Craig-Bampton modes
  (6 static modes of its second interface, 8 eigen modes), connected by `GenericJoint` on the markers; the reference
  one mesh of `ObjectSolidFEM` with the same clamp and load on best-fit markers; the load rises within a tenth of the
  first period; generalized-$\alpha$ with $\rho_\infty = 0.8$, 100 steps per period. The tip difference to the
  reference in the first period / the largest over four periods (m), and the largest tip displacement in the last
  period over that in the first, of 100 periods:

| setup | standard (0) | alternative (1) | best fit (2) |
|---|---|---|---|
| straight, $L = 2$, 2 boxes; tip rotation 0.4 rad bending, 0.15 rad twist (linear) | 0.61 / 1.03; 0.97 | 0.086 / 0.17; 0.97 | 0.23 / 0.85; 0.99 |
| straight, 4 boxes | 0.85 / 1.00; 0.85 | 0.22 / 0.60; 1.00 | 0.12 / 0.13; 1.00 |
| straight, 5 boxes (20 periods) | - | - / 0.84; 0.84 | - / 0.45; 1.00 |
| L shape, legs 1.2, 2 boxes, out-of-plane tip force | 0.56 / 0.82; 0.88 | 0.14 / 1.43; **the solver fails at 6.4 s** | 0.16 / 0.37; 0.99 |
| straight, 2 boxes, load factor 0.05 | 0.036 (one period) | 0.0052 | 0.0051 |

The tip displacement amplitude is about 1.2 m (straight) and 0.9 m (L shape).

- At small loads the alternative approach and the best fit agree (0.0052 and 0.0051 m), both about 9 percent of the
  amplitude from the reference - the error of the cut into two boxes with RBE3 interfaces against one continuous mesh,
  not of the marker (Section 9.1). The standard approach is off already there (half the rotation of a plane face, Section 3).
- At large deflection the comparison is not uniform: with 2 boxes the alternative approach is closer to the reference,
  with 4 boxes the best fit, which also changes least between 4 and 2 boxes over four periods; with 5 boxes both drift in
  phase. The best fit keeps its amplitude over 100 periods in every setup; the alternative approach loses 16 percent in
  20 periods with 5 boxes, and in the L shape it gains amplitude and fails after 3.6 periods.
- An interpretation, not yet checked: a linear modal body represents the rotation of a face by the linearized rotation
  $\boldsymbol{\theta}$ of its displacements, which the alternative approach takes as $\exp(\boldsymbol{\theta})$; the
  best fit of the same displacements is $\arctan$ of it, with a stretch. Each fits a different reading of the linear
  body, so neither is exact for a box that bends by more than about 0.2 rad; the best fit is the rotation that does
  work with the moment, which may be why it is the stable one.
- Cost: the best fit sums over the nodes of the face and decomposes in every evaluation, 4 to 7 times the time of the
  alternative approach on these models (22 s against 5 s for 100 periods of 2 boxes).

## 9. The study of the interfaces of ObjectFFRFreducedOrder (#3611, RG22.2.2)

The script `tools/benchmarks/markerSuperElementRigidInterfaceStudy.py` compares the marker modes on bodies of
`ObjectFFRFreducedOrder` (Hurty-Craig-Bampton modes: the static modes of the interfaces, 8 eigen modes) with a reference
of nonlinear TET10 meshes (`ObjectSolidFEM`), at eight levels of deformation, over 2 periods against the reference and
over 100 periods for the stability.

**Setups** ($E = 10^7$, $\nu = 0.3$, $\rho = 1000$; each of two parts one body):

| setup | parts | interfaces | joint between the parts | modes |
|---|---|---|---|---|
| beam | 2 boxes $1 \times 0.2 \times 0.2$ (block mesh, cells 0.1) | flat, square | `GenericJoint`, rigid | RBE3 |
| beamRBE2 | the same | the same | the same | RBE2 |
| tube | 2 tubes, $r_o = 0.1$, $r_i = 0.06$, length 1 (NGsolve) | flat, annular | rigid | RBE3 |
| Lshape | 2 legs of 1.2, square 0.2, the second along $y$ | flat, square; the joint on the side face of the first leg | rigid | RBE3 |
| hinge | 2 lapped plates $1 \times 0.2 \times 0.1$ with an eye (NGsolve) | the cylinder surfaces of the eyes (about 300 nodes) | revolute (`GenericJoint`, axis free) with a torsional spring | RBE3 |
| hingeRBE2 | the same | the same | the same | RBE2 |

- **The reference is cut like the reduced model**: the same two meshes, the same joints. An RBE3 interface of the
  reference is a best-fit `MarkerSuperElementRigid` on the mesh; an RBE2 interface is a light rigid body (a cube of
  0.05) on which every node of the interface sits by a spherical joint - the joints, the clamp, the load and the sensor
  act on that body.
- **The load** rises within a tenth of the first period: a tip force (bending) and a torque (twist, $0.375$ of the
  bending rotation; not in the L shape, whose force twists the first leg). The torque is a couple of two forces of
  constant direction at two points of the tip interface 0.1 apart - the translations of `localHT`, which turn with the
  interface (RG22.2.9) -, so that the load is conservative. The level is the linear static tip rotation of the
  load: 0.01, 0.03, 0.1, 0.2, 0.3, 0.5, 0.7, 1 rad (the hinges 0.01, 0.1, 0.3, 1).
- generalized-$\alpha$, $\rho_\infty = 0.8$, 100 steps per period; the variants: 0 standard, 1 alternative (with the
  consistent tangent operator, Section 9.2), 2 the best fit from the modal matrices (#3612), 2n the best fit from the
  mesh nodes (`precomputeMarkerModes = False`, for the cost).
- **The material of the reference** is `MaterialSolidBasic` (Saint Venant-Kirchhoff). Where it fails - it loses
  stability in compression below a principal stretch of $1/\sqrt{3}$ - the reference is run again with
  `MaterialSolidNeoHooke` of the same $E$ and $\nu$, marked (NH) in the tables. Both agree for small strains (the
  static tip rotations of the beam within 0.6 percent up to level 1), so the levels stay comparable; the reduced
  models are linear in their modes anyway.

### 9.1 What changed the setup

- **An uncut reference measures the cut, not the marker.** Against one continuous mesh, the alternative approach and the
  best fit of the 2-box beam differ by 13 percent of the amplitude already at level 0.01 (the 9 percent of Section 8);
  the reduced model of the same single mesh (clamp and tip only) by 0.9 percent; against the cut reference 0.3 percent.
  The two RBE3 faces of a cut let the section warp, which one continuous mesh does not.
- **A `LoadTorqueVector` of constant direction does work on a body that turns about two axes**: with it, the
  amplitude of the tube at level 0.1 grows by 1.3 (standard), 1.4 (alternative), 2.8 (best fit) in 100 periods; without
  the torque, or with the couple, it does not grow in any mode.
- **The standard approach transmits half the bending rotation of a flat face** (Section 3): clamped alone it is right
  (0.9 percent at level 0.01), but where the rotation of a face passes a joint, the beam is about 1.8 times too stiff
  (error 93 percent at level 0.01).

### 9.2 The tangent operator of the alternative approach (#3451)

The rotation of the alternative approach is $\mathbf{A}\exp(\boldsymbol{\theta})$, with $\boldsymbol{\theta}$ linear
in the modal coordinates. With `rotationsExponentialMap = 2` (the default) the angular velocity in the frame is
$\mathbf{T}_{\exp}(\boldsymbol{\theta})\,\dot{\boldsymbol{\theta}}$ - but the angular velocity of
$\exp(\boldsymbol{\theta})$, expressed in the frame, is $\mathbf{T}_{\exp}(\boldsymbol{\theta})^{\mathrm{T}}
\dot{\boldsymbol{\theta}}$. Measured on the tip face of the beam at random modal coordinates, the angular velocity of
the marker against the central difference of its rotation matrix:

| rotation of the face (rad) | `rotationsExponentialMap = 2` | 3 ($\mathbf{T}_{\exp}^{\mathrm{T}}$) | 4 | best fit |
|---|---|---|---|---|
| 0.02 - 0.04 | 0.020 | 2e-12 | 9e-5 | 1e-10 |
| 0.11 - 0.27 | 0.25 | 8e-12 | 3e-3 | 3e-11 |
| 0.26 - 0.81 | 0.74 | 6e-12 | 6e-3 | 1e-10 |

(relative error; the face rotation differs per row since each run draws its own coordinates). So the angular velocity
and the rotation Jacobian of the default are not the rate of its rotation, in first order of the rotation: the
reaction moment of a joint on the marker does work. This is what makes the alternative approach fail:

- beam level 0.3: the amplitude grows from 0.89 to 1.73 m in 70 periods, Newton fails at 72 - the same with the whole
  Jacobian by numerical differentiation (`doSystemWideDifferentiation`), so it is in the equations, not in the Jacobian;
- beamRBE2 level 1: Newton fails at 15 periods with 610 iterations per step; with the numerical Jacobian it runs all 100
  periods at 9 iterations - here the analytic Jacobian fails first;
- with the transposed operator (1t) all of these run 100 periods at 8 to 9 Newton iterations per step, the amplitude
  constant.

The consistent operator (1t) became the alternative approach (decided below, #3613); the tables of Section 9.3 have it
as variant 1.

### 9.3 Results

Generated by `... report <folder>`; error: the largest distance of the tip from the reference over the first period
and over 2 periods, relative to the largest tip displacement of the reference; amplitude: the largest tip displacement
in the last period over that in the first, of 100 periods (below 1 also by the beat of bending and twist); failed: the
period at which Newton failed; times on 8 to 14 parallel runs (to compare within a row only), 2n for 10 periods.

**Lshape**: period 1.783 s, reference nodes 625 + 625, modes 14 + 14, interface nodes clamp 25, j1 25, tip 25

| level | tip rotation of the reference | error 2 periods: 0 / 1 / 2 | first period: 0 / 1 / 2 | amplitude after 100 periods: 0 / 1 / 2 | time (s): ref / 0 / 1 / 2 / 2n | Newton per step: ref / 0 / 1 / 2 |
|---|---|---|---|---|---|---|
| 0.01 | 0.017 | 0.869 / 0.003 / 0.003 | 0.683 / 0.002 / 0.001 | 0.956 / 0.990 / 0.993 | 4.3 / 1.8 / 2.1 / 2.5 / 2.0 | 4.71 / 4.57 / 5.54 / 5.61 |
| 0.03 | 0.051 | 0.867 / 0.010 / 0.009 | 0.682 / 0.006 / 0.004 | 0.908 / 0.992 / 0.988 | 5.1 / 2.2 / 2.3 / 2.9 / 2.3 | 5.87 / 5.51 / 6.28 / 6.35 |
| 0.1 | 0.168 | 0.858 / 0.034 / 0.040 | 0.678 / 0.020 / 0.020 | 0.996 / 0.954 / 0.970 | 7.3 / 2.6 / 2.8 / 3.4 / 2.5 | 7.00 / 6.53 / 6.96 / 6.98 |
| 0.2 | 0.331 | 0.839 / 0.069 / 0.120 | 0.669 / 0.040 / 0.062 | 0.992 / 0.927 / 0.925 | 9.5 / 3.0 / 3.2 / 3.7 / 2.7 | 7.64 / 6.97 / 7.36 / 7.25 |
| 0.3 | 0.484 | 0.815 / 0.103 / 0.215 | 0.657 / 0.061 / 0.115 | 0.930 / 0.911 / 0.869 | 11.4 / 3.3 / 3.6 / 4.1 / 2.8 | 7.96 / 7.19 / 7.58 / 7.42 |
| 0.5 | 0.750 | 0.755 / 0.162 / 0.357 | 0.626 / 0.102 / 0.212 | 0.876 / 0.909 / 0.961 | 14.8 / 3.7 / 4.0 / 4.7 / 2.9 | 7.78 / 7.53 / 7.82 / 7.84 |
| 0.7 | 0.965 | 0.682 / 0.204 / 0.429 | 0.589 / 0.144 / 0.280 | 0.944 / 0.926 / 0.974 | 15.0 / 3.9 / 4.5 / 5.0 / 3.1 | 7.79 / 7.77 / 8.04 / 8.22 |
| 1 | 1.206 | 0.559 / 0.284 / 0.480 | 0.531 / 0.207 / 0.336 | 0.937 / 1.001 / 0.989 | 18.5 / 4.4 / 4.6 / 5.3 / 3.2 | 8.35 / 8.07 / 8.28 / 8.58 |

**beam**: period 1.238 s, reference nodes 525 + 525, modes 14 + 14, interface nodes clamp 25, j1 25, tip 25

| level | tip rotation of the reference | error 2 periods: 0 / 1 / 2 | first period: 0 / 1 / 2 | amplitude after 100 periods: 0 / 1 / 2 | time (s): ref / 0 / 1 / 2 / 2n | Newton per step: ref / 0 / 1 / 2 |
|---|---|---|---|---|---|---|
| 0.01 | 0.023 | 0.932 / 0.002 / 0.002 | 0.642 / 0.002 / 0.002 | 0.759 / 0.991 / 0.987 | 5.9 / 2.7 / 3.2 / 3.6 / 3.1 | 5.62 / 5.00 / 5.42 / 5.44 |
| 0.03 | 0.068 | 0.932 / 0.007 / 0.007 | 0.641 / 0.007 / 0.007 | 0.761 / 0.899 / 0.892 | 7.5 / 3.1 / 3.4 / 4.3 / 3.4 | 5.96 / 5.67 / 6.17 / 6.21 |
| 0.1 | 0.225 | 0.929 / 0.023 / 0.060 | 0.634 / 0.023 / 0.032 | 0.749 / 0.848 / 0.864 | 10.5 / 3.9 / 4.5 / 4.8 / 3.8 | 6.89 / 6.66 / 7.20 / 7.18 |
| 0.2 | 0.443 | 0.921 / 0.047 / 0.199 | 0.618 / 0.043 / 0.102 | 0.877 / 0.989 / 0.989 | 14.7 / 4.4 / 4.5 / 5.2 / 4.2 | 7.64 / 7.29 / 7.77 / 7.49 |
| 0.3 | 0.645 | 0.899 / 0.076 / 0.347 | 0.592 / 0.062 / 0.173 | 0.976 / 0.987 / 0.995 | 14.2 / 4.3 / 5.1 / 5.9 / 4.5 | 7.96 / 7.64 / 8.16 / 7.93 |
| 0.5 | 0.990 | 0.799 / 0.175 / 0.560 | 0.550 / 0.105 / 0.296 | 0.986 / 0.986 / 0.995 | 14.2 / 5.1 / 6.1 / 6.3 / 4.8 | 7.59 / 8.18 / 8.65 / 8.41 |
| 0.7 (NH) | 1.247 | 0.695 / 0.161 / 0.550 | 0.488 / 0.138 / 0.315 | 0.850 / 0.997 / 1.019 | 20.2 / 5.6 / 6.3 / 6.8 / 5.0 | 8.67 / 8.48 / 8.93 / 8.57 |
| 1 (NH) | 1.524 | 0.538 / 0.259 / 0.597 | 0.448 / 0.192 / 0.352 | 0.855 / 0.998 / 1.023 | 31.8 / 6.3 / 6.1 / 6.7 / 5.1 | 9.98 / 8.85 / 8.79 / 8.64 |

**beamRBE2**: period 1.238 s, reference nodes 525 + 525, modes 14 + 14, interface nodes clamp 25, j1 25, tip 25

| level | tip rotation of the reference | error 2 periods: 0 / 1 / 2 | first period: 0 / 1 / 2 | amplitude after 100 periods: 0 / 1 / 2 | time (s): ref / 0 / 1 / 2 / 2n | Newton per step: ref / 0 / 1 / 2 |
|---|---|---|---|---|---|---|
| 0.01 | 0.019 | 0.919 / 0.024 / 0.024 | 0.666 / 0.011 / 0.011 | 0.963 / 1.010 / 1.010 | 3.4 / 2.5 / 2.6 / 3.3 / 2.4 | 4.83 / 4.87 / 4.49 / 4.57 |
| 0.03 | 0.057 | 0.918 / 0.024 / 0.028 | 0.666 / 0.011 / 0.013 | 0.981 / 0.948 / 0.951 | 4.3 / 3.0 / 3.4 / 4.0 / 2.9 | 4.47 / 5.56 / 5.76 / 5.97 |
| 0.1 | 0.188 | 0.915 / 0.024 / 0.065 | 0.660 / 0.020 / 0.032 | 0.974 / 0.834 / 1.000 | 7.0 / 3.6 / 4.2 / 4.8 / 3.8 | 6.25 / 6.49 / 7.04 / 7.02 |
| 0.2 | 0.374 | 0.907 / 0.038 / 0.170 | 0.644 / 0.038 / 0.086 | 0.881 / 0.851 / 0.961 | 10.1 / 4.1 / 4.9 / 5.4 / 4.2 | 6.91 / 7.09 / 7.64 / 7.43 |
| 0.3 | 0.551 | 0.897 / 0.058 / 0.283 | 0.621 / 0.055 / 0.149 | 0.785 / 0.887 / 0.978 | 11.6 / 4.3 / 5.3 / 5.8 / 4.4 | 7.58 / 7.48 / 8.11 / 7.80 |
| 0.5 | 0.843 | 0.851 / 0.105 / 0.478 | 0.570 / 0.083 / 0.245 | 0.757 / 0.947 / 0.990 | 12.9 / 4.9 / 6.1 / 6.3 / 4.7 | 6.97 / 8.00 / 8.56 / 8.21 |
| 0.7 | 1.098 | 0.751 / 0.157 / 0.586 | 0.533 / 0.114 / 0.317 | 0.873 / 0.947 / 0.993 | 14.3 / 5.3 / 6.7 / 6.9 / 4.8 | 7.79 / 8.36 / 8.78 / 8.49 |
| 1 | 1.387 | 0.656 / 0.241 / 0.628 | 0.483 / 0.161 / 0.364 | 0.990 / 0.976 / 1.000 | 22.6 / 5.9 / 6.7 / 7.0 / 4.8 | 8.99 / 8.72 / 8.92 / 8.49 |

**hinge**: period 2.006 s, reference nodes 1855 + 2001, modes 14 + 14, interface nodes clamp 35, eyeA 296, eyeB 300, tip 35

| level | tip rotation of the reference | error 2 periods: 0 / 1 / 2 | first period: 0 / 1 / 2 | amplitude after 100 periods: 0 / 1 / 2 | time (s): ref / 0 / 1 / 2 / 2n | Newton per step: ref / 0 / 1 / 2 |
|---|---|---|---|---|---|---|
| 0.01 | 0.025 | 0.752 / 0.002 / 0.003 | 0.463 / 0.002 / 0.002 | 0.994 / 1.003 / 0.999 | 163.0 / 2.8 / 3.1 / 4.6 / 36.7 | 5.16 / 4.39 / 4.65 / 4.66 |
| 0.1 | 0.249 | 0.749 / 0.025 / 0.083 | 0.455 / 0.023 / 0.043 | 0.965 / 0.999 / 0.989 | 1010.3 / 3.4 / 4.4 / 7.2 / 70.3 | 7.23 / 6.38 / 6.62 / 6.50 |
| 0.3 | 0.699 | 0.664 / 0.091 / 0.360 | 0.401 / 0.064 / 0.188 | 0.977 / 0.973 / 0.987 | 2229.9 / 3.4 / 4.8 / 8.4 / 100.2 | 7.89 / 7.39 / 8.10 / 7.79 |
| 1 | 1.594 | 0.396 / 0.356 / 0.586 | 0.359 / 0.210 / 0.370 | 1.032 / 0.994 / 1.017 | 6503.7 / 5.5 / 6.7 / 12.3 / 116.7 | 11.12 / 8.39 / 8.62 / 8.54 |

**hingeRBE2**: period 2.006 s, reference nodes 1855 + 2001, modes 14 + 14, interface nodes clamp 35, eyeA 296, eyeB 300, tip 35

| level | tip rotation of the reference | error 2 periods: 0 / 1 / 2 | first period: 0 / 1 / 2 | amplitude after 100 periods: 0 / 1 / 2 | time (s): ref / 0 / 1 / 2 / 2n | Newton per step: ref / 0 / 1 / 2 |
|---|---|---|---|---|---|---|
| 0.01 | 0.023 | 0.796 / 0.050 / 0.051 | 0.486 / 0.023 / 0.023 | 0.986 / 1.008 / 1.011 | 53.6 / 2.5 / 3.2 / 4.6 / 37.1 | 4.71 / 4.19 / 4.59 / 4.55 |
| 0.1 | 0.231 | 0.773 / 0.062 / 0.119 | 0.476 / 0.029 / 0.056 | 0.980 / 1.015 / 1.006 | 178.6 / 4.2 / 5.0 / 7.6 / 76.7 | 6.89 / 6.34 / 6.49 / 6.43 |
| 0.3 | 0.647 | 0.700 / 0.125 / 0.396 | 0.430 / 0.067 / 0.199 | 0.997 / 0.987 / 0.980 | 316.0 / 5.3 / 7.2 / 10.7 / 114.7 | 7.75 / 7.26 / 7.94 / 7.64 |
| 1 | 1.521 | 0.419 / 0.406 / 0.642 | 0.357 / 0.206 / 0.358 | 0.998 / 1.009 / 1.036 | 887.4 / 8.2 / 9.6 / 16.4 / 171.6 | 10.10 / 8.35 / 8.57 / 8.56 |

**tube**: period 1.226 s, reference nodes 5612 + 5612, modes 14 + 14, interface nodes clamp 87, j1 87, tip 87

| level | tip rotation of the reference | error 2 periods: 0 / 1 / 2 | first period: 0 / 1 / 2 | amplitude after 100 periods: 0 / 1 / 2 | time (s): ref / 0 / 1 / 2 / 2n | Newton per step: ref / 0 / 1 / 2 |
|---|---|---|---|---|---|---|
| 0.01 | 0.020 | 0.948 / 0.002 / 0.002 | 0.653 / 0.002 / 0.002 | 1.000 / 0.995 / 0.996 | 83.2 / 2.2 / 2.6 / 3.4 / 7.9 | 5.82 / 4.02 / 4.94 / 5.21 |
| 0.03 | 0.059 | 0.947 / 0.006 / 0.006 | 0.652 / 0.006 / 0.006 | 0.988 / 0.854 / 0.868 | 104.3 / 2.8 / 3.2 / 3.9 / 9.3 | 6.80 / 5.02 / 5.89 / 6.00 |
| 0.1 | 0.196 | 0.946 / 0.020 / 0.047 | 0.649 / 0.020 / 0.025 | 0.839 / 0.966 / 0.998 | 173.0 / 3.3 / 3.7 / 4.5 / 11.5 | 7.22 / 6.33 / 7.05 / 7.02 |
| 0.2 | 0.387 | 0.941 / 0.039 / 0.157 | 0.637 / 0.039 / 0.083 | 0.759 / 0.932 / 0.948 | 259.7 / 4.0 / 4.5 / 5.1 / 12.9 | 7.93 / 7.09 / 7.63 / 7.47 |
| 0.3 | 0.564 | 0.936 / 0.063 / 0.295 | 0.621 / 0.056 / 0.152 | 0.931 / 0.954 / 0.964 | 309.0 / 3.9 / 4.5 / 5.2 / 13.0 | 8.42 / 7.46 / 8.13 / 7.82 |
| 0.5 | 0.876 | 0.887 / 0.135 / 0.500 | 0.576 / 0.091 / 0.268 | 0.875 / 0.911 / 0.986 | 376.0 / 4.7 / 5.5 / 6.1 / 14.2 | 8.38 / 7.96 / 8.58 / 8.27 |
| 0.7 | 1.132 | 0.807 / 0.244 / 0.636 | 0.556 / 0.137 / 0.352 | 0.911 / 1.002 / 1.006 | 418.1 / 4.5 / 5.7 / 6.1 / 14.3 | 8.94 / 8.29 / 8.89 / 8.50 |
| 1 (NH) | 1.707 | 0.874 / 0.750 / 0.862 | 0.874 / 0.750 / 0.862 | 1.019 / 0.975 / 0.999 | 947.0 / 4.9 / 5.1 / 5.9 / 13.9 | 39.18 / 8.65 / 9.14 / 8.81 |

The Saint Venant-Kirchhoff reference fails at levels 0.7 and 1 of the beam (after 0.6 and 0.4 periods) and at level 1
of the tube (0.4 periods), with 20 to 40 Newton iterations per step. With Neo-Hooke the beam runs both periods; the tube
at level 1 fails at 0.83 periods with Neo-Hooke as well (its thin wall buckles in compression), so its errors compare
up to that time only. The reference of the hinge with RBE3 costs 160 to 6500 s (1100 to 17300 s before the markers
worked on the coordinates of their mesh nodes, #3614), against 50 to 900 s with RBE2 (spherical joints); the times are
of 20 parallel runs.

### 9.4 Conclusion

- **Accuracy**: up to level 0.03 the alternative approach and the best fit agree; from level 0.1 on the alternative
  approach is the closest to the reference in every setup, and the best fit has 2 to 4 times its error (beam 0.3:
  0.35 against 0.08; tube 0.5: 0.50 against 0.14; hinge 0.3: 0.36 against 0.09); RBE2 the same. The interpretation of
  Section 8 fits: a linear modal body bends a face by linear displacements, which the alternative approach reads as the
  rotation $\exp(\boldsymbol{\theta})$ - as the reduced body was built - and the best fit as the rotation of a
  stretched node set.
- **The couple turning with the interface** (RG22.2.8): the reference and the reduced models now get the same load. The
  hinge with RBE3 at level 0.01 is within 0.2 percent of the reference (2.9 percent before), with RBE2 5 percent (6.7);
  the errors of the beam and the tube are smaller by up to 0.02 of the amplitude below level 0.5 (0.10 at level 0.7 of
  the tube), the L shape (no couple) is unchanged.
- **Stability**: all three variants run all 100 periods in all 40 cases, with 4 to 10 Newton iterations per step; the
  standard approach is stable but wrong.
- **Cost**: the modal best fit costs 0 to 60 percent more than the alternative approach; the best fit from the nodes
  (2n) 8 times the modal one for 25 nodes, 25 times for 87 (tube), 60 times for 300 (hinge).
- So the decision of RG22.2.4 holds: **the alternative approach** is the default, and the best fit the mode for
  superelements without a frame (`ObjectSolidFEM`, `ObjectGenericODE2`), where the marker carries the whole rotation
  and the alternative approach loses the moment (Sections 3, 8); on `ObjectFFRFreducedOrder` the best fit is a stable
  but less accurate choice.

**Decided** (maintainer 2026-11-20, #3613):

1. The angular velocity and the rotation Jacobian of the standard and the alternative approach are the rate of their
   rotation $\exp(\boldsymbol{\theta})$, with the transposed tangent operator in the frame (#3451); the variant 1t of the
   tables is the alternative approach now. Of the test suite, only the test models of the marker changed.
2. The new parameter `rotationMode` (`MarkerRotationMode`: `Standard`, `Alternative`, `BestFit`), default `Alternative`
   for all bodies; `BestFit` recommended for superelements without a frame. `useAlternativeApproach` forwards to it,
   `rotationsExponentialMap` is deprecated (its default 2 is the consistent operator), both with a period until 2031.
3. The standard approach is deprecated.
4. The test models show which mode fits which case: markerSuperElementRigidBeamTest.py (bodies of
   ObjectFFRFreducedOrder, references cut like the reduced model, RBE2 by spherical joints) and
   markerSuperElementRigidSolidTest.py (the cantilever of Section 3 on ObjectSolidFEM); the essentials are in the manual,
   theoryModal.md, *The rotation of an interface in joints*. The cost of the Jacobian of a joint on a many-node marker of
   ObjectSolidFEM and the failing TET10 reference at large rotations are issues of their own.
