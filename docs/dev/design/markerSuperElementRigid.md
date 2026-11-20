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
  constant direction, 0.1 apart, so that the load is conservative. The level is the linear static tip rotation of the
  load: 0.01, 0.03, 0.1, 0.2, 0.3, 0.5, 0.7, 1 rad (the hinges 0.01, 0.1, 0.3, 1).
- generalized-$\alpha$, $\rho_\infty = 0.8$, 100 steps per period; the variants: 0 standard, 1 alternative, 1t the
  alternative with the transposed tangent operator (`rotationsExponentialMap = 3`, Section 9.2), 2 the best fit from the
  modal matrices (#3612), 2n the best fit from the mesh nodes (`precomputeMarkerModes = False`, for the cost).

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

For the study, the rotation Jacobian now takes the operator of the angular velocity for `rotationsExponentialMap` 3 to
6 (before, $\mathbf{T}_{\exp}$ for all of them; `ComputeJacobians` in `CMarkerSuperElementRigid.cpp`); the default 2 is
unchanged.

### 9.3 Results

Generated by `... report <folder>`; error: the largest distance of the tip from the reference over the first period
and over 2 periods, relative to the largest tip displacement of the reference; amplitude: the largest tip displacement
in the last period over that in the first, of 100 periods (below 1 also by the beat of bending and twist); failed: the
period at which Newton failed; times on 8 to 14 parallel runs (to compare within a row only), 2n for 10 periods.

**Lshape**: period 1.783 s, reference nodes 625 + 625, modes 14 + 14, interface nodes clamp 25, j1 25, tip 25

| level | tip rotation of the reference | error 2 periods: 0 / 1 / 1t / 2 | first period: 0 / 1 / 1t / 2 | amplitude after 100 periods: 0 / 1 / 1t / 2 | time (s): ref / 0 / 1 / 1t / 2 / 2n | Newton per step: ref / 0 / 1 / 1t / 2 |
|---|---|---|---|---|---|---|
| 0.01 | 0.017 | 0.869 / 0.005 / 0.003 / 0.003 | 0.682 / 0.003 / 0.002 / 0.001 | 0.948 / 0.998 / 0.990 / 0.993 | 2.5 / 1.5 / 1.7 / 1.4 / 2.3 / 1.9 | 4.71 / 4.43 / 5.22 / 5.54 / 5.61 |
| 0.03 | 0.051 | 0.867 / 0.016 / 0.010 / 0.009 | 0.681 / 0.008 / 0.006 / 0.004 | 0.954 / 0.957 / 0.992 / 0.988 | 2.9 / 1.9 / 2.0 / 1.7 / 2.7 / 1.9 | 5.87 / 5.82 / 6.38 / 6.28 / 6.35 |
| 0.1 | 0.168 | 0.857 / 0.054 (failed at 22.4 T) / 0.034 / 0.040 | 0.677 / 0.025 / 0.020 / 0.020 | 0.869 / 3.041 / 0.954 / 0.970 | 4.0 / 2.3 / 49.7 / 1.9 / 2.9 / 2.1 | 7.00 / 6.52 / 253.41 / 6.96 / 6.98 |
| 0.2 | 0.331 | 0.840 / 0.110 (failed at 10.9 T) / 0.069 / 0.120 | 0.668 / 0.052 / 0.040 / 0.062 | 0.921 / 1.727 / 0.927 / 0.925 | 5.8 / 2.6 / 32.3 / 2.6 / 3.2 / 2.5 | 7.64 / 6.96 / 335.32 / 7.36 / 7.25 |
| 0.3 | 0.484 | 0.817 / 0.172 (failed at 6.8 T) / 0.103 / 0.215 | 0.656 / 0.080 / 0.061 / 0.115 | 0.994 / 1.837 / 0.911 / 0.869 | 6.7 / 2.9 / 19.1 / 2.9 / 3.7 / 2.4 | 7.96 / 7.17 / 282.96 / 7.58 / 7.42 |
| 0.5 | 0.750 | 0.765 / 0.323 (failed at 3.6 T) / 0.162 / 0.357 | 0.628 / 0.143 / 0.102 / 0.212 | 0.898 / 1.659 / 0.909 / 0.961 | 8.0 / 3.0 / 1.4 / 3.7 / 3.9 / 2.5 | 7.78 / 7.59 / 38.35 / 7.82 / 7.84 |
| 0.7 | 0.965 | 0.709 / 0.516 (failed at 3.2 T) / 0.204 / 0.429 | 0.597 / 0.215 / 0.144 / 0.280 | 0.900 / 1.135 / 0.926 / 0.974 | 8.9 / 3.4 / 14.0 / 4.1 / 4.2 / 2.7 | 7.79 / 7.96 / 398.60 / 8.04 / 8.22 |
| 1 | 1.206 | 0.628 / 0.633 (failed at 2.0 T) / 0.284 / 0.480 | 0.551 / 0.378 / 0.207 / 0.336 | 0.822 / - / 1.001 / 0.989 | 10.2 / 4.0 / 0.8 / 4.4 / 4.2 / 2.7 | 8.35 / 8.46 / 44.57 / 8.28 / 8.58 |

**beam**: period 1.238 s, reference nodes 525 + 525, modes 14 + 14, interface nodes clamp 25, j1 25, tip 25

| level | tip rotation of the reference | error 2 periods: 0 / 1 / 1t / 2 | first period: 0 / 1 / 1t / 2 | amplitude after 100 periods: 0 / 1 / 1t / 2 | time (s): ref / 0 / 1 / 1t / 2 / 2n | Newton per step: ref / 0 / 1 / 1t / 2 |
|---|---|---|---|---|---|---|
| 0.01 | 0.023 | 0.933 / 0.003 / 0.003 / 0.004 | 0.642 / 0.003 / 0.003 / 0.003 | 0.760 / 0.996 / 0.997 / 0.994 | 2.2 / 1.8 / 2.0 / 1.6 / 3.0 / 2.3 | 5.50 / 4.93 / 5.36 / 5.32 / 5.35 |
| 0.03 | 0.067 | 0.933 / 0.007 / 0.008 / 0.010 | 0.642 / 0.007 / 0.008 / 0.008 | 0.762 / 0.958 / 0.954 / 0.951 | 2.5 / 2.1 / 2.3 / 1.8 / 3.1 / 2.9 | 6.09 / 5.54 / 6.21 / 6.03 / 6.03 |
| 0.1 | 0.224 | 0.931 / 0.023 / 0.024 / 0.064 | 0.637 / 0.023 / 0.024 / 0.035 | 0.772 / 0.851 / 0.750 / 0.847 | 3.1 / 3.1 / 3.7 / 2.4 / 4.0 / 3.1 | 6.82 / 6.65 / 7.65 / 7.09 / 7.06 |
| 0.2 | 0.438 | 0.924 / 0.049 / 0.055 / 0.205 | 0.623 / 0.045 / 0.046 / 0.105 | 0.764 / 0.971 / 0.950 / 0.975 | 4.1 / 3.8 / 5.1 / 3.0 / 4.7 / 3.5 | 7.34 / 7.34 / 8.93 / 7.77 / 7.53 |
| 0.3 | 0.638 | 0.901 / 0.079 (failed at 71.9 T) / 0.095 / 0.353 | 0.598 / 0.064 / 0.067 / 0.177 | 0.774 / 1.939 / 0.993 / 0.996 | 4.9 / 3.9 / 154.3 / 3.2 / 5.0 / 3.3 | 7.76 / 8.05 / 184.62 / 8.18 / 7.99 |
| 0.5 | 0.987 | 0.812 / 0.183 / 0.195 / 0.568 | 0.558 / 0.110 / 0.115 / 0.302 | 0.740 / 1.122 / 0.996 / 1.006 | 5.2 / 4.2 / 21.2 / 4.0 / 6.0 / 4.0 | 8.15 / 8.54 / 26.17 / 8.55 / 8.40 |
| 0.7 | 1.249 | 0.485 / 0.137 (failed at 81.7 T) / 0.139 / 0.273 | 0.485 / 0.137 / 0.139 / 0.273 | 0.761 / 1.036 / 0.998 / 1.008 | 19.0 / 5.3 / 664.1 / 4.3 / 6.0 / 3.8 | 22.52 / 9.00 / 786.30 / 8.80 / 8.55 |
| 1 | 1.308 | 0.402 / 0.117 (failed at 4.8 T) / 0.117 / 0.233 | 0.402 / 0.117 / 0.117 / 0.233 | 0.935 / 1.035 / 0.999 / 1.013 | 23.2 / 5.2 / 13.9 / 4.7 / 6.2 / 4.0 | 32.76 / 9.18 / 253.94 / 9.13 / 8.62 |

**beamRBE2**: period 1.238 s, reference nodes 525 + 525, modes 14 + 14, interface nodes clamp 25, j1 25, tip 25

| level | tip rotation of the reference | error 2 periods: 0 / 1 / 1t / 2 | first period: 0 / 1 / 1t / 2 | amplitude after 100 periods: 0 / 1 / 1t / 2 | time (s): ref / 0 / 1 / 1t / 2 / 2n | Newton per step: ref / 0 / 1 / 1t / 2 |
|---|---|---|---|---|---|---|
| 0.01 | 0.019 | 0.919 / 0.024 / 0.024 / 0.024 | 0.666 / 0.011 / 0.011 / 0.011 | 0.959 / 1.015 / 1.013 / 1.014 | 2.8 / 2.1 / 2.5 / 1.5 / 2.7 / 1.9 | 4.83 / 4.79 / 4.81 / 4.43 / 4.61 |
| 0.03 | 0.057 | 0.918 / 0.024 / 0.024 / 0.028 | 0.666 / 0.011 / 0.011 / 0.013 | 0.973 / 0.994 / 0.986 / 0.990 | 3.4 / 2.7 / 2.8 / 1.9 / 3.3 / 2.1 | 4.47 / 5.49 / 5.61 / 5.60 / 5.67 |
| 0.1 | 0.188 | 0.915 / 0.027 / 0.024 / 0.065 | 0.660 / 0.020 / 0.020 / 0.032 | 0.980 / 0.764 / 0.837 / 0.972 | 3.5 / 3.0 / 3.7 / 2.6 / 4.1 / 3.0 | 6.25 / 6.44 / 7.09 / 6.86 / 6.87 |
| 0.2 | 0.374 | 0.908 / 0.042 / 0.039 / 0.170 | 0.643 / 0.039 / 0.039 / 0.086 | 0.995 / 1.009 / 0.960 / 0.988 | 4.9 / 3.4 / 4.1 / 2.9 / 4.6 / 3.3 | 6.91 / 7.17 / 8.05 / 7.52 / 7.34 |
| 0.3 | 0.551 | 0.897 / 0.065 / 0.058 / 0.283 | 0.620 / 0.056 / 0.056 / 0.148 | 0.976 / 0.894 / 1.007 / 0.991 | 6.0 / 3.5 / 5.3 / 3.4 / 4.9 / 3.2 | 7.58 / 7.63 / 8.69 / 8.02 / 7.72 |
| 0.5 | 0.843 | 0.849 / 0.120 (failed at 38.1 T) / 0.106 / 0.481 | 0.567 / 0.086 / 0.084 / 0.246 | 0.997 / 0.908 / 0.968 / 0.999 | 7.0 / 4.2 / 11.7 / 4.1 / 5.5 / 3.6 | 6.97 / 8.34 / 30.88 / 8.45 / 8.16 |
| 0.7 | 1.098 | 0.749 / 0.181 / 0.161 / 0.590 | 0.528 / 0.115 / 0.115 / 0.319 | 0.983 / 0.967 / 0.995 / 1.004 | 8.2 / 4.6 / 11.9 / 4.7 / 5.4 / 3.8 | 7.79 / 8.67 / 12.52 / 8.68 / 8.41 |
| 1 | 1.387 | 0.645 / 0.276 (failed at 15.0 T) / 0.250 / 0.635 | 0.477 / 0.171 / 0.162 / 0.367 | 0.739 / 0.997 / 0.984 / 0.991 | 12.7 / 5.1 / 95.0 / 4.4 / 5.3 / 3.4 | 8.99 / 9.26 / 610.87 / 8.54 / 8.61 |

**hinge**: period 2.006 s, reference nodes 1855 + 2001, modes 14 + 14, interface nodes clamp 35, eyeA 296, eyeB 300, tip 35

| level | tip rotation of the reference | error 2 periods: 0 / 1 / 1t / 2 | first period: 0 / 1 / 1t / 2 | amplitude after 100 periods: 0 / 1 / 1t / 2 | time (s): ref / 0 / 1 / 1t / 2 / 2n | Newton per step: ref / 0 / 1 / 1t / 2 |
|---|---|---|---|---|---|---|
| 0.01 | 0.025 | 0.747 / 0.029 / 0.029 / 0.029 | 0.459 / 0.029 / 0.029 / 0.029 | 0.991 / 1.000 / 1.000 / 0.996 | 1116.8 / 2.2 / 2.7 / 2.4 / 3.6 / 21.4 | 4.70 / 4.66 / 5.23 / 5.16 / 4.96 |
| 0.1 | 0.249 | 0.745 / 0.021 / 0.021 / 0.080 | 0.454 / 0.016 / 0.016 / 0.043 | 0.965 / 0.988 / 0.992 / 1.005 | 3877.4 / 3.4 / 4.1 / 4.5 / 5.9 / 48.1 | 6.74 / 6.70 / 7.15 / 7.16 / 6.88 |
| 0.3 | 0.700 | 0.674 / 0.085 / 0.089 / 0.369 | 0.405 / 0.045 / 0.045 / 0.189 | 0.969 / 0.982 / 0.996 / 0.985 | 8444.6 / 4.3 / 6.0 / 6.2 / 8.5 / 76.9 | 7.50 / 7.51 / 8.30 / 8.29 / 7.96 |
| 1 | 1.638 | 0.378 / 0.349 / 0.344 / 0.582 | 0.347 / 0.209 / 0.197 / 0.364 | 1.020 / 0.997 / 0.999 / 1.026 | 17322.3 / 5.0 / 8.0 / 8.2 / 8.5 / 81.4 | 8.47 / 8.57 / 9.70 / 8.55 / 8.49 |

**hingeRBE2**: period 2.006 s, reference nodes 1855 + 2001, modes 14 + 14, interface nodes clamp 35, eyeA 296, eyeB 300, tip 35

| level | tip rotation of the reference | error 2 periods: 0 / 1 / 1t / 2 | first period: 0 / 1 / 1t / 2 | amplitude after 100 periods: 0 / 1 / 1t / 2 | time (s): ref / 0 / 1 / 1t / 2 / 2n | Newton per step: ref / 0 / 1 / 1t / 2 |
|---|---|---|---|---|---|---|
| 0.01 | 0.023 | 0.801 / 0.067 / 0.067 / 0.067 | 0.489 / 0.035 / 0.035 / 0.035 | 0.989 / 1.015 / 1.015 / 1.016 | 20.8 / 1.4 / 1.7 / 1.8 / 2.3 / 14.9 | 4.71 / 4.49 / 5.06 / 5.06 / 4.97 |
| 0.1 | 0.231 | 0.775 / 0.069 / 0.070 / 0.122 | 0.478 / 0.055 / 0.055 / 0.063 | 0.981 / 1.004 / 1.000 / 1.004 | 108.5 / 2.9 / 3.3 / 3.4 / 4.8 / 45.7 | 6.89 / 6.57 / 7.00 / 6.99 / 6.75 |
| 0.3 | 0.647 | 0.692 / 0.101 / 0.101 / 0.376 | 0.427 / 0.095 / 0.095 / 0.192 | 0.996 / 1.001 / 0.987 / 0.984 | 196.1 / 3.3 / 4.7 / 4.9 / 6.5 / 61.8 | 7.75 / 7.39 / 8.03 / 8.12 / 7.74 |
| 1 | 1.521 | 0.398 / 0.342 / 0.335 / 0.619 | 0.373 / 0.226 / 0.219 / 0.375 | 1.015 / 0.988 / 1.006 / 1.028 | 711.4 / 5.7 / 12.6 / 6.8 / 11.8 / 117.7 | 10.10 / 8.37 / 10.01 / 8.37 / 8.73 |

**tube**: period 1.226 s, reference nodes 5612 + 5612, modes 14 + 14, interface nodes clamp 87, j1 87, tip 87

| level | tip rotation of the reference | error 2 periods: 0 / 1 / 1t / 2 | first period: 0 / 1 / 1t / 2 | amplitude after 100 periods: 0 / 1 / 1t / 2 | time (s): ref / 0 / 1 / 1t / 2 / 2n | Newton per step: ref / 0 / 1 / 1t / 2 |
|---|---|---|---|---|---|---|
| 0.01 | 0.019 | 0.948 / 0.002 / 0.002 / 0.002 | 0.653 / 0.002 / 0.002 / 0.002 | 1.001 / 1.009 / 1.005 / 1.005 | 109.7 / 1.8 / 2.0 / 2.4 / 2.3 / 6.3 | 5.83 / 3.97 / 4.72 / 4.87 / 5.14 |
| 0.03 | 0.058 | 0.947 / 0.006 / 0.007 / 0.008 | 0.652 / 0.006 / 0.006 / 0.006 | 1.000 / 0.958 / 0.924 / 0.942 | 130.0 / 2.1 / 2.6 / 2.8 / 3.5 / 7.8 | 6.83 / 5.30 / 5.79 / 5.77 / 5.92 |
| 0.1 | 0.192 | 0.946 / 0.020 / 0.023 / 0.051 | 0.648 / 0.020 / 0.021 / 0.027 | 0.947 / 0.745 / 0.817 / 0.959 | 155.5 / 3.1 / 3.5 / 3.3 / 3.9 / 9.8 | 7.00 / 6.47 / 7.22 / 6.87 / 6.87 |
| 0.2 | 0.381 | 0.942 / 0.041 / 0.049 / 0.163 | 0.636 / 0.040 / 0.041 / 0.086 | 1.042 / 1.063 / 0.872 / 0.966 | 230.2 / 3.2 / 5.9 / 4.1 / 4.4 / 9.5 | 7.80 / 7.31 / 9.29 / 7.56 / 7.38 |
| 0.3 | 0.559 | 0.937 / 0.070 (failed at 83.7 T) / 0.085 / 0.305 | 0.620 / 0.058 / 0.061 / 0.156 | 1.200 / 0.925 / 0.924 / 0.979 | 228.1 / 4.0 / 8.5 / 4.6 / 5.0 / 11.5 | 8.27 / 7.86 / 13.04 / 8.05 / 7.74 |
| 0.5 | 0.868 | 0.894 / 0.149 / 0.168 / 0.517 | 0.576 / 0.097 / 0.103 / 0.275 | 0.989 / 0.985 / 0.947 / 0.982 | 194.3 / 4.8 / 7.0 / 5.1 / 5.2 / 11.4 | 8.91 / 8.57 / 9.86 / 8.65 / 8.28 |
| 0.7 | 1.126 | 0.817 / 0.339 / 0.344 / 0.662 | 0.559 / 0.148 / 0.156 / 0.359 | 1.020 / 0.982 / 0.963 / 0.989 | 534.1 / 5.0 / 9.8 / 5.5 / 4.7 / 9.9 | 10.19 / 8.71 / 11.48 / 8.82 / 8.45 |
| 1 | 1.178 | 0.396 / 0.113 (failed at 58.0 T) / 0.113 / 0.204 | 0.396 / 0.113 / 0.113 / 0.204 | 1.019 / 1.007 / 0.992 / 1.001 | 886.4 / 4.9 / 330.8 / 5.8 / 4.7 / 10.1 | 42.95 / 8.97 / 564.19 / 9.42 / 8.75 |

The tetrahedra reference fails at levels 0.7 and 1 of the beam (after 0.6 and 0.4 periods) and at level 1 of the tube
(0.4 periods), with 20 to 40 Newton iterations per step; there the errors compare up to that time only. The reference
of the hinge with RBE3 costs 1100 to 17300 s: about 70 s per Jacobian of the
joint between the eye markers of 300 nodes, against about 1 s with RBE2 (spherical joints) and for the tube (87 nodes);
the marker mode of the reference (1 or 2) makes no difference.

### 9.4 Conclusion

- **Accuracy**: up to level 0.03 the alternative approach and the best fit agree; from level 0.1 on the alternative
  approach, with either operator, is the closest to the reference in every setup (1t and 1 within 0.02 of the
  amplitude where 1 still runs), and the best fit has 2 to 4 times the error of 1t (beam 0.3: 0.35 against 0.10; tube 0.5: 0.52 against
  0.17; hinge 0.3: 0.37 against 0.09); RBE2 the same. The interpretation of Section 8 fits: a linear modal body bends a
  face by linear displacements, which the alternative approach reads as the rotation $\exp(\boldsymbol{\theta})$ - as
  the reduced body was built - and the best fit as the rotation of a stretched node set.
- **Stability**: 1t and 2 run all 100 periods in all 40 cases, with 4 to 10 Newton iterations per step. The default 1
  fails in 13 of 40 (from level 0.1 on in the L shape), 0 never fails but is wrong.
- **Cost**: 1t costs what 1 costs where 1 converges, and less where 1 struggles; the modal best fit 0 to 60 percent
  more than 1t; the best fit from the nodes (2n) 8 times the modal one for 25 nodes, 25 times for 87 (tube), 60 times
  for 300 (hinge).
- So the fast and stable default exists and needs no switch: **the alternative approach with the consistent tangent
  operator**. The best fit is the mode for superelements without a frame (`ObjectSolidFEM`, `ObjectGenericODE2`),
  where the marker carries the whole rotation and the alternative approach loses the moment (Sections 3, 8); on
  `ObjectFFRFreducedOrder` it is a stable but less accurate choice, cheap with #3612.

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
