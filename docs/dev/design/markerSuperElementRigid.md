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
  amplitude from the reference - the error of the reduced model itself (two linear boxes, RBE3 interfaces), not of the
  marker. The standard approach is off already there (half the rotation of a plane face, Section 3).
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
