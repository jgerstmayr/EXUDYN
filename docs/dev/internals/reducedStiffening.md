# The stiffening of reduced bodies inside

How a reduced body (`ObjectFFRFreducedOrder`) gets the stiffness of its centrifugal prestress: the geometric
stiffening matrices and the parametric stiffening fitted over the speed, computed by `exudyn.FEM` for the mode basis,
stored in the `FEMmodel`, passed to the object, evaluated with their Jacobian in C++, and used by the reduced Campbell
diagram. What a user does, with the measurements, is in the manual, {ref}`sec-theory-cms-stiffening`; the equations of
the object are on its item page, {ref}`sec-objectffrfreducedorder-geometricstiffening` and the section after it. The
element formulas the tangents come from are `MeshEvaluator` of [solidElements.md](solidElements.md), the package
around it is [femPackage.md](femPackage.md); what is still open is in section 5 of the design note
[FEMredesign.md](../design/FEMredesign.md).

## 1. The files

| file | what |
|---|---|
| `python/exudyn/FEM/stiffening.py` | `_StiffeningMixin` of `FEMmodel`: `GetInertiaLoadVectors`, `ComputeGeometricStiffeningMatrices`, `ComputeParametricStiffeningMatrices`; `_CentrifugalStaticStates` (Newton's method), `_SupportOfBasis`, `_TangentDerivative`, `_MeshEvaluator`; `_GeometricStiffnessMatrices` and `_ParametricStiffnessParameters`, the parameters of the object from the stored dicts |
| `python/exudyn/FEM/CMS.py` | the static shapes of the basis (`ComputeInertiaReliefModes`, `ComputeStaticResponseModes`) and the solves under them (`_InertiaRelief`, `_FixedStaticResponse`); `ComputeMassAndStiffnessMatrices(prestressState=...)`; `ComputeCampbellDiagram(reduced, geometricStiffening, parametricStiffening)`; `ObjectFFRFreducedOrderInterface`, which keeps both dicts, saves them and passes them in `AddObjectFFRFreducedOrder` |
| `python/exudyn/FEM/FEMcore.py` | the data members `geometricStiffening` and `parametricStiffening`; the setter of `modeBasis`, which clears them |
| `python/exudyn/FEM/nonlinear.py`, `src/Pymodules/PySolidMeshEvaluator.h` | `MeshEvaluator`: the internal forces and the tangent of the mesh, in C++ for all element types |
| `python/exudyn/analysis/rotordynamics.py` | `_MatrixModes`: the eigenvalues of $\mathbf{M}\ddot{\mathbf{q}} + (\mathbf{D} + \Omega\mathbf{G})\dot{\mathbf{q}} + (\mathbf{K} + \Omega^2\mathbf{K}_2 + \Omega^4\mathbf{K}_4 + \ldots)\mathbf{q} = \mathbf{0}$ per speed |
| `python/exudyn/misc/mainSystemExtensions.py` | `mbs.CreateFFRFReducedOrderObject(..., geometricStiffening, parametricStiffening)`, passed to `AddObjectFFRFreducedOrder` |
| `definitions/itemDefsObjects.py` | the parameters `geometricStiffnessMatrices`, `parametricStiffnessMatrices`, `parametricStiffnessOffsets`, `parametricStiffnessReferenceSpeed`, `parametricStiffnessAxis` and the equations of `ObjectFFRFreducedOrder` |
| `src/ImplObjects/CObjectFFRFreducedOrder.cpp` | the force in `ComputeODE2LHS`, its Jacobian in `ComputeJacobianODE2_ODE2`, `GetAvailableJacobians` |
| `src/System/checkPreAssembleConsistenciesObjects.cpp` | the sizes of the parameters, the refusal of both forms together |
| `src/System/CLoad.cpp` | `LoadDistributed` of type `FrameMotion`, the inertia forces of a moving frame on the solid elements: the full mesh the reduced body is tested against |

## 2. What the reduced body has, and what is added

The kinetic energy of the reduced body, $\mathbf{p} = \mathbf{r} + \mathbf{A}(\mathbf{X} + \boldsymbol{\Psi}\mathbf{q})$,
gives the gyroscopic coupling, the spin softening $-\Omega^2\mathbf{M}_\perp$, the Euler terms and the centrifugal
load exactly for any constant basis $\boldsymbol{\Psi}$, all in the mass matrix and the quadratic velocity vector. The
linear elastic force $\mathbf{K}_r\mathbf{q}$ lacks the stiffness $\mathbf{K}_G(\boldsymbol{\sigma}_0)$ of the
prestress, which comes from the strain energy at second order: a blade spun beyond its first bending frequency
diverges, and a tilted disk lacks the centrifugal moment of its hoop and radial stresses, so that the conical whirl
of a disk rotor falls below that of a beam with rigid sections (26 percent for the backward whirl at 1500 rad/s in
`ffrfRotorCampbellTest.py`). The stiffening is therefore needed for every disk rotor, not only for thin blades. With
`frame='none'` the basis holds the rigid motions, and the stiffening acts on them as well, which is physical. The spin
softening is in the kinetic energy and is never added to the stiffening a second time.

Two forms add the stiffening; both are computed for the mode basis, and both belong to it:

| | geometric stiffening | parametric stiffening |
|---|---|---|
| elastic force of the modal coordinates | $\big(\mathbf{K}_r + \sum_{k=1}^6 p_k\bar{\mathbf{K}}_k\big)\mathbf{q}$ | $\mathbf{K}_r\mathbf{q} + \sum_{k=1}^d p^k\big(\bar{\mathbf{K}}_k\mathbf{q} - \mathbf{f}_k\big)$ |
| load parameters | $p_k$ the six products $\omega_i\omega_j$ of the angular velocity of the frame in body coordinates | $p = (\mathbf{a}^\mathrm{T}\boldsymbol{\omega}/\Omega_\mathrm{ref})^2$, the spin about the body axis $\mathbf{a}$ |
| the matrices | the derivative of the reduced tangent along the static response to each unit load, at zero prestress | a polynomial fitted to the reduced tangents at the nonlinear static states of some speeds |
| computed by, stored in | `ComputeGeometricStiffeningMatrices`, `fem.geometricStiffening` | `ComputeParametricStiffeningMatrices`, `fem.parametricStiffening` |

## 3. The geometric stiffening matrices

`ComputeGeometricStiffeningMatrices(material, loadCases, support)`:

1. **The unit loads**, `GetInertiaLoadVectors(loadCases)`: the mass matrix of the mesh times the body force per unit
   density of each load parameter, $n \times k$, about the origin of the mesh, which is the origin of the body frame:

   | load case | parameters | field per parameter |
   |---|---|---|
   | `'omegaSquared'` | $\omega_1^2, \omega_2^2, \omega_3^2, \omega_1\omega_2, \omega_2\omega_3, \omega_1\omega_3$ | the terms of $-\tilde{\boldsymbol{\omega}}\tilde{\boldsymbol{\omega}}\mathbf{x}$, e.g. $(0, y, z)$ for $\omega_1^2$ and $(-y, -x, 0)$ for $\omega_1\omega_2$ |
   | `'angularAcceleration'` | $\alpha_1, \alpha_2, \alpha_3$ | $-\mathbf{e}_i \times \mathbf{x}$ |
   | `'acceleration'` | $a_1, a_2, a_3$ | $-\mathbf{e}_i$ |

   The order of `_inertiaLoadCases` is the order of the blocks in the object.
2. **The support** (`_SupportOfBasis`): `None` follows the frame of the basis - the first interface clamped for
   Hurty-Craig-Bampton modes with `frame='firstInterface'` (a blade or an arm), inertia relief otherwise (frame
   `'none'` or `'meanAxis'`, the other bases: a rotor or a free body) -, or `'inertiaRelief'`, or the index of an
   interface.
3. **The static responses** $\mathbf{u}_k$: with inertia relief one saddle-point solve of the stiffness with the six
   rows $\mathbf{R}^\mathrm{T}\mathbf{M}$ and the ties (`_InertiaRelief`); a load balanced completely by the rigid-body
   inertia, a uniform acceleration, gives no prestress and a zero matrix, and a shift of the origin adds only such a
   uniform field. With a clamped interface the sparse factorization with its nodes held (`_FixedStaticResponse`).
4. **The derivative of the tangent** along each $\mathbf{u}_k$ at the reference (`_TangentDerivative`):
   $\big(\mathbf{K}_T(\varepsilon\mathbf{u}_k) - \mathbf{K}_T(-\varepsilon\mathbf{u}_k)\big)/(2\varepsilon)$ with
   the tangents of `MeshEvaluator`, $\varepsilon\max|\mathbf{u}_k|$ = 1e-3 of the size of the mesh: exact for
   St. Venant-Kirchhoff, whose tangent is quadratic in $\mathbf{u}$, of the order $\varepsilon^2$ for the other laws.
   It is $\mathbf{K}_G(\boldsymbol{\sigma}(\mathbf{u}_k))$ together with the initial-displacement part of the material
   stiffness. `TangentDirectionalDerivative` with its step of 1e-4 would give ten times the round-off in the reduced
   matrices.
5. **The projection** $\bar{\mathbf{K}}_k = \boldsymbol{\Psi}^\mathrm{T}(\partial\mathbf{K}_T/\partial\mathbf{u}\cdot\mathbf{u}_k)\boldsymbol{\Psi}$,
   symmetrized. The basis is not changed: the static shapes are added before, by `ComputeInertiaReliefModes` or
   `ComputeStaticResponseModes` of the columns of `GetInertiaLoadVectors`, else the reduced body misses the
   centrifugal stretch and its stress. `'outsideBasis'` is the mass-weighted part of each $\mathbf{u}_k$ outside the
   span of the basis; above 1 percent for all three $\omega_i^2$ the function warns (`FEM.basisLacksCentrifugalStretch`)
   - a rotor needs the stretch of its axis only.

The result, `fem.geometricStiffening` = {'loadCases', 'matrices' ($k \times m \times m$), 'support',
'basisColumns', 'outsideBasis'}, is saved with the `FEMmodel` file and with the file of
`ObjectFFRFreducedOrderInterface`. `_GeometricStiffnessMatrices` stacks the six blocks of `'omegaSquared'` to the
$6m \times m$ parameter `geometricStiffnessMatrices` and refuses matrices of another number of modes
(`'basisColumns'`) or without that load case; the blocks of the accelerations are computed and stored, not passed
to the object.

## 4. The parametric stiffening

`ComputeParametricStiffeningMatrices(speeds, material, rotationAxis, support, basisFunction, numberOfModes, ..., degree=3)`
refuses a mesh with ties (the element formulas do not contain them), then:

1. **The static states** $\mathbf{u}_0(\Omega_s)$ (`_CentrifugalStaticStates`): Newton's method on
   $\mathbf{f}_\mathrm{int}(\mathbf{u}) - \Omega^2\mathbf{M}\mathbf{P}(\mathbf{X} + \mathbf{u}) = \mathbf{0}$, the
   centrifugal load at the deformed position ($\mathbf{P}$ the projection normal to the axis through the origin, the
   field of `FrameMotion`), the forces and tangents of `MeshEvaluator`, the Jacobian $\mathbf{K}_T(\mathbf{u}) -
   \Omega^2\mathbf{M}\mathbf{P}$; the support as in section 3, inertia relief by the six rows
   $\mathbf{R}^\mathrm{T}\mathbf{M}\mathbf{u} = 0$ with multipliers (scaled to the stiffness). The speeds are taken in
   ascending order, continued in $\Omega^2$ from the state of the previous one (scaled), the step halved where Newton
   fails, an error when the step falls below 1e-4 of the target.
2. **The basis.** Without `basisFunction` the basis is `modeBasis`. With it, `basisFunction(fem)` is called with the
   linear stiffness and with the tangent of each speed (`stiffnessMatrix` exchanged and restored); each mode is
   normalized by its mass and weighted by $1/\omega$ of its Rayleigh quotient in the stiffness of its speed, and the
   basis is the leading part of the mass-weighted decomposition of all of them, `numberOfModes` columns, the rigid
   motions kept exactly if the first basis has them. Equal weights lost the low modes when the bases have many columns.
3. **The static states in the span**: the part of the states outside the basis is added (to 1e-4 of their size), and
   for a basis with the rigid motions also their rotations $\mathbf{e}_k\times\mathbf{u}_0$, the rigid motions of the
   deformed mesh; without them a free rotor gets spurious low frequencies. A changed basis is scaled to the largest
   entry 1 per column and replaces `modeBasis`, which clears the dicts of the former basis.
4. **The fit**: $\bar{\mathbf{K}}_0 = \boldsymbol{\Psi}^\mathrm{T}\mathbf{K}\boldsymbol{\Psi}$ is fixed, so that one
   speed gives the secant exactly; $p_s = (\Omega_s/\Omega_\mathrm{ref})^2 \in (0, 1]$ with $\Omega_\mathrm{ref}$ the
   largest speed; $\bar{\mathbf{K}}_1 \ldots \bar{\mathbf{K}}_d$ by least squares from
   $(\bar{\mathbf{K}}_T(p_s) - \bar{\mathbf{K}}_0)/p_s = \sum_k p_s^{k-1}\bar{\mathbf{K}}_k$, the reduced tangents
   symmetrized; with fewer speeds than $d$ the higher terms are zero.
5. **The offsets**: $\mathbf{f}_s = \bar{\mathbf{K}}(p_s)\,\mathbf{q}_{0,s} - \boldsymbol{\Psi}^\mathrm{T}\mathbf{f}_\mathrm{int}(\mathbf{u}_0(\Omega_s))$,
   $\mathbf{q}_{0,s}$ the mass-weighted projection of the state, fitted the same way, so that the reduced elastic force
   $\bar{\mathbf{K}}(p)\mathbf{q} - \mathbf{f}(p)$ is that of the mesh at its static state. The tangent alone leaves
   the steady stretch percents short.

`fem.parametricStiffening` = {'rotationAxis', 'speeds', 'degree', 'referenceSpeed', 'matrices' ($(d+1) \times m \times
m$), 'offsets' ($(d+1) \times m$, the first row zero), 'support', 'basisColumns', 'staticStates', 'reducedStaticStates',
'fitError', 'offsetFitError', 'addedModes'}, saved with both files. `_ParametricStiffnessParameters` gives the object
the matrices 1 to $d$ stacked ($dm \times m$), the offsets 1 to $d$, the reference speed and the unit axis of
`rotationAxis` in body coordinates; matrix 0 is `stiffnessMatrixReduced`.

## 5. In ObjectFFRFreducedOrder

**The force** (`ComputeODE2LHS`, only with `computeFFRFterms`): after the reduced stiffness and damping and the
quadratic velocity vector, at the local angular velocity $\boldsymbol{\omega}$ of the rigid body node, the modal rows
get $\sum_k p_k(\boldsymbol{\omega})\bar{\mathbf{K}}_k\mathbf{q}$ (`GeometricStiffeningParameters`, the blocks $k m$
to $(k+1)m - 1$) or $\sum_k p^k(\bar{\mathbf{K}}_k\mathbf{q} - \mathbf{f}_k)$ (`ParametricStiffening`). An empty
parameter skips its branch, so the object without stiffening is unchanged to the bit. The potential energy and the
damping matrix do not contain the stiffening: `AddObjectFFRFreducedOrder` builds the Rayleigh and the modal damping
from the linear reduced stiffness.

**The Jacobian** (`ComputeJacobianODE2_ODE2`, analytic for Euler parameters and Tait-Bryan angles without a
`forceUserFunction` and without `numericalJacobian`, else numerical, `GetAvailableJacobians`): the stiffness
$\sum_k p_k\bar{\mathbf{K}}_k$, or $\sum_k p^k\bar{\mathbf{K}}_k$, in the block of $\mathbf{q}$; with
$\boldsymbol{\omega} = \mathbf{G}_\mathrm{local}(\boldsymbol{\theta})\dot{\boldsymbol{\theta}}$ and
$\mathbf{C} = \partial\mathbf{f}/\partial\boldsymbol{\omega}$, $m \times 3$ -
$[\bar{\mathbf{K}}_k\mathbf{q}]_k\,\partial\mathbf{p}/\partial\boldsymbol{\omega}$ for the geometric stiffening,
$\partial\mathbf{f}/\partial p\;2(\mathbf{a}^\mathrm{T}\boldsymbol{\omega})/\Omega_\mathrm{ref}^2\,\mathbf{a}^\mathrm{T}$
for the parametric one - the block of the rotation velocities gets $\mathbf{C}\mathbf{G}_\mathrm{local}$ and the
block of the rotation parameters $\mathbf{C}\,\partial(\mathbf{G}_\mathrm{local}\dot{\boldsymbol{\theta}})/\partial\boldsymbol{\theta}$:
$-\mathbf{G}_\mathrm{local}(\dot{\boldsymbol{\theta}})$ for Euler parameters, in which $\mathbf{G}_\mathrm{local}$
is linear, and the derivatives by the angles 1 and 2 for Tait-Bryan angles. The quadratic velocity vector itself is
differentiated by the modal coordinates analytically and by the rotation parameters by local differences
([superElements.md](superElements.md), [systemJacobians.md](systemJacobians.md)).

**The checks** at `Assemble`: `geometricStiffnessMatrices` empty or $6m \times m$; `parametricStiffnessMatrices`
empty or $nm \times m$, its offsets empty or $n \times m$, the reference speed positive, the axis a unit vector; the
two forms not together, as both contain the stiffening of the spin. `AddObjectFFRFreducedOrder` refuses the pair
earlier with a clearer message, and both together with `hyperReduction`, whose nonlinear force contains the
stiffening when the basis has the centrifugal shapes.

## 6. The reduced Campbell diagram

`FEMmodel.ComputeCampbellDiagram(reduced=True)` projects the equations of the frame turning with the mesh on the
basis: $\mathbf{M}_r$, $\mathbf{K}_r$, the gyroscopic matrix $2\boldsymbol{\Psi}^\mathrm{T}\mathbf{X}\mathbf{M}\boldsymbol{\Psi}$
(`GetGyroscopicMatrix`) and the spin softening $-\boldsymbol{\Psi}^\mathrm{T}\mathbf{M}_\perp\boldsymbol{\Psi}$ as the
matrix of $\Omega^2$; a dense eigenproblem of size $2m$ per speed (`_MatrixModes`), the zeros of the rigid motions at
the scale of the mesh; the circumferential harmonics and the tracking on the modes of the mesh
$\boldsymbol{\Psi}\boldsymbol{\zeta}$. `geometricStiffening=True` adds the block of $\omega_\mathrm{axis}^2$ of the
stacked matrices to the matrix of $\Omega^2$, the stiffness of the object spinning about that axis.
`parametricStiffening=True` replaces $\mathbf{K}_r$ by $\bar{\mathbf{K}}_0$, adds $\bar{\mathbf{K}}_1/\Omega_\mathrm{ref}^2$
to the matrix of $\Omega^2$ and passes $\bar{\mathbf{K}}_k/\Omega_\mathrm{ref}^{2k}$ as the matrices of $\Omega^{2k}$,
$k \ge 2$; it needs the same axis. The full mesh has no stiffening in this function: its prestressed tangent at one
speed is `ComputeMassAndStiffnessMatrices(prestressState=u0)`, the tangent of `MeshEvaluator` at $\mathbf{u}_0$ with
the mass of the reference.

## 7. Decisions

| decision | reason |
|---|---|
| parameters of `ObjectFFRFreducedOrder`, no new object (P6 of FEMredesign.md) | the stiffening needs the angular velocity of the rigid body node, which the object has |
| one numpy matrix of $6m \times m$ in the fixed order of the $\omega_i\omega_j$, no list of load case names (P15) | no new parameter type; the accelerations would extend it to $12m$ rows |
| only the $\omega_i\omega_j$ in the object (P9) | the accelerations couple into the mass matrix; they wait for a test that needs them (open, FEMredesign.md section 5) |
| the data in the `FEMmodel`, cleared by a new basis, refused for another number of modes (P12) | matrices of another basis, even of a second eigensolution of the same mesh, move the results by percents |
| the basis functions add the static shapes, not `ComputeGeometricStiffeningMatrices` (P13) | one place that changes the basis; the matrices report what is missing |
| the support follows the frame of the basis (P14) | inertia relief gives a blade a tension that vanishes at both ends; a rotor on bearings is self-equilibrated |
| the tangents from `MeshEvaluator` (P16, #4055) | all element types, 6 to 10 times faster than the temporary system of the first version, the same to round-off |
| geometric and parametric stiffening exclusive, and both exclusive with `hyperReduction` (P18) | each contains the stiffening of the spin |
| $\bar{\mathbf{K}}_0$ fixed to the linear reduced stiffness, the degree 3 by default | one speed is the secant of Holzinger et al. exactly; the degree 3 follows a stretched blade 4 to 10 times closer than 2 |

## 8. Tests

| test | what it checks |
|---|---|
| `python/testing/test_femTangentStiffness.py` | the tangent and $\partial\mathbf{K}_T/\partial\mathbf{u}\cdot\mathbf{u}$ of `MeshEvaluator` for all element types against differences of the system and closed forms of linear fields |
| `fem/femMeshEvaluatorTest.py` | `MeshEvaluator` for the seven types, the mixed mesh, an element in two element sets |
| `fem/femPrestressedStiffnessTest.py` | `prestressState`: the tangent against the system Jacobian; a stretched plate against the Kirchhoff plate |
| `fem/femGeometricStiffeningTest.py` | the unit loads against their resultants; a clamped blade, Southwell 1.20 (Euler-Bernoulli 1.193), against the full mesh with its own geometric stiffness; the clearing by a new basis; the umbrella mode of a rotor disk rising by 3 percent at 1500 rad/s |
| `fem/femParametricStiffeningTest.py` | the static states against the static solve with `FrameMotion`; the reduced diagram of a soft blade against the full mesh at its static states, the global basis; a small prestress against the geometric stiffening; one speed the secant; the object: steady state, `forceUserFunction`, eigenvalues, save and load; the refusals; a free steel rotor with inertia relief |
| `fem/femReducedCampbellTest.py` | the reduced diagram against the full mesh without, and against the prestressed full mesh with stiffening; in the turning frame against the linearized object; the refusals; RBE2 and RBE3 seats |
| `ffrf/ffrfGeometricStiffeningTest.py` | the object against the same force in a `forceUserFunction` and zero matrices against the linear body; the spin-up beam against `ObjectBeamGeometricallyExact2D`; the rotating beam against Hodges and Rutkowski; the rotor with stiffening; the basis independence (frame `'none'` against the mean-axis frame); the Jacobian against the numerical one; Tait-Bryan angles, Euler parameters and the Lie group node |
| `ffrf/ffrfSpinUpSolidTest.py` | the spin-up beam against `ObjectSolidFEM` of the same mesh with `FrameMotion`, and the hyper-reduced body against it |
| `ffrf/ffrfParametricStiffeningRotorTest.py` | two unbalanced rotors, tilted frame and tilted mesh against the rotor along $z$; the `forceUserFunction`; the Jacobian; the refusals; modes of the other sign |
| `ffrf/ffrfRotorTwoDisksTest.py` | the secant of one speed (Holzinger et al.) in time against the full mesh in the turning frame |
| `solids/solidFEMFrameMotionTest.py`, `solids/solidFEMRotorTurningFrameTest.py` | the full-mesh references: `FrameMotion`, its Jacobian, a rotating disk, the Southwell relation, the rotor in the turning frame |
| `analysis/ffrfRotorCampbellTest.py` | the baseline without stiffening: the reduced rotor on bearings against the full mesh and a Timoshenko beam |

The examples `ffrfRotorWithDisks.py` and `ffrfBladedRotor.py` compare the reduced body without stiffening, with the
secant stiffness and the full mesh on the meshes of Holzinger et al.
