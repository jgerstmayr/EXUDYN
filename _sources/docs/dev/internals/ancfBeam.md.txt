# ObjectANCFBeam inside

How the 3D ANCF beam with cross-section deformation computes, with 2 nodes (linear) or 3 nodes (quadratic, left,
middle, right): one kernel templated on the number of nodes, the deformations as functions of the slopes, the
integration rules, the stress-free reference and the Jacobian. For whoever changes the element; the strains, the
mass matrix and the parameters are on the item page of ObjectANCFBeam, the frame of the two cross-section vectors in
[symmetricBasis.md](symmetricBasis.md), beam elements along a curve in [beamCurves.md](beamCurves.md).

## 1. The kernel

`src/ImplObjects/CObjectANCFBeam.cpp`, namespace `ANCFBeamKernel`, templated on `NN`, the number of nodes (#3663): the
2-node element keeps its fixed sizes (`ConstSizeVector<9 * NN>`, `SlimVector<3 * NN>`), the 3-node one gets its own.
Every member function of `CObjectANCFBeam` dispatches once, `GetNumberOfNodes() == 2 ? F<2>(...) : F<3>(...)`;
`CheckPreAssembleConsistency` accepts 2 or 3 nodes.

- **Nodes and coordinates**: `NodePointSlope23`, 9 coordinates per node - the position $\rv$ and the cross-section
  vectors $\rv_y$, $\rv_z$; `ElementCoordinates<NN>` collects them (with the reference, of the reference configuration
  itself, the velocities, the accelerations or the displacements).
- **Shape functions**: `AxialShapeFunctions<NN>` - linear in $x/L$, or quadratic in $\xi = 2x/L$ with the middle node
  at $x = 0$ - and `ShapeFunctions<NN>(kind, localPosition, L)`, a compressed vector of $3\,NN$ entries per kind of
  `SF` (the position, its derivatives by $x$, $y$, $z$, $y$ and $x$, $z$ and $x$): entry $3n + k$ multiplies vector $k$
  of node $n$, so a field is `Map` of the vector and the coordinates.
- **Deformations as functions of the slopes**: the twist and curvatures of $[\rv_y, \rv_z, \rv_y', \rv_z']$ (12
  values), the axial and shear deformation of $[\rv_x, \rv_y, \rv_z]$ (9), the cross-section deformation of
  $[\rv_y, \rv_z]$ (6), each a template on the number type; the slopes are linear in the coordinates, $\mathbf{s} =
  \mathbf{P}\qv$. The frame of the cross section is the symmetric basis of $\rv_y$, $\rv_z$, the frame of
  `NodePointSlope23` and of the output `Rotation` (#2228, #2992).
- **Forces** (`ElasticForces<NN>`): per integration point the deformation and its derivative by the element
  coordinates by automatic differentiation (`EXUmath::AutoDiffVectors`), the stiffness and the viscous damping of the
  same form; with `energy` only the elastic energy, by the same deformations and rules.
- **Jacobian** (`ElasticForcesJacobian<NN>`, `AddDeformationJacobian`, #3213): the forces are
  $\mathbf{P}\tp\mathbf{g}\tp\boldsymbol{\sigma}$ with $\mathbf{g} = \partial\mathbf{d}/\partial\mathbf{s}$; their
  derivatives by $\qv$ and $\dot\qv$ by the second derivatives $\mathbf{H}_k = \partial^2 d_k/\partial\mathbf{s}^2$ of
  nested automatic differentiation by the slopes - the size of the slopes (at most 12), not of the coordinates -, then
  $\mathbf{P}\tp[\dots]\mathbf{P}$ in the coordinates.
- **Mass matrix**: precomputed once (`PreComputeMassTerms`, `MassMatrix<NN>`), integrated exactly from $\rho A$ and the
  second moments of the section; `computeMassMatrixInversePerBody` is refused.
- The position, rotation and mass-weighted Jacobians of the markers and loads (`PositionJacobian<NN>`,
  `RotationJacobian<NN>`, `JacobianTransposedTimesVectorDerivative<NN>`, `MassWeightedPositionJacobian<NN>`) and the
  outputs (`PointValue<NN>`, `SectionStrains<NN>`) use the same shape functions.

## 2. Integration

Reduced integration against shear and membrane locking (`OrderCurvature`, `OrderAxialShear`: 1 Gauss point for 2
nodes, 2 for 3 nodes); the cross-section penalty at the Lobatto points, the nodes (2 or 3); the mass matrix with 2 or
3 Gauss points, exact. `StrainLocal` and `CurvatureLocal` are given at the integration points of the forces: constant
in the 2-node element, linear in the 3-node element.

## 3. The stress-free reference

`strainIsRelativeToReference` $f_{ref}$ and the constant `referenceAxialShearStrain` $\boldsymbol{\gamma}_0$ and
`referenceTwistCurvature` $\boldsymbol{\kappa}_0$ (#3668): at each integration point the deformation of the stress-free
state is the constant one plus $f_{ref}$ times the deformation of the reference configuration of the nodes, computed by
the same functions from the reference coordinates (`ElementCoordinates` of `ConfigurationType::Reference`); the forces
act on the difference, the cross-section penalty likewise on its value minus $f_{ref}$ times its reference value. With
$f_{ref} = 0$, the default, the straight beam with unit, orthogonal cross-section vectors is stress-free; with 1 a
curved or twisted reference configuration of the nodes, as `beams.GenerateBeamElementsAlongCurve` creates it; the
constant strains give a precurved or pretwisted beam, a heated bimetal strip or a piezo layer without loads.
$f_{ref}$ is a real factor, so the reference deformation is computed only where it is not zero.

## 4. What takes only the 2-node element

`MarkerBodyBeamShape`, and with it `ObjectJointSliding`, take the 2-node element only: the pre-assemble check of the
marker refuses a 3-node ObjectANCFBeam. `MarkerBeamCurve` takes both, the middle node of a 3-node element at the half
of its length.

## 5. Tests

`ANCFBeamTest.py`, `ANCFBeamJacobianTest.py` (the analytic Jacobian against differences), `ANCFBeamEigTest.py`,
`ANCFBeamGeometricallyExactComparisonTest.py`, `ANCFBeam3NodeTest.py` (the 3-node element: a cantilever accurate with
a few elements), `ANCFBeamReferenceStrainsTest.py` (a quarter circle as stress-free reference with 2 and 3 nodes, a
reference curvature bending a straight cantilever into a circle without energy, a reference axial strain and twist);
`curveBuilderBeamsTest.py` (quarter circles of both orders against Castigliano).
