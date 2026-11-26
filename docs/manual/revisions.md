(sec-revisions)=
# Revisions

What changed between one release of Exudyn and the next, in prose, for somebody who has models
written against the previous one. Every single resolved issue is in the
[changelog](../../CHANGELOG.md), and the issues themselves are in the
{ref}`issue tracker <sec-issuetracker>`; this chapter is the short version, and a new section is
added on top of it at each release.

This chapter is deliberately short. The development behind it is recorded **step by step** in
plans and logs, which are working documents of the project rather than user documentation:
*revision2026* (what version 1.12 is) and *revision2026b* are closed, *revision2026c* is open.
They are linked from the [developer documentation](../dev/README.md), together with the
[decisions](../dev/DECISIONS.md) that set the course of the project.

(sec-revisions-after-1-13)=
## After version 1.13

**`ObjectANCFBeam` with 3 nodes** (#3663): two nodes give the linear element, three nodes - left, middle, right -
the quadratic one, with reduced integration against locking; a cantilever converges with a few quadratic elements.
Its mass-weighted Jacobian, used by `LoadMassProportional`, put the whole weight on the last node (#3664): a free
element under gravity turned; results of `ObjectANCFBeam` models with gravity change. The inertia of its cross section
vectors (#3665) now comes from the second moments of the section, $J_{yy}$, $J_{zz}$, $J_{yz}$ of
`BeamSection.inertia`: before, only the sum of the two vectors had mass, weighted in global directions, so the mass
matrix was singular and depended on the orientation; results of dynamic `ObjectANCFBeam` models change.

**`MarkerBeamCurve` on 3D beams** (#3666, #3667): the curve along a chain of `ObjectANCFBeam` elements with 2 or 3
nodes or of `ObjectBeamGeometricallyExact` elements, its frame from the cross sections, so that a body guided with
locked rotations turns with the twist of the beam; `sectionOffset` puts the curve on a point of the cross section, a
rail on the surface of the beam.

**Precurved `ObjectANCFBeam`** (#3668): with `strainIsRelativeToReference` = 1 the reference configuration of the
nodes is stress-free, a curved or twisted beam keeps its shape without loads; `referenceAxialShearStrain` and
`referenceTwistCurvature` add constant strains without stress, e.g. the curvature of a heated bimetal strip or of a
piezo layer. The default, the straight beam stress-free, is unchanged.

**Friction in the contact of two tubes** (#3669): `ObjectContactCurveCurve` has the contact law of the other
primitive contacts - the exponent, the impact models with the restitution coefficient and the regularized dry friction -
for the point and the line contact, and a `contactForceUserFunction`, as `ObjectContactSphereCurve` now has too; its
data node has 7 coordinates instead of 5.

**`ObjectContactCircleCurve`** (#3674): a circle of a rigid marker - a wheel, a roller, with a sharp or a round rim -
against a tube on a curve marker, with the contact law, friction and user function of the other tube contacts; a
wheel rolls on a rigid or flexible rail.

**Damping of `ObjectBeamGeometricallyExact`** (#3675): the diagonal of the damping matrix of its `BeamSection` damps
the rates of its strains, Kelvin-Voigt; it was not used before, and a damping matrix with other entries is now rejected.

**The deformation of beams drawn scaled** (#3676): `visualizationSettings.bodies.deformationScaleFactor` now also
scales the displacements of the ANCF cables, `ObjectANCFBeam` and the geometrically exact beams in the drawing, for
structures that do not move as a whole; `rollerCoasterFlexible.py` has the damped track and the setting.

**The label of the vertical axis of the scopes** (#3682): drawn upwards left of the tick labels, `yLabel` or, if it is
empty, the output variable shared by all lines of the scope (`Position`, `Velocity Y`); before, only a given `yLabel`
was written above the plot.

**The closest points of two tubes at the end of a curve** (#3683): `ObjectContactCurveCurve` converges when the
closest point lies at the end of an open curve, e.g. at the end of a beam lying on another one; before, the iteration
did not converge there and the contact force was that of the last iterate.

**`ObjectContactCircleCable2D` on a moving circle** (#3685): the force on the circle no longer counts the share of a
neighbouring segment twice; the results change where the circle is on a moving body and two neighbouring segments are
in contact.

**`exudyn.curves.CurveBuilder`** (#3686): curves built piece by piece - lines, arcs, helices, twists, transitions of
continuous curvature, splines through points or frames, symbolic curves with a tolerance, closed curves - for the
curve markers and for beams.

**`beams.GenerateBeamElementsAlongCurve`** (#3687): beam elements of every beam type along a curve, stress-free in the
curved reference configuration, with a number of elements or a largest element length, and the curve marker on
request.

**`ObjectJointSliding` and `MarkerBodyBeamShape` deprecated** (#3693, #3694): they warn when added and are removed in
1.15; `ObjectJointCurve` on one `MarkerBeamCurve` over the chain of beam elements replaces them - no list of markers
and offsets, the data node `[segment, s]` with `segment = -1` for the one that contains `s`. `ANCFslidingJoint.py`
and `NGsolveFFRFSlidingJoint.py` use it. The curve is a C2 B-spline of the nodes, not the shape of the elements: under
a concentrated load on a very flexible beam the results differ, e.g. by 0.7 % of the sliding coordinate in
`ANCFslidingJoint.py` with 48 elements, and by less with more elements.

**`ObjectContactFrictionCircleCable2D` with `offset`** (#3695): the offset of the contact, as the frictionless
`ObjectContactCircleCable2D` has; the two items compute the gap and the forces on the markers in the same code.

**`CompileExport` on Linux and macOS** (#3701): the compiled export of a `SymbolicSystem` links the C++ runtime; before,
the library could not be loaded there.

**`MaterialSolidUser`, a solid law of a user function** (#3688): the second Piola-Kirchhoff stress of a
`stressUserFunction(mbs, t, itemNumber, X, E, E_t, h0, h, parameters)` of the strain and its rate at each integration
point of `ObjectSolidTetrahedron` and `ObjectSolidFEM`, symbolic - in the threads, its derivatives from the recording -
or in Python, its derivatives by central differences; the parameters of the law in `userParameters`. Laws of the
invariants (Neo-Hooke, Mooney-Rivlin), anisotropic and viscous laws (Kelvin-Voigt with $\dot \Em$) are written in a
few lines; `materialSolidUserTest.py` checks Neo-Hooke and Mooney-Rivlin against the built-in materials.

**`ObjectContactCurveTriangle`, a floor for beams** (#3699): a tube - a curve marker with a radius, e.g. a
`MarkerBeamCurve` along beams - against a triangle or a planar quad of a rigid marker, a line contact integrated by 4
Gauss points per segment of the curve, with the contact law and friction of the primitive contacts; beams lying on the
ground come to rest. `flexibleBeamsFalling.py` has the floor.

**The time and the integration point in symbolic user functions** (#3689): `mbs.systemData.GetTime(configurationType)`
is read at every call of a recorded function, e.g. the step size `t - mbs.systemData.GetTime(StartOfStep)` of a rate
law, without keeping it from the threads. In the `stressUserFunction` of `MaterialSolidUser`,
`mbs.GetObjectOutputBody(itemNumber, variableType, X)` with the arguments of the law reads the temperature, position,
displacement and velocity of the integration point, which the element gives.

**`MarkerBeamCurve` on the shapes of the elements** (#3700): with `elementShape=True` each segment is the shape of its
element - the Hermite polynomial of an ANCF cable, the polynomial through the nodes of the other beams - instead of
the curvature continuous B-spline, so that a joint acts on the nodes of its element only. `ObjectJointCurve` on it
gives the results of `ObjectJointSliding`, to round-off.

**Beams drawn with a deformation scale: the cross sections turn with it** (#3704): with
`bodies.deformationScaleFactor` the sections of the 3D beams are drawn with their rotation relative to the reference
scaled by the factor; before, they were drawn in the global orientation as soon as the factor was not 1. The height
of the 2D beams turns with the scaled angle and keeps its length.

**`MaterialSolidUser` with a history** (#3690): `numberOfHistoryVariables` per integration point; the
`stressUserFunction` gets the history of the start of the step `h0` and as stored now `h`, and returns the stress and
the updated history, which the element keeps in its data node. Plasticity, viscous and damage laws are written as user
laws: `materialSolidUserHistoryTest.py` reproduces `LawPlasticityJ2` and `LawViscoelasticMaxwell` to round-off. The
output variable `HistoryLocal` gives the history of a material at a local position or a mesh node.

**`MaterialSolidUser` with switches** (#3691): the `postNewtonUserFunction` of the material is called at each
integration point after a converged Newton solve and returns an error, a recommended step size and the new history -
stick and slip, a crack open or closed; the solver repeats the step while the error exceeds
`discontinuous.iterationTolerance`. `materialSolidUserPostNewtonTest.py`: a Prandtl element in 3D, whose stress function
reads its state from the history, gives the results of `LawPlasticityJ2` under a cyclic load.

**Material laws as user functions, a guide** (#3692): the section *Material laws* of the symbolic user functions
collects how a law of `MaterialSolidUser` gets what it needs beyond the strain - the temperature, the position, a
history, the step size, a switch, an output - with the test models; `solidPiezoPatchTest.py` is a piezoelectric patch
actuator of the user law, whose voltage acts by the eigenstress and whose charge density is a history entry.

**A symbolic user function shared by several systems in threads** (#3705): a recording assigned to an item after it
had been evaluated in threads - e.g. to the items of a second system - deleted its copies for the threads, and the
next solve with `parallel.numberOfThreads > 1` corrupted the heap or crashed; now one recording serves any number of
items and systems.

**The theory of the nonlinear solid elements** (#3709): a section of the theory chapter, {ref}`sec-theory-solids`,
gives the theory `ObjectSolidTetrahedron` and `ObjectSolidFEM` share - the element, the strains, the equations, the
integration rules, the materials, the history at the integration points, the initial stress, the loads, the outputs -,
and their reference pages what is particular to each. `mbs.GetMaterialHistorySize(materialNumber)` gives the number of
history values per integration point of a material, the size of the data nodes of the solid elements.

**`MarkerBeamCurve` on `ObjectBeamGeometricallyExact2D`** (#3696): the curve of the positions of the nodes of 2- or
3-node elements in the plane, with the constant `director` as on `ObjectANCFCable2D`; `sectionOffset` must be zero.

**`ObjectJointCurve2D`** (#3697): `ObjectJointCurve` in the plane - 2 position equations and, with
`constrainRotation`, the rotation about $z$ locked to the tangent - for 2D bodies on a planar curve marker, e.g.
`MarkerBeamCurve` on 2D cables or 2D geometrically exact beams; on the curve of the cable elements (`elementShape`) it
gives the results of `ObjectJointSliding2D`, on the B-spline a curvature continuous path with the segment switching of
the curve markers.

**The solution in memory** (#3710): `simulationSettings.solution.storeInternal` keeps the rows of the solution file -
at the times of `solution.file.writePeriod`, with the quantities of `solution.file.export` - in memory, with or without
the file, up to `solution.internalSizeLimit` (50 MB). `mbs.GetSolutionData()` returns them, or the solution file of
the last simulation, as `LoadSolutionFile` does, and `mbs.SolutionViewer()` shows them without a file;
`mbs.ResetSolutionData()` frees them. See {ref}`sec-solver-storeinternal`. The header of a text solution file counts
the ODE1 velocities by `solution.file.export.ODE1Velocities`, as the rows are written; before, it counted them by
`export.velocities`, and a file with only one of the two could not be read (#3712).

**The warnings in `exudyn.diagnostics`** (#3711): every warning of the C++ core and of the Python library is counted
in the category `exudyn.diagnostics.warnings` by its class, e.g. `solver.minimumStepSize`, stored with the line of the
script (at most 1000 records) and printed for the first 10 of each class, as
`Python WARNING [file, line] (class): message`; a script or a library warns the same way with
`exudyn.diagnostics.Warn(event, message)`. `exudyn.config.suppressWarnings` stops the printing of all warnings, events
and deprecations, which are still counted. The category `solver` prints each of its events once (it counted them
only); the warnings of the library that were printed with `print` reach the log file now. See
{ref}`sec-solver-diagnostics`.

**Library errors raise** (#3716): the functions of the Python library that printed an ERROR and continued raise a
`ValueError` where the result would be wrong - `SetSolutionState` with a row out of range, `SolutionViewer` and
`AnimateSolution` with an illegal run mode or `rowIncrement < 1`, `RigidBodyInertia.Rotated` with a center of mass
not at the origin, `FEMinterface.AddElasticSupportAtNode` and `AddNodeMass` with several node types,
`ImportMeshFromNGsolve` with elements other than tetrahedra, `ReadNodesFromAbaqusInp` with a malformed file, the robot
Jacobians with more transformations than links - and warn through `exudyn.diagnostics.Warn` otherwise (an empty
solution, the dialogs). `graphics.SolidOfRevolution` sets `nTiles < 2` to 2 and draws at least two curved elements
around; `RigidBodyInertia` warns once about the triangle inequality; `robotics.mobile.Generatrix2Polynomial` warns
when the fitted roll is not convex, which it reported for the opposite case.

**`ObjectContactCircleCurve` with an analytic Jacobian** (#3698): faster on curves of many coordinates, e.g. the car of
`rollerCoasterFlexible.py` on wheels runs its 8 s in a minute instead of 40 minutes; with a
`contactForceUserFunction` the Jacobian is numerical.

**`ObjectANCFBeam` with an exact Jacobian** (#3213): the element computes the ODE2 Jacobian of its elastic forces and
their damping by nested automatic differentiation by the slopes of its integration points, in parallel with the other
objects, instead of the numerical differentiation by the system; `flexibleBeamsFalling.py` runs its first 0.5 s in
14 s instead of 23 s.

**Standard materials** (#3720): `exudyn.materials.StandardMaterial(MaterialName.Steel)` gives a `MaterialSolidBasic`
with the density, Young's modulus and Poisson's ratio of a common material - steels, cast iron, aluminium, titanium,
copper, glass, concrete, ABS, PLA, PMMA and a soft rubber -, typical values at room temperature for examples and first
models.

**`exudyn.FEM` without the old formats** (#3721): the module needs SciPy and says so at the import; the NPY file format
of NumPy 1.x is no longer read or written by `SaveToFile` and `LoadFromFile` of `FEMinterface` and
`ObjectFFRFreducedOrderInterface` - NPZ is the default -, so an old `.npy` file is loaded with Exudyn 1.13 and NumPy 1.x
and saved again as NPZ. Removed with the old internal sparse format of before 1.8.69: `useOldCSRformat`,
`CSRtoScipySparseCSR` and `ScipySparseCSRtoCSR` (the matrices are SciPy CSR matrices; `SparseTripletsToScipySparseCSR`
converts triplets), `ConvertDenseToCompressedRowMatrix` (`scipy.sparse.csr_matrix`), `AddEntryToCompressedRowSparseArray`,
`CSRtoRowsAndColumns` (`.shape`), `MapSparseMatrixIndices`, and the checks `scipyInstalled`, `WarnNumpy2`,
`CheckForSciPyAndWarn`, `CheckForSciPyAndError`, `CheckForSciPyMatrix`. The argument `forceVersion` of
`FEMinterface.LoadFromFile` is ignored.

**`exudyn.FEM` is a package** (#3725): the topic files `FEMcore` (the class `FEMinterface`), `mesh`, `misc`,
`importers`, `ngsolveInterface`, `CMS`, `FFRF` and `nonlinear`; `FEMinterface` keeps all its methods, and
`from exudyn.FEM import ...` works as before. A script that imported a file of the package by its path, rather than
`exudyn.FEM` by its name, imports `exudyn.FEM` now.

**Internal names of `exudyn.FEM` removed** (#3727): `VectorDiadicUnitMatrix3D` (`np.kron(v, np.eye(3)).T`),
`CyclicCompareReversed`, `FileNameToMode`, `ConvertHexToTrigs` and `ConvertTetToTrigs`
(`FEMinterface.VolumeToSurfaceElements`, `GetSurfaceTriangles`), `ResortIndicesOfCSRmatrix`, `ResortIndicesOfNGvector`
and `ResortIndicesExudyn2NGvector` (`ImportMeshFromNGsolve` sorts), `PostProcessingModesToStorage` and
`PostProcessingModesFromStorage` (`FEMinterface.SaveToFile`, `LoadFromFile`), `Tet4`, `FiniteElement` and
`MaterialBaseClass` (`ComputePostProcessingModes`; `ObjectSolidTetrahedron`, `ObjectSolidFEM` and the material items),
and `FEMinterface.CheckConsistency`, which only printed. The default arguments of the functions of `exudyn.FEM` that
were lists are tuples.

**Mass and stiffness matrices without NGsolve** (#3729): `FEMinterface.ComputeMassAndStiffnessMatrices(material)`
computes the mass and stiffness matrices of a tetrahedral mesh with the elements of `ObjectSolidFEM`, for a material item
or one per element set; the eigenmodes, the Hurty-Craig-Bampton modes and the other computations of `FEMinterface`
follow from them, for a mesh of `CreateTetrahedralBlockMesh` or of the Abaqus import as well.

**Sections from a material** (#3740): `exudyn.materials.BeamSectionFromMaterial(material, sectionGeometry)` computes
the `BeamSection` of a linear elastic material and a polygon, circle, ellipse or tube - area, second moments, torsion
constant, shear correction, inertia per length, the damping matrix from the Rayleigh $\beta$ of the material;
`RectangularSection`, `CircularSection` and `TubeSection` create the geometries; `PlateSectionFromMaterial(material,
thickness)` gives the `PlateSection` of an isotropic plate, and `PlaneStressMatrix` its material matrix, which
`ShellMesh` uses.

**Beam generators and ShellMesh take a section** (#3739): `GenerateBeamElementsAlongLine` and
`GenerateBeamElementsAlongCurve` take `beamSection`, which gives the section parameters of a copy of `beamTemplate`, or
without a template those of a beam of `beamType` (default `ObjectANCFBeam`); `GenerateBeamElementsAlongCurve` needs no
template then. `ShellMesh` takes `plateSection` instead of `youngsModulus`, `poissonsRatio`, `density`, `thickness` and
the damping factors; its two damping factors default to None, meaning 0.

**Cables, 2D beams and the thin plate take a section** (#3737): the item classes of `ObjectANCFCable`,
`ObjectANCFCable2D`, `ObjectALEANCFCable2D` and `ObjectBeamGeometricallyExact2D` take `sectionData`, a `BeamSection`,
and `ObjectANCFThinPlate` a `PlateSection`, which fills their section parameters - e.g. the bending stiffness of a 2D
beam from `stiffnessMatrix[5][5]`; the item page lists the map. Either the section or the parameters is given: a
section together with a section parameter, two entries that must be equal and differ (the two bending stiffnesses of
`ObjectANCFCable`) and a coupling of the entries used raise a ValueError. In the item classes, the section parameters
default to None, which stands for their former default. The dictionary of the item has the parameters, as before.

**The section classes** (#3736): `BeamSection`, `BeamSectionGeometry` and the new `PlateSection` (the section data of
`ObjectANCFThinPlate`) take their members as keyword arguments, `exu.BeamSection(stiffnessMatrix=C, massPerLength=m)`;
`GetDictionary` returns the members - it returned an empty dict, and pickling lost the data -, `SetDictionary` raises
for an unknown key, and the repr is the constructor call. They are documented on the page
{ref}`sec-cinterface-structuralelements` of the Python-C++ interface instead of the structures pages; the members, their
names and defaults are unchanged.

**Tubes and circles drawn for beams** (#3735): `BeamSectionGeometry` has `crossSectionType` `Tube` with `innerRadius`
(the outer radius is `crossSectionRadiusY`), drawn as the outer and the inner surface with rings at both ends; a
`Circular` section is drawn as a circle or an ellipse of its two radii instead of a line; both with
`general.circleTiling` segments.

**The interface joint** (#3742): `ObjectJointInterface` joins two `MarkerSuperElementInterface`, or an interface and
a rigid marker, by Lagrange multipliers - equal positions, rotations and field amplitudes -, the constraint counterpart
of `ObjectConnectorInterfaceSpringDamper`; see {ref}`sec-theory-cms-interfacetie`.

**The Jacobian of a contact after a switch of the patch or segment** (#3757): a contact or joint that takes the
coordinates of the new patch or curve segment of its marker - `ObjectContactSphereSurface` on plates and meshes, the
curve contacts, `ObjectJointCurve` on beam and superelement curves, the sliding joints - also differentiates by them
numerically; before, its Jacobian had the columns of the first patch, and Newton slowed down or failed once the body
of the surface deformed, e.g. a heavy ball crossing the elements of a soft plate.

**`mbs.DeleteMaterial` of a material in use** (#3767): a material that an object uses is not deleted (a ValueError
names the object), and the objects on the materials after the deleted one take their new numbers; before, the object
kept a number that pointed to another material or to none.

**`SolveImplicitRungeKutta(method='LobattoIIIC4GGL')`** (#3765): the method of `exudyn.symbolics.advancedSolvers` has the
name of the C++ solver, `DynamicSolverType.LobattoIIIC4GGL`; the name `'LobattoIIIC4-GGL'`, which no release had, is
gone.

**The surface of hexahedra points outward** (#3758): `FEMinterface.VolumeToSurfaceElements` orients the triangles of
`Hex8` and `Hex20` elements by the sign of the volume of each element, as for the tetrahedra; before, all triangles of
a hexahedral mesh in the node order of Abaqus C3D8 and C3D20 pointed inward, and the renderer lit their back side.

**`FEMinterface.VolumeToSurfaceElements` in linear time** (#3753): the faces are counted by their nodes, so that the
surface of 24 000 Tet4 takes 0.05 s instead of 21 s; `CreateTetrahedralBlockMesh` and the mesh imports, which call it,
are as much faster. The triangles, their order and orientation are the same; elements in several lists are allowed.

**Joints on superelement markers along the Euler parameters** (#3215): `MarkerSuperElementRigid` and
`MarkerSuperElementPosition` on a superelement with an Euler parameter reference frame (`ObjectFFRFreducedOrder`,
`ObjectFFRF`) give the derivative along the Euler parameters, which the local Jacobians of the joints and connectors on
them lacked; their constraint Jacobian is now the derivative of the equations also off the unit sphere, where the
predictor of a time step puts the parameters.

**`ObjectANCFThinPlate` drawn with `deformationScaleFactor`** (#3756): the plates draw their displacements scaled by
`visualizationSettings.bodies.deformationScaleFactor`, as the beams and the superelements: the mid surface and the
slopes of the scaled displacements, the thickness along the normal of these slopes.

**A contact switching at the start of a step** (#3755): a contact whose gap closes closer to the start of a step
than `timeIntegration.minimumStepSize` - after the step was reduced to reach the contact, or with the contact at a
step boundary - no longer stops the implicit solver: the state switches in a step of the minimum step size.

**Examples of flexible bodies** (#3754): `flexBodyDemoPlasticCantilever.py` - an elasto-plastic `ObjectSolidFEM`
bar with a sphere on `MarkerSuperElementRigid`, hit by a ball and bent for good -, `flexBodyDemoSlidingRails.py` - a
carriage on two flexible `ObjectFFRFreducedOrder` rails with `MarkerSuperElementCurve` and `ObjectJointCurve` -, and
`flexBodyDemoTiedBodies.py` - a pendulum of two reduced pieces with the interface modes `FlexibleIE` and a rubber
`ObjectSolidFEM` end, tied by `ObjectJointInterface`.

**Contacts on deformable surfaces: `MarkerPlateSurface` and `MarkerSuperElementSurface`** (#3749): the elements of
`ObjectANCFThinPlate` - the midsurface or a face - and the triangles of a mesh (3 or 6 mesh nodes, the faces of Tet4
and Tet10) of `ObjectSolidFEM`, `ObjectFFRFreducedOrder` and the other superelements are surfaces for
`ObjectContactSphereSurface`: a ball on a plate or on a solid, as on a rigid surface; the contact takes the coordinates
of its active patch only. See {ref}`sec-theory-surfaces`.

**`MarkerRigidSurface` and `ObjectContactSphereSurface`** (#3746): the first surface marker puts the patches of
`exudyn.surfaces` on a rigid marker, and a sphere touches it on the side of its normal - a ball on a plate, in a bore,
on a dome -, the closest point on the active patch, the patch switched after a step, with the contact law, friction and
user function of the other primitive contacts; `mbs.GetMarkerSurfaceOutput` evaluates a surface marker; see
{ref}`sec-theory-surfaces`.

**Surfaces in 3D: `exudyn.cUtilities.Surface` and `exudyn.surfaces`** (#3745): the surface of the coming surface
markers, of rectangular patches - planes, parts of cylinders, spheres and ellipsoids, exact, and Bezier patches up to
degree 5 -, with the position and its derivatives to the second order, the unit normal and its derivatives, boxes and
the closest point on a patch and over the patches in reach; `exudyn.surfaces` writes the patches.

**Reduced bodies joined at an interface** (#3733, #3741, #3743): `MarkerSuperElementInterface` gives the pose of an
interface of an `ObjectFFRFreducedOrder` and the amplitudes of its fields, which it evaluates anywhere through their
coefficients from `FEMinterface.GetInterface`, and `ObjectConnectorInterfaceSpringDamper` joins two such interfaces by
an elastic layer - a normal and a tangential stiffness and damping at the nodes of the interface or at points given, or
a `tractionUserFunction` per point for nonlinear laws and gaps; `exudyn.FEM.InterfaceQuadrature` gives the points of a
simplified section (#3744) -, so that the parts of a body, each reduced with the
modes of `FlexibleIE`, deform as one body; on `ObjectSolidFEM` the marker takes the best-fit rigid motion of the interface, so that
the spring-damper joins a reduced part to a geometrically nonlinear one (#3734); see {ref}`sec-theory-cms-interfacetie`.

**Interface elements between RBE2 and RBE3** (#3732): `ComputeHurtyCraigBamptonModes` computes the static modes of
`HCBstaticModeSelection.FlexibleIE` - RBE3 plus the weighted projections of the interface displacements on polynomial
fields - and of `PolynomialIE` - RBE2 plus these fields, which the interface nodes follow exactly -, with
`interfaceFields` a list of `'stretch'`, `'shear'`, `'warping'`, `'bending'` or a degree; without fields they are RBE3
and RBE2. `FEMinterface.GetInterface` gives the frame, the coordinates and the fields of an interface and the projector
of its amplitudes, and the mode computation keeps them in `FEMinterface.interfaces`. A C profile cut in two reduced
bodies, tied by these amplitudes, twists as the one body to 0.4 percent with fields of degree 3, against +4.5 percent
with RBE3 and -42 percent with RBE2.

**Material items in `exudyn.FEM`** (#3731): `ImportMeshFromNGsolve(mesh, material=...)`,
`ComputePostProcessingModes(material=...)`, `ComputePostProcessingModesNGsolve(fes, material=...)` and
`CreateNonlinearFEMObjectGenericODE2NGsolve(mbs, mesh, material=...)` take a `MaterialSolidBasic` item or its dict, for
the regions of an NGsolve mesh `{name: material}`, the last also a material number of `mbs`; so one material item serves
the modes, the reduced body and `ObjectSolidFEM`. The old arguments - density, Young's modulus and Poisson's ratio,
`materials`, `KirchhoffMaterial` - stay; one way is given at a time.

**The weights of Tet10 interfaces** (#3730): `FEMinterface.GetNodeWeightsFromSurfaceAreas` takes the 6-node triangles
of a quadratic mesh, a corner $A/19$ and a mid node $16A/57$ of each triangle, for every source of the mesh. Before,
the mid nodes of an interface of `CreateTetrahedralBlockMesh` or of the Abaqus import had weight 0, and those of the
NGsolve import $A/4$ of each face from its split into 4 flat triangles. Models with RBE3 modes or with
`MarkerSuperElementRigid` on a Tet10 interface change: a cantilever under an end moment by these weights rotates its
end face as the beam to 0.2 percent instead of 5 percent.

**The stresses of Tet10 meshes in reduced bodies** (#3748): `FEMinterface.ComputePostProcessingModes` evaluates the
strains of the quadratic shape functions at the ten nodes of each Tet10, averaged at the nodes, and computes all modes
at once. Before, it took the corner tetrahedra: the mid nodes had zero stress and the variation within an element was
lost - in a wall of one element, about half the stress. The stresses of a reduced body now agree with those of
`ObjectSolidFEM` on the same mesh; stress and strain contours of Tet10 models of `ObjectFFRFreducedOrder` change.

**`ComputeHurtyCraigBamptonModes` checks its weights** (#3722): `boundaryNodesWeights` that do not fit
`boundaryNodesList` raise a ValueError; the check never ran, and wrong weights failed later with an IndexError or gave
wrong modes.

**The step after a reduction of the step size** (#3717): the implicit time integration restarts a rejected step from
the algorithmic accelerations of the start of the step and with a new Jacobian; before, the step with the smaller step
size started from the algorithmic accelerations that the rejected step had changed and, with modified Newton, from the
Jacobian of its last iteration. Results of models whose steps are reduced change slightly, and they no longer depend on
the round-off of a run with several threads.

**`CoordinateConstraint` drawn smaller, without a circle at the ground** (#3707): the circles at the markers have the
diameter of a twentieth of `connectors.defaultSize` (5 mm by default) instead of the whole size, and a marker on a
ground node gets none, whose position has no meaning for a coordinate; a solid clamped by constraints to one ground
node showed a large ring there.

**Contour plots of beams with a cross section** (#3677): `ObjectBeamGeometricallyExact` and `ObjectANCFBeam` drawn
with a `sectionGeometry` show the contour colors on the section; before, only the line drawing had them, and a contour
plot of their strains or section forces showed nothing.

**The slopes of the ANCF nodes drawn as a basis** (#3678): `nodes.showNodalSlopes` draws the slope vectors with
`nodes.basisSize` times their length, in the colors of their axes, as arrows or with `nodes.drawNodesAsPoint` as lines,
instead of lines in the color of the node scaled with its size; `nodes.showBasis` draws the frame of the slopes of
`NodePoint2DSlope1`, `NodePointSlope12` and `NodePointSlope23`. `NodePointSlope12` drew its slopes in the frame of
`NodePointSlope23`, `NodePointSlope1` always along $x$.

**Section quantities of `ObjectANCFBeam`** (#3679): the output variables `StrainLocal`, `CurvatureLocal`, `ForceLocal`
and `TorqueLocal`, for sensors and contour plots, as the other 3D beams have them.

**`GenerateBeamElementsAlongLine` for all beams** (#3680): also `ObjectANCFBeam` with 2 and 3 nodes and
`ObjectBeamGeometricallyExact`, with the new arguments `axisY` (the orientation of the cross section) and `nodeType`.

**The roller coaster on wheels** (#3684): `rollerCoasterFlexible.py` runs the car on two bogies with wheels and
guide rollers on two rails of the flexible track, through `ObjectContactCircleCurve`; the joint version stays as an
option.

**`flexibleBeamsFalling.py`** (#3672): three flexible beams falling across two rods and onto each other through
`ObjectContactCurveCurve`, until 1.6 s, when they lie on the rods and on each other; the manual section on curves
explains the step size at impacts.

**`rollerCoasterFlexible.py`** (#3673): the roller coaster on a flexible track of geometrically exact beams on posts,
the car on `MarkerBeamCurve` with the spline of the track as reference curve.

**Images of a stored solution without a window** (#3661): `SC.renderer.RedrawAndGetImage(useRaytracer=True)`,
`GetGraphicsData`, `ZoomAll` and `ZoomToItem` drew the current state also after `SetSolutionState(...,
exu.ConfigurationType.Visualization)`, so every image of a solution showed its last step. A state written into the
Visualization configuration is now drawn until the current state is written, a solver runs or the system is assembled.

**`ObjectJointSliding` without a force of its sliding coordinate** (#3652): as for `ObjectJointSliding2D` (#3603), the
algebraic coordinate of the sliding coordinate, its change in the step, acted as a multiplier on the cable coordinates;
on a moving cable this was a moment proportional to the step size. Results with a sliding joint on a flexible cable
change slightly. Both sliding joints take the sliding coordinate in the equations and outputs as the value of the data
node at the start of the step plus that change, also between a step and the next.

**Rigid bodies and geometrically exact beams only on rigid-body nodes** (#3649): `ObjectRigidBody2D` and
`ObjectBeamGeometricallyExact` accepted nodes of slopes (NodePoint2DSlope1, NodePointSlope12, NodePointSlope23) and
NodeUser and read a slope as the rotation; such a model is now refused at Assemble. The mass points are correct on
every node they accept, also at the node of a cable.

**The Newton iteration accepts a stagnation at the round-off level** (#3643): a step whose residual cannot be reduced
any more because the Newton increment is below the resolution of the coordinates - a body at rest on stiff contacts,
whose residual stays at about $10^{-10}$ - counts as converged instead of reducing the step to the minimum
(`newton.roundOffFactor`, `newton.stagnationContraction`, the event `newtonRoundOff` of `exudyn.diagnostics`).
Results of models that stagnated in some steps change slightly; `roundOffFactor = 0` gives the former behaviour.

**The explicit solvers take an eliminated coordinate out of the mass matrix** (#3639): a coordinate fixed by
`CoordinateConstraint` to the ground has its row and column of the mass matrix replaced by those of the unit matrix.
Before, the full mass matrix was solved and the acceleration of the coordinate set to 0 afterwards, which gave wrong
accelerations where the mass matrix couples it with free coordinates - beams and finite elements clamped by
constraints, e.g. an `ANCFCable2D` cantilever deflected 3 to 7 % less than with the implicit solvers. Results of such
models with the explicit solvers change. The automatic step size rejects a step whose error estimate is nan or
infinite and repeats it with a tenth of the step; before, the step was accepted and the solution became nan (#3640).
A stage whose coordinates are no longer finite rejects the step as well, instead of stopping with a singular mass
matrix (#3641).
A coordinate prescribed by `offsetUserFunction_t` gets its acceleration, by a difference in time, and its inertia
acts on the free coordinates coupled with it; before, its acceleration was taken as 0, and a finite element pulled by
prescribed coordinates moved differently than with the implicit solvers (#3645). The reaction force of an eliminated
`CoordinateConstraint` is computed; before, its `Force` was 0 under the explicit solvers (#3644).
`ObjectContactConvexRoll` recommends the step to a switch of the contact from the rate of the gap and no longer prints
a line at each switch (#3642).

**`MarkerRigidCurve`, the first curve marker** (#3647): a curve of `exudyn.curves` in the frame of any rigid marker
(rigid bodies, rigid nodes, kinematic-tree links, superelement frames), evaluated at a curve parameter with its
position, frame, curvature, velocities and Jacobians; `mbs.GetMarkerCurveOutput` reads it from Python.
**`ObjectJointCurve`** (#3650) guides a point or a rigid body along it - a slider on a rail, a roller coaster - with the
curve parameter as a coordinate of the joint, the rotations about the curve frame lockable and a driving force along
the curve. **`MarkerBeamCurve`** (#3651) is the curve along a chain of ANCF cables, open or closed (a belt), continuous
with its curvature across the elements, which deforms with the cable; `ObjectJointCurve` on it guides a body along a
flexible beam.
`ObjectJointCurve` turns a body about the tangent with the curve parameter by `twist` (a nut on a curved threaded
rod) and prescribes the curve parameter by `curveCoordinateUserFunction` (#3653); the example `rollerCoaster.py` runs a
car around a track with a loop and banked turns. The equation of the sliding coordinate of `ObjectJointCurve` and the
sliding joints is no constraint for the solver: the initial accelerations take the axial force, which acted only from
the first step on, and the check of the initial conditions no longer reports it (#3653).
`MarkerBeamCurve` takes elements of different length, continues the end elements of an open chain with their slopes
(the ends were straight), and adds the B-spline of the nodal displacements to an exact reference curve,
`referenceSegments` (#3654); a joint with locked rotations on a flexible curve takes the change of its curvature into
its Jacobian.
**`MarkerSuperElementCurve`** (#3655) is the curve through points embedded in a superelement - `ObjectFFRFreducedOrder`,
`ObjectFFRF`, `ObjectSolidFEM`, `ObjectGenericODE2` -, each a weighted mean of mesh nodes, continuous with its
curvature, on an exact reference curve in the body frame if given; `FEMinterface.CurveSamples` embeds a curve in the
mesh. `ObjectJointCurve` on it guides a body along a deformable solid or its reduced-order model. On `ObjectFFRF`,
`ObjectSolidFEM` and `ObjectGenericODE2` a segment has only the coordinates of its samples (#3657).
**`ObjectContactSphereCurve`** (#3658) is the contact of a sphere with a tube, a curve marker with a radius - rigid,
on a beam or in a mesh: the closest point of the curve is followed by a local Newton iteration, with the contact law and
friction of the other sphere contacts; balls on rails, on wires and on flexible tubes.
**`ObjectContactCurveCurve`** (#3662) is the contact of two tubes: point contact where they cross, line contact along
a window of one curve where they are nearly parallel, blended in between; rods on rods, a cable lying across a tube.
How the curves are built, how smooth they must be for a use and how their users switch the segments is explained in
{ref}`sec-theory-curves` (#3659); the example `curveMarkersDemo.py` (#3660) shows beads on a C1 and a C2 wire, a
sleeve on a flexible cable and a marble on two rails, with the force at a jump of the curvature and the error of the
steps that switch a segment.

**Curves in 3D: `exudyn.cUtilities.Curve` and `exudyn.curves`** (#3646): the curve of the coming curve markers, of
cubic and quintic polynomial segments and exact screw segments (lines, arcs, helices), with the position, a frame of
the tangent and a director and their derivatives, boxes and the closest point; `exudyn.curves` builds it from screws,
Hermite data, quintic transitions and C2 or C4 splines through points with a rotation-minimizing director.

**`exudyn.diagnostics` counts what happened in a run** (#3638): events that do not stop a simulation but explain its
result, in the categories `localIterations` (a local iteration of an item that did not converge), `itemWarnings`
(an item outside its valid range, e.g. a sliding joint at the end of its chain), `solver` and `deprecation`. Each has
`counts`, `reportLevel` (0 counts, 1 also stores records with the item, the system and the time, 2 also prints),
`GetRecords()` and `Reset()`; `exu.diagnostics.Summary()` and `HasEvents()` cover all, and a solver with
`verboseMode` >= 1 prints the counts at its end. What changes for a script: `exu.sys['deprecationUse']` is replaced
by `exu.diagnostics.deprecation.counts`, keyed `'source.name'`; `exu.special.solver.initialConstraintsViolations` by
`exu.diagnostics.solver.counts['initialConstraintsViolations']`; `exu.special.deprecations.recordUse` is removed, as
the uses are always counted. The one-time warnings of the sliding joints, of `ObjectJointALEMoving2D` and of
`ObjectContactCurveCircles` are printed once per event name and counted; that of `ObjectContactConvexRoll` is
counted only. See {ref}`sec-solver-diagnostics`.

**ObjectContactCurveCircles has a new contact model** (#3634): the segments are straight, cubic or quintic
(`polynomialData` with 0, 2 or 4 columns, used by the contact), and the penetration, radial to the circle, is integrated
along the parts of the curve inside the circle (`contactModel = 1`, the default) or taken at the deepest point of each
contact region (`contactModel = 2`), so that conformal contacts, joints and corners of segments and several contacts of a
circle give smooth forces; `contactModel = 0` is deprecated and computed as 1. The data node holds the contact regions,
2 values for each of `maximumContactRegions` (2) per circle, initialized with -1 - a node of the earlier size, 3 per
segment, is refused with the size it must have. Friction gives a torque on the circle body. The output variables are per
circle (`ForceLocal`, `DisplacementLocal`, `VelocityLocal`), and `Force` and `Torque` give the load on the curve body.
Results of models with the item change. Each circle gets the generalized forces of its own marker, also at an offset or
on bodies of different kinds (#3625). The item has an analytic Jacobian (#3635): Newton converges at the default
tolerances also for circles at rest, and a chain drive is computed several times faster.

**Roller chain drives** (#3631): `exudyn.machines` has `RollerChain` (from its dimensions, or
`RollerChain.FromStandard('08B')` for the chains of series B of ISO 606), `RollerChainSprocket` (the tooth form of
DIN 8196, its outline and its polynomial contact segments for ObjectContactCurveCircles) and `RollerChainDrive`, which
places the links around the sprockets with the rollers in the seats, the sprockets turned to match, and the remaining
links in a slack span, and creates the links, joints and contacts (`CreateItems`); `RollerChainDrive.CenterDistance`
gives the distance of two sprockets for a chain length. `graphics.RollerChainSprocket` and `graphics.RollerChainLink`
draw them. `chainDriveExample.py` is a drive of three sprockets with a tensioner built on them.

**CTRL-C stops a simulation cleanly**, in a console and with the interrupt of Spyder's kernel: the solver finishes the
current step, closes its files and prints `SIMULATION STOPPED BY USER (CTRL-C)`; a running Python user function
completes. With `exu.special.solver.throwErrorWithCtrlC = False` (the default) the solve returns normally, with `True`
it raises `KeyboardInterrupt`; a second CTRL-C raises `KeyboardInterrupt` at once. Before, the simulation ended with a
`SystemError` or a `ModelError` and the message `SOLVER FAILED`, for both values of the flag (#3628).

**A helical (screw) joint**, `ObjectJointHelicalZ` with `mbs.CreateHelicalJoint`: the frame of marker 1 turns about the
$z$-axis of marker 0 and moves along it by the pitch per radian; the five constraints can be switched off one by one
(with the coupling off it is the cylindrical joint, with the pitch zero the revolute joint) (#3421, #3423).

**`mbs.SetPreStageUserFunction(function)`**, `function(mbs, t)`, is called at the time of each stage of the solvers:
loads and control targets set there keep the order of the multi-stage solvers, which values set in
`PreStepUserFunction` reduce to about 1. The implicit Runge-Kutta solvers call `PreNewtonResidualUserFunction` (#3535).

**Intel MKL PARDISO as sparse solver** (experimental): `exu.LinearSolverType.PardisoMKL` factorizes and solves with
PARDISO when MKL is installed in the Python environment (`pip install mkl`); Exudyn loads it at run time, so nothing
changes without it. The residual is checked after the factorizations; above the tolerance the solve is refined on the
factorization (`refinementSteps`, 3), and a matrix that still fails is solved with `EigenSparse`'s SparseLU, the
next one with PARDISO again, up to `maximumFallbacks` (10) times, after which the simulation continues with
SparseLU, with a warning; the settings are in `simulationSettings.linearSolver` (`numberOfThreads`,
`residualCheckPeriod`, `residualTolerance`, `refinementSteps`) and `simulationSettings.linearSolver.pardiso`
(`fallback`, `maximumFallbacks`, `parameters`), and `exu.special.solver.PardisoInfo()` tells whether MKL is found
(#3431, #3538, #3633). `solver.GetLinearSolverInfo()`
of the solver classes, for example `mbs.sys['dynamicSolver'].GetLinearSolverInfo()`, gives the counters of the linear
solver of the last simulation as a dict: the factorizations and solves, those of SparseLU and of PARDISO, the checks,
refinement steps, perturbed pivots, fallbacks, the nonzeros in the factors and the memory of PARDISO (#3542). With several threads,
`simulationSettings.parallel.suspendWorkersDuringFactorization` lets the worker threads sleep during a factorization (#3428).
`exu.special.solver.multithreading.StartPersistentThreads(n)` keeps `n` threads for all solvers with
`parallel.numberOfThreads = n`, sleeping between the runs (#3437). `exu.special.solver.eigenSparse.parallelSubstitution`
(experimental) solves the factors of `EigenSparse` by the subtrees of a nested-dissection ordering on the threads
(#3432). `EigenSparse` solves with the rows of its factors, about twice as fast as the solve of Eigen (#3441);
`exu.special.solver.eigenSparse.solveByRows = False` switches back. `exu.special.solver.multiThreadingLoadBalancing` is
deprecated: every solve sets it from `simulationSettings.parallel.useLoadBalancing` (#3627). `view0.scene.hideMbs` ... `view3.scene.hideMbs` leave the graphics of chosen systems out of a view
(#3442). The raytracer always balances its tiles dynamically over its threads, so it reaches its
best time with `raytracer.numberOfThreads` near the number of logical processors (#3439); `raytracer.numberOfThreads = 0`,
the new default, selects that number (#3445). The raytracer has threads of its own, so it renders in parallel also while a
solver runs, from a user function or from the renderer thread (#3438). Its images are 13-23 % faster with the same result: the shadow of reduced resolution is smoothed in parallel, a hit is shaded only if it is the closest one, and a ray stops at its length (#3468); the shadow is precomputed at reduced resolution only if a light has a `lightRadius`, so without one the hard shadow is computed at full resolution instead of being blurred (#3469). Soft shadows are sampled on a spiral rotated from pixel to pixel, without the rings of the fixed pattern (#3475); `raytracer.advanced.adaptiveShadowSamples` traces a few samples first and the others only at the edges of a shadow (#3476); the shadow of reduced resolution is smoothed and interpolated by depth, so it does not bleed across silhouettes (#3477). Transparent objects let light through in proportion to their transparency (#3471), a directional light casts soft shadows with `lightRadius` as its angular radius in radians (#3472), and the shadow ray starts at a distance relative to the scene size (#3470). Images with shadows change slightly. A material with a `roughness` > 0 gets blurred reflections in the raytracer, with `raytracer.reflectionSamples` rays per pixel (default 8; 1 for sharp reflections), which multiplies the cost of its reflections (#3473). `raytracer.advanced.minimumShadowWeight` saves the shadow rays of weak reflections and refractions (#3486). The raytracer shows soft shadows by default: `raytracer.lightRadiusVariations` is 12 (was 1, hard shadows); `exportImages.saveImageTimeOut` is 30000 ms (was 5000), so that slow renderings finish their images (#3617). `ObjectFFRF` gives its mass matrix to the solver as sparse triplets,
8-20 times faster for meshes of some hundred to thousand nodes; its parameter `sparseMassMatrix = False` switches back
(#3449); `mbs.ComputeItem(body, exu.ComputeItemType.MassMatrix)` also works for a body with a
sparse mass matrix (#2183). `simulationSettings.linearSolver.dropThreshold` leaves out the entries of the sparse Newton
Jacobian that are tiny relative to their row and column - round-off of rotations and of numerical derivatives -; the
default 0 leaves out only exact zeros (#3448).
`MarkerSuperElementPosition` and `MarkerSuperElementRigid` on `ObjectFFRFreducedOrder` compute their sums over the mesh
nodes from weighted sums of the modes, formed once at Assemble: 30-170 times faster for interfaces of 135-620 nodes; the
parameter `precomputeMarkerModes = False` of the object computes them from the mesh nodes as before (#2184). A changed
`weightingFactors` of such a marker takes effect without a new Assemble; the position of a
`MarkerSuperElementPosition` with weights that do not sum up to 1 follows the floating frame like that of
`MarkerSuperElementRigid` (#3450).
`ObjectFFRF` computes its ODE2 Jacobian itself, as sparse triplets: 550 times faster than the numerical one at 1525
nodes, which shortens the whole simulation there by a third; its parameter `numericalJacobian = True` lets the system
differentiate it as before (#3447).

**Screws in the graphics**: `graphics.ScrewThread` draws external and internal threads, single- or multi-start, right- or
left-handed, with the metric, triangular, trapezoidal or square profile or one given as points, cut, chamfered or running
out at the ends; `graphics.HexagonPrism`, `graphics.Bolt` and `graphics.Nut` assemble heads, shanks and nuts;
`machines.MetricThread('M10')` gives the ISO metric coarse threads M2 to M60 with the sizes of the hexagon bolt and nut
(#3425).

**Contour colors in the raytracer follow the color bar inside a triangle**: the raytracer interpolates the contour value
between the vertices and then takes its color from the color bar, so that a coarse element whose value spans the range
shows all colors of the bar instead of a mix of its end colors; the 6-node triangles interpolate the value
quadratically. OpenGL interpolates the colors of the vertices as before, and `SC.renderer.GetGraphicsData()` returns
these colors (#3539). The 6-node triangles and quadratic lines with a contour color are split at least
`openGL.advanced.curvedTriangleContourMinTiling` times per edge (default 4, at most `curvedTriangleMaxTiling`), so that
the quadratic field of a flat element is drawn; 1 splits them by their curvature only (#3540). A value at the end of
the range is no longer drawn in the color outside the range by the round-off of the interpolation (#3541).

**OpenGL draws the faces without the computation info and the coordinate system**: with
`view0.window.showComputationInfo = False` and `view0.scene.drawCoordinateSystem = 0` the window and
`SC.renderer.RedrawAndGetImage()` showed only the background after the first frame (#3543).

**Tetrahedra from NGsolve**: `FEMinterface.ImportMeshFromNGsolve` stores the elements as `Tet4` (`meshOrder=1`) or
`Tet10` (`meshOrder=2`) in the node order of Abaqus C3D4 and C3D10, the corners positively oriented, and
`elementSets` has one set per material of the mesh, named as the material; with `meshOrder=2` the elements were the
four corners as `Tet4` before. `VolumeToSurfaceElements` gives outward triangles for tetrahedra of either orientation;
those of Abaqus meshes pointed inward (#3528).

**Materials as items**: `mbs.AddMaterial` adds a material - its type named by its solid law, `SolidBasic`,
`SolidNeoHooke` or `SolidMooneyRivlin`, with the density and the Rayleigh damping -, referred to by a `MaterialIndex`;
`GetMaterial`, `ModifyMaterial`, `GetMaterialParameter`, `SetMaterialParameter` (by a path, `'damping.beta'`),
`GetMaterialDefaults`, `GetMaterialNumber` and `DeleteMaterial` work as for the other items, and a pickled system keeps
its materials. The classes `MaterialSolidBasic`, `MaterialSolidNeoHooke`, `MaterialSolidMooneyRivlin` and
`LawDampingRayleigh` of `exudyn.itemInterface` give them as `ObjectMassPoint` gives an object, and the reference manual
has a page for each. The finite elements that use them follow (#3522).

**Solid tetrahedra**: `ObjectSolidTetrahedron` is a geometrically nonlinear solid element with 4 or 10 `NodePoint`
nodes (TET4, TET10) on a material item - St. Venant-Kirchhoff (`MaterialSolidBasic`), Neo-Hooke or Mooney-Rivlin, with
the Rayleigh damping of the material -, with an analytic Jacobian, the consistent or lumped mass, `linearKinematics`, and
`activeElement=False` for an element that only reads its nodes. The output variables `Strain` and `Stress` give the
Euler-Almansi strain and the Cauchy stress in global coordinates, `StrainLocal` and `StressLocal` the Green-Lagrange
strain and the second Piola-Kirchhoff stress (#3529).

**Meshes of solid tetrahedra**: `ObjectSolidFEM` is a mesh of these elements as one object, for large meshes: the
elements given as rows of mesh node numbers, the mass as sparse triplets, the work of the residual, the Jacobian and the
mass matrix split into tasks of `elementsPerTask` elements, which run on all threads together with the other items.
`MarkerSuperElementPosition`, `MarkerSuperElementRigid`, `MarkerBodyMass` and `LoadMassProportional` act on it, and
the strains and stresses are averaged at the mesh nodes, for sensors and contour colors.
`exudyn.FEM.nonlinear.CreateSolidFEM(mbs, fem, material)` adds a mesh of a `FEMinterface`,
`FEMinterface.CreateTetrahedralBlockMesh` makes the mesh of a block without a mesher, and
`exudyn.FEM.nonlinear.CreateSolidTetrahedraFromFEM` adds single `ObjectSolidTetrahedron` on elements of a mesh, for example as
views for the stress at a point. The single element now computes with the coordinates of its nodes, the displacements,
instead of differences of positions, which lowers the residual of round-off; for steel it was above the default
tolerance of Newton's method (#3531). A load on `MarkerSuperElementPosition` or `MarkerSuperElementRigid` is
differentiated by the coordinates of its mesh nodes and of the reference frame only, not by all coordinates of the
object; a static solve of 19683 coordinates with an end load takes 15 s instead of 570 s (#3532). The same holds for every connector and joint on these markers, on `ObjectSolidFEM`, `ObjectGenericODE2` and `ObjectFFRF`: the marker depends on these coordinates only, and its Jacobians from `mbs.ComputeItem` have these columns; a torsional spring between two faces of 289 nodes takes 1.2 s per Jacobian instead of 88 s (#3614). The translation of `localHT` of `MarkerSuperElementRigid` is a point fixed to the interface and turns with it - a joint or a lever arm away from the weighted position of the mesh nodes; before, it was a shift in the frame of the superelement, which on `ObjectSolidFEM` stayed fixed in space. `offset` is deprecated (removed in 2031) and sets this translation; `CreateFFRFReducedOrderObject` takes `superElementRigidMarkersLocalHTs` only. Models with an offset on `ObjectFFRFreducedOrder` change by the elastic rotation of the interface times the offset (#3621). `LoadMassProportional` on a body whose positions are linear in its coordinates, such as `ObjectSolidFEM`, is not differentiated, as it does not depend on them: the static Jacobian of a block of 6069 nodes under gravity takes 0.05 s instead of 2 s (#3618). `meanDilatation` of
`ObjectSolidTetrahedron` and `ObjectSolidFEM` takes the volumetric energy of a `MaterialSolidMooneyRivlin` with the
mean dilatation of each element, one pressure per element, so that nearly incompressible materials do not lock (#3544).

**Plasticity**: `LawPlasticityJ2` (`yieldStress`, `hardeningModulus`) in the group `plasticity` of
`MaterialSolidBasic` is J2 plasticity with linear isotropic hardening, additive in the Green-Lagrange strain;
`ObjectSolidTetrahedron` keeps the plastic strain of its integration points in a `NodeGenericData` (`dataNodeNumber`),
computes the stress by the radial return with the consistent tangent and writes the history after each step (#3545); `ObjectSolidFEM` takes it with one data node per element
(`dataNodeNumbers`), which `CreateSolidFEM` adds; the stress outputs include the plastic strain (#3550).

**Viscoelasticity**: `LawViscoelasticMaxwell` (`shearModuli`, `relaxationTimes`) in the group `viscoelasticity` of every
material type is generalized Maxwell viscoelasticity: branches of a spring and a dashpot on the deviatoric strain,
parallel to the solid law, their viscous strains kept in the data nodes of `ObjectSolidTetrahedron` and `ObjectSolidFEM`
(6 values per branch and integration point, #3551).

**Surface pressure**: `ObjectSolidTetrahedron` takes a pressure on its faces, `pressureFaces` (the faces of Abaqus
C3D4/C3D10) and `pressures`; with `followerPressure` it acts on the current faces with the follower stiffness in the
Jacobian, otherwise on the reference faces. The static solver ramps it with its load factor. With `activeElement=False`
only the pressure acts, so that single elements on the surface of an `ObjectSolidFEM` carry a pressure on the mesh (#3559).

**Rolling, drilling and the bristle of a contact**: `ObjectContactSphereTriangle` takes a rolling resistance
(`rollingFriction`, `rollingViscousFriction`), a drilling resistance about the normal (`drillingFriction`,
`drillingRadius`, `drillingViscousFriction`), both proportional to the normal force, and an elastic bristle of the
sliding friction (`frictionStiffness`, `frictionDamping`), so that a body under a load below the Coulomb limit rests
without creeping. The bristle needs 8 data coordinates instead of 4; `CreateSphereTriangleContact` takes the
parameters and sizes the data node (#3560). `ObjectContactCylinderTriangle` takes the rolling resistance about the
cylinder axis and the bristle of each of its contact points, which adds 4 data coordinates per point;
`CreateCylinderTriangleContact` takes the parameters and sizes the data node (#3546). `ObjectContactCylinderCylinder`
takes the rolling resistance about the axes of the cylinders, with the effective radius of the two, and the bristle
(#3548); `ObjectContactConvexConvex` the bristle (#3549). The limit of the bristle holds for its force with the damping,
also in ObjectContactSphereTriangle (#3572). Two cylinders lying side by side with a slight tilt are in line contact,
not in contact by their caps (#3571). `ObjectContactConvexConvex` takes the separation along a face normal where GJK reported a box resting on a face
as touching (#3573). `ObjectContactSphereTorus` takes the rolling and drilling resistance and the bristle
with the parameters and the data node of `ObjectContactSphereTriangle`, 8 data coordinates with the bristle; its
post Newton step estimates the error of a switch of the friction regime with the contact force (#3547). A sphere outside the plane of the torus
gets its contact by the projection of its center into that plane along the axis of the torus; before, the
projection shifted every coordinate by the distance to the plane (#3595).

**The weight of a curved ANCF thin plate**: a mass-proportional load on `ObjectANCFThinPlate` is its mass matrix times
the translation of the load vector, so that the weight of curved elements and of a variable thickness is exact; before,
it came from a coarser integration of the flat element, 6 % too small for a quarter hemisphere (#3567).

**The modified Newton method after a contact switches**: when a contact, friction or another switching connector reports
a change of its state in the discontinuous iteration, the modified Newton method updates its Jacobian for the next
iteration; before, the flag the objects set was read by no solver, and the Jacobian of the previous state was kept.
On the contact test models this saves 5 % of the Newton iterations and 12 % of the time; the results of contact
models change within the tolerances of the iterations, a bouncing impact model by its sensitivity to the step size.
`discontinuous.updateJacobianAfterSwitch = False` keeps the old behaviour (#3574).

**ANCF thin plate**: `ObjectANCFThinPlate` is no longer marked as under construction; its description names the
benchmarks the element is checked on, and the cantilever, hemispherical shell and Schwab plate tests show their
convergence over the mesh when run directly (#3566, #3568).

**The static solver and the reaction forces**: `SolveStatic` gives the Lagrange multipliers, and so the output `Force`
of the constraints and joints, with the sign of the dynamic solvers; before, they had the opposite sign after a static
solve. A script that reads a reaction force after `SolveStatic` sees the opposite sign now. The Jacobian of the static
solver now contains the derivative of the reaction forces with the sign of its residual. `CoordinateConstraint` and
`CoordinateVectorConstraint` give $\lambda$, the generalized force on marker 0; the force on marker 1 is
$-k_{m1}\lambda$ (#3552, #3553). The ODE2 rows of the residual and the Jacobian of the static solver, as
`MainSolverStatic` gives them, have the signs of the time integration: $\Km\qv - \fv + \Cm_{\qv}\tp\tlambda$ and the
tangent stiffness $\Km$ (#3562).

**The reaction torques of the 3D joints**: `TorqueLocal` of `ObjectJointGeneric`, `ObjectJointRevoluteZ`,
`ObjectJointPrismaticX` and `ObjectJointHelicalZ` is the torque of the joint on marker 0 in the joint frame $J0$, as
`ForceLocal` is the force. Before, it copied the multipliers of the rotation equations: the components about $y$ and $z$
had the opposite sign, and for the revolute joints the components about $x$ and $y$ were exchanged; a script reading
`TorqueLocal` gets other values now (#3581): a value $\tv_{old}$ recorded before converts to $(t_{old,x},\, -t_{old,y},\, -t_{old,z})$, for `ObjectJointRevoluteZ` and a `ObjectJointGeneric` with a free rotation about $z$ to $(t_{old,y},\, -t_{old,x},\, 0)$, at a deflected joint only approximately (#3587). `ObjectJointPrismatic2D` gives its torque as `Torque` (#3583).
`ObjectJointGeneric` refuses `alternativeConstraints=True`, whose equations have a singular Jacobian at the solution
(#3582). The descriptions of all constraints and joints say which marker and frame their reaction outputs refer to: the
force on marker 0, except the force on the disc of `ObjectJointRollingDisc` (#3558).

**Thermal expansion**: a material has the group `thermalExpansion`, `LawThermalExpansion` with the coefficient and the
reference temperature (#3522), and `ObjectSolidTetrahedron` and `ObjectSolidFEM` take prescribed nodal temperatures,
`temperature`: the elastic part of the deformation, without the thermal stretch, gives the stress (#3533). The output
`Temperature` gives the temperature, interpolated in `ObjectSolidTetrahedron` and at the mesh nodes of `ObjectSolidFEM`,
also as contour (#3586).

**The plastic strain as output and the strain as contour**: `ObjectSolidTetrahedron` and, at the mesh nodes,
`ObjectSolidFEM` give `StrainPlasticLocal`, the plastic part of the Green-Lagrange strain of `LawPlasticityJ2`. As
contour with component -1, `StrainLocal`, `Strain` and `StrainPlasticLocal` of six components show the equivalent
strain; before, they showed no colors (#3575). `ObjectSolidTetrahedron` draws the contour colors at its corners; before, its faces had one color (#3585).

**The renderer started after a solve** shows the current state: `SC.renderer.Start()` copies it to the visualization state; before, a renderer started after `SolveStatic` showed the state of the last update, often the initial one. If a SystemContainer created later took the renderer, `SC.renderer.Start()` and `mbs.SolutionViewer()` attach it to `SC` again, as long as it is not running (#3584).

**The distance of convex shapes resting on a face**: `exudyn.cUtilities.Distance` and the contacts using it
(`ObjectContactCylinderCylinder`, `ObjectContactSphereCylinder`, `ObjectContactConvexConvex`) take the face normals of
a box, a triangle and the caps of a cylinder or cone as candidates of the penetration normal: for two almost parallel
touching faces, EPA gave now and then the normal of a side face with a depth of the size of the shape (#3578).

**The automatic contour range of a nearly constant field** is at least `contour.advanced.minimumRelativeRange` (default
1e-4) times the larger of the absolute minimum and maximum, widened symmetrically: such a field is drawn in the color
of the middle of the color bar; before, it showed the colors of its round-off. 0 switches it off (#3591).

**A second layer of the icon bar**: the icons of the four views and of lines, edges, faces, transparency and shadow are
two icons, View and Display, each opening a row of its choices to its left when the mouse stays on it; two new icons
choose the output variable of the contour plot and its component, from the common ones, with their symbols (#3592,
#3593). See {ref}`sec-gui-sec-iconbar`.

**The plastic strain of the solid tetrahedra at a node** is the linear field through the integration points of each
element at the node (the value of the one point of TET4), averaged over the elements of the node; the stresses at the
node take it as well. Before, the mean of the points of an element was used, which gave too low values at a surface and
spots in the contour plot of a fine mesh. `CreateSolidTetrahedraFromFEM` gives each element the data node of its
history and the temperatures of its nodes (#3596).

**The stresses of plastic solid tetrahedra at a node** are the linear field of the stresses of the integration points
of each element at the node, averaged over the elements of the node, as the plastic strain. Before, they were the
stresses of the strain at the node minus the plastic strain there, which exceeded the yield stress at higher loads and
showed spots in the contour plot (#3598).

**A surface pressure on ObjectSolidFEM**: `pressureFaces` (one row `[element, face]` per face), `pressures` and
`followerPressure`, as for `ObjectSolidTetrahedron`, computed with the elements in the parallel tasks of the mesh;
`FEMinterface.GetSolidElementFaces` gives the faces whose corners are in a list of nodes, for example of a plane.
Before, a pressure on a mesh needed inactive single tetrahedra on its surface (#3599).

**`LoadDistributed`, a load of a field of the position and the velocity**: `distributedLoadType` chooses an
acceleration, the centrifugal field of a rotation (`parameters` the point on the axis and the angular velocity vector)
or a Python or symbolic `loadUserFunction(mbs, t, loadNumber, position, referencePosition, velocity, density,
parameters)`. On `MarkerBodyMass`, `ObjectSolidTetrahedron` and `ObjectSolidFEM` integrate the field at the points of
their mass rule, with its derivatives in the Jacobian of the loads (the spin softening of a rotor); on a marker with a
position it acts at the point with the weight `pointWeight`, usually the mass there (#3600).

**`ObjectJointSliding2D` without a force of the sliding coordinate**: the increment of the sliding coordinate in the
step, an algebraic coordinate of the joint, acted as a multiplier on the bodies - a force proportional to the step size,
which accelerated a point sliding freely by 0.5 percent in 1 s with a step of 0.01 and gave wrong initial accelerations.
Results of models with the joint change slightly. `Force` of `useClassicalFormulation=False` is the global force on
marker 0, the multiplier of the normal equation times the normal of the cable; before, it was $[0, \lambda_1, 0]$ (#3603).

**`MarkerSuperElementRigid`: `rotationMode` and the best-fit rotation**: the parameter `rotationMode`
(`exu.MarkerRotationMode`, or 0 to 2) chooses how the marker computes the rotation of its mesh nodes: `Alternative`
(the default) for bodies with a reference frame such as `ObjectFFRFreducedOrder`; `BestFit`, the rotation of the polar
decomposition of the weighted node positions with its exact angular velocity and Jacobian, for large rotations of the
interface on superelements without a reference frame such as `ObjectSolidFEM` (#3606) - on `ObjectFFRFreducedOrder`
with `precomputeMarkerModes` computed from modal 3 x 3 matrices (#3612); `Standard` is deprecated. The angular velocity
and the rotation Jacobian are the rate of the rotation now, with the transposed tangent operator: the alternative
approach is stable at large deformation of an interface, where it could gain energy and fail before; results of models
with the marker in a joint change in second order of the marker rotation (#3451, #3611). `useAlternativeApproach`
(forwarding to `rotationMode`) and `rotationsExponentialMap` are deprecated (#3613). Which mode fits which body:
theoryModal.md, *The rotation of an interface in joints*.

**An initial stress of the solid tetrahedra**: `initialStress` of `ObjectSolidFEM` (one row of 6 values per integration
point of the elements) and of `ObjectSolidTetrahedron` (6 values per point) is an initial second Piola-Kirchhoff stress
$\mathbf{S}_0$ added to the stress of the law - in the forces, the geometric stiffness (the stress stiffening of a
prestressed part), the strain energy, the trial stress of `LawPlasticityJ2` and the outputs. A residual or prestress
given as a field is evaluated at the points by `exudyn.FEM.nonlinear.InitialStressFromFunction`; `mbs.GetObjectOutputIntegrationPoints`
gives the positions, strains and stresses at the integration points, also as the initial stress of another model on
the same mesh. An initial stress that is not in equilibrium is brought there by a static solution first (#3597).

**Inactive bodies**: `activeBody=False` of `ObjectMassPoint` and `ObjectRigidBody` takes a body out of the equations -
no mass, no forces -, while its node, markers, outputs and drawing work as before and `SystemEnergy` skips it; set
during a simulation by `SetObjectParameter`, as `activeConnector` of the connectors (#3527).

**The equations of a symbolic system as C++**: `SymbolicSystem.Export` writes the forces and the mass matrix as C++
files that run without Exudyn - or as numpy -, with a header of the sizes, the parameters and the pattern of the mass
matrix, the explicit steps (explicit Euler and RK44, Euler parameters included) and, optionally, a program
integrating them; `exudyn.symbolics.systemExport` compiles them (`CompileExport`) and loads them as a system for the
solvers of `exudyn.symbolics` (`CompiledSystem`), whose `Simulate` runs all steps in the compiled code; with
`jacobians=`, the Jacobians of the forces are exported too, and `Simulate` runs the generalized-alpha method in the
compiled code; `outputs=` exports user outputs - expressions of `SystemVariables` or a `SensorMarker` -, which
`CompiledSystem.Outputs` evaluates; the example `symbolicSystemExportRobot.py` exports a robot and compares the
solvers (#3520).

**A symbolic recording as C++**: `GetFlatProgram(format='C++')` writes the scalar form of a recording or of expressions,
a C++ function template and a function of `double` on the standard library only; `exudyn.symbolics.codeExport` has the
scalar form also as plain Python statements, compiled by Numba with `ToFunction(..., scalar=True, jit=numba.njit)`,
and writes a matrix as the values of its nonzero entries (`WriteScalarProgram`, `Scalarize`) (#3523, #3525).

**The reeving system** (`ObjectConnectorReevingSystemSprings`) computes the rope between two sheaves with axes that are
not parallel correctly; the tangent points were wrong for such sheaves (#3412).

**Gravity on an ObjectFFRF**: a `LoadMassProportional` on a `MarkerBodyMass` acts on all coordinates of the body as the
loads of its mass matrix at the mesh nodes, with the deformed positions; before, only the coordinates of the reference
frame got it, at a center of mass that was always computed as the origin. `ObjectFFRFinterface.AddObjectFFRF` applies its
argument `gravity` this way and returns the load as `loadGravity`; before, the argument was ignored (#3404).

**The viscous rolling friction** of `ObjectConnectorRollingDiscPenalty` acts against the velocity of the trail for any
orientation of the disc axis; it used the velocity of the center of the disc, which is the same only for an axis
parallel to the plane. On a moving ground body, the moment of this force is applied as well (#926).

**Make mp4 of the SolutionViewer** opens on the directory and the file pattern of the images that 'Record frames'
writes (`exportImages.saveImageFileName` with `exudyn.config.outputDirectory`, given by
`exudyn.interactive.ExportedImagesLocation`). `ConvertImages2Video` raises a `FileNotFoundError` if the first image
is missing and a `RuntimeError` if ffmpeg fails, instead of printing an error, and returns the path of the video (#3403).

**The URDF import** draws the boxes, cylinders and spheres of the visual elements, which were left out, and
`GetURDFrobotData` returns the names of the links fixed to the base in `baseLinkNames`; a child before its parent in the
file is read after it (#3393).

**The visualization of an item** is given as its `V` class or as a dictionary with only the parameters that differ from
the defaults; a parameter the item does not have raises a `ValueError` instead of being ignored. `item.visualization`
is always the `V` class (#2342).

**Buttons and sliders in the render window** (#3400): `SC.renderer.AddButton` and `AddSlider`, with one user function
`SC.renderer.SetControlUserFunction(f)`, `f(controlID, data)`, and `exudyn.interactive.WindowControls` with one
function per element; `visualizationSettings.general.iconBarAndControlsInImages` puts them and the icon bar into saved
images. See {ref}`sec-gui-controls`. serialRobotInteractiveLimits.py moves the Staeubli TX2-90L by them and by the
mouse (#3362).

**Zoom and move a scope** while the simulation is paused or finished: the mouse wheel over a scope zooms it, dragging
moves its lines, a double click resets it (#3401).

**The performance tests of the Exudyn paper, run again**: the scripts are in
`python/Examples/publications/MSD2024Gerstmayr`, and the results against the paper are in
{ref}`sec-overview-basics-performancepaper` (#3505). **The Spot example** `robotics/spotReinforcementLearning.py`
shows a trained SAC policy, `spotReinforcementLearningSAC.zip`, without a training run (#3506).

**Rigid bodies on Euler parameters with the explicit solvers**: `NodeRigidBodyEP` with its constraint is integrated
by all explicit solvers - for `ObjectRigidBody`, the floating base of `ObjectKinematicTree` and the FFRF objects -, with
the constraint on the acceleration level in the mass matrix and the Euler parameters projected onto the unit norm after
each step; before, the solver refused the node. See {ref}`sec-explicitsolver-eulerparameters` (#3507).

**The kinematic tree as user item**: `UserItemCreator.CreateKinematicTree` of `exudyn.symbolics.userItems` creates a
kinematic tree with a fixed base as a user body with the arguments of `mbs.CreateKinematicTree`, recorded symbolically
with one recording per topology, see {ref}`sec-useritemcreator` (#3508); with `baseNodeNumber`, a `NodeRigidBodyEP`,
its base floats, for the implicit and the explicit solvers (#3511); `AddKinematicTreeMarker` puts a rigid marker on
a link, for joints, connectors, loads, sensors and contacts on the tree (#3513). The symbolic system takes the tree,
its markers - any `MarkerBodyUser` with symbolic user functions - and the connectors, distance constraints and loads on
them; `CreateDistanceConstraint` of the creator takes a marker (#3515). The exact Jacobian of `SymbolicSystem` is that
of its equations also for joints on Euler parameters away from the origin of the body (#3516). The revolute,
prismatic and spherical joints of the creator take a marker of `AddKinematicTreeMarker`, whose frame `localRotation`
turns against the link (#3517). `SetKinematicTreeParameter` sets a parameter of the user kinematic tree in the tree
and its markers (#3518). `Robot.CreateKinematicTree(mbs, userItemCreator=creator)` creates a robot as user kinematic
tree, also on a floating base, with `PreStepControl` and `AddSensors` (#3519).

**The forces and torques per link of a kinematic tree act as documented**: `linkForces` and `linkTorques` of
`ObjectKinematicTree` acted in the opposite direction, and a force at the origin of a link gave a moment about the
global origin; a force now acts at the origin of its link, with the result of a `LoadForceVector` on a
`MarkerKinematicTreeRigid` there (#3510). `mbs.CreateKinematicTree` passes its arguments `linkForces`, `linkTorques`
and `forceUserFunction` to the tree, which it left out (#3509). A tree with link forces has no potential energy.

**The lists of vectors and matrices are Python sequences**: a `for` loop over a `Vector2DList`, `Vector3DList` or
`Vector6DList` stops at its end and an index out of range raises `IndexError`, as for the matrix lists; before, both
ended in an `InternalError`. Each of the five lists is built from a list of its own type as a copy,
`Vector3DList(x)` (#3512).

**The velocity of a link of a kinematic tree on a floating base** - of `MarkerKinematicTreeRigid` and of the output
`Velocity` - is the Jacobian of the link point times the velocities, also when the Euler parameters of the base are off
the unit norm, as in the stages of the explicit solvers; before, it differed there from the Jacobian that the loads and
connectors use (#3514).

**Faster 3D joints.** `ObjectJointGeneric`, `ObjectJointRevoluteZ` and `ObjectJointPrismaticX` compute their equations
on the relative frame of their joint frames with analytic derivatives, see {ref}`sec-constraintjacobian`; their
reaction forces take half the time, a chain of revolute joints with modified Newton about 20 % less in all. The results
are the same. The velocity level of the alternative constraints of ObjectJointGeneric is now the time derivative of
these constraints (#2884).

**Reproducible results on every platform.** The C++ code computes `sin`, `exp`, `atan2`, ... with its own portable
functions instead of those of the platform's library, which round some results differently; `exudyn.cMath` gives the
same functions to Python, and the test models use it for their initial values. The test models give the same results
on Windows and Linux to the last bit; models with contact or friction change slightly against 1.13. See
{ref}`sec-exudyn-cmath-why` (#2954, #2959, #2963).

**`exudyn.cUtilities`** computes the rotation and kinematics functions of `exudyn.rigidBodyUtilities` in C++, which
calls it: `ComputeOrthonormalBasisVectors` and `GramSchmidt` return a 3x3 array of the vectors as rows (unpacked as
before), and a wrong size or a singular input raises a `ValueError` (#2960, #2961).
`RotationVector2RotationMatrix` of a rotation vector longer than 2 pi rotates by its length; the angle was reduced by
2 pi without the vector, which gave no rotation matrix (#3073).

**`exudyn.HT` has one way for each operation.** `SetTranslation(p)`, `RotateVector(v)`, `RotateVectorTransposed(v)`,
`SetIdentity()`, `Get()` and `Invert()` are removed; write `H.translation = p` or `exu.HT(translation=p)`,
`H.rotation @ v`, `H.rotation.T @ v`, `exu.HT()`, `(H.rotation, H.translation)` and `H = H.Inverse()` (#3181).
**`exudyn.Twist`** is the velocity of a frame, `velocity` and `angularVelocity` in global components; `PointVelocity`,
`LocalTwist` and `RelativeTwist` of `exudyn.cUtilities` compute with an HT and a Twist. `exudyn.symbolics.kinematics`
has `HT` and `Twist` for symbolic parts, with the same methods, and the three functions for both (#3182).
**The user functions of ObjectConnectorUser and ObjectJointUser take the frame and twist of each marker**:
`forceUserFunction(mbs, t, itemNumber, HT0, twist0, HT1, twist1, dataCoordinates, parameters)` and
`constraintUserFunction(mbs, t, itemNumber, HT0, HT1, parameters)`, the `jacobianUserFunction` likewise; `HT0.translation`
is the former `position0`, `HT0.rotation` `rotationMatrix0`, `twist0.velocity` and `twist0.angularVelocity` the former
velocities. A recorded user function gets a `kinematics.HT` and a `kinematics.Twist` with the same methods (#3183).
`H.rotation`, `H.translation`, `twist.velocity` and `twist.angularVelocity` are read-only numpy views of the object: they
follow its later changes, and writing into them raises; `np.array(H.translation)` copies (#3184). `kinematics.HT` also
has `GetRotationVector`, `GetRxyz`, `LogSE3`, `SetExpSE3`, `LogR3xSO3` and `SetExpR3xSO3` (#3185). `exudyn.HT` and
`exudyn.Twist` of symbolic arguments give these classes (#3186). `UserItemCreator.CreateSphereSphereContact` creates
the linear contact of two spheres as ObjectConnectorUser, which is recorded (#3187). A recorded forceUserFunction or
rhsUserFunction of ObjectGenericDAE gives its Jacobian by the one-pass derivative, a Python one numerically (#3189).
`SymbolicSystem` takes ObjectGenericDAE with recorded user functions: its ODE2, ODE1 and algebraic equations, their
couplings in the exact `SystemJacobian`, and `Equations()` and `GetFlatProgram` with the ODE1 coordinates `y` in the
ODE2 forces and the new result `ODE1ReactionTermsLHS` (#3190). ObjectGenericDAE has a `massMatrixUserFunction`, a
`constraintUserFunction` of q, q_t, y and the multipliers z, added to its algebraic equations, and a
`jacobianUserFunction` of the derivatives of all its user functions; a recorded constraint gives its Jacobian in one
pass, a Python one needs the jacobianUserFunction; `SymbolicSystem` takes the recorded ones (#3191).
**`esym.LookupTable(values, step, start, outside)`** interpolates values at equal steps linearly, `table(x)` for a time,
a coordinate or a parameter, with its derivative in the Jacobians and in the export; `exudyn.symbolics.utilities` has
`SampleTime(t, period)` and `Noise(t, step, length, seed)` (#3192). `UserItemCreator` has
`CreateCartesianSpringDamper`, `CreateRigidBodySpringDamper` (both formulations), `CreateCoordinateConstraint` - an
ObjectGenericDAE, whose massMatrix may be empty for an object that only constrains coordinates - and `CreateTorque`,
equal to the built-in items to 1e-12 (#3193). The `postNewtonStepUserFunction` of ObjectConnectorUser gets the frames
and twists of the markers as its forceUserFunction, `(mbs, t, itemNumber, HT0, twist0, HT1, twist1, dataCoordinates,
dataCoordinatesStartOfStep, parameters)`, and returns the vector `[discontinuousError, recommendedStepSize, *data]`,
so that it can be recorded; it got the markers as objects and returned a tuple before (#3194). ObjectGenericDAE has
data nodes, `nodeNumbersData`: every user function gets the data coordinates `x` after `y` (after `z` in the
constraint and Jacobian functions), and a `postNewtonStepUserFunction(mbs, t, itemNumber, q, q_t, y, z, x, x0,
parameters)` updates them after each Newton iteration, e.g. for a discrete controller (#3195). `SymbolicSystem`
takes the data coordinates of ObjectConnectorUser and ObjectGenericDAE with their recorded post-Newton functions:
`system.data` holds them, `PostNewton` updates them, `Equations(postNewton=True)` and `GetFlatProgram` give the
post-Newton functions, and `SolveGeneralizedAlpha` and `SolveExplicit` repeat a step while the error of a switch is
above `discontinuous.iterationTolerance`, as Exudyn's solvers (#3196). `UserItemCreator.CreateSphereSphereContact`
switches by a data node in its post-Newton step, as the built-in contact, and has the impact models 1 and 2 with the
restitution coefficient: equal to `mbs.CreateSphereSphereContact` to 1e-13, also with damping and the implicit solver,
whose solution now converges with the step size (#3197). `esym.Function` is up to 5.6 times faster to create, as it
finds the named variables without the export structure (#3198). `exudyn.symbolics.utilities.SparseMatrix` declares a
matrix of few nonzero entries by its triplets; its products are the scalar operations of the entries, equal to the dense
product, at 100 rows 3 times faster to evaluate and 5 times faster to differentiate (#3199).
`exudyn.symbolics.utilities.IfThenElse` is `esym.IfThenElse` for a symbolic condition and a Python `if` for a number.
`UserItemCreator` has one kind per Create function: the contacts with and without an impact model are the kind
`sphereSphereContact`, both formulations of the rigid-body spring-damper the kind `rigidBodySpringDamper`, each
formulation recorded once (#3203).
With several threads (`parallel.numberOfThreads`), the implicit and static solvers compute the analytic and automatic
Jacobians of the ODE2 equations of the objects without Python user functions in parallel, once the system has
`parallel.multithreadedLowerLimitJacobians` of them; an ANCF cable of 2000 elements takes 4.6 instead of 20.9 ms per
Jacobian with 8 threads (#1203). The Jacobian of the algebraic equations of the constraints without Python user
functions and of the Euler parameter nodes is computed in parallel too; 2000 joints take 0.34 instead of 2.44 ms with
8 threads (#1202). ObjectRigidBody on Euler parameters and Tait-Bryan angles differentiates its gyroscopic and
centrifugal forces itself, also in parallel; 2000 bodies take 0.39 instead of 1.57 ms per Jacobian, 0.06 ms with 8
threads (#3209); ObjectRigidBody2D with a center of mass likewise (#3210).
With `computeLoadsJacobian`, the implicit and static solvers include the loads on ODE1 coordinates in the Jacobian,
and the dependencies of loads on ODE1 coordinates, declared by the new `mbs.systemData.AddODE1LoadDependencies` as
`AddODE2LoadDependencies` declares those on ODE2 coordinates; a load on ODE2 coordinates with ODE1 dependencies raised
an error before (#1548). The pressure equations of ConnectorHydraulicActuatorSimple have an analytic Jacobian (#3214),
and connectors on MarkerKinematicTreeRigid their local Jacobian, with the derivatives of the marker Jacobians and
velocities by the joint coordinates; a tree of six links with a spring-damper and a contact on each link takes 0.38
instead of 1.08 s with full Newton (#3216). ObjectFFRFreducedOrder computes its Jacobian - the reduced stiffness and
damping matrices and the derivatives of the quadratic velocity terms -, in parallel; perfObjectFFRFreducedOrder with 24
modes takes 6.9 instead of 13.4 s with full Newton; `numericalJacobian = True` gives the numerical Jacobian of the system
(#3212). `newton.numericalDifferentiation.constraintReactionDerivative = True` adds the derivative of the reaction
forces of the constraints to the Jacobian, off by default (#3230). ObjectRigidBody on NodeRigidBodyRotVecLG has its
Jacobian in closed form, in parallel, and the markers on the node give the derivatives of their velocities, so that
contacts with friction on it have their local Jacobian; a chain of 200 bodies with spherical joints takes 1.24 instead
of 1.96 s with full Newton (#3217). The markers of ObjectKinematicTree share the frames of its links, which the tree
computes once per state instead of once per marker, also with several threads; a tree of 20 links with a spring-damper
on each link takes 0.27 instead of 1.22 s with RK44 (#3229).
A named symbolic variable is a variable of a scope: `esym.Real(name, value, scope=mbs)` gives the variable of that name
in `mbs.symbolicVariables`, the new scope of the model - a new one, or the one there with the value set -, and without
`scope` the one of `esym.variables`; a symbolic user function reads only its arguments and the variables of
`mbs.symbolicVariables`, which `mbs.Reset()` empties and `GetDictionary` keeps. Scripts whose user functions read
`esym.variables` create these variables with `scope=mbs` (#3208, #3231). The parameters of the user items of `UserItemCreator` may be
expressions of such variables (`stiffness=k/2 + 0.1*m1`), kept in `creator.parameterBindings`, which `SymbolicSystem`
takes as `parameters`; a connector at the center of a user mass point is on a marker of its body (#3159, #3207).
`RigidBodyInertia` and its shapes take symbolic values, e.g. `InertiaCuboid(density=rho, sideLengths=[L, 0.1, 0.1])`,
so that the inertia of a user rigid body is an expression of the parameters (#3159). `SymbolicSystem` takes the values
of the parameters as an input of its recordings: `SetParameterValues` no longer builds the system again, and
`ODE2RHSParameterJacobian` and `MassMatrixParameterJacobian` give the derivatives by the parameters (#3159).
`CreateRigidBodySpringDamper`, `CreateTorsionalSpringDamper` and `CreateSphereSphereContact` have an example in their
documentation, as the other Create functions. `exudyn.Twist` and `kinematics.Twist` add and subtract, `twist1 -
twist0`; `JointJacobianUserFunction(constraintUserFunction)` of `exudyn.symbolics.userItems` gives the
jacobianUserFunction of an ObjectJointUser from its constraint function (#3235). The position and rotation Jacobians
of NodeUser and MarkerBodyUser are no longer computed by central differences: a connector or joint on a user item needs
its Jacobian functions, which Assemble checks (#3107).
ObjectKinematicTree takes a floating base, `baseNodeNumber`, a rigid body node - NodeRigidBodyRotVecLG for the
explicit solvers -, whose frame is the base of the tree (#1549). The tree has its own Jacobian, computed in parallel,
which contains the derivative of the mass matrix term, `jacobianMassMatrixDerivative`: a chain of 60 links with a
spring-damper on each link needs 317 instead of 1591 Newton iterations in 50 steps, 1.2 instead of 6.1 s, 0.46 s with
four threads (#3211).
`localPosition` of MarkerBodyRigid and MarkerKinematicTreeRigid and `rotationMarker0/1` of the joints and connectors
are documented as deprecated, to be removed in favour of `localHT` of the rigid body markers; they work as before and
give no warning yet (#3179).
`UserItemCreator.CreateTorsionalSpringDamper` takes `unlimitedRotations`, its default True: the angle continues over
the turns by a data node of the connector, as the built-in item (#3218). `UserItemCreator.CreateSphereSphereContact`
takes `dynamicFriction` and `frictionProportionalZone`: the friction of the built-in contact at the contact point,
switched between stick and slip by the data node (#3219). `SolveGeneralizedAlpha` and `SolveExplicit` of
`exudyn.symbolics.solvers` repeat a step with the recommended step size of a post-Newton step and grow the step again,
as Exudyn's solvers with `timeIntegration.adaptiveStep`; the statistics give `rejectedSteps` (#3220).
The reference pages of the Python utilities leave out the functions, classes and methods whose names start with an
underscore: they are internal and may change without notice (#3224).
The chapter on the solvers is "Solvers and system equations", with a section on the system equations and on the
system Jacobian: which item provides which Jacobian, what is computed in parallel, the options and what the Jacobian
leaves out (#3223).
The chapter "Symbolic system and user functions" has the sections Symbolic system - with the notebook
tutorialSymbolicSystem, which solves a symbolic replicate of a system and shows its solution in mbs -, Symbolic user
functions, User items - with UserItemCreator - and Symbolic solvers (#3222, #3225).
`newton.numericalDifferentiation.doSystemWideDifferentiation` computes the whole Jacobian numerically, the algebraic
equations included, for dense and sparse matrices; `forAE`, `forODE2` and `forODE2Connectors` are deprecated and have no
effect - each object provides its Jacobian, analytic, automatic or numerical by its own coordinates. A model that set
one of them gets the object's own Jacobian and may need a few Newton iterations more or fewer (#3205).
The contacts SphereSphere, SphereTorus, SphereTriangle, ConvexRoll and Coordinate, ConnectorRollingDiscPenalty and
ConnectorCoordinateSpringDamperExt compute their Jacobians from the kinematics of their markers, including how the
velocities of the markers change with the coordinates, also in parallel; the analytic Jacobian of
ConnectorCoordinateSpringDamperExt ignored factor0 and factor1 (#3204).
The local Jacobians of the connectors and joints on rigid bodies with Euler parameters contain the derivative along
the Euler parameters, on which the unnormalized rotation matrix depends; they are the exact derivatives of the
residual, and models with Euler parameters need fewer or, in some, more Newton iterations (#3201).
ConnectorHydraulicActuatorSimple and ConnectorRigidBodySpringDamper with `useIntrinsicFormulation` compute the
Jacobians of their forces locally, also in parallel; the pressure equations of the actuator stay numerical (#3201).
`doSystemWideDifferentiation` takes the factors of the solver for the reaction forces of the algebraic equations and
differentiates them by the Lagrange multipliers; with joints on Euler parameters, its Newton iterations could fail before (#3206).

**`ObjectUserBody`**, a body whose mass matrix, forces, positions, rotations and Jacobians are Python user
functions; body markers, sensors, loads and connectors work on it, see {ref}`sec-item-objectuserbody` (#2986). It
allocates no memory in a time step, with Python or symbolic user functions (#3046).

**The user functions of `ObjectUserBody` and `NodeUser` get `qRef, qTotal, q_t` and `parameters`** (#3056, #3062): the
reference coordinates, the total coordinates and the velocities of the configuration asked for, and a parameter vector of the
item, which `exudyn.advancedUtilities.ParameterLayout` maps to named quantities and back; the
outputVariableUserFunction also gets `q_tt`, the graphicsDataUserFunction of ObjectUserBody the coordinates of the
visualization configuration. One recorded symbolic user function serves every body of a kind with its own parameters.
The outputVariableUserFunction of ObjectUserBody provides every output variable the body does not compute itself -
strains, curvatures, stresses, forces, torques, potential energy, accelerations, the user types (#3057).
`constantMassMatrix=True` calls its massMatrixUserFunction once and keeps the result (#3058). With a
`massIntegralUserFunction`, MarkerBodyMass and LoadMassProportional (gravity) act on it (#3063). Its
`graphicsData` is given in local coordinates and drawn with every point mapped by the positionUserFunction, so that a
deformable user body is drawn deformed (#3064).
**ObjectConnectorUser** is a connector whose Python user function gets its markers as `exudyn.ConnectorMarker`: it reads
them - also any point of a marker's body - and applies forces and torques through them, so that a contact can search the
closest point on a flexible body and act there (#2975). With a NodeGenericData, its user functions get the data
coordinates, which a postNewtonStepUserFunction updates, for contact and friction (#3102).
The new page {ref}`sec-useritems` explains how the user items are set up (#2979).
**ObjectJointUser** constrains two rigid markers by 1 to 6 equations of their frames, written in Python, e.g. a screw
joint (#2976). **MarkerBodyUser** is a marker on several bodies whose position and rotation are Python functions of their
coordinates, with `providedMarkerType` Position or Position | Orientation; the built-in connectors, joints, loads and
sensors act on it (#3065, #3103). ObjectUserBody needs no mass matrix for a static problem (#3104).
**MarkerNodeUser** is a coordinate marker on several nodes whose value and Jacobian are Python functions of their
coordinates, e.g. the distance of two points; CoordinateConstraint, CoordinateSpringDamper and LoadCoordinate act on it (#3236).
**`exudyn.symbolics.kinematics`** has the rotation matrices, G matrices and their conversions of `exudyn.cUtilities` with
the same names and arguments and a last argument `functions`: with `exudyn.symbolic` they return symbolic matrices and
vectors for symbolic user functions, with `numpy`, `math` or `exudyn.cMath` numpy arrays (#3069).
**A symbolic recording as code**: `GetFlatProgram(format='numpy' | 'symbolic' | 'sympy', flatten=...)` of a symbolic
user function, `exudyn.symbolic.GetFlatProgram(expressions, ...)` and `ToString(format=...)` of an expression write it
as Python of numpy, exudyn.symbolic or sympy, which compute what Exudyn computes; `GetFlatProgramData()` gives the
operations as a Python structure, and `exudyn.symbolics.codeExport` writes the formats from it (#3087, #3088).
`exudyn.symbolics.systemModel.SymbolicSystem(mbs)` evaluates the mass matrix (also sparse), the forces and the residual
`M q_tt - f` of a system of user bodies and generic ODE2 objects with symbolic user functions, by exudyn.symbolic, and
writes a computed state back into mbs for the renderer and the sensors; its base class `SymbolicSystemBase` is the
interface of the solvers (#3110, #3113), its Jacobian of the residual by `Diff` of the recordings (#3115).
`SolveExplicit(system, simulationSettings, solverType)` integrates such a system - or equations written with numpy as
`NumpySystem` - by explicit Euler, RK44 or velocity Verlet with constant step size, as Exudyn's explicit solver does,
with the mass matrix inverted per body if `timeIntegration.explicit.computeMassMatrixInversePerBody`, and writes the
solution file and the sensors of mbs (#3112); it takes ObjectConnectorUser with a symbolic forceUserFunction on
markers of point nodes and of the ground (#3121) and on markers of user bodies, with the rotations (#3129), and LoadForceVector, LoadTorqueVector, LoadMassProportional and
LoadCoordinate, constant or with a symbolic user function, on markers of point nodes, node coordinates and user bodies
(#3118). `exudyn.symbolics.userItems.UserItemCreator(mbs)` has `CreateGround`, `CreateMassPoint`,
`CreateSpringDamper` and `CreateForce` with the arguments of those of mbs and creates ObjectUserBody and
ObjectConnectorUser instead of the built-in objects, so that one script builds a system of either; `Record()` makes
their user functions symbolic, one recording per kind of item (#3125); `CreateRigidBody` (on NodeRigidBodyRxyz, with
the center of mass) and `CreateTorsionalSpringDamper` (#3128); `CreateRevoluteJoint`, `CreatePrismaticJoint`,
`CreateSphericalJoint` and `CreateDistanceConstraint` as ObjectJointUser with the equations of the built-in joints
(#3140); `SymbolicSystem` takes them, with their constraint equations and reaction forces, and `SolveGeneralizedAlpha`
integrates the system with the joints (#3141); it takes ObjectGenericODE1 with a symbolic rhsUserFunction and
LoadCoordinate on ODE1 coordinates (`ODE1RHS`, `ODE1Jacobian`, #3144); its `SystemJacobian` is exact, with
the constraint blocks of the joints and the derivative of their reaction forces (#3145);
`Equations(algebraicEquations=True, ODE2ReactionForcesLHS=True)` and `GetFlatProgram(results=[...])` give the constraint
equations of the joints and their reaction forces, of q, t and the algebraic coordinates `z` (#3146). `SolveGeneralizedAlpha(system,
simulationSettings)` integrates a system of `exudyn.symbolics.systemModel` by the generalized-alpha or Newmark method with
constant step size, as `SolveDynamic` does, with the Jacobian of the residual by `Diff` of the recordings (#3126).
`SymbolicSystem.Equations(format)` gives the mass matrix, the forces of `M q_tt = f` and the mass matrices of the
bodies of such a system as expressions in the variables `q`, `q_t` and `t` - exudyn.symbolic or sympy -, and
`GetFlatProgram(format)` writes them as flat program, or as numpy, exudyn.symbolic or sympy code (#3130, #3132); the examples
symbolicSystemSpringDamper.py and symbolicSystemRigidBodyPendulum.py show them. `SymbolicSystem` evaluates the forces
and the mass matrix by two recordings of the composed system, one call each (`composeSystem=True`, #3131). The
interface `SymbolicSystemBase` and its solvers have ODE1 and algebraic coordinates, as Exudyn's: `SolveExplicit`
integrates ODE1 coordinates, `SolveGeneralizedAlpha` also index-3 constraints, and `NumpySystem` takes both (#3134).
`UserFunction.EvaluateJacobian` differentiates a recording by all components of an argument in one pass over its flat
program, in a memory block of the program kept between the calls (#3116); `SymbolicSystem.ODE2ResidualLHSJacobian` uses it on
the composed system. `exudyn.symbolic.GetStatistics(expressions, detailed)` and `GetStatistics()` of an expression or a
recording count its nodes, operations, leaves, shared nodes, depth, the size of its tree and the operations of its flat
program, with `detailed=True` per operation and per kind (#3142). `exudyn.symbolic.Function(result, inputs, name)` records an
expression in declared inputs - a list of named variables or an `esym.VariableSet`, which now holds named Vectors and
Matrices as well and keeps the order in which they were added - as a UserFunction without item and without `mbs`;
`SymbolicSystem` composes its system by it (#3149). A recording is evaluated and differentiated by a table of its operations, which computes the scalar operations without calling their nodes - a simulation with a recorded force of many scalar operations runs in less than half the time, with the same results bit for bit (#3157); `Diff` of an expression and `EvaluateJacobian` take the derivative by the same table in one pass, and `mod`, `min` and `max`, which have no derivative, raise only where the variable enters them (#3171); `esym.Optimize` folds constants by the same table, and `GetStatistics` counts the operations of the table as `tableOperations` (#3160). `SystemVariables(system)` of `exudyn.symbolics.systemModel` gives the system variables `q`, `q_t`, `y`, `y_t`, `z` and `t` as one `esym.VariableSet` and the positions, velocities, rotation matrices and angular velocities of markers as expressions of them, so that an expression of marker states is a function of the system coordinates with its Jacobian in one pass (#3151). A parameter of a user item may be a named `esym.Real`, `UserItemCreator.CreateMassPoint(mass=m1)`: the item gets its value, `SymbolicSystem(mbs, parameters=creator.parameterVariables)` keeps the variable in `Equations()` - so its derivatives by `m1` follow -, and `SetParameterValues({'m1': 3.})` sets the variable and the items (#3152). **ObjectJointUser** has a `graphicsDataUserFunction`, as ObjectConnectorUser, and the joints of `UserItemCreator` are drawn by it - a cylinder along the axis, a sphere, a line (#3147); the `graphicsDataUserFunction` of ObjectConnectorUser is now called, which the redraw did for bodies only, so the spring-dampers of `UserItemCreator` are drawn (#3161). `SymbolicSystem.Equations(ODE1RHS=True)` gives the right-hand side of the ODE1 equations as expressions of the ODE1 coordinates `y`, which `GetFlatProgram` also writes (#3162). The Python parts built on `exudyn.symbolic` are the package **`exudyn.symbolics`**: `kinematics` (the rotation and kinematics functions), `codeExport`, `userItems` (UserItemCreator), `systemModel` (SymbolicSystem, NumpySystem, SystemVariables) and `solvers` (#3165). **ObjectGenericODE1** without `rhsUserFunction` gives the Jacobian of its right-hand side analytically, its system matrix, and `solver.ComputeJacobianODE1RHS` adds the ODE1 Jacobian to the system Jacobian, which it did not do before (#3167). `SymbolicSystem` computes the Jacobians of the connectors and joints by one expression per item in the coordinates of its bodies and nodes, differentiated in one pass - about 5 times faster than before (#3166, #3169). **`esym.Jacobian(expression, variable)`** gives the derivative of an `esym.Real` or `Vector` by a named `Real` or `Vector` as new expressions - a Jacobian matrix, which can be evaluated, recorded, exported and differentiated again, e.g. for a Hessian (#3163). **ObjectGenericDAE** couples ODE2, ODE1 and algebraic equations on the coordinates of its nodes - ODE2 nodes, NodeGenericODE1 and NodeGenericAE for the Lagrange multipliers -, the linear terms by matrices, the nonlinear ones by a `forceUserFunction` and a `rhsUserFunction` (#3170).
**ObjectConnectorUser**: its `forceUserFunction` gets the positions, velocities, rotations and angular velocities of its
two markers and returns the forces (and torques) on them, which the connector applies through the marker Jacobians,
also as symbolic user function; the access to the markers as `exudyn.ConnectorMarker` objects, for forces at points a
function computes itself, is the `markerAccessUserFunction`; a `graphicsDataUserFunction` draws the connector (#3119).
ObjectUserBody works with `timeIntegration.explicit.computeMassMatrixInversePerBody` (#3120).
**`Diff` of symbolic vectors and matrices**: `exudyn.symbolic.Vector.Diff` and `Matrix.Diff` by a named scalar or by a
component of a named vector, `Real.Diff(vector, component)`, and `UserFunction.EvaluateJacobian(argumentName, ...)`, the
Jacobian of a recorded user function by one of its arguments (#3115). The functions of **`exudyn.cMath`** take an
`exudyn.symbolic.Real` and then compute as those of `exudyn.symbolic`, so that one function written with cMath is also
recorded (#3114).
**`exudyn.symbolic.Optimize`** merges equal subexpressions of symbolic expressions into one node and removes `1*x`,
`x+0` and operations of numbers, with the same results; `CreateSymbolicUserFunction` applies it by default
(`optimize=True`), which computes a symbolic user function written for clarity about twice as fast (#3085). The flat
evaluation computes `IfThenElse` with its operands instead of as a tree, which computed values it shares with the rest
of the function again (#3089).
**Multithreading with user functions**: with more than one thread, the forces of the bodies and connectors without
user functions are computed in parallel; an object with a user function at the start of the list was computed there as
well and once more in the main thread, and the last objects were left out - a wrong result with a symbolic user
function, a hang with a Python one. Fixed (#3093).
**Symbolic user functions in the parallel loops**: with more than one thread, an item whose user functions are all
symbolic is computed in the threads, as an item without user functions - each thread evaluates its own copy of the
recording, with the same results; an item with a Python user function, and the connectors, loads and bodies that read
it, are computed in the main thread. A chain of 4000 spring-dampers with one symbolic springForceUserFunction takes
0.77 s with 4 threads instead of 1.30 s (#2978). The post-Newton step of the connectors, e.g. a Python
postNewtonStepUserFunction of ObjectConnectorRigidBodySpringDamper, ran in the threads and hung; it runs in the main
thread if a connector has a Python user function (#3095). A named `exudyn.symbolic.Matrix` created from an array was
counted twice in `Matrix.__newCount` (#3092).
**A Python `if` on a symbolic value raises a `TypeError` while recording**, and so do `and`, `or` and `not`: Python
took every symbolic value as true, so a recorded function silently took the first branch for every call. A decision at
each call is `exudyn.symbolic.IfThenElse(condition, a, b)`, a decision at recording `x.Evaluate()` (#3096).
**ObjectJointUser needs its jacobianUserFunction**: `Assemble` raises for an active joint without it; the Jacobian was
computed by central differences, which gives artifacts in a constraint (#3101).
**Symbolic user functions read other items**: in a function recorded by `CreateSymbolicUserFunction`,
`mbs.GetNodeOutput`, `GetObjectOutput`, `GetObjectOutputBody`, `GetMarkerOutput` and `GetSensorValues` are read by C++
at every call, with the same results as the Python function; they were constants of the recording. Every other
attribute of `mbs` raises an `AttributeError` while recording (#2984), see {ref}`sec-symbolicuserfunctions`.
**Symbolic user functions with fixed-size vector and matrix arguments** copy them in one pass: the
springForceTorqueUserFunction of ObjectConnectorRigidBodySpringDamper takes 0.43 instead of 0.58 microseconds per call
(#3039).
**Deep symbolic recordings**: a recording takes a time linear in its size - a chain of 4000 steps records in 0.013 s
instead of 1.0 s - and does not overflow the stack at any depth, nor does deleting or printing it; the value of a new
expression is computed from the values of its operands when they were recorded. `Evaluate()` and `Diff()` of an
expression deeper than 10000 operations raise a `ValueError` instead of crashing, `exudyn.symbolic.GetDepth` gives the
depth, and `SetValue` of a named variable raises while `CreateSymbolicUserFunction` records a function (#3090).

**`NodeUser`**, a node with any number of coordinates whose position, and optionally orientation, are Python user
functions; the Jacobians are computed by central differences if they are not given; node markers, SensorNode, loads
and connectors work on it, e.g. for a node of a user element (#2974).

**User types**: `OutputVariableType`, `NodeType` and `MarkerType` have `UserType0` to `UserType3` for user items, which
`exu.special.userTypes.SetName` names, see {ref}`sec-exudyn-special-usertypes` (#2989).

**`SensorUserFunction.itemNumbers`**: the user function gets item numbers instead of sensor numbers and reads the
items through mbs, e.g. the energy of a group of bodies (#2977).

**Messages**: the exception of a failed `SolveDynamic` or `SolveStatic` carries the whole message, and nothing is
printed (#1977); an error in graphics data names the item and the entry of the list, and not-a-number is refused in
every type of graphics data (#2304, #2305). With `show.computationTime`, the CPU-time statistics list the time spent
in user functions (#2007). A line copied in the simulation or visualization dialog stays in the clipboard after
the dialog closes (#2994).

**The frame of two slopes** - of NodePointSlope12 and NodePointSlope23, ObjectANCFBeam and ObjectANCFThinPlate - is
their symmetric basis, `exudyn.rigidBodyUtilities.SymmetricBasis`: symmetric in the two slopes and independent of
their lengths, with a consistent angular velocity and rotation Jacobian; ObjectANCFThinPlate has a rotation, so
MarkerBodyRigid acts on it. Models with rigid markers on these items change slightly (#2228). ObjectANCFBeam measures its
strains in the same frame, so a torque on its node no longer shears the cross section; results change slightly
(#2992).

**`ShellMesh`** scales the slopes of each element edge so that the cubic edge follows the mapped surface - on a
cylinder about a thousand times closer than with the chord lengths (#2226).

**Consistent initial conditions**: the implicit solver checks the initial positions and velocities against the
constraints and warns, naming the item; `generalizedAlpha.projectInitialVelocities = True` projects the initial
velocities onto the constraints, see {ref}`sec-solver-initialconstraints` (#2234).

**Drift of the constraints**: with `generalizedAlpha.checkConstraintDrift`, the solver checks the drift of the
position-level constraints during the run and stops above `constraintDriftTolerance`; `SolveDynamic` switches it on
for `TrapezoidalIndex2`. `mbs.ComputeConstraintResiduals`, `ComputeItemType.ConstraintDrift` and
`AlgebraicEquations_t`, the output variable `ConstraintEquation` of every constraint and `SystemConstraintDrift` give
the drift at any time, see {ref}`sec-solver-constraintdrift` (#565).

**`exudyn.systemUtilities`**, the functions of a whole system, see {ref}`sec-systemquantities` (#2997):
`SystemEnergy` and `SystemConstraintDrift` with `Compute()`, `ComputeItems()` and `AddSensor()`,
`ComputeSystemGraph` - the graph without drawing - and `DrawSystemGraph`, `LoadPotentialEnergy`, `NumericalJacobian`
and `ComputeConstraintResiduals`; `from exudyn.utilities import *` includes it, and with it `DrawSystemGraph` again.
`SystemEnergy`, `LoadPotentialEnergy` and `NumericalJacobian` are no longer in `exudyn.advancedUtilities`;
`SystemEnergy.ComputeSystemEnergies()` is `Compute()`, `CreateLoadEnergySensor(mbs, load)` is
`SystemEnergy(mbs, items=[load]).AddSensor(components=['loads'])`. `NumericalJacobian` takes `systemCoordinates`,
`velocityLevel` and `epsilon = 1e-8` (#3004).

**Python user functions get numpy arrays**: a vector or matrix argument - `q`, `q_t` of ObjectGenericODE2 and
ObjectUserBody, the factors of SensorUserFunction, the load vector of a load, displacement, stiffness and offset of a
spring-damper - is a read-only numpy array that views the memory of Exudyn, valid during the call, instead of a list
(#3008, #3011); a function computing with single items, `u[0]`, is slower than before, one in vectorized form faster; `-k*q` and `K @ q` work without
`np.array(q)`, and a vector user function costs the same for any size. A function that writes into its arguments, adds
lists to them or keeps them for the next call has to copy them; `exudyn.special.deprecations.userFunctionListArguments
= True` gives the lists for the transition, see {ref}`sec-userfunctions` (#3008).

**Symbolic user functions** that return a vector run without memory allocation and several times faster (#3005,
#3006), and a component of a vector argument, `q[0]`, can be used in them (#3007); `postNewtonFunction`, the
`constraintUserFunction` of ObjectConnectorCoordinateVector and the `outputVariableUserFunction` of ObjectUserBody can
be symbolic now (#2985). `exudyn.symbolic.Vector` and `Matrix` have `dot()` and the operator `@` with numpy's meaning,
and a numpy array leaves `@` and `*` with a symbolic operand to it, so that one function computes with numpy arrays and
symbolic vectors (#3011).

**Symbolic user functions compute a shared value once per call** (#3053, #3054): the recording - numbers, vectors
and matrices - is evaluated as a list of operations instead of a tree; `GetFlatProgram()` shows the list,
`flatEvaluation = False` restores the tree evaluation.

**The operators of exudyn.symbolic are those of numpy** (#3015): `*` of two symbolic vectors, of two matrices and of a
matrix and a vector raises a TypeError, because numpy multiplies the components - write `a @ b` or `a.dot(b)` for the
scalar and matrix products and `a.multiply(b)` or `np.multiply(a, b)` for the product of the components;
`exudyn.special.deprecations.symbolicStarProduct = True` restores the old meaning for the transition (#3016). `==` of
two symbolic vectors raises a TypeError as well. Numpy's functions record with symbolic operands - `np.sin(x)`,
`np.sqrt(x)`, `np.arctan2(y, x)`, `np.multiply`, `np.dot`, a numpy array plus or times a symbolic vector -, a vector
divided by a scalar, `2**x`, `abs(x)`, `v[-1]`, `sum(v)` and `len(v)` work, and CreateSymbolicUserFunction records `q`
and `q_t` of ObjectGenericODE2, ObjectGenericODE1, ObjectUserBody, ObjectKinematicTree and the FFRF objects with their
size, so that they combine with constant vectors. The expression of a product prints as `@`.
While recording, a symbolic expression or named variable converted to float raises a TypeError - `math.sin(x)`,
`float(x)`, `np.array([x], dtype=float)` recorded a constant without a message; `np.sin(x)` and `esym.sin(x)` record,
and `x.Evaluate()` gives the value (#3017).
`esym.Matrix` has `A.T`, `transpose()` and rows `A[i]`, `esym.Vector` slices `v[a:b]`, a scalar or a list added, and
numpy's functions of each component, `np.sin(v)` (#3018).
`esym.cross(a, b)` is the cross product of two vectors, as `np.cross` (#3070), `esym.pi` is `math.pi` (#3071), and
`IfThenElse` takes numbers as the condition and the branches (#3072). The derivative `Diff` of `atan2` had the wrong
sign (#3076).

**Symbolic user functions with matrix results** (#3020): the mass matrices and Jacobians of ObjectGenericODE2 and
ObjectUserBody, the rotation matrix of ObjectUserBody, the mass matrices of ObjectFFRF and ObjectFFRFreducedOrder and
the `jacobianUserFunction` of ObjectConnectorCoordinateVector can be symbolic: the function returns an `esym.Matrix`,
a list of lists or a numpy array of symbolic items, and the item evaluates it without Python - an ObjectGenericODE2
with a 6 x 6 mass matrix function solves nine times faster than with the Python function. A matrix result built from
components, `[[m if i == j else 0. for j in range(n)] for i in range(n)]`, is sparse: its components that are the
constant 0 are left out when the function is recorded, and the others are added to the sparse system matrix as
triplets (#3022); a matrix computed with operations is dense. Symbolic matrix expressions allocate no memory per call
(#3021), and a numpy matrix returned by a Python user function is copied once into the item (#1864).

**Orienting imported triangles** (#2281): `graphics.OrientTriangles(graphicsData)` orients the triangles of a
TriangleList consistently - two triangles on an edge run it in opposite directions - and every closed part outward,
merging points by position, so that the triangles of an STL file, which have points of their own, are connected; it
recomputes the normals and returns a report on request; `graphics.CheckTriangleOrientation` reports without changing.
`FromSTLfile`, `FromSTLfileASCII` and `FromPointsAndTrigs` take `orientTriangles=True`, for STL files whose triangles are
not oriented consistently.

**A ruler in the render window** (#2244): `visualizationSettings.view0.window.showRuler` or the key F5 shows scales at
the bottom and the left border of an orthographic view (perspective 0), with ticks at 1, 2 or 5 times a power of 10;
in an axis-aligned view the labels are the coordinates of the view, as the mouse coordinates (F3) show them, else the
distance from the end of the scale. The raytracer draws it as well.

**Textures** (#2154, #2155, #3029 to #3036): `SC.renderer.AddTexture(name, image, interpretation, flags)` adds an
image - a numpy array of uint8 or of floats in [0, 1], grey, RGB or RGBA, e.g. from `graphics.ImageFromFile` - by its
name, shared by all SystemContainers; `exu.TextureInterpretation` says how its channels are drawn (A as opacity or as a
mask) and `exu.TextureFlags`, combined with `|`, how it is filtered, repeated and combined with the color of the
triangles. A
`TriangleList` with `'texture': name` and `'textureCoordinates'` (u, v per point) is drawn with it by OpenGL and by the
raytracer; 6-node triangles with a texture become four flat ones. `graphics.Quad` and `graphics.Cylinder` take
`texture=name`, and `graphics.ProjectTexture` gives any TriangleList texture coordinates by a planar, box, cylindrical
or spherical projection. `visualizationSettings.openGL.showTextures = False` draws the colors of the points instead.
`SC.renderer.GetGraphicsData()` returns the textured triangles under `texturedTriangles`. `texturesExample.py` shows a
wooden floor and a cylinder with a computed pattern, rendered with the raytracer. `SC.renderer.GetTexture(name)` gives
a texture as a dict - `name`, `image` (uint8, first row at the top), `interpretation` (its name, e.g. `'RGB'`) and
`flags` -; `SC.renderer.GetDictionary()` and `SC.GetDictionary()` contain all textures this way under `'textures'`,
their `SetDictionary` adds them again, and `Robot.GetDictionary()` contains those its graphics name, so that they are
saved, e.g. with `SaveDictToHDF5` (#3268).

**Bits combine with `|`**: the values of `OutputVariableType`, `NodeType`, `MarkerType`, `CrossSectionType`,
`LinearSolverType` and `TextureFlags` combine with `|` and `&` into an int, as in C++ (#3037).

**`graphics.CheckerBoard`** is one quad of two triangles with a texture of its two colors (#3036), drawn as before;
`useTexture=False` gives the triangles of the pattern, as needed for a contact mesh made from it with
`graphics.ToPointsAndTrigs`; colors that encode a material give the triangles as well.

**An icon bar in the render window** (#3026): it folds in from the right border when the mouse comes near it, with
icons for quit, zoom all, zoom to a region given by two clicks, the views, the ruler, the mouse coordinates, lines, edges, faces, transparency, the update
interval and the visibility of the items, see {ref}`sec-gui-sec-iconbar`; `visualizationSettings.view0.window.showIconBar`
switches it off, `general.iconBarScaling`, `iconBarFoldDistance` and `iconBarTimeout` adjust it. SHIFT and dragging
with the left mouse button zooms to the rectangle dragged (#3040).

**Stored configurations CFG0 to CFG3** (#3043, #3045): four sets of `visualizationSettings` and model
views in `~/.exudyn/config.json`, which the icons CFG0 to CFG3 of the icon bar switch to (CTRL: store the
current settings and view); stored from the dialog with the buttons → CFG0 ... of **store settings** and
**store model view**, or from a script with `exudyn.misc.GUI.StoreVisualizationSettings(SC, CFG=0)`,
see {ref}`sec-usersettings-storedconfigurations`. An icon of the icon bar switches the shadow (#3044).

**`SolveExplicit` of `exudyn.symbolics.solvers` eliminates fixed coordinates**: algebraic equations that fix one
coordinate each, such as a coordinate constraint to the ground, are eliminated with
`timeIntegration.explicit.eliminateConstraints`, as Exudyn's explicit solver does; other algebraic equations are
refused (#3238).

**Scopes in the render window** (#3237): three per view, `visualizationSettings.view0.window.scope0` to `scope2`,
shown with `window.showScopes` or the scope icon, plot stored sensor values over time or over another sensor, up to
the visualization time, in OpenGL and the raytracer and in saved images; without sensor lists they show the first
three sensors that store their values, see {ref}`sec-gui-scopes`. Lines, texts and points in the coordinates of the
graphs are added with `SC.renderer.scopes.SetGraphics`, `AddGraphics`, `GetGraphics` and `ClearGraphics`, see
{ref}`sec-rendererscopes`. The stored values of a sensor are read and written under a lock, so that the renderer no
longer reads them while the solver appends a row.

**`SC.renderer.GetDictionary()` and `SetDictionary()`** (#2075): the materials, the static graphics of the scopes and
the render states of the enabled views as one dictionary; `exudyn.config` has the same pair.

**Explicit solvers with eliminated coordinates** (#3240): the coordinates of CoordinateConstraints to the ground are
fixed in every stage of the Runge-Kutta methods, not only at the end of the step, to the value of their equation
(offset, factor and user function) instead of 0. RK44 and DOPRI5 keep their order with them - RK44 was of order 1 -,
and the results of explicit models with such constraints change accordingly; a CoordinateConstraint with
`velocityLevel=True` raises with `eliminateConstraints`.

**The legend of a scope** writes the sensor name and the component, `m0.Pos-X`, and `m0.Pos-Y over m0.Pos-X` over
another sensor, instead of the name and the output variable; the default `backgroundColor` of the scopes is
`[0.95, 0.95, 1, 0.9]` (#3248). The colors, the line width and the font size of all scopes are in
`visualizationSettings.sensors.scopes`; each scope has `location` as `[[xmin, ymin], [xmax, ymax]]` and the ranges
`minMaxX` and `minMaxY` (#3251). The three default scopes fill the height of the window, a third each, and
`xResolution` is 1 by default; a plot over another sensor draws every stored value, every (1/`xResolution`)-th
below 1 (#3252).

**The visualization settings dialog** refuses a list or a matrix that the setting cannot take - rows of different
length, a float where an integer belongs, a number for a list - with a message and the description of the setting,
and keeps the value it had (#3249).

**The automatic step size of ODE23 and DOPRI5** (#3245): the error of a coordinate is scaled by
`absoluteTolerance + relativeTolerance*max(|q_new|, |q_start|)` - before, without the absolute values, a negative
coordinate made the scale small, zero or negative and the steps too small; and the step sizes come from the PI
controller of the implicit Runge-Kutta solvers instead of the elementary rule, see {ref}`sec-explicitsolver`. The
steps and results of these solvers change slightly; on the test models the errors became smaller.

**The dynamic solvers write at the exact write times** (#3286): the solution file and the sensors are written at the
multiples of `solution.file.writePeriod` and `solution.sensors.writePeriod` and at the end. A write time within a step
takes the state interpolated between the start and the end of the step - the ODE2 coordinates by the cubic Hermite
polynomial of the coordinates and velocities, the velocities by its derivative, the accelerations, ODE1 and algebraic
coordinates linear, the coordinates of Lie group nodes linear, the data coordinates of the end of the step. A write
period that is a multiple of the step gives the rows as before; a period smaller than the step gives a row per period
instead of one per step, and the automatic step sizes of DOPRI5 and ODE23 give rows at the multiples. A period of 0
writes every step.

**The solvers of `exudyn.symbolics.solvers` write at the exact write times** (#3241): the result, the solution file
and the sensors at the multiples of their write periods, the state within a step interpolated by the cubic Hermite
polynomial, see {ref}`sec-symbolicsolvers`. `MainSolverExplicit`, `MainSolverImplicitSecondOrder` and `MainSolverStatic` have `WriteSensorsToFile`.

**Euler parameters in the symbolic system** (#3238): `UserItemCreator.CreateRigidBody` creates the user rigid body on
a `NodeRigidBodyEP` - the default node type, as for `mbs.CreateRigidBody` - besides `NodeRigidBodyRxyz`;
`SymbolicSystem` takes the algebraic equation of the node, and `SolveExplicit` integrates such bodies with the
projection of the Euler parameters after each step.

**Changes of the system while the renderer runs** (#3239): `mbs.Reset()`, adding, deleting and modifying items,
`mbs.Assemble()` and setting visualization parameters (`Set...Parameter` of a name starting with `V`) wait until the
render thread has finished reading the system, and the render thread waits for them; a script may rebuild its model
while the window stays open. Setting other parameters does not wait.

**`SolveTrapezoidalGGL` of `exudyn.symbolics.advancedSolvers`** (#3242): the trapezoidal rule with the GGL
stabilization of index-3 constraints for symbolic systems, of order 2 and without numerical damping, with constant
steps or a step size controlled by the local errors of the coordinates and velocities, with
`timeIntegration.absoluteTolerance` and `relativeTolerance` and a PI controller (#3243), see
{ref}`sec-symbolicsolvers`. **`SolveImplicitRungeKutta`** (#3244, #3246, #3247): implicit Runge-Kutta methods for
symbolic systems with constraints - Lobatto IIIA of order 4 with the constraints at the end of the step, Lobatto IIIC
of order 4 with the GGL stabilization (damping) and Radau IIA of order 3 -, with constant steps or an automatic step
size by an estimate of the local error of the order of the method (#3250), with ODE1 and data coordinates; the
argument `errorEstimate` of both solvers selects the estimate of two steps or of one (#3253).

**Robotics.** The tool frame of `RobotTool` is relative to the frame of the last link, in `LinkHT`, the inverse
kinematics and the graphics of the kinematic tree (#3255). `ManipulatorFrankaEmikaPanda` of `exudyn.robotics.models`
replaces `ManipulatorPANDA` (deprecated), with the kinematics and the hand of the Robotics Toolbox; the inertias of
`ManipulatorPuma560` are physical, see its docstring (#3255). The URDF import is `exudyn.robotics.urdfImport`
(`LoadURDFrobot`, `GetURDFrobotData`, `GetRoboticsToolboxInternalModel`, `MakeCorkeRobot`; the names in
`robotics.utilities` are deprecated) (#3256). `exudyn.cUtilities.KinematicChain`, created by
`Robot.GetKinematicChain()`, computes the frames, the Jacobian and the static torques of a robot in C++, about 1 us per
call (#3259), and `InverseKinematicsAnalytic(HT, qReference)` gives all solutions of the inverse kinematics of 3R robots
and of 6R robots with a spherical wrist (Puma560, KUKA, Staeubli) or of the UR geometry, the nearest to `qReference`
first, in about 8 us; `Robot.InverseKinematicsAnalytic` is the same in Python. `exudyn.robotics.future` is removed:
use these instead of `ComputeIK3R`, `ComputeIKPuma560` and `ComputeIKUR` (#3260). `ManipulatorStaubliTX2_90L`
(kinematics of the URDF, estimated inertias), the profiles `ProfilePolynomial5` and `ProfileCartesianLinear` (a straight
line of the tool, the joint coordinates by the analytic inverse kinematics at each evaluation), and
`Robot.SetControl(trajectory, compensation)` with `mbs.SetPreStepUserFunction(robot.PreStepControl)` for the joint
control of the kinematic tree; see the example staubliTX2trajectories.py (#3262). `urdfImport.LoadURDFgraphics` reads
the visual STL meshes of a URDF without the Robotics Toolbox, with options for the orientation of the triangles and
smoothened normals, and `AddURDFgraphics` puts them on the links of a Robot; the TX2-90L names its URDF for it (#3263).
`ArmConfiguration(q)` of KinematicChain and Robot gives the signs [shoulder, elbow, wrist] of a solution of the inverse
kinematics, from the joint axes and independent of the DH convention, and `InverseKinematicsAnalytic(HT, qReference,
configuration)` returns only the solutions of a configuration, e.g. `ArmConfiguration(qReference)` (#3265).
`Robot.BuildFromDictionary`, deprecated, is removed (#3266). `InverseKinematicsNumerical(HT, qInitial, weights,
tolerance, maxIterations, restarts)` of KinematicChain and Robot solves the inverse kinematics of any serial robot by
Levenberg-Marquardt, in about 10 us in C++ and with restarts from a fixed sequence of starts, returning `(q, success,
iterations)`; the class `InverseKinematicsNumerical` of `exudyn.robotics` is deprecated and calls it (#3269).
`Robot(q0, enableEndStops, frictionRegularization)` and the `RobotLink` arguments `jointLimits`, `viscousFriction`,
`coulombFriction`, `endStopStiffness` and `endStopDamping` (for all links: `SetJointFriction`, `SetEndStops`) give the
initial configuration, the joint friction and the end stops of both models, `CreateKinematicTree` and
`CreateRedundantCoordinateMBS`, by a `CoordinateSpringDamperExt` on the joint coordinate; `PreStepControl` controls
both models, and `Robot.AddSensors(mbs, outputVariables)` adds the joint coordinates, velocities and drive forces as one
vector each. The redundant model measures each joint coordinate by a relative coordinate marker; its torsional
spring-dampers act about the joint axis also for `'Rx'` and `'Ry'`, and its first joint takes the translation of
`preHT`. `MarkerBodiesRelativeRotationCoordinate` has `localRotation0` and `localRotation1`, the frames between which
it measures. `LinkDict2Robot` passes the `jointLimits` of the models (#3270).
`Robot.GetDictionary()` and `Robot.SetDictionary(robotDict)` store and rebuild a robot with its links, base, tool and
their graphics data; `exudyn.advancedUtilities.SaveDictToHDF5` saves the dict, and stores a list of only int or only
float values as one dataset (#3267). A Robot created without `base` or `tool`, and a RobotBase or RobotTool without
`visualization`, gets its own: before, all of them shared one object, so that the tool graphics of one robot appeared on
every other robot (#3268). `ProfileCartesianCircular` (the arc through a via point to the end),
`ProfileCartesianScrew` (the tool frame turned about an axis and moved along it) and `ProfileCartesianSpline` (through
via frames, position and rotation as natural cubic splines) of `exudyn.robotics.motion` complete the Cartesian paths;
with `keepConfiguration=True` (default) they and `ProfileCartesianLinear` keep the arm configuration of the start and
raise when the joint coordinates jump on the path, through or close to a singular configuration. `Trajectory.Add`
raises if a profile starts at other coordinates than the trajectory ends, by more than `jumpTolerance` (#3272). The
dict of `Robot.GetDictionary()` has a format version, `'dictionaryVersion'` (1), raised by 1 when the format changes
between two releases; `SetDictionary` reads the earlier versions and refuses a later one. `Robot.GetGlobalToolHT(q)`
gives the tool frame in global coordinates; for many evaluations `GetKinematicChain().ToolHT(q)` is about 100 times
faster. The example staubliTX2trajectories.py saves the robot with its meshes as HDF5 file (#3273).
`Trajectory.Add(profile, blendTimeWithNext)` blends a profile with the next one: the next starts by this time earlier,
and the trajectory is the sum of the motions of both, so that it passes near the via point without stopping and
reaches the end of the next profile exactly. `Evaluate`, `EvaluateCoordinate` and `GetTimes` take `enableBlending`
(default True) to compare with the profiles one after the other, and `GetBlendings(kinematicChain)` gives for each
blending its times and the distances from the via point - of the coordinates and of the tool - at which it starts and
by which it passes. The example staubliTX2blending.py shows a handling task with and without blending (#3274).
`KinematicChain(..., inertias)` and `KinematicChain.InverseDynamics(q, q_t, q_tt)` give the joint torques of the
inverse dynamics by the recursive Newton-Euler algorithm (about 2 us for 6 links), `Robot.InverseDynamics` the same in
Python; `Robot.SetControl(trajectory, compensation='dynamic')` adds them as feed-forward to the PD control of both
models, which then follow a fast trajectory of the TX2-90L 20 times more closely than with `'static'` (#3276).
The models of `exudyn.robotics.models` have named `'configurations'` - for the Puma560, UR5 and Panda those of the
Robotics Toolbox (`'qz'`, `'qr'`, ...), for the TX2-90L upright and ready with the tool pointing down - and an
`'initialConfiguration'`; `LinkDict2Robot(model, initialConfiguration='model')` (or a name, or coordinates) sets
`Robot.q0`, and `friction=True` gives the links the friction of the model, for the Puma560 from the motor data of the
Robotics Toolbox. Without these arguments the robots are as before (#3277). The joint limits of
`ManipulatorPuma560` are those of the Robotics Toolbox 1.5; `Manipulator4Rsimple` is removed. The robotics examples
use the robots of `exudyn.robotics.models`, `Robot.SetControl` with `PreStepControl`, `Robot.AddSensors` and
`PlotSensor`; serialRobotInteractiveLimits.py limits the joints by the end stops of `Robot.SetEndStops` (#3279).
The URDF import of `exudyn.robotics.urdfImport` works with the Robotics Toolbox 1.5: `GetRoboticsToolboxInternalModel`
creates the RTB's model (UR3, UR5, UR10, KinovaGen3 and a few more are downloaded by robot_descriptions on their first use),
`LoadURDFrobot` reads a URDF or xacro file with the ROS packages next to it; `GetURDFrobotData` adds the links without
joint (fixed joints) to the joint link above them, with their graphics and their mass, so that the robots with such
links - the Interbotix robots, Spot, ANYmal - have the kinematics of the RTB; its argument `urdf` is no longer used
(#3280).
The user manual has a chapter {ref}`Robotics <sec-robotics>` - the modules, the workflows, the URDF import and ROS -
with the notebook tutorialRobotics of the Puma560 (#3281). `GetURDFrobotData` handles flipped joints (the URDF
coordinate in a link frame turned by `flipHT`), reports the problems of the mass and inertia of each link in
`'inertiaProblems'`, computes the data of a link without any from its meshes with `densityForInertiaEstimation`, completes partly given data by `CompleteInertiasFromMeshes` (#3357), and draws textured meshes with their texture (#3282). `Trajectory.Add(profile,
blendTimeWithNext='auto')` chooses the largest overlap within the deceleration and acceleration phases in which the
blending is not faster than the profiles (or `maxVelocities` of `Trajectory`, where larger), a given blend time is
checked against these limits when `maxVelocities` are given, and `blendSpace='cartesian'` blends two Cartesian
profiles by the sum of the motions of the tool, which then rounds the corner in the plane of two lines (#3283).
A robot read from a URDF file and saved by `Robot.GetDictionary` as HDF5 keeps the masses computed from its meshes,
its corrected inertias and its textures, and loads without the Robotics Toolbox; the test model urdfRobotHDF5Test.py
loads such a robot of a small URDF file in `python/TestModels/testData/urdf` (#3285).

**`graphics.FromSTLfile` without numpy-stl** (#3264): binary and text STL files are read with numpy, and with
`density` the volume, mass, center of mass and inertia are computed from the mesh; `scale` takes three factors, and
`useNumpySTL=True` reads the file with numpy-stl as before; numpy-stl is in the extra `[all]` instead of `[common]` (#3536). `urdfImport.LoadURDFgraphics` uses it.

**STL files keep their orientation** (#3275): STL files and Exudyn both have the corners of a triangle counterclockwise
seen from outside and the normals outward, which OpenGL draws as the front. `graphics.FromSTLfile`,
`FromSTLfileASCII`, `ExportSTL` and `urdfImport.LoadURDFgraphics` therefore no longer invert the triangles and normals
by default (`invertTriangles=False`, `invertNormals=False`); a script that passed nothing and relied on the inversion
passes `invertTriangles=True, invertNormals=True`. `checkOrientation=True` of the readers warns if a mesh encloses a
volume with its triangles inward. `graphics.OrientTriangles` orients an open part that encloses a volume - a housing
with gaps, as in many URDF meshes - outward by its signed volume, as a closed one.
`visualizationSettings.raytracer.advanced.backFaceColor` draws the faces seen from their back in a color, to check
the normals of a mesh in the raytracer.

**Implicit Runge-Kutta solvers in C++.** `DynamicSolverType.TrapezoidalGGL`, `LobattoIIIA4`, `LobattoIIIC4GGL` and
`Radau3` run with `mbs.SolveDynamic` on every model of the implicit solver: index-3 constraints without index
reduction, orders 2, 4, 4 and 3 in positions and velocities, with constant steps or, by default, the automatic step
size of `timeIntegration.automaticStepSize` with the tolerances `absoluteTolerance` and `relativeTolerance` and the
error estimate of `timeIntegration.errorEstimate`, of one step or of two steps (#3287); they allocate no memory per
step; velocity-level constraints (rolling) are solved at the implicit stages; Lie group nodes work at all step sizes,
with the tangent operator in the stage Jacobian (#3261, #3288), and keep the order of the method: the rotation of a
stage is composed with the increment of Runge-Kutta-Munthe-Kaas, which the explicit solvers use (#3290).

**The composition of rotation vectors keeps small rotations** (#3288): `EXUlie::CompositionRotationVector` and
`lieGroupBasics.CompositionRuleForRotationVectors` take the composed angle from the vector part of the quaternion
product instead of from the cosine of its half: a rotation increment below about 1e-8 rad was rounded to zero, which
stopped the Newton iteration of the implicit Runge-Kutta solvers at small steps. Simulations with Lie group nodes
(`NodeRigidBodyRotVecLG`) change at the level of rounding; models with contact and friction, which amplify it, by up
to 1e-4 relative.

**The initial accelerations are right for Euler parameters and Lie group nodes** (#3289): the term of the initial
velocities, the second derivative of the constraints along the motion, is a central difference along the motion -
the rotation of a Lie group node by the composition with its angular velocity, the constraint Jacobian of Euler
parameters with its part along the parameters. With initial velocities it was wrong for both, on the spatial slider
crank by up to a quarter of the accelerations, and limited LobattoIIIA4 to order 2. Generalized-alpha starts from these
accelerations: models with initial velocities and constraints change, by 1e-9 relative with other nodes, by 1e-7 on
the spatial slider crank with Lie group nodes.

**The initial accelerations include the constraints at velocity level and those depending on the time** (#303,
#574): the term C_q v of a velocity-level constraint (a rolling disc, a `CoordinateConstraint` with `velocityLevel`) was
left out, and so were the derivatives by the time, e.g. of an `offsetUserFunction`; a prescribed motion that starts
from rest got no initial acceleration. Both come now from the residuals of the constraints by central differences
along the motion and in time; the user functions of the constraints are therefore also evaluated up to two steps of 1e-3
of the simulated time, at most 2e-3, before the start time. Rolling discs and coins with initial velocities change by up to 5e-3 relative, a
GenericJoint with an offset user function by 2e-11.

**ODE1 coordinates keep the order 2 in the generalized-alpha solver** (#3258): the trapezoidal rule of the ODE1
coordinates started from zero derivatives, so the first step lost h/2 times their right-hand side and the ODE1
coordinates converged with order 1. They start now from their derivatives at the initial state, in
`MainSolverImplicitSecondOrder` and in `exudyn.symbolics.solvers.SolveGeneralizedAlpha`; models with ODE1 coordinates
(ObjectGenericODE1, ObjectGenericDAE, symbolic systems with ODE1 coordinates) change, by up to a few percent in short
simulations of a lag.

**The modified Newton method keeps the ODE1 coordinates when it restarts a step** (#3300): a restart of the
generalized-alpha solver, after bad contractivity, set the coordinates back to the start of the step but took the
derivatives of the ODE1 coordinates of the rejected iteration, an error of about h^2 per restart. Models with ODE1
coordinates and `useModifiedNewton = True` (the default) whose Newton iteration restarts change.

**LobattoIIIA4 and Radau3 converge with small steps** (#3307): the Newton iteration followed the rounding of the
position constraints, divided by h^2, and stalled at a residual that grew as the step shrank; with steps of about
1e-5, or on a flexible body below 6e-5, the solvers reduced the step until they stopped. A position constraint
residual at the rounding of the coordinates counts as zero now. Results of these solvers change at the level of the
Newton tolerance.

**Distances of convex shapes and the contact of a sphere with a cylinder.** `exudyn.cUtilities.ConvexShape` (sphere,
capsule, cylinder, box, triangle, convex points) and `exudyn.cUtilities.Distance` give the signed distance, the
closest points and the normal of two shapes in their frames (#3317). `ObjectContactSphereCylinder` is a penalty
contact of a sphere and a finite cylinder, with the contact law and friction of ObjectContactSphereTriangle and a
data node of 3 coordinates; `contact.show.cylinders` draws its cylinder (#3320). The sphere contacts and the new one
have the output variable `Distance`, the signed gap, also when the contact is deactivated (#3319).
`ObjectContactSphereTriangle(infinitePlane=True)` contacts the plane of the triangle instead, one-sided along its
normal and without edges, for a floor or a wall of any size (#3323).
Both items take a `contactForceUserFunction(mbs, t, itemNumber, gap, gap_t, normal, tangentialVelocity,
impactVelocity)`, returning the contact force on marker 0, instead of their contact law; it can be a symbolic user
function (#3324).
**ObjectContactSphereTriangle and ObjectContactSphereTorus report their own type**: `mbs.GetObject(i)['objectType']`
gave `ContactSphereSphere` for both, so that the dictionary of such an item, added again, created a sphere-sphere
contact (#3325).
**Every item reports the type under which it can be added again**: `mbs.GetObject(i)['objectType']` of ObjectANCFBeam,
ObjectBeamGeometricallyExact and ObjectConnectorHydraulicActuatorSimple was a name no factory knows, that of
ObjectContactPrimitiveConvex was `ContactConvexConvex`, and `mbs.GetMarker(i)['markerType']` of MarkerBodiesRelativeRotationCoordinate
`BodiesRelativeTranslationCoordinate`; it is now `ANCFBeam`, `BeamGeometricallyExact`, `ConnectorHydraulicActuatorSimple`,
`ContactPrimitiveConvex` and `BodiesRelativeRotationCoordinate` (#3502).
**The output Torque of the sphere contacts has the sign of the torque on marker 0** (#3328): ObjectContactSphereSphere,
SphereTriangle, SphereTorus and SphereCylinder gave the negative of the friction torque on marker 0 that their output
Force goes with; a ball sliding in +x showed a torque about -y while it starts to turn about +y. The simulation was
not affected; sensors of this output change their sign.
**Contacts of cylinders with cylinders and triangles** (#3329): `ObjectContactCylinderCylinder` and
`ObjectContactCylinderTriangle` (with `infinitePlane`) are penalty contacts of finite cylinders with the contact law of
the sphere contacts, the output `Distance` and a `contactForceUserFunction`. Up to 4 contact points carry a line or a
face of contact - a roller on the floor rests on the two ends of its line, a standing cylinder on three points of its
rim -, each with its block of 3 coordinates in a data node of 12.
**The cylinders and cones drawn in C++ show their outside** (#3330): the cylinders of contact items, connectors,
the hydraulic actuator and the rolling disc, and the arrows and axes of frames had their faces wound inward, so that
they looked flipped in the renderer.
**The impact model of the contacts has names** (#3327): `impactModel` of the contact items and of the Create functions
takes `exu.ContactImpactModel.Linear`, `.HuntCrossley` or `.GonthierCarvalhoMartins`; the integers 0, 1 and 2 are
still accepted, and the parameter is read back as the enumeration.
**Contacts of convex polytopes and of truncated cones** (#3331, #3332): `ObjectContactConvexConvex` is the penalty
contact of two convex shapes given by points and triangles (numpy arrays), with up to 8 contact points on faces - a
box rests on its 4 corners. `ObjectContactConeCone` and `ObjectContactConeTriangle` (with `infinitePlane`) are the
contacts of truncated cones, with the contact points of the cylinder contacts and `contact.show.cones`.
`exudyn.cUtilities.ConvexShape('Cone', radius, length, radius1=...)` gives their distance.
**Systems with a Cartesian spring-damper of UserItemCreator on a mass point are drawn** (#3333): its drawing asked
the position marker for a rotation, and the error stopped the drawing of all user items of the system.
**Contacts inside a hollow cylinder and a hollow cone** (#3334): `ObjectContactCylinderCylinder(isHollowCylinder1=True)`
and `ObjectContactConeCone(isHollowCone1=True)` put shape 0 inside shape 1, a bore or a conical seat open at both ends -
a shaft in a bore or through a ring, a taper in its seat; the data node needs 24 coordinates then.
**A lubricated journal bearing** (#3335): `ObjectJournalBearing` is a revolute joint with clearance whose oil film
carries the journal with the force of the infinitely short (Ocvirk) or long (Sommerfeld) bearing, `exu.JournalBearingModel`,
and a contact where the eccentricity exceeds the clearance; a `forceUserFunction` adds further models. A journal turning either way about
the axis of the bearing floats on the film (#3345).
**Plastic contacts with adhesion for cylinders, cones and convex shapes** (#3336): the adhesive elasto-plastic model of
`ObjectContactSphereSphere` (`contactPlasticityRatio`, `adhesionCoefficient`, `adhesionExponent`, `constantPullOffForce`)
is an option of the cylinder, cone and convex contacts; each contact point then has 4 data coordinates.
**A convex shape resting on a face of another stays on it** (#3338): the penetration of two convex shapes that touch on
faces, as a cube resting on a box, was in some poses returned as 0 with the normal of the opposite side, and
`ObjectContactConvexConvex` pushed the cube into the box; `exudyn.cUtilities.Distance` and the contact items give the
penetration of the faces, and such contacts are faster; where the algorithm stops before it converges, the penetration
is refined, so that a polytope resting on a face keeps the normal of the face (#3346). A polytope of more than 8
points landing on a face, as an icosahedron, no longer stops the solver (#3349).
**The contact items draw their forces** (#3339): with `visualizationSettings.contact.showContactForces`, the contacts
between spheres, cylinders, cones, triangles and polytopes and `ObjectJournalBearing` draw the force on marker 0 as a
red arrow and the force on marker 1 as a green one, meeting at each contact point; `contact.contactForcesRadius` is new.
**The contact shapes are switched on in `contact.show` and colored in `contact.color`** (#3340):
`visualizationSettings.contact.show.spheres`, `.triangles`, `.tori`, `.cylinders`, `.cones` and the same members of
`contact.color`; `contact.showSpheres`, `showTriangles`, `showTori`, `colorSpheres`, `colorTriangles` and `colorTori`
still work and warn that they are deprecated.
**Create functions of the contacts between primitive shapes** (#3342): `mbs.CreateSphereCylinderContact`,
`CreateCylinderCylinderContact`, `CreateCylinderTriangleContact`, `CreateConeConeContact`, `CreateConeTriangleContact` and
`CreateConvexConvexContact` add the item with its markers and a data node of the right size; cylinders and cones are
placed by a local position and a local axis on their body. `CreateSphereTriangleContact` takes the triangle points as a list as well,
as it said, and the option `infinitePlane` (#3347).
**The contacts are a group of the reference manual** (#3344): the contact items, `ObjectConnectorRollingDiscPenalty`
and `ObjectJournalBearing` are listed under Object (Contact), with a general page on the data node, the active set
and the Create functions.
**A Robot from a URDF in one call** (#3356): `urdfImport.RobotFromURDFdata` creates the `Robot` from the data of
`GetURDFrobotData`, and `Robot.SaveToHDF5` / `LoadFromHDF5` store it with its graphics. `urdfImport.ReduceURDFrobotData` leaves out joints and links, such as the fingers of a gripper (#3372).
**The robots of `robotics.models`** (#3373, #3374, #3375): `ManipulatorUR5` and `ManipulatorFrankaEmikaPanda` are by default in the joint frames of the URDF, with simple collision shapes; the former models with `useDH=True`. New are `ManipulatorUR10`, `ManipulatorKukaLBRiiwa14` and `QuadrupedANYmalB`.
**Output within the step for Lie group nodes** (#3389): the rotation of a Lie group node at a write time within a step is the cubic Hermite polynomial in the Lie algebra relative to the start of the step, its displacements as all other coordinates; before, all its coordinates were linear in the step.
**`ShortcutPath`** (#3390) connects points anywhere on the path, not only waypoints, and leaves out waypoints that are not needed, so that detours of the random search disappear.
**Joint torque loads of `CreateRedundantCoordinateMBS` deprecated** (#3386): `createJointTorqueLoads` and `jointLoadUserFunctionList` are removed on 2027-01-01, use `Robot.SetControl`; the function creates no such loads any more unless they are given.
**Path planning and navigation** (#3383, #3384): the module `robotics.navigation` with RRT-Connect and shortcuts for serial robots, an occupancy grid with A\*, RRT-Connect in the plane and pure pursuit for mobile robots; `Trajectory.FromWaypoints`.
**Collision geometries from URDF files** (#3382): `GetURDFrobotData(collision=True)`, `RobotFromURDFdata`, and up to two capsules per link by `FitCapsulesToMesh`, also for the robots of `robotics.models`.
**The collision check of a robot** (#3380): `Robot.GetCollisionModel` and `exudyn.cUtilities.CollisionModel` with `MinimumDistance`, `IsFree` and `IsEdgeFree`.
**A floating base for robots** (#3359): `Robot.CreateKinematicTree(mbs, floatingBase=inertia)`.
**Contact shapes are transparent by default**, the colors of `contact.color` with the alpha value 0.8, so that the contact forces inside them are visible; this changes the look of existing models with contact shapes (#3376).
**`VelocityVerlet`** is no longer marked as under development (#3377).
**Capsules in the contacts, and primitives against polytopes** (#3364, #3365, #3366): `ObjectContactCylinderCylinder` has the options
    `isCapsule0` and `isCapsule1`, and `ObjectContactPrimitiveConvex` with `mbs.CreatePrimitiveConvexContact` is the contact of a
    sphere, capsule, cylinder or truncated cone, `exu.ContactPrimitiveType`, with a convex polytope. `graphics.Capsule` draws a capsule.
    **Which dynamic solver to take** (#3370): the solver manual has recommendations, and warns that the error of the algebraic
    coordinates, the constraint forces, grows again at very small steps (#3369).
    **ManipulatorStaubliTX2_90L** (#3371): 0.4 kg of its link 5 moved to link 6, the total mass unchanged.
    **Radau5, an implicit Runge-Kutta solver of order 5** (#3318): `exu.DynamicSolverType.Radau5` and `'Radau5'` of
`SolveImplicitRungeKutta`, Radau IIA with three stages for index-3 constraints: order 5 in positions and velocities,
order 3 in accelerations and multipliers, L-stable, with constant or automatic steps; a step costs about half a step of
`LobattoIIIC4GGL`.

**The examples and test models run from any directory** (#3303): those that read data from `testData` - the FFRF
and Abaqus test models, `texturesExample.py`, `pymeshlabFileImport.py`, `netgenSTLtest.py`, the slider crank of the
publications - find it beside their own file instead of in the working directory.

**ObjectKinematicTree allocates no memory per step** (#3291): it copied the joint velocities in each evaluation
of its mass matrix, forces and Jacobian, up to 29 times per step of an implicit solver.

**The fast module refuses what the regular one refuses** (#3293): checks of the input to `exudyn.symbolic` - the
inputs of `esym.Function`, the sizes of vector and matrix operands, `Diff`, `EvaluateJacobian`, what a recording
must not do - and the calls of `mbs.GetNodeOutput` and alike on a system that is not assembled were compiled out of
`exudynCPPfast`, which then crashed or computed with wrong sizes; they raise in both modules. A pickle that names
`exudyn.exudynCPP`, as a stored FEM mesh may, loads with the fast module.
The fast module keeps every check whose error a user can cause - a wrong size, index or parameter - and leaves out
only the checks of Exudyn's own invariants and the range checks of its vectors and matrices (#3295).

**Zoom to an item** (#3027): CTRL+A in the render window centers the view on the item selected with the left mouse
button and zooms such that it fills the window; `SC.renderer.ZoomToItem(oBody)` does the same from Python.

**Drawing with user functions in a renderer thread**: the markers, connectors, loads and sensors on an ObjectUserBody
and every load with a user function are drawn in the main thread, together with the graphics user functions, so that
the render thread never calls Python; `loads.drawWithUserFunction` draws a Python user function with multithreaded
rendering as well (#3003).

**`SystemContainer(attachToRenderer=False)`** creates a container only to compute, which leaves the render window with
the container of the model; `InverseKinematicsNumerical` uses it (#2259).

**Multithreading pays for medium-sized models** (`parallel.numberOfThreads > 1`): the objects, loads, constraints and, for a mass matrix that changes, the product of mass matrix and accelerations of a residual run in one parallel region, so that 5 rigid bodies with 5 connectors already run about 25 % faster on 4 threads; a model with too few items in every list runs serially, whatever `numberOfThreads` is, and `parallel.multithreadedLowerLimitResiduals` is 10 instead of 20 (#3494, #3500). The threads of a computation run each on a physical core of their own (`exu.special.solver.multithreading.pinThreadsToCores`, True by default; set it False if several processes compute with threads at the same time), and a waiting thread sleeps after `exu.special.solver.multithreading.workersIdleSpinTime` (1 ms) (#3494). Results of implicit solvers with bodies whose mass matrix changes differ in the last bits, as the sums are taken in another order; sensitive models, such as contacts, may differ more.

(sec-revisions-1-13)=
(sec-revisions-1-12)=
## Version 1.13

A revision of the whole project rather than a feature release: the layout of the repository, the
build, the tests, the documentation and the development tools. Most of it is invisible from a
model script. The parts that are not are first.

```{note}
The individual issues of this revision carry **1.11.x** version numbers, because the micro
version counts closed issues continuously and does not restart; **1.12.0** is the point at which
the revision was declared complete. 1.12 itself was **not published**: **1.13.0** is the first
release after 1.11 and carries the revision together with what followed it.
```

### What can break a script

**`ObjectANCFThinPlate` computes other values.** Its curvatures use the material measure - for a strip
the curvature of `ObjectANCFCable2D` -, its integration rules changed (`useReducedOrderIntegration` 0: Gauss
5 x 5; 1 and 2: Lobatto 3 x 3 for the membrane, Gauss 2 x 2 for the bending), and a variable thickness gives
the stiffness from the local thickness. Results change slightly; the outputs change in form: `StrainLocal`
has 6 components through the thickness instead of the 3 membrane strains, `CurvatureLocal` and `TorqueLocal`
are in the order $xx,\, yy,\, xy$ with one sign - positive where the surface bends towards its normal -, and
`StressLocal` has the opposite sign of its bending part (#2857, #2864).

**`bodyOrNodeList` and `bodyList` of the Create functions are not accepted**: the items are given in
`itemNumbers`; a script that passes either gets a `TypeError` that says so, and `exudev scripts --fix` renames
them (#2863).

**Visualization parameters of items that draw nothing are gone**: `show` of `Node1D`, the generic nodes,
`ObjectGenericODE1`, the coordinate markers, `LoadCoordinate` and `SensorUserFunction`, `show` and `color` of
`ObjectConnectorCoordinateVector`, and `drawSize` of `ObjectConnectorGravity`. A script that gives them, e.g.
`visualization=VCoordinateVectorConstraint(show=False)`, leaves them out; `exudev scripts` finds them (#2843).

**`exudyn.AccessFunctionType.SuperElementAlternativeRotationMode` is gone**: it was a mode of
`MarkerSuperElementRigid` (`useAlternativeApproach`), not an access type, and is passed as an argument
now (#2744).

**Star imports export only what a module defines.** `from exudyn.utilities import *` used to drag
in everything that module had imported itself — `np`, `sin`, `cos`, `sqrt`, `graphics` and more.
Every module now declares `__all__`, so a script that relied on those names arriving *through*
Exudyn raises `NameError`. The fix is one line at the top of the script:

```python
import numpy as np
from math import sin, cos, sqrt
import exudyn.graphics as graphics
```

**`from exudyn.utilities import *` provides less** (#2756): no longer the beam generators, the
MainSystem extensions and the old graphics helpers, which each have their own place. A script that
used them without importing them gets a `NameError`, and the fix is one line:

| name | write instead |
|---|---|
| `GenerateStraightLineANCFCable2D`, `GenerateSlidingJoint`, `GenerateAleSlidingJoint`, `GenerateStraightBeam` | `from exudyn.beams import GenerateStraightBeam` (the one used) |
| `CreateDistanceSensorGeometry`, `CreateDistanceSensor`, `DrawSystemGraph` | `mbs.CreateDistanceSensor(...)`, `mbs.DrawSystemGraph(...)` |
| `color4red`, `color4steelblue`, ... | `graphics.color.red`, `graphics.color.steelblue`, ... |
| `GraphicsDataRectangle(x0, y0, x1, y1, color)` | `graphics.Lines([[x0,y0,0], [x1,y0,0], [x1,y1,0], [x0,y1,0], [x0,y0,0]], color=color)` |
| `GraphicsDataOrthoCubeLines(x0, y0, z0, x1, y1, z1, color)` | `graphics.BrickXYZ(x0, y0, z0, x1, y1, z1, addFaces=False, addEdges=True, edgeColor=color)` |
| `RefineMesh`, `ShrinkMeshNormalToSurface`, ... - the mesh functions of `exudyn.graphicsDataUtilities` | `from exudyn.graphicsDataUtilities import RefineMesh` (the one used) |

`GraphicsDataRectangle`, `GraphicsDataOrthoCubeLines` and the `color4...` names are deprecated; the
scripts of the repository use `exudyn.graphics` for them. `exudev scripts <folder>` names every such
line of a script.

**Names that are gone.** Eleven small vector helpers were removed from `exudyn.basicUtilities`
— numpy does all of them, faster and in one call; what they did is in the
[`basicUtilities.py` of Exudyn 1.11.0](https://github.com/jgerstmayr/EXUDYN/blob/e44aca1b4fe3e5f4d820ff407fb3fd30b6581c1c/main/pythonDev/exudyn/basicUtilities.py).
They returned lists, numpy returns arrays:

| removed | use |
|---|---|
| `NormL2(v)`, `VSum(v)` | `np.linalg.norm(v)`, `np.sum(v)` |
| `VAdd(a, b)`, `VSub(a, b)`, `ScalarMult(s, v)` | `np.array(a) + b`, `np.array(a) - b`, `s*np.array(v)` |
| `VMult(a, b)` (the scalar product) | `np.dot(a, b)` |
| `Vec2Tilde(v)`, `Tilde2Vec(m)` | `Skew(v)`, `Skew2Vec(m)` of `exudyn.rigidBodyUtilities` |
| `DiagonalMatrix(n, value)`, `eye2D`, `eye3D` | `value*np.eye(n)`, `np.eye(2)`, `np.eye(3)` |

The 23 deprecated `GraphicsData...` aliases in `exudyn.utilities` are gone as well; the current names
are in `exudyn.graphics` - mostly the old name without the prefix, `GraphicsDataSphere` is
`graphics.Sphere`. The exceptions: `GraphicsDataOrthoCubePoint` is `graphics.Brick`, `GraphicsDataCube`
`graphics.Cuboid`, `GraphicsDataOrthoCube` `graphics.BrickXYZ`, `GraphicsDataLine` `graphics.Lines`,
`GraphicsDataFromSTLfileTxt` `graphics.FromSTLfileASCII`, `GraphicsData2PointsAndTrigs`
`graphics.ToPointsAndTrigs`, `ExportGraphicsData2STL` `graphics.ExportSTL` and
`MergeGraphicsDataTriangleList` `graphics.MergeTriangleLists`
([the aliases of 1.11.0](https://github.com/jgerstmayr/EXUDYN/blob/e44aca1b4fe3e5f4d820ff407fb3fd30b6581c1c/main/pythonDev/exudyn/utilities.py)).

**Functions that moved inside the package**: from `exudyn.utilities` into `basicUtilities`,
`advancedUtilities` and `mainSystemExtensions`. A script that imports from `exudyn.utilities` in
the usual way notices nothing; one that imported such a function by its full module path imports it
from `exudyn.utilities` instead.

**The files a run writes by default are in `solution/`**: the solution file is
`solution/coordinatesSolution.txt`, and the solver information and the restart file are there as
well, so that a run writes nothing beside the script. A script that reads the solution file back as
`'coordinatesSolution.txt'` reads the new name `'solution/coordinatesSolution.txt'` instead; a script
that sets its own file names keeps them. `exudev scripts <folder>` finds both, and every file a script
names without a directory.

**`InitializeFromRestartFile` is gone** from `exudyn.utilities`: it raised "not fully implemented" in
every version. The restart file is still written (`simulationSettings.solution.restart`); how a
simulation continues from it is #2850.

**Item dictionaries are more forgiving, not less**: a parameter that is left out keeps its default
or its current value, where it used to raise `KeyError`.

**A settings file changes what a script does, if you make one.** `~/.exudyn/config.json` is read at
import into `exudyn.special.overrideSettings` and can override `exudyn.config`, any plain
`visualizationSettings` — in **every** such structure that is created, not only in a
`SystemContainer` — the size and position of a dialog, and the settings of the results monitor, which
has no file of its own ([](#sec-usersettings)). Nothing writes it by itself, `import exudyn`
prints one note naming what came from it, and `EXUDYN_NO_USER_SETTINGS=1` ignores it — which is what
a bug report needs. The test suites set that variable for themselves.

**`ObjectContactConvexRoll.rBoundingSphere` is read-only.** It is computed from
`coefficientsHull`, and setting it never had an effect: the value was recomputed whenever the
parameters changed. It is no longer an argument of the item and can no longer be set, so a script
that passed it says so instead of being quietly ignored - delete the argument. Reading it — and `pContact`, the current
potential contact point — works as before, with `mbs.GetObjectParameter(objectNumber, 'pContact')`.

**OpenVR is removed.** The `--openvr` build flag, the settings under
`visualizationSettings.interactive.openVR`, the `openVR` entry of the render state and the
example `openVRengine.py` are gone. It could only be used with a head mounted display or an
emulator, it was never part of a released wheel - it had to be compiled in - and it stood in the
way of the coming rendering work. A script that only sets `openVR` settings runs once those lines are
deleted; one that needs a head mounted display stays on Exudyn 1.11.

**The text export of an image is removed.** `exportImages.saveImageFormat = 'TXT'`, the four
`exportImages.saveImageAsText...` settings and `exudyn.plot.LoadImage` are gone.
`SC.renderer.GetGraphicsData()` gives the same drawing elements, and more of them, as numpy arrays,
without a render window; `exudyn.plot.PlotImage` draws what it returns, so a vector figure of a model
is `PlotImage(SC.renderer.GetGraphicsData(), fileName='model.pdf')`.

**GraphicsData comes as rows.** The functions of `exudyn.graphics` return points, normals, colors,
triangles and edges as 2D numpy arrays - one row per point, color or triangle - and so does
`mbs.GetObject(..., addGraphicsData=True)`; they had been flat lists. Given to Exudyn, both forms are
read. A script that indexes a returned list as flat, `g['points'][3*i+1]`, reshapes it first:
`np.array(g['points']).reshape(-1,3)[i,1]` works for both. `graphics.Sphere` returns the new type
`Spheres` for a whole sphere instead of a `TriangleList`; the functions of `exudyn.graphics` that need
triangles convert it (#2709).

**Round primitives are curved.** `graphics.Cylinder`, `SolidOfRevolution` (and with it `Arrow`, `Basis`,
`Frame`, `RigidLink`, `BallBearingRings`) and `Torus` return 6-node triangles (`triangles6`) and curved
rims (`edges3`) instead of flat triangles. `nTiles` keeps its meaning, the number of flat segments
around: half as many curved elements carry them, and the renderer draws at least those segments. A
script that reads `g['triangles']` of such a shape gets the flat ones with
`graphics.Triangles6ToTriangles(g)`; `graphics.ToPointsAndTrigs` does this itself, so a contact mesh
made from a cylinder with an even `nTiles` has the same facets as before, on more triangles (#2709).

**The rotation of an ANCF slope node is one frame.** `NodePointSlope23` and the cross section of
`ObjectANCFBeam` rotate with the orthonormal frame of their slopes ($
v_z$ normalized, $
v_y$
orthogonalized against it), and their angular velocity and rotation Jacobian are now its
derivatives; they were a least-squares fit of both slopes, which differs where the cross section
deforms. Joints and torques on these nodes converge as they should; the angular velocity output of a
deformed cross section, and results with joints on slope nodes, change slightly (#2763).

**The time integration uses the modified Newton method by default.** `timeIntegration.newton.useModifiedNewton` is
`True`: the Jacobian is kept over the steps and computed again only when Newton converges badly, which is much faster
for most models. Results change within the tolerances of Newton - in most models from the eighth digit on, with
contact and friction earlier; set it to `False` for the full Newton method. `staticSolver.newton` keeps the full Newton method (#2815).

**The robotics classes compute with `exudyn.HT`.** `Robot.LinkHT`, `JointHT`, `COMHT`, `StdDH2HT`, `ModDHKK2HT`,
`InverseKinematicsNumerical.GetCurrentRobotHT` and `dictJointType2HT` return `exu.HT` instead of 4x4 numpy arrays, and
`RobotBase.HT`, `RobotTool.HT`, `RobotLink.localHT` and `preHT` are stored as `exu.HT`, given as `exu.HT` or 4x4 matrix
as before; the kinematics is about twice as fast. Scripts written for numpy arrays keep working: an `exu.HT` is indexed
as its 4x4 matrix (`H[0:3,3]`, also for writing, except the last row), `H1 @ H2` is the product and `H @ x` what numpy
computes, `copy.deepcopy` copies it, and `np.array(H)` gives the matrix. What no longer works is numpy arithmetic on it,
such as `H1 - H2`: use `np.array(H1) - np.array(H2)` (#2821).

**`rigidBodyUtilities.HT` is gone; its name is `exudyn.HT` now.** The shortcut `HT` of the function
`HomogeneousTransformation(A, r)`, which `from exudyn.utilities import *` brought into a script, is
removed, so that `HT` means one thing - the class `exu.HT`. A script that called `HT(A, r)` for a 4x4
array writes `HomogeneousTransformation(A, r)` (#2781).

### What is new to use

**Optional packages by name.** `pip install "exudyn[basic]"` installs scipy and matplotlib with Exudyn, which most
models need; `[common]` adds what frequently used features need, `[tests]`, `[all]` and `[rl]` the larger sets, see
{ref}`sec-install-extras`.

**Renamed settings keep working.** A simulation setting that is renamed answers to its old name with a
`DeprecationWarning` that names the new one, as the visualization settings do: `parallel.multithreadedLLimitLoads`,
`...Residuals`, `...Jacobians` and `...MassMatrices` are `parallel.multithreadedLowerLimitLoads` and so on, until 2031 (#2588, #2800).
The same holds for item parameters: a renamed one is still taken under its old name - in the item class, in a
dictionary and by `mbs.GetObjectParameter`/`SetObjectParameter` - with a warning naming the new one; the page of the
item lists it (#2589).

**`mbs.CreateLinearSpringDamper`** creates a linear spring-damper along an axis between two rigid bodies or rigid
markers, with the arguments of the joints - `itemNumbers`, `position`, `axis`, `useGlobalFrame` -, e.g. inside a
prismatic joint (#1953).

**A singular Jacobian with adaptive steps reduces the step.** With `adaptiveStep` (the default) or automatic step size,
the static and the implicit dynamic solvers take a singular system Jacobian as a failed step and reduce the step size,
instead of stopping at once; a singularity of the model still ends the run, at the minimum step size, with the
causing coordinate in the solver message and file (#1337). `SC.GetSystem(i)` keeps its `SystemContainer` alive, as
`SC.AddSystem()` does, so that a system returned from a function works after the container went out of scope (#2851).
`ObjectContactFrictionCircleCable2D` without a friction model - `frictionStiffness` and `frictionVelocityPenalty`
zero - has no tangential force, also when its data node starts in slip (#1290).

**A dynamic simulation continues from its restart file.** With `solution.restart.write` the solvers write the state
every `solution.restart.writePeriod` and at the end, and with `solution.restart.continueIfAvailable` the same script,
started again, continues from it - appending to its solution and sensor files -, for a job that is stopped and
resubmitted; see the user manual, *Continuing a simulation from its restart file* (#2850).

**The Create functions take bodies, nodes or markers in `itemNumbers`.** `CreateSpringDamper`,
`CreateCartesianSpringDamper`, `CreateRigidBodySpringDamper` and `CreateDistanceConstraint` take a body at its local
position, a node or a marker for each side; the joints and `CreateTorsionalSpringDamper` a body or a rigid marker;
`CreateCoordinateConstraint` a body - its coordinates counted over its nodes -, a node, or None for the ground; the
sphere contacts the sphere on a body, node or marker and the triangle or quad on a body; `CreateForce` and
`CreateTorque` one body, node or marker in `itemNumber`. `bodyNumbers` and `bodyNumber` are the deprecated names
until 2031, which `exudev scripts --fix` rewrites; the rolling discs keep `bodyNumbers`, as they take bodies only
(#2863, #2337).

**More markers on more bodies.** `ObjectRotationalMass1D` takes forces and connectors anywhere on
its table, not only on its axis; `ObjectANCFBeam` takes `MarkerBodyRigid`, so torques and joints with
rotations act on its cross sections (#2775).

**ANCF thin plates: damping, thickness and surface maps.** `ObjectANCFThinPlate` has Kelvin-Voigt damping of
the membrane and the bending stiffness (`stiffnessProportionalDamping`, `bendingStiffnessProportionalDamping`),
which does not damp a rigid motion, and takes 12 thickness values - a thickness and its two gradients per
node, which `ShellMesh` computes from a `thicknessFunction`. `ShellMesh(surfaceMap=...)` maps the mesh onto a
surface, with the maps of `exudyn.shells.SurfaceMap` - `SurfaceMap.Cylinder`, `ConeFrustum`,
`HemisphericalShell`, `ToroidalPanel`, ... - or a map of one's own; `exudyn.shells` has functions for
constraints, edge loads and hinges of plate nodes (`AddNodeConstraints`, `AddClampToGround`, `ApplyEdgeLoad`,
`AddEdgeSpringDamper`, ...). `visualizationSettings.bodies.shells` draws the contour at a thickness coordinate
(`contourZeta`), interpolated from the corners of the elements (`reducedInterpolation`), and along the normal
(`drawNormal`) (#2857, #2858, #2859, #2864).

**`GeneralContact` can keep a contact while the bodies penetrate.** With
`keepContactWhilePenetrating = True` a sphere-sphere or sphere-triangle contact acts as long as the
bodies penetrate, and its damping may pull at the end of the contact, as `ObjectContactSphereSphere` and
`ObjectContactSphereTriangle` do; by default it acts only while its force presses (#2848).

**What an item computes, from Python.** `mbs.ComputeItem(item, what)` computes, at the current state,
what the solver computes for one object, node or marker - the position and rotation Jacobians of a
body at a local position, its mass matrix and right-hand side, the forces of a connector, the
equations, constraint Jacobian and reaction forces of a joint, the kinematics of a marker -, and
`mbs.ComputeItem(item)` lists what applies (`exu.ComputeItemType`).
`exudyn.advancedUtilities.NumericalJacobian` gives the numerical derivative to compare with, for
testing a model or an item of one's own (#2779).

**`exudyn.HT`, the homogeneous transformation of the C++ core.** `exu.HT(rotation=A, translation=p)`
composes with `*` (`H1*H2`, and `H*v` for a point), inverts (`Inverse()`), and converts to and from the
4x4 matrix (`HT44()`, `exu.HT(T44)`) - faster than the 4x4 numpy arrays of
`exudyn.rigidBodyUtilities`, whose function `HomogeneousTransformation` stays (#2780). It converts the rotation from and to Euler
parameters, Tait-Bryan angles and the rotation vector, and the reference coordinates of the three rigid body nodes
(`GetCoordinatesEP()`, `SetCoordinatesRxyz(q)`, ...), gives the frame of one HT seen from another (`Relative`),
interpolates (`InterpolateSO3`, `InterpolateSE3`) and the angle and axis of its rotation; its Set functions return it,
so that `exu.HT().SetRotationAxis(axis, angle)` is one line (#2810). `LogSE3()` and `SetExpSE3(v)` give and take the
motion vector of a screw motion, `LogR3xSO3()` and `SetExpR3xSO3(v)` the translation and the rotation vector (#2819).
The example `homogeneousTransformationInterpolation.py` drives rigid bodies along both interpolations; `exu.HT(H)`
copies an HT (#2824).

**The output variable `HomogeneousTransformation`.** Every node, body point, marker and connector that
gives `Position` and `RotationMatrix` also gives `HomogeneousTransformation`, the 4x4 matrix [A p; 0 1]:
`GetNodeOutput`, `GetObjectOutputBody` and `GetMarkerOutput` return it as an `exu.HT`, a sensor stores
its 16 values row by row, from which `exu.HT(values)` makes the HT (#2780, #2789, #2792).

**A frame as one parameter.** `ObjectGround` takes its frame as `referencePosition` and
`referenceRotation` or at once as `referenceHT` - a 4x4 matrix, its 16 values or an `exu.HT`; a
parameter left `None` is not given, and an HT given with one of its parts must agree with it.
`CreateGround` and `CreateRigidBody` take `referenceHT`, and `CreateRigidBody` also `initialHT` for
`initialRotationMatrix` and `initialDisplacement` (#2793, #2794). The rigid markers take `localHT`, a frame
with a rotation in the body, link or node: `MarkerBodyRigid` and `MarkerKinematicTreeRigid` with `localPosition` as
its translation, `MarkerSuperElementRigid` with `offset`, `MarkerNodeRigid` a rotation only - so a joint can take its
axis from its markers instead of `rotationMarker0/1` (#2795).
`ObjectKinematicTree` takes its joint transformations and offsets as one list `jointHTs`, and numpy reads an `exu.HT`
as its 4x4 matrix (`np.array(H)`), so the HT functions of `exudyn.rigidBodyUtilities` and the robotics classes take an
`exu.HT` wherever they take a 4x4 array (#2798, #2799).

**The rotation of a joint is its markers'.** `rotationMarker0/1` of `ObjectJointGeneric`, `ObjectJointRevoluteZ`,
`ObjectJointPrismaticX`, `ObjectConnectorRigidBodySpringDamper` and `ObjectConnectorTorsionalSpringDamper` are deprecated and removed in 2031: the rotation is given to the
markers as `localHT`, e.g. `MarkerBodyRigid(bodyNumber=b, localHT=HomogeneousTransformation(A, p))`; setting one
other than the unit matrix gives a `DeprecationWarning` at the line that adds the item. The `Create...` functions,
`AddRevoluteJoint`, `AddPrismaticJoint`, `GetJointArgs` and the robotics classes put the rotation into the markers
they create (#2745). `ObjectConnectorRigidBodySpringDamper` applies `rotationMarker0` after the frame of marker 0,
as the joints do and as its page says; a model with a `rotationMarker0` other than the unit matrix moves differently
than before (#2801). `ObjectContactCurveCircles` has no `rotationMarker0` any more: it was used only for drawing,
and `Assemble()` refused any value other than the unit matrix; the curve lies in the frame of marker 0 (#2803).

**Deprecations: once, counted, and found.** A deprecated setting, item parameter or function warns once per session
and name; `exu.special.deprecations.warnOnce = False` shows every use, to find all of them in a script. Every use is
counted in `exu.sys['deprecationUse']`, by source (`simulationSettings`, `visualizationSettings`, `items`, `functions`)
and name, so a test sees whether a model used anything deprecated (`recordUse`). `exudev scripts` also reports deprecated
and removed item parameters, as keyword of the item class and as key of an item dictionary (#2804, #2805, #2806).

**The deprecated functions of the Python library warn as well.** `AddRigidBody`, `AddRevoluteJoint`,
`AddPrismaticJoint`, `graphics.BrickXYZ`, `GenerateStraightLineANCFCable2D` and the others marked DEPRECATED in their
description, and the arguments `bodyList` of the `Create...` functions and `numberOfChildren`/`survivingIndividuals` of
`GeneticOptimization`, give a `DeprecationWarning` at the line of the script, once per session, and are counted in
`exu.sys['deprecationUse']['library']`; each says what to use instead. They, and the deprecated functions of the C++
module, are removed in 2029; `exudev scripts` reports them in a script (#2807).

**The simulation settings, reordered.** No substructure ends in `Settings` any more, everything of the solution file
is in `solution.file`, of the sensors in `solution.sensors`, of the restart file in `solution.restart`, and the solver of
`mbs.SolveDynamic` is a setting. Every old name still works until 2031, with a `DeprecationWarning` naming the new one,
and **`exudev scripts <folder> --fix`** rewrites a script to the new names (#2813):

| old | new |
|---|---|
| `solutionSettings` | `solution` |
| `solutionSettings.writeSolutionToFile`, `coordinatesSolutionFileName`, `solutionWritePeriod` | `solution.file.write`, `.name`, `.writePeriod` |
| `solutionSettings.appendToFile`, `binarySolutionFile`, `writeFileHeader`, `writeFileFooter`, `writeInitialValues` | `solution.file.append`, `.binary`, `.writeHeader`, `.writeFooter`, `.writeInitialValues` |
| `solutionSettings.solutionInformation`, `flushFilesDOF` | `solution.file.information`, `.flushAboveCoordinates` |
| `solutionSettings.exportVelocities`, `exportAccelerations`, ... | `solution.file.export.velocities`, `.accelerations`, ... |
| `solutionSettings.sensorsStoreAndWriteFiles`, `sensorsWritePeriod`, `sensorsAppendToFile`, `sensorsWriteFileHeader`, `sensorsWriteFileFooter` | `solution.sensors.active`, `.writePeriod`, `.append`, `.writeHeader`, `.writeFooter` |
| `solutionSettings.writeRestartFile`, `restartFileName`, `restartWritePeriod` | `solution.restart.write`, `.name`, `.writePeriod` |
| `solutionSettings.outputPrecision` (files) | `solution.precision` |
| `outputPrecision` (console) | `consolePrecision` |
| `linearSolverSettings`, `linearSolverType` | `linearSolver`, `linearSolver.solverType` |
| `displayComputationTime`, `displayGlobalTimers`, `displayStatistics` | `show.computationTime`, `show.globalTimers`, `show.statistics` |
| `timeIntegration.simulateInRealtime`, `realtimeFactor`, `realtimeWaitMicroseconds` | `timeIntegration.realtime.active`, `.factor`, `.waitMicroseconds` |
| `timeIntegration.explicitIntegration` | `timeIntegration.explicit` |
| `timeIntegration.explicitIntegration.dynamicSolverType` | `timeIntegration.solverType` |
| `newton.newtonResidualMode`, `newton.useNewtonSolver` | `newton.residualMode`, `newton.active` |
| `numericalDifferentiation.forODE2connectors`, `staticSolver.constrainODE1coordinates` | `forODE2Connectors`, `constrainODE1Coordinates` |

`timeIntegration.solverType` (default `GeneralizedAlpha`) is the solver `mbs.SolveDynamic` uses; a `solverType` given
to `SolveDynamic` is used for that run and the setting is set back afterwards - `SolveDynamic` no longer leaves the
explicit solver type written into the settings. An `exudyn.MainSolverExplicit` used directly takes the solver from
`timeIntegration.solverType` and refuses an implicit one with a message naming the setting.

The binary solution file (`solution.file.binary`) stores its numbers as `float` if `solution.precision` is below 8 and
as `double` otherwise (#2816).

**Item parameters without the prefix `physics`, and a few more renamed.** The parameters of the bodies and finite
elements lost their prefix - `physicsMass` is `mass`, `physicsInertia` is `inertia`, `physicsCenterOfMass` is
`centerOfMass`, `physicsLength`, `physicsMassPerLength`, `physicsAxialStiffness`, `physicsBendingDamping` and the others
of the beams and the plate likewise; `radiusSphere` is `sphereRadius` (`ContactSphereTorus`, `ContactSphereTriangle`),
the friction of `ObjectConnectorCoordinateSpringDamperExt` is `dynamicFrictionForce`, `staticFrictionOffsetForce` and
`viscousFrictionFactor` (N s/m), `factorValue1` of `ObjectConnectorCoordinate` is `factor1`, `rollingFrictionViscous`
of `ObjectConnectorRollingDiscPenalty` is `rollingViscousFriction` (s/m), and `intrinsicFormulation` and
`classicalFormulation` are `useIntrinsicFormulation` and `useClassicalFormulation`. The `Create...` functions take the
new names. Every old name still works until 2031 with a `DeprecationWarning` - in the item class, in a dictionary, in
`GetObjectParameter`/`SetObjectParameter` and as argument of a `Create...` function - and `exudev scripts --fix`
rewrites it (#2814).

**A system without coordinates** - only ground, sensors and user functions - is solved by every
solver: time advances, the user functions are called and the sensors record (#2790).

**The frame of a rigid marker** is drawn with `visualizationSettings.markers.showBasis` and
`basisSize`: three lines in red, green and blue, or three arrows with short heads (#2791).

**Curved shapes in GraphicsData.** 6-node (quadratic) triangles - the key `triangles6` of a
`TriangleList` - quadratic lines (`Lines` with `shape` `'quadratic'`) and quadratic edges (`edges3`)
are drawn curved: the renderers split them when they draw, as fine as
`visualizationSettings.openGL.advanced.curvedTriangleTilingAngle` asks, and a change of it shows at
once; each edge is split by its own curvature, so a surface curved in one direction is not split along the
other. The type `Spheres` draws many spheres at once, and the raytracer intersects them exactly. The round
shapes of `exudyn.graphics` - `Cylinder`, `Sphere` (also partial and hollow), `Torus`, `SolidOfRevolution`,
`Tube`, `LinkedCylinders` and the shapes built from them - consist of 6-node triangles, as do the surfaces of
quadratic NGsolve meshes and of Tet10 meshes (`FEMinterface.VolumeToSurfaceElements`) in the FFRF objects.
`python/Examples/graphicsCurvedShapes.py` shows them all (#2709).

**A command line for the installed package**: `python -m exudyn info` prints the version, where
the package is installed, which compiled module is loaded and which optional packages are present
— the first thing to put into a bug report. `monitor`, `plot` and `demo` are the other three
commands; see {ref}`sec-commandline`.

**Errors say what kind of problem they are.** Everything Exudyn raises derives from
`exudyn.ExudynError` *and* from the matching Python built-in, so `except ValueError` still works
and `except exudyn.SolverError` is now possible — see
{ref}`Errors: what Exudyn raises <sec-overview-basics-errors>`.

**Two environment variables keep a run quiet**, which matters for parameter studies and for
anything that runs unattended: `EXUDYN_SUPPRESS_UI_WINDOW_OPEN=1` opens no renderer, viewer, plot
or dialog window, and `EXUDYN_OUTPUTDIRECTORY=<path>` puts the files a model writes where you want
them.

**The windows can remember where you put them.** The settings dialog has a **store settings** and a
**store positions** button, the render window has a size and a position among its settings
(`view0.window.renderWindowSize` and `renderWindowPosition`), and
`exudyn.plot.StorePlotWindowGeometry()` keeps the plot windows of `PlotSensor` where they are
arranged. Everything goes into `~/.exudyn/config.json`, after showing what will be written
([](#sec-usersettings)).

**The scene as data**: `SC.renderer.GetGraphicsData()` returns every line, sphere, circle, text and
triangle the renderer would draw, each with the item that drew it, and needs no window - for a test
that checks what a model looks like, or for a figure drawn with matplotlib.

**Stopping a simulation from a script**: `SC.renderer.StopSimulation()` does what closing the
render window does - the running simulation ends after its step, a later one before its first, and
neither is reported as a solver failure - from a user function, another thread or a test;
`mbs.SetRenderEngineStopFlag(False)` lets the next one run again.

**`exudyn.types`** answers questions about items from Python: which markers an object accepts,
which item types exist.

**`mbs.Inspect(itemIndex, what)`** asks an existing item what it provides and requests - its output
variables, its type flags, the node and marker types it requests, the access functions of a body -
as lists of the exported enumerations; `what` is a member of `exu.InspectType`, or `None` for all
that apply. A node marker answers the node types its node must provide as requirements, each a list of
alternatives (#2817). The test model `inspectTest.py` shows it.

**Tutorials as notebooks.** `python/Notebooks/` holds the tutorials as Jupyter notebooks, stored with the outputs of
their last run; the documentation shows them with these outputs, and `python/Examples/notebooks/` holds the same code as
scripts. `exudev notebooks` runs them and stores the outputs. `exudyn.interactive.ShowImage(SC)` shows the scene in a notebook -
an image of the raytracer, without a window (#2831). The examples of the Python-C++ interface chapter are notebooks
of `python/Notebooks/reference/`, those of the user manual's pages on graphics, solving and the renderer notebooks of
`python/Notebooks/snippets/`; the tests run them, so each example on these pages shows what it printed.

**Kinetic and potential energy as output variables** (`OutputVariableType.KineticEnergy`,
`PotentialEnergy`) of the bodies, beams, plates, superelements and spring-dampers, and
`exudyn.advancedUtilities.SystemEnergy` for the energy of a whole system with its loads; an item
that cannot compute its energy - with a user function defining its force - says so, and
`mbs.Inspect` does not list it. The test models `energiesTest.py` and `energiesFlexibleBodiesTest.py`
show them.

**Springs and ropes drawn as tubes.** `visualizationSettings.connectors.curveTiling` is the number of segments of a
full turn of a spring winding or of the arc of a rope on a sheave, and `connectors.drawSimplified = False` draws the windings
of the springs as a tube instead of lines and `ObjectConnectorDistance` as a rod of its `drawSize`; the rope of
`ObjectConnectorReevingSystemSprings` is one closed tube along its spans and arcs (#2839, #2843). A 3D beam without
section geometry is drawn as a line, and its contour colors follow it (#2837, #2843). `ObjectConnectorGravity`, if
shown, is a line between its markers, and `SensorLoad` is drawn at the marker of its load (#2843).

### What is new to read

The documentation is **Markdown** and is built with Sphinx for every release; the hand-written
chapters are `docs/manual/`, and everything under `docs/generated/` — the reference manual of all
items, the Python utilities, the examples and the test models — is written by the generators from
the definitions and the docstrings.

Until this release the documentation was **one PDF, `theDoc.pdf`** — a name that still appears in
older issues, in scripts and in printed notes. It is the HTML documentation now: the same content,
searchable, and one place per subject instead of a chapter and a PDF section saying it twice.

**Installing and building are told once each.** The installation instructions come before the
first example, and building from source - which used to be described in three places that
disagreed - is one page of the developer documentation, together with a page that takes a new
developer from cloning the repository to a passing test run and one on the git workflow (#2646).

**`CHANGELOG.md`** is new: every resolved issue of the **current** release, newest first, with
a table of every release above it. The version number says where an issue landed — the micro
version *is* the count of issues closed in a release, so 1.10.160 is the 160th issue closed in
release 1.10. The earlier releases are on the issue tracker page, which carries more about each
issue than the changelog does, and the two no longer print the same list twice (#2599).

### What changed behind the scenes

The wheels for Windows, Linux and macOS are built by continuous integration on every tagged
release, and the documentation is built the same way. Everything else a maintainer does — build,
test, documentation, issues, release — runs through one driver, `exudev`, which replaced sixteen
batch files. None of that changes anything for a user of a wheel; it changes how quickly a fix
reaches one.
