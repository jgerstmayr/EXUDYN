(sec-theory-cms)=
# Modes and model order reduction

A flexible body of small deformation in large motion is modelled by the floating frame of reference formulation
({ref}`FFRF <FFRF>`) with model order reduction, also denoted as component mode synthesis ({ref}`CMS <CMS>`): the
motion of the body is that of a reference frame, and its deformation relative to the frame a combination of a few
modes of the mesh. This page describes the modes that a `FEMmodel` computes, the reduced body
[](#sec-item-objectffrfreducedorder) built from them, its interfaces to joints, its damping and its stresses. The mesh,
its sets and its matrices are described in {ref}`sec-fem`.

## What a reduced body needs

A standard input data (SID) has been defined for flexible bodies in multibody systems [Schwertassek1999]. The FFRF
of displacement-based solid finite elements [ZwoelferGerstmayr2021] needs much less:

- the reference positions of the nodes, `nodes['Position']`, with three displacement coordinates per node,
- the mass matrix `massMatrix` and the stiffness matrix `stiffnessMatrix`,
- the modes, `modeBasis`.

The elements are needed only for the drawing (the `surface`), for the stress modes and to compute the matrices; the
formulation is independent of the element technology - the order, the integration - of the finite element program
that computed the matrices.

## Eigenmodes

(fig-hingepartmesh)=
```{figure} /docs/figures/modesHinge/HCBhingeMesh.png
:width: 400

Test model and mesh for hinge created with Netgen (linear tetrahedral elements).
```

As an example, we consider a part denoted as 'hinge' in the following, see {numref}`fig-hingepartmesh`. The model is
the example `python/Examples/NGsolveCMStutorial.py`; `python/Examples/CMStutorial.py` is the same model without
NGsolve, meshed by `CreateExtrudedMesh`.

With the mass and stiffness matrices of the mesh, `fem.ComputeEigenmodes(...)` computes the eigenmodes
`fem.modeBasis` and the eigenvalues `fem.eigenValues`, and `fem.GetEigenFrequenciesHz()` gives the eigenfrequencies
in Hz, of the linear, undamped mechanical system

$$
  \Mm \ddot \qv(t) + \Km \qv(t) = \fv(t) \, .
$$ (theory-eigenmodes-eom)

Here, the total number of coordinates of the system is $n$,
thus having the vector of system coordinates $\qv \in \Rcal^n$,
vector of applied forces $\fv \in \Rcal^n$,
mass matrix $\Mm \in \Rcal^{n \times n}$ and stiffness matrix $\Km \in \Rcal^{n \times n}$.
If we are interested in free vibrations of the system, without any boundary conditions or interconnections to other bodies, {eq}`theory-eigenmodes-eom` can be converted to a generalized eigenvalue problem. Using the approach
$\qv(t) = \vv \mathrm{e}^{\mathrm{i} \omega t}$ in {eq}`theory-eigenmodes-eom`, and thus $\ddot \qv(t) = -\omega^2 \qv(t)$, we obtain

$$
    \left[ \left(-\omega^2 \Mm + \Km \right) \vv \right] \mathrm{e}^{i\omega t} = \Null \, .
$$ (theory-eigenmodes-harmonicequation)

Assuming that {eq}`theory-eigenmodes-harmonicequation` is valid for all times, the **generalized eigenvalue problem** follows that

$$
  \left(-\omega^2 \Mm + \Km \right) \vv = \Null \, ,
$$ (theory-eigenmodes-gep)

which can be rewritten as

$$
  \det \left(-\omega^2 \Mm + \Km \right) = 0 \, ,
$$ (theory-eigenmodes-gep2)

and which defines the eigenvalues $\omega_i^2$ of the linear system, where $i \in \{0, \ldots, n-1\}$. Note that in this case, the eigenvalues are the squared eigenfrequencies (in rad/s).
We can use eigenvalue algorithms to compute the eigenvalues $\omega_i^2$ and according eigenvectors $\vv_i$ from Python.
`fem.ComputeEigenmodes(...)` solves it by default with ARPACK, `eigsh(...)` of `scipy.sparse.linalg` in the
shift-invert mode, with the factorization chosen by `backend` ({ref}`sec-fem-matrices`), and for
small dense problems (`useSparseSolver=False`) with `eigh(...)` of `scipy.linalg`.
As an output, we obtain the smallest `nEigenModes` eigenvectors (=eigenmodes) (Eigenvectors are the result of the eigenvalue algorithm, such as the QR algorithm. The mechanical interpretation of eigenvectors are eigenmodes, that can be visualized as shown in the figures of this section.) of the system.
Here, we will also use synonymously the terms 'eigenmodes' and 'normal modes', which result from an eigenvalue/eigenvector computation using certain (or even no) boundary conditions.

(fig-hingepartfreefreemodes)=
```{figure} /docs/figures/freeFreeModesStress.png
:width: 800

Lowest 8 free-free modes for hinge finite element model, contour plot for $xx$-stress component.
```

Clearly, if there are no supports included in the stiffness matrix, the resulting eigenmodes will contain 6 rigid body modes and we will also call this case for the computation of eigenmodes the free-free case, in analogy to a simply supported beam.
This rigid body modes, which are usually not needed (=unwanted) in the succeeding computation, can be excluded with an according option in
`fem.ComputeEigenmodes(excludeRigidBodyModes = ...)`

For our test example, 8 eigenmodes are shown in {numref}`fig-hingepartfreefreemodes`, where the 6 rigid body modes have been excluded (so in total, 14 eigenvectors were computed).
The 8 eigenfrequencies for the chosen coarse mesh with mesh size $h=0.01$ and 1216 nodes result as

$$
  f_{0..7} = [ 671.59, 707.17, 1298.50, 1929.97, 1971.76, 3141.47, 3595.34, 4317.51] Hz
$$
Note, that a computation with a finer mesh, using mesh size $h=0.002$ and 100224 nodes, leads to significantly different eigenfrequencies, starting with $f_0=371.50\,$Hz. This shows that quadratic finite elements would be more appropriate for this case.

After the computation of modes, it is always a good idea to visualize and/or animate these modes. We can do this, using the function `AnimateModes(...)` available in `exudyn.interactive`, which allows us to inspect and animate modes and to create animations for these modes, see the mentioned example.

Clearly, the free-free modes in {numref}`fig-hingepartfreefreemodes` are not well suited for the modeling of the deformations within the hinge, if the bolt and the bushing shall be fixed to ground or to another part.
Therefore, we can use modes based on ideas of Hurty [Hurty1965] and Craig-Bampton [CraigBampton1968], as shown in the following.

(sec-hurty-craig-bampton-modes)=
## Hurty-Craig-Bampton modes

This section will describe the computation of static and eigen (normal) modes using FEMmodel.
The theory is based on Hurty [Hurty1965] and Craig-Bampton [CraigBampton1968], but often only attributed to Craig-Bampton.
Furthermore, boundaries are also called interfaces (Here, and in the description of various Python functions, we will use boundary and interface often synonymously, as flexible bodies can be either connected to ground in the sense of a classical 'support-type' boundary condition, or they can represent the boundary of the flexible body as an interface to joints (via markers).), as they either represent surface sections of our finite element model which are connected to the ground or they represent interfaces to joints and are connected to other bodies.

The computation of so-called static and normal modes follows a simple concept based on finite element mass and stiffness matrices.
The final goal of the computation of modes is to approximate the solution $\qv \in \Rcal^n$
by means of a reduction basis $\tPsi \in \Rcal^{n \times m}$
and a reduced set of coordinates $\pv \in \Rcal^m$, for which we assume $m \ll n$.

In order to include boundary/interface effects, we separate our nodes and the nodal coordinates into

- a) boundary nodes $\qv_b \in \Rcal^{n_b}$ and
- b) internal or inner nodes $\qv_i \in \Rcal^{n_i}$.

We assume that internal nodes are not exposed to boundary/interface conditions or to forces.

Therefore, we may rewrite {eq}`theory-eigenmodes-eom` as follows

$$
  \mp{\Mm_{bb}}{\Mm_{bi}}{\Mm_{ib}}{\Mm_{ii}} \vp{\ddot{\qv}_b}{\ddot{\qv}_i} + \mp{\Km_{bb}}{\Km_{bi}}{\Km_{ib}}{\Km_{ii}} \vp{\qv_b}{\qv_i} =   \vp{\fv_b}{\Null}
$$ (eq-guyanirons)

or, equivalently,

$$
\begin{aligned}
  \Mm_{bb} \ddot{\qv}_b + \Mm_{bi} \ddot{\qv}_i +\Km_{bb}  {\qv}_b + \Km_{bi}  {\qv}_i  = {\fv}_b \\
  \Mm_{ib} \ddot{\qv}_b + \Mm_{ii} \ddot{\qv}_i +\Km_{ib}  {\qv}_b + \Km_{ii}  {\qv}_i  = \Null \, .
\end{aligned}
$$
A pure static condensation follows from {eq}`eq-guyanirons` with the assumption that inertia terms are neglected,
leading to the static result for internal nodes,

$$
  {\qv}_{i,stat}=-\Km_{ii}^{-1} \Km_{ib} {\qv}_{b} \, .
$$
A pure static condensation, also denoted as Guyan-Irons method, keeps boundary coordinates but removes all internal modes, using the approximation

$$
  \vp{\qv_b}{\qv_i} \approx \vp{\Im}{-\Km_{ii}^{-1} \Km_{ib}}  \qv_b = \tPsi^{GI} \qv_b \, ,
$$ (eq-guans-red)

which leads to no approximations ('exact') results for the static case, but poor performance in highly dynamic problems.

Significant improvement result from the Hurty-Craig-Bampton method, which adds eigenmodes of the internal coordinates (internal nodes).
We assume that $\tPsi_{ii}$ is the matrix of eigenvectors as a solution to the eigenvalue problem

$$
  \left(-\omega^2 \Mm_{ii} + \Km_{ii} \right) \vv = \Null \, ,
$$ (theory-eigenmodes-gepii)

Hereafter, we will only keep the lowest (or other appropriate) $m$ eigenmodes in a reduced eigenmode matrix,

$$
  \tPsi^{(red)}_{ii} = \left[\tPsi_{ii,0}, \ldots, \tPsi_{ii,m-1} \right]
$$
Combining these 'fixed-fixed' eigenvectors with the Guyan-Irons reduction {eq}`eq-guans-red`, we obtain the
Hurty-Craig-Bampton modes as

$$
  \vp{\qv_b}{\qv_i} \approx \vp{\Im}{-\Km_{ii}^{-1} \Km_{ib}}  \qv_b  +  \vp{\Null}{\tPsi_{r,i}}  \pv_{r} \, ,
$$
or in matrix form

$$
  \vp{\qv_b}{\qv_i} \approx \mp{\Im}{\Null}{-\Km_{ii}^{-1} \Km_{ib}}{\tPsi_{r,i}}   \vp{\qv_b}{\pv_r} = \tPsi^{HCB} \pv^{HCB} \, .
$$ (theory-eigenmodes-hcb)

The disadvantage of {eq}`theory-eigenmodes-hcb` is evident by the fact that there may be a large number of boundary/interface nodes, leading to a huge number of static modes (100s or 1000s) and thus making the model reduction inefficient. Therefore, we can switch to other interfaces, as described in the following.

### Definition of RBE2 / RBE3 interfaces

A powerful extension, which is available in many finite element as well as flexible multibody codes, is the definition of special boundary/interface conditions, based on pure rigid body motion.
The so-called RBE2 boundaries are defined such that they are firmly connected to a rigid frame, thus the boundary or interface can only undergo rigid body motion.
The advantage of this procedure is that, in comparison to {eq}`theory-eigenmodes-hcb`, the number of boundary/interface modes is given by 6 *rigid body* modes, which allow simple integration into standard joints of multibody systems, e.g., the `GenericJoint`.
The disadvantage is that such modes usually lead to artificial stiffening and stresses close to the boundary.

For so-called RBE3 boundaries, the kinematics is significantly different. The displacement of RBE3 boundaries is the (weighted) average displacement of all boundary nodes. The resulting forces at the RBE3 boundary are equally distributed, again using node-weighting.
The (linearized) rotation of RBE3 boundaries is computed as the weighted displacements of the boundaries and including the distance to the rotation axes.
Forces due to torques at RBE3 boundaries are computed according to the weighting, again considering the distance to the rotation axes, see the according formulas later on. The computation of RBE3 boundaries widely follows the formulation of the `MarkerSuperElementRigid`, see {ref}`sec-item-markersuperelementrigid`.

`FEMmodel.ComputeHurtyCraigBamptonModes` takes the type of the interfaces from `computationMode`, or from the `'type'`
of an interface dict: `HCBstaticModeSelection.RBE2`, `RBE3`, or the interface elements `FlexibleIE` and `PolynomialIE`
of {ref}`sec-theory-cms-interfaceelements`. RBE2 suits an interface that is rigid in the real part, e.g. a flange
bolted to a stiff part; a free body, a shaft in its bearing seats or the cut between two reduced bodies take RBE3 or
FlexibleIE, as RBE2 stiffens them (see the next sections). Without `computationMode`, the interfaces without a type of
their own are RBE2 and a warning (`FEM.interfacesDefaultRBE2`) recalls the choice;
`computationMode=HCBstaticModeSelection.RBE2` keeps them rigid without it.

### Computation of Hurty-Craig-Bampton modes with RBE2 interfaces

In the following section, we show the procedure for the computation of static modes for the RBE2 rigid-body interfaces.
Note that eigenmodes directly follow from matrices $\Mm_{ii}$ and $\Km_{ii}$ as described in {ref}`sec-hurty-craig-bampton-modes`.
The implementation is given in `fem.ComputeHurtyCraigBamptonModes(...)`, see {ref}`sec-fem-femmodel-computehurtycraigbamptonmodes`.

First, we use the index $j$ here as a node index, having the clear correspondence to the coordinate index $i$, that node $j$ has coordinates
$[3\cdot j,\; 3\cdot j+1,\; 3\cdot j+2]$.
Furthermore, nodes are split into boundary and internal nodes, which then leads to according internal and boundary coordinates.
We shall note that this sorting is never done in the finite element model or matrices, but just some indexing (referencing) lists are generated and used throughout, using valuable features of `numpy.linalg` and `scipy.sparse`.

For a certain boundary node set $B=[j_0, \; j_1, \; j_2, \; ...] \in \Ncal^{n_b}$ with certain $n_b$ node indices $j_0, ...$, we define one boundary set. The following transformations need to be performed for every set of boundary node lists. We also assume that weighting of all boundary nodes is equal, which may not be appropriate in all cases.

If we assume that there may only occur rigid body translation and rotation for the whole boundary node set, which is according to the idea of so-called RBE2 boundary conditions, it follows that the translation of all boundary nodes is given by

$$
  \Tm_t = \vr{ \Im }{ \vdots}{ \Im} \in \Rcal^{3 n_b \times 3}
$$
with $\Im \in \Rcal^{3\times 3}$ identity matrices.
The nodal translation coordinates on boundary $B$ are denoted as $\qv_{B,t} \in \Rcal^3$. The translation of the boundary/interface is mapped to the boundary coordinates as follows (assuming only one boundary $B$),

$$
  \qv_{b,t} = \Tm_t \, \qv_{B,t}
$$
The nodal rotation coordinates on boundary $B$ are denoted as $\qv_{B,r} \in \Rcal^3$. The rotation of the boundary/interface is mapped to the boundary coordinates as follows (assuming only one boundary $B$),

$$
  \qv_{b,r} = \Tm_r \, \qv_{B,r}
$$
The computation of matrix $\Tm_r$ is more involved. It is based on nodal (reference) position vectors $\rv^{(0)}_j$, $j \in B$,
the midpoint of all boundary nodes,

$$
  \rv^{(m)} = \frac{1}{n_b} \sum_{j=0}^{n_b-1} \rv^{(0)}_j
$$
and the position relative to the midpoint, denoted as

$$
  \rv_j = \rv^{(0)}_j - \rv^{(m)} \, .
$$
Note that the coordinate system refers to the system used in the underlying finite element mesh.
The transformation for rotation follows from

$$
  \Tm_r = \vr{ \tilde \rv_0 }{ \vdots}{ \tilde \rv_{n_b-1}} \in \Rcal^{3 n_b \times 3} \, .
$$
The total nodal coordinates at the boundary, representing translations and rotations, follow as

$$
  \qv_{B} = \vp{\qv_{B,t}}{\qv_{B,r}} \, ,
$$
and the transformation matrix for the translation and rotation simply reads

$$
  \Tm = [\Tm_t \quad \Tm_r] \in \Rcal^{3n_b \times 6} \, ,
$$
which provides the total mapping of boundary rigid body motion

$$
  \qv_{b} = \Tm \, \qv_{B} \, ,
$$
which is the sum of translation and rotation.

As an example, having the boundary nodes sorted for two boundary node set $B_0$ and $B_1$, we obtain the following transformation for the Hurty-Craig-Bampton method with only 6 modes per boundary node set,

$$
  \vp{\qv_b}{\qv_i} \approx \mr{ \Tm_0}{\Null}{\Null} {\Null}{\Tm_1}{\Null}
                            {-\Km_{ii}^{-1} \Km_{ib}\vp{\Tm_0}{\Null} }{-\Km_{ii}^{-1} \Km_{ib}\vp{\Null}{\Tm_1} }{\tPsi_{r,i}}
  \vr{\qv_{B_0}}{\qv_{B_1}}{\pv_r} \, .
$$ (theory-eigenmodes-hcbrbe2)

with the new boundary node vector $\qv_b = [\qv_{B_0}\tp \quad \qv_{B_1}\tp]\tp$.

 **Notes**:

- The inverse $\Km_{ii}^{-1} $ is not computed, but this matrix is LU-factorized using sparse techniques.
- The factorization only needs to be applied to six vectors for every relevant boundary node set.
- One set of boundary nodes can be omitted from the final static modes in {eq}`theory-eigenmodes-hcbrbe2`, because keeping all boundary modes, would introduce six rigid body motions to our mode basis, what is usually not wanted nor needed.

Using again the examples given in {numref}`fig-hingepartmesh`, we now obtain a set of modified modes using the function `fem.ComputeHurtyCraigBamptonModes(...)`.
{numref}`fig-hingepartstaticmodesa` shows the first 6 rigid body modes. Note that these modes are automatically removed in the function `fem.ComputeHurtyCraigBamptonModes(...)` with default settings.
{numref}`fig-hingepartstaticmodesb` shows the second set of 6 rigid body modes.
Finally, 8 eigenmodes have been computed for the fixed-fixed case (where all boundary/interfaces nodes are fixed),
see {numref}`fig-hingepartfixedfixedmodes`.
The eigenfrequencies for this case now are significantly higher than in the free-free case, reading

$$
  f_{0..7} = [1277.35, 1469.86, 3336.91, 3584.28, ...]
$$
(fig-hingepartstaticmodesa)=
```{figure} /docs/figures/HCBmodesHingeStaticA.png
:width: 800

Static modes for bolt rigid body interface, using Hurty-Craig-Bampton method; top three images show (x,y,z)-translation modes, bottom three images show (x,y,z)-rotation modes; contour color represents norm of displacements.
```

(fig-hingepartstaticmodesb)=
```{figure} /docs/figures/HCBmodesHingeStaticB.png
:width: 800

Static modes for bushing rigid body interface, using Hurty-Craig-Bampton method; top three images show (x,y,z)-translation modes, bottom three images show (x,y,z)-rotation modes; contour color represents norm of displacements.
```

(fig-hingepartfixedfixedmodes)=
```{figure} /docs/figures/HCBmodesHingeEigenmode.png
:width: 800

Eigenmodes for fixed-fixed case, resulting from Hurty-Craig-Bampton method; contour color represents norm of displacements.
```

### Computation of Hurty-Craig-Bampton modes with RBE3 interfaces

With `computationMode = HCBstaticModeSelection.RBE3` and interfaces with weights, the six static modes of an
interface follow the weighted mean motion of its nodes (RBE3) instead of a rigid motion of all of them (RBE2): the
interface deforms, and the weights - usually the surface areas of the nodes, `FEMmodel.GetNodeWeightsFromSurfaceAreas` -
distribute the forces of a joint on it.

With the number of eigenmodes, the static modes and the eigenmodes with the interfaces fixed span all displacements
that the interface conditions allow: with RBE3 every displacement of the mesh, so that the free-free modes of the
basis converge to those of the free mesh; with RBE2 only those in which the interface nodes move rigidly, so that they
converge to the mesh with rigid interfaces, not to the free mesh. On the coarse free rotor of
[femReducedCampbellTest.py](../../python/TestModels/fem/femReducedCampbellTest.py) (Hex20, the bearing seats of
0.04 m as interfaces, `frame='none'`) the conical free-free mode is 649.35 Hz with RBE3 and 8 eigenmodes and 648.66 Hz
with 32, against 648.58 Hz of the mesh; with RBE2 it is 667.14 Hz with 8 and 666.65 Hz with 32 eigenmodes, near the
666.63 Hz of the mesh with rigid seats, 2.8 percent stiff. With three times as many shaft elements the rigid seats
stiffen it by 1.4e-3. A body whose interfaces are not rigid - a free body, a shaft in its bearing seats - takes RBE3
or FlexibleIE interfaces, or the free-free eigenmodes of `ComputeEigenmodes`.

(sec-theory-cms-interfaceelements)=
### Interface elements between RBE2 and RBE3

RBE2 makes an interface rigid and stiffens the body near it; RBE3 averages the interface and leaves it free, so that two
reduced bodies joined by their RBE3 interfaces deform independently at the cut - too soft, as the warping of an open
cross-section shows. The interface elements add polynomial **fields** of the interface to the six rigid motions:

- `HCBstaticModeSelection.FlexibleIE` (flexible interface element, RBE3-like): besides the weighted mean displacement and
  rotation, the weighted projections $a_j = \sum_i w_i \tPhi_j^{(i)} \cdot \uv^{(i)}$ of the interface displacements on
  the fields $\tPhi_j$ are constraints of the static modes - one static mode per field, the interface otherwise free;
  the eigenmodes leave all amplitudes zero. Without fields it is RBE3.
- `HCBstaticModeSelection.PolynomialIE` (polynomial interface element, RBE2-like): the interface nodes follow the rigid
  motions plus the fields exactly, one static mode per field. Without fields it is RBE2.

The fields come from `FEMmodel.GetInterface(nodeList, weights, fields)`: the principal axes of the weighted nodes
give the in-plane axes and the normal of the interface and the coordinates $(u, v)$ of its nodes; `fields` is a list of
`'stretch'` ($u$ along $u$, $v$ along $v$), `'shear'`, `'warping'` ($w = u v$ along the normal) and `'bending'`
($w = u^2$, $w = v^2$), or a degree $d$ for all monomials $u^a v^b$, $1 \le a + b \le d$, of the three components. The
fields are made orthonormal to the rigid motions and to each other in the inner product weighted by the node weights,
so that a rigid motion has no field amplitudes. `ComputeHurtyCraigBamptonModes(..., computationMode=FlexibleIE,
interfaceFields=...)` computes them for each interface and keeps them in `FEMmodel.interfaces`.

`'warping'` is the warping of a doubly symmetric section; for an open section whose warping refers to its shear center,
such as a C profile, a degree of 2 or 3 captures it. On a C profile of Tet10, clamped and twisted by an end moment and cut
in the middle into two reduced bodies, the twist over that of the one body is 0.58 with RBE2 at the cut, 1.045 with
RBE3, 1.019 and 1.004 with FlexibleIE of degree 2 and 3, and 0.73 with PolynomialIE of degree 2 - FlexibleIE converges
to the one body with the degree, PolynomialIE stays on the stiff side.

The types can be mixed in one basis: an interface dict carries its own `'type'`, which replaces `computationMode` for
it, e.g. a rigid RBE2 flange and an averaging RBE3 or FlexibleIE cut,
```python
fem.ComputeHurtyCraigBamptonModes([dict(fem.GetInterface(flange), type='RBE2'),
                                   dict(fem.GetInterface(cut, fields=2), type='FlexibleIE')], nEigenModes=8)
```
The nodes of the RBE2 and PolynomialIE interfaces are prescribed - by their rigid motion and fields in their own static
modes, fixed in all others - and the RBE3 and FlexibleIE interfaces are constraints on the other coordinates; one sparse
saddle-point solve gives all static modes and the eigenmodes. A node of a rigid interface may not be in another
interface. `FEMmodel.interfaces` then holds all interfaces, each with its `'type'`.

(sec-theory-cms-interfacetie)=
### Joining reduced bodies at an interface

Two `ObjectFFRFreducedOrder` of the parts of a body, each with the modes of FlexibleIE and the same fields at the cut,
are joined by `ObjectConnectorInterfaceSpringDamper` on a `MarkerSuperElementInterface` at the cut of each: the marker gives the
pose of a `MarkerSuperElementRigid` on the interface nodes plus the field amplitudes $\av = \Am \qv_m$, linear in the
modal coordinates. The spring-damper is a layer over the interface: at its nodes, or at points given, the relative
displacement of the two sides - each point moved by the pose and by the fields, which the marker evaluates anywhere
through their coefficients - gives a traction by a normal and a tangential stiffness, or by a user function per point
(nonlinear laws, a gap that opens), and the forces follow from its integral; a stiff layer is a penalty joint.
`InterfaceQuadrature(sectionGeometry, interface)` gives the points and weights of a simplified section - a rectangle,
a polygon, a circle or a tube - in the coordinates of the interface, whose moments are those of the area, while the
weights of the nodes follow the mesh (`TestModels/ffrf/interfaceLayerTest.py`). Built from the same nodes, `GetInterface` gives the two sides the same frame and fields:

```python
interfaceA = femA.GetInterface(cutA, femA.GetNodeWeightsFromSurfaceAreas(cutA), 3)
mA = mbs.AddMarker(MarkerSuperElementInterface(bodyNumber=oA, meshNodeNumbers=interfaceA['nodes'],
                   weightingFactors=interfaceA['weights'], interfaceFields=interfaceA['fields'],
                   interfaceFieldCoefficients=interfaceA['coefficients'], interfaceAxes=interfaceA['axes'],
                   interfaceLength=interfaceA['length']))
#mB in the same way on the other body
mbs.AddObject(ObjectConnectorInterfaceSpringDamper(markerNumbers=[mA, mB], normalStiffness=k, tangentialStiffness=k))
```

With FlexibleIE of degree 3, the joined C profile twists as the one reduced body to 0.5 percent, statically in the linear
range and at a twist of 0.3 rad against the geometrically nonlinear tetrahedra (`ObjectSolidFEM`), and its twist after
a moment step follows the one body to 7 percent of the largest twist, against 36 percent with RBE3 and no fields
(`TestModels/ffrf/interfaceSpringDamperFFRFTest.py`).

`ObjectJointInterface` joins the same markers by Lagrange multipliers instead of a penalty: equal positions, the
skew-symmetric part of the relative rotation zero and equal amplitudes, $6 + k$ equations for $k$ fields. Equal
amplitudes make the displacements of the two interfaces equal in the space of the fields, weakly as a mortar method
does, not node by node, which would over-constrain the reduced bodies. The joined C profile twists as with the stiff
spring-damper to 1e-4, its joint carries the end moment in its multipliers, and a rigid body joined to a reduced end
holds the fields of the interface at zero (`TestModels/ffrf/interfaceJointFFRFTest.py`):

```python
mbs.AddObject(ObjectJointInterface(markerNumbers=[mA, mB]))
```

On `ObjectSolidFEM`, which has no frame, `MarkerSuperElementInterface` with `rotationMode` BestFit gives the amplitudes
of the displacements relative to the best-fit rigid motion of the interface, so that the spring-damper or the joint joins a reduced body to the
geometrically nonlinear part of a body: the C profile with its clamped half reduced and its loaded half as
`ObjectSolidFEM` twists as the solid of one piece to 0.5 percent, in the linear range and at 0.3 rad. The same holds
for `ObjectGenericODE2`, e.g. a linear FE body of `FEMmodel.CreateLinearFEMObjectGenericODE2`, whose mesh nodes are
its nodes: two blocks joined at a cut bend and stretch as one block to 0.4 percent
([interfaceGenericODE2Test.py](../../python/TestModels/ffrf/interfaceGenericODE2Test.py)). `ObjectFFRF` is not supported, as
its mesh nodes move with its frame.

(sec-theory-cms-referenceconditions)=
## Reference conditions

The modes of an `ObjectFFRFreducedOrder` must not contain a rigid body motion, otherwise its mass matrix is singular.
Which deformations the modes leave out defines the reference frame of the body, its reference conditions. In the
`ObjectFFRF`, an `ObjectConnectorCoordinateVector` constrains the coordinates of the mesh to a Tisserand frame.

- **The frame attached to an interface**: `frame=HCBframe.firstInterface` of `ComputeHurtyCraigBamptonModes`, the
  default, leaves out the rigid motion of the first interface, which then moves with the frame. `frame=HCBframe.none`
  keeps it, with the rigid body motion in the modes.
- **The mean-axis frame**: modes $\tPsi$ that are mass-orthogonal to the six rigid body motions $\boldsymbol{\Phi}_r$,
  the linearized Tisserand (Buckens) conditions

  $$
    \boldsymbol{\Phi}_r^T \Mm \tPsi = \Null \, .
  $$

  The conditions are linear in the modal coordinates, so the frame keeps them in every deformation, and they do not
  depend on the point about which the rotations are taken. The free-free eigenmodes without the rigid ones
  (`ComputeEigenmodes` with `excludeRigidBodyModes=6`), the modes of `ComputeInertiaReliefModes` and of
  `ComputeFreeInterfaceModes` fulfill them, and the Hurty-Craig-Bampton modes with `frame=HCBframe.meanAxis`: the
  modes of the frame at the first interface without their rigid body part. The reduced body with them moves in the
  same space as with the frame at the first interface, so its linear results are the same, e.g. its eigenfrequencies,
  free and in joints, and the eigenmodes of its reduced matrices alone are the free-free modes.
  `CheckMeanAxisConditions` gives the largest cosine, in the inner product
  of $\Mm$, between a mode and the rigid body motions: of round-off size in the mean-axis frame, almost 1 for the
  Hurty-Craig-Bampton modes with the frame at an interface, whose static modes move against the frame.
- **Modes with rigid body motions**, kept or imported from elsewhere, need constraints of the frame, e.g., an
  `ObjectConnectorCoordinateVector` on the `NodeGenericODE2` of the `ObjectFFRFreducedOrder`, which are left to the user.

**Inertia relief.** A load $\fv$ on a free body accelerates it as a rigid body; the inertia of this motion balances
the part $\Mm \boldsymbol{\Phi}_r (\boldsymbol{\Phi}_r^T \Mm \boldsymbol{\Phi}_r)^{-1} \boldsymbol{\Phi}_r^T \fv$ of
the load, and the rest deforms the body:

$$
  \Km \xv = \Pm \fv, \quad \Pm = \Im - \Mm \boldsymbol{\Phi}_r (\boldsymbol{\Phi}_r^T \Mm \boldsymbol{\Phi}_r)^{-1} \boldsymbol{\Phi}_r^T, \quad \boldsymbol{\Phi}_r^T \Mm \xv = \Null \, .
$$

`ComputeInertiaReliefModes` solves this with the six rows $\boldsymbol{\Phi}_r^T \Mm$ as constraints in one sparse
saddle-point system, so the result does not depend on a support of the body; with any statically determinate
support and the rigid part removed afterwards it is the same. A uniform acceleration such as gravity is balanced
completely and does not deform the free body. Typical loads are a centrifugal field, loads at interfaces or at single
nodes.

**Free-interface modes.** `ComputeFreeInterfaceModes` gives the bases of Herting and Rubin: the free-free eigenmodes
$\boldsymbol{\Phi}_n$ without the rigid ones, and the residual modes of the interfaces - the inertia-relief modes of
the unit forces and moments of each interface, distributed to its nodes by the weights as the loads of a
`MarkerSuperElementRigid` (RBE3), and of the fields of a FlexibleIE interface, without their part in
$\boldsymbol{\Phi}_n$. The residual attachment modes of Rubin differ from the inertia-relief modes of Herting only by
a part in the span of $\boldsymbol{\Phi}_n$, so both give the same basis. All modes are mass-orthonormal and
stiffness-orthogonal, so the reduced body has the free-free eigenfrequencies of $\boldsymbol{\Phi}_n$ exactly, and they
fulfill the mean-axis conditions.

**Which basis.** The fixed-interface modes of Hurty-Craig-Bampton contain the deformation of the body held at its
interfaces, the free-interface modes that of the free body and, by the residual modes, the static response to the
loads of its interfaces. In [freeInterfaceModesTest.py](../../python/TestModels/ffrf/freeInterfaceModesTest.py), a block of
$0.06 \times 0.1 \times 1$ with RBE3 interfaces at both ends, 4 eigenmodes and 12 residual modes give the first 4
free-free frequencies of the mesh exactly and the 5th 9 percent too high, and, with one interface clamped by a joint,
the first 4 frequencies to $2 \cdot 10^{-6}$; Hurty-Craig-Bampton modes with 4 eigenmodes and the frame at the first
interface give 0.9 to 2.5 percent free and up to 1.5 percent clamped. The free-interface modes need no reference
interface, e.g., for a free rotor disk; the Hurty-Craig-Bampton modes need no free-free eigenmodes, whose computation
needs more time for a large mesh.

(sec-theory-cms-reducedbody)=
## The reduced body

`mbs.CreateFFRFReducedOrderObject(name, fem, ...)` ([](#sec-mainsystemextensions-createffrfreducedorderobject)) adds
the reduced body of the `modeBasis` of a `FEMmodel` to a system: the rigid body node of the floating frame, a
`NodeGenericODE2` of the modal coordinates, the object [](#sec-item-objectffrfreducedorder), whose mass matrix and
quadratic velocity vector of the FFRF are computed in C++, and a `MarkerSuperElementRigid` on each boundary node set
of the modes, named `name:boundaryName`, for the joints. Its arguments are the reference position, rotation and
velocities of the frame, gravity and the damping, section {ref}`sec-theory-cms-modaltools`.
`ObjectFFRFreducedOrderInterface` of `exudyn.FEM.CMS` builds the same body in steps, also with Python user functions.

The markers of the superelements act on the mesh nodes of the body: `MarkerSuperElementPosition` on a node or on a
point inside the mesh (`GetEmbeddedPoint`), `MarkerSuperElementRigid` on a node set (section
{ref}`sec-theory-cms-interfacerotation`), `MarkerSuperElementInterface` on an interface with fields (section
{ref}`sec-theory-cms-interfacetie`) and `MarkerSuperElementSurface` on faces, e.g. for a surface pressure.
`SensorSuperElement` gives the displacements, velocities and, with the stress modes of section
{ref}`sec-theory-cms-stresses`, the stresses and strains at the mesh nodes.

The reduced body is linear in its deformation relative to the frame. The stiffening of a rotating body by its
centrifugal prestress is added by the matrices of section {ref}`sec-theory-cms-stiffening`; other prestresses and
large deformations are not in it. For these, the mesh or a part of it is modelled by the nonlinear solid elements of
{ref}`sec-theory-solids`; a reduced body is joined to such a part at an interface, section
{ref}`sec-theory-cms-interfacetie`.

(sec-theory-cms-interfaces)=
## Interfaces and boundaries

An important part of component mode synthesis is the definition of the boundaries or interfaces of a body: surface
areas by which it is fixed to the ground or connected to other bodies by joints. Boundary and interface are used
synonymously here; they separate the boundary (b) from the internal (i) nodes of the modes.

An interface is a node set, with weights for the averaging and for the distribution of forces, section
{ref}`sec-theory-cms-nodeweighting`. The node sets come from the imports and the generators, or from the geometric
queries and the surface patches of the `FEMmodel` ({ref}`sec-fem-femmodel`); `GetInterface(nodes, weights, fields)`
gives the dict of an interface for `ComputeHurtyCraigBamptonModes`. The weights by the surface areas need the surface
of the mesh, `VolumeToSurfaceElements`.

(sec-theory-cms-nodeweighting)=
## Node weighting

As mentioned in the literature [HeirmanDesmet2010], there are certain advantages to use regular meshes on boundaries/interfaces.
However, industrial relevant geometries often cannot be meshed by regular hexahedral meshes which leads to unstructured tetrahedral elements with (nearly) arbitrary triangular surfaces.
While being a more general approach, an according nodal weighting is inevitable for unstructured surface meshes.
As a drawback, accurate nodal weighting for application of forces or for computation of average displacements or rotations requires the information of underlying finite element interpolation functions, which are avoided in the present approach.
A simplified, first order accurate functionality is provided by `GetNodeWeightsFromSurfaceAreas`, which reconstructs nodal weights for a set of node numbers from a given triangulated surface in `FEMmodel`.
After identification of surface triangles and computation of according triangle areas, the weight $w_i$ of every node $i$ is built upon the according area of all connected triangles $j$,

$$
  w_i = \frac{1}{3 A_B} \sum_{j} A_j  \, , \quad \mathrm{and} \quad \sum_i w_i = 1
$$
using the total area $A_B$ of the boundary.
This weighting leads to nearly constant strain distribution along the cross section of a fixed bar with equally distributed axial forces.
On a quadratic (Tet10) mesh, the faces are 6-node triangles, for every source of the mesh. The consistent integral of
their shape functions vanishes at the corners and cannot be used for averaging; instead, each triangle $j$ gives its
lumped (HRZ) mass scaled to its area,

$$
  \frac{A_j}{19} \quad \mathrm{to\ each\ corner}, \qquad \frac{16 A_j}{57} \quad \mathrm{to\ each\ mid\ node} ,
$$
so that every node of the interface carries weight; the sum of each triangle is $A_j$ and its weighted centroid is the
centroid of the triangle.

(sec-theory-cms-interfacerotation)=
## The rotation of an interface in joints

A joint or a torque acts on an interface through a `MarkerSuperElementRigid`, whose `rotationMode` decides how the
rotation of the interface follows from the displacements of its nodes:

- `Alternative` (the default): the rotation vector $\ttheta = \Wm^{-1} \sum_i w_i \tilde \pv_i \uv_i$ of the node
  displacements, weighted by the inertia $\Wm = -\sum_i w_i \tilde \pv_i \tilde \pv_i$ of the node set, and the rotation
  $\exp(\ttheta)$ relative to the frame of the body, with its exact rate as angular velocity. A linear modal body bends
  a face by linear displacements; the alternative approach reads them as the rotation the reduced body was built for.
- `BestFit`: the rotation $\Rm$ of the polar decomposition $\Hm = \Rm \Sm$ of
  $\Hm = \sum_i w_i (\xv_i - \bar \xv) \pv_i\tp$, the rotation that fits the weighted nodes best, for rotations of any
  size; its angular velocity is the exact rate of $\Rm$. With `precomputeMarkerModes` it is computed from $3 \times 3$
  matrices of the modes, at about the cost of the alternative approach.
- `Standard` (deprecated): weights the displacements by the squared distances of the nodes, which gives half the
  bending rotation of a flat face.

In short: **`Alternative` for bodies with a reference frame** (`ObjectFFRFreducedOrder`), where an
interface turns little relative to the frame of its body, and **`BestFit` for superelements without a reference frame**
(`ObjectSolidFEM`, `ObjectGenericODE2`), where the marker carries the whole rotation of the interface. The two
comparisons below show why, and how large deformations change the results of RBE2 and RBE3 interfaces.

### Interfaces without a reference frame: a cantilever with an end moment

The test model `markerSuperElementRigidSolidTest.py`: a cantilever of `ObjectSolidFEM` (TET10, length 1, square
$0.05 \times 0.05$, $E = 10^7$, $\nu = 0$), clamped at one end; a `LoadTorqueVector` $M = \varphi E I / L$ on a
`MarkerSuperElementRigid` of the nodes of the other end face (weights by area) bends it into a circular arc with the end
rotation $\varphi$ (the elastica); static solution in 20 load steps. The rotation of the end face, measured by a second,
unloaded `BestFit` marker on the same nodes, as a fraction of $\varphi$:

| $\varphi$ (rad) | 0.1 | 0.5 | 1.0 | $\pi/2$ | 2.5 |
|---|---|---|---|---|---|
| `BestFit` | - | 1.020 | 1.021 | 1.023 | 1.028 |
| `Alternative` | 1.015 | 0.92 | 0.76 | 0.61 | 0.46 |
| `Standard` | 0.51 | 0.50 | 0.46 | 0.41 | 0.34 |

The 2-3 percent of `BestFit` are the discretization of the mesh. The alternative approach is right for small rotations;
beyond, the moment loses its effect - roughly it is scaled by $\cos\varphi$ -, since the rotation vector and its
Jacobian are those of the reference geometry. The standard approach weights by the polar moment of the node set, which
is twice the moment of inertia of a flat face about its bending axis.

### Interfaces of reduced bodies: two parts in joints, against tetrahedra

The study `tools/benchmarks/markerSuperElementRigidInterfaceStudy.py` (the test model
`markerSuperElementRigidBeamTest.py` runs three of its setups, short and coarse in the test suite, in full when run
directly) builds structures of two parts, each an `ObjectFFRFreducedOrder` with Hurty-Craig-Bampton modes - the static
modes of its interfaces with RBE3 or RBE2 conditions, and 8 eigen modes. The first part is clamped at one interface, the
parts are connected by an `ObjectJointGeneric` between `MarkerSuperElementRigid` markers of their interfaces, and the load acts
on the free end of the second part.

| setup | parts | interfaces; joint | reference nodes |
|---|---|---|---|
| beam | 2 boxes $1 \times 0.2 \times 0.2$ | flat, square, 25 nodes; rigid | 525 + 525 |
| tube | 2 tubes, length 1, radii 0.1 and 0.06 | flat, annular, 87 nodes; rigid | 5612 + 5612 |
| Lshape | 2 legs of 1.2, square 0.2 | flat, 25 nodes; rigid | 625 + 625 |
| hinge | 2 lapped plates $1 \times 0.2 \times 0.1$ | the eye bores, about 300 nodes; revolute | 1855 + 2001 |

The interfaces have RBE3 modes; beamRBE2 and hingeRBE2 are the beam and the hinge with RBE2 modes. All parts have $E = 10^7$, $\nu = 0.3$, $\rho = 1000$; the boxes are meshed by blocks of cells 0.1, the tubes and the
plates by NGsolve. The second leg of the L shape runs along $y$, with the joint on the side face of the first leg. The
plates of the hinges are lapped and have an eye each; their revolute joint is an `ObjectJointGeneric` with the rotation about
the axis of the eyes free, and a torsional spring.

- **The reference** is the same two parts as meshes of nonlinear tetrahedra (`ObjectSolidFEM`, TET10) with the same
  joints. An RBE3 interface of the reference is a `BestFit` marker on the nodes of the interface. An RBE2 interface is a
  light rigid body (a cube of 0.05) that holds every node of the interface by a spherical joint; the joints, the clamp,
  the load and the sensor act on that body.
- **The load** rises within a tenth of the first period and then stays: a force at the tip (bending) and a couple
  (twist, 0.375 of the bending rotation; not in the L shape, whose force twists the first leg). The couple is two forces
  of constant direction, 0.1 apart, at the translations of `localHT` of two markers on the tip interface, which turn
  with the interface; so the load is conservative.
- **The level** is the linear static tip rotation of the load: 0.01, 0.03, 0.1, 0.2, 0.3, 0.5, 0.7 and 1 rad (the
  hinges 0.01, 0.1, 0.3, 1).
- **Time integration**: generalized-$\alpha$ with $\rho_\infty = 0.8$, 100 steps per period of the first eigenmode;
  2 periods compared with the reference, 100 periods for the stability of the reduced models.

{numref}`tab-interface-errors` compares the three modes of `MarkerSuperElementRigid` in the reduced models with the
reference. Its last three columns are **errors, not results**: the largest distance between the tip of the reduced
model and the tip of the reference over 2 periods, divided by the largest tip displacement of the reference - 0.002 is
0.2 percent of the amplitude, 0.93 is 93 percent. The column *rotation* is a result of the reference, its largest tip
rotation, and shows how large the deformation at that level is.

```{table} The relative tip errors of the reduced models against the tetrahedral reference, per setup, level and mode of the interface markers
:name: tab-interface-errors

| setup | level | rotation of the reference (rad) | error `Standard` | error `Alternative` | error `BestFit` |
|---|---|---|---|---|---|
| beam | 0.01 | 0.023 | 0.93 | 0.002 | 0.002 |
| | 0.1 | 0.23 | 0.93 | 0.023 | 0.060 |
| | 0.3 | 0.65 | 0.90 | 0.076 | 0.35 |
| | 1 | 1.52 | 0.54 | 0.26 | 0.60 |
| beamRBE2 | 0.01 | 0.019 | 0.92 | 0.024 | 0.024 |
| | 0.3 | 0.55 | 0.90 | 0.058 | 0.28 |
| | 1 | 1.39 | 0.66 | 0.24 | 0.63 |
| tube | 0.01 | 0.020 | 0.95 | 0.002 | 0.002 |
| | 0.3 | 0.56 | 0.94 | 0.063 | 0.30 |
| | 0.7 | 1.13 | 0.81 | 0.24 | 0.64 |
| Lshape | 0.01 | 0.017 | 0.87 | 0.003 | 0.003 |
| | 0.3 | 0.48 | 0.82 | 0.10 | 0.22 |
| | 1 | 1.21 | 0.56 | 0.28 | 0.48 |
| hinge | 0.01 | 0.025 | 0.75 | 0.002 | 0.003 |
| | 0.3 | 0.70 | 0.66 | 0.091 | 0.36 |
| | 1 | 1.59 | 0.40 | 0.36 | 0.59 |
| hingeRBE2 | 0.01 | 0.023 | 0.80 | 0.050 | 0.051 |
| | 0.3 | 0.65 | 0.70 | 0.13 | 0.40 |
| | 1 | 1.52 | 0.42 | 0.41 | 0.64 |
```

- **Small deformation** (up to about 0.03 rad): `Alternative` and `BestFit` agree, within 0.2 to 0.3 percent of the
  amplitude with RBE3 interfaces and 2.4 to 5 percent with RBE2 interfaces - the difference between the RBE2 modes of the reduced
  body and the nodes held by spherical joints in the reference. `Standard` is 75 to 95 percent off: the parts are too
  stiff, as each interface transmits half its bending rotation.
- **Large deformation**: from about 0.1 rad on, `Alternative` is the closest to the reference in every setup; `BestFit`
  has 2 to 4 times its error. A linear modal body bends a face by linear displacements, which the alternative approach
  reads as the rotation $\exp(\ttheta)$, as the reduced body was built; the best fit reads them as the rotation of a
  stretched node set. At 1 rad all reduced models are 25 to 40 percent off: there each part bends by about half the tip
  rotation relative to its floating frame, beyond what its linear modes represent.
- **Stability**: all three modes run 100 periods in all 40 cases with 4 to 10 Newton iterations per step; the amplitude
  after 100 periods stays within 0.83 to 1.04 of the first period with `Alternative` and `BestFit` (below 1 also by the
  beat of bending and twist).
- **Cost**: the reduced models take 2 to 16 s for 100 periods; `BestFit` with `precomputeMarkerModes` costs 0 to 60
  percent more than `Alternative`, the best fit from the mesh nodes (`precomputeMarkerModes = False`) 8 times more for
  interfaces of 25 nodes, 25 times for 87 and 60 times for 300. The references take 4 to 950 s for 2 periods, the hinge
  with RBE3 160 to 6500 s - its joint couples two interfaces of about 300 nodes.

### What does not work, and what to watch for

- **An angular velocity that is not the rate of the rotation.** If the angular velocity and the rotation Jacobian of a
  marker are not the exact rate of its rotation - for $\exp(\ttheta)$ the tangent operator must be the transposed one in
  the frame of the body -, the reaction moment of a joint does work on the marker. With such an operator the amplitude
  of the beam at level 0.3 grows from 0.89 m to 1.73 m in 70 periods and Newton fails; 13 of the 40 cases failed. All
  modes of `MarkerSuperElementRigid` use the exact rate.
- **A reference of one continuous mesh.** A reduced model of two parts with rigidly joined RBE3 interfaces differs from
  one uncut mesh by about 13 percent of the amplitude even for small deformation, since the two RBE3 faces of the cut let
  the section warp, which the continuous mesh does not; against a reference cut in the same way the difference is 0.3
  percent. A reference for the coupling of interfaces must be cut like the reduced model.
- **A `LoadTorqueVector` of constant direction** does work on a body that turns about two axes: the amplitude of the
  tube at level 0.1 grows by a factor 1.3 (`Standard`), 1.4 (`Alternative`) and 2.8 (`BestFit`) in 100 periods. A
  couple of two forces of constant direction is conservative; its points are given by the translations of `localHT` of
  the markers, which turn with the interface. With points that did not turn with the elastic rotation of the interface,
  the hinge at level 0.01 differed by 2.9 percent instead of 0.2 percent - reference and reduced model got different
  loads.
- **The material of the reference.** `MaterialSolidBasic` (Saint Venant-Kirchhoff) loses stability in compression below
  a principal stretch of $1/\sqrt{3}$: the reference of the beam fails at levels 0.7 and 1 after 0.6 and 0.4 periods, at
  the corner of the free face of the clamp. `MaterialSolidNeoHooke` with the same $E$ and $\nu$ agrees with it for small
  strains (static tip rotations within 0.6 percent up to level 1) and runs these cases; the tube at level 1 fails also
  with Neo-Hooke after 0.83 periods, as its thin wall buckles, so it compares up to that time.
- **The cost of many interface nodes** on `ObjectSolidFEM`: a joint on a `MarkerSuperElementRigid` is differentiated
  over the coordinates of the interface nodes, about 1.3 s per Jacobian for 300 nodes, and grows with their number. On
  `ObjectFFRFreducedOrder` with `precomputeMarkerModes` the cost does not depend on the number of nodes.

(sec-theory-cms-modaltools)=
## Checking modes and modal damping

The modes of `modeBasis` are checked against the mass and stiffness matrices of the mesh with the methods of the
`FEMmodel`, which call the functions of `exudyn.analysis.modal` on them:

- `ComputeModalMasses(directions=None)`: participation factors and effective masses
  $m_{\mathrm{eff},ik} = (\boldsymbol{\phi}_i^T \Mm \rv_k)^2 / (\boldsymbol{\phi}_i^T \Mm \boldsymbol{\phi}_i)$ for the unit motions $\rv_k$, by
  default the rigid-body directions of `GetRigidBodyDirections()` (translations along $x$, $y$, $z$ and small
  rotations about the center of mass). The cumulative `'effectiveMassRatios'` show how much of the mass the modes of
  a clamped body move, e.g. above 0.9 in each excited direction for a base excitation.
- `CheckMassOrthogonality(tolerance)`: eigenmodes are mass orthogonal; Hurty-Craig-Bampton modes are not, as their
  static modes couple with the eigenmodes.
- `ComputeMAC(modes)`: the modal assurance criterion, weighted with $\Mm$, of `modeBasis` against other modes of the
  mesh, e.g. of another solver or setting.
- `CheckStaticResponse(forces, fixedNodes)`: the static displacements under nodal forces with the fixed nodes held,
  by the full stiffness matrix and in the span of the modes; `'relativeError'` tells whether the basis represents
  this load case - loads on an interface are represented by its static modes, a load elsewhere needs the static
  response as a mode of its own.

The reduced body is damped by the Rayleigh damping $\alpha \Mm_{\mathrm{r}} + \beta \Km_{\mathrm{r}}$
(`massProportionalDamping` and `stiffnessProportionalDamping` of `AddObjectFFRFreducedOrder` and
`mbs.CreateFFRFReducedOrderObject`), which damps every mode with the ratio
$\zeta_{\mathrm{R},i} = \alpha/(2\omega_i) + \beta\omega_i/2$, and `dampingRatios` with `dampingModes='reduced'` correct it in the eigenmodes
$\boldsymbol{\phi}_i$ with $\omega_i$ of the reduced matrices $\Mm_{\mathrm{r}}$, $\Km_{\mathrm{r}}$:

$$
  \Dm_{\mathrm{r}} = \alpha \Mm_{\mathrm{r}} + \beta \Km_{\mathrm{r}} + \Mm_{\mathrm{r}} \left(\sum_i \frac{2 (\zeta_i - \zeta_{\mathrm{R},i}) \omega_i}{\mu_i} \boldsymbol{\phi}_i \boldsymbol{\phi}_i^T \right) \Mm_{\mathrm{r}}, \quad \mu_i = \boldsymbol{\phi}_i^T \Mm_{\mathrm{r}} \boldsymbol{\phi}_i
$$

gives each eigenmode its damping ratio $\zeta_i$ exactly, one value for all or one per mode; a mode with `None` in the
list, and a mode of zero frequency, keeps the Rayleigh damping
([modalDampingTest.py](../../python/TestModels/ffrf/modalDampingTest.py)); `exudyn.analysis.ComputeModalDampingMatrix`
computes this matrix for any mass and stiffness matrices. For Hurty-Craig-Bampton modes with the frame at the first
interface (`HCBframe.firstInterface`) these are the eigenmodes of the body held there, into which the static modes are
mixed; in the mean-axis frame they are the free-free modes
([femModalToolsTest.py](../../python/TestModels/fem/femModalToolsTest.py)).

Damping ratios are usually measured on the free body, hung on soft strings, and its modes are not the eigenmodes of
the reduced matrices. The free-free modes $\bar{\boldsymbol{\phi}}_i$ of the reduced body are the flexible eigenmodes
of its six rigid-body motions $\mathbf{R}$ (`GetRigidBodyDirections`), which the floating frame represents, together
with the modes $\boldsymbol{\Psi}$ of the basis, which have no rigid-body motion:

$$
  \bar{\Mm} = \left[\begin{array}{cc} \mathbf{R}^T \Mm \mathbf{R} & \mathbf{R}^T \Mm \boldsymbol{\Psi} \\ \boldsymbol{\Psi}^T \Mm \mathbf{R} & \Mm_{\mathrm{r}} \end{array}\right], \quad
  \bar{\Km} = \left[\begin{array}{cc} \mathbf{0} & \mathbf{0} \\ \mathbf{0} & \Km_{\mathrm{r}} \end{array}\right]
$$

Its six rigid-body modes have no modal part. With `dampingModes='freeFree'`, the default of `AddObjectFFRFreducedOrder`
and `mbs.CreateFFRFReducedOrderObject`, `dampingRatios` are those of the free-free modes, in the order of their
frequencies, and the damping matrix of the modal coordinates is

$$
  \Dm_{\mathrm{r}} = \sum_i \frac{2 \zeta_i \omega_i}{\mu_i} \mathbf{b}_i \mathbf{b}_i^T, \quad \mathbf{b}_i \text{ the modal part of } \bar{\Mm} \bar{\boldsymbol{\phi}}_i, \quad \mu_i = \bar{\boldsymbol{\phi}}_i^T \bar{\Mm} \bar{\boldsymbol{\phi}}_i
$$

which gives every free-free mode its ratio and keeps the modes uncoupled; a mode with `None` gets the Rayleigh ratio
$\zeta_{\mathrm{R},i}$, and the rigid-body motion is not damped. For a basis of free-free eigenmodes both kinds of
modes are the same. `fem.ComputeFreeFreeDampingRatios(measuredFrequenciesHz, measuredDampingRatios)` pairs the
measured modes with the free-free modes of `modeBasis` by the frequency or, with mode shapes measured at some nodes
(`measuredNodes`, `measuredModes`), by the MAC (`exudyn.analysis.PairModes`), so that the measured modes may come in
any order. It returns the `dampingRatios`, `None` for the modes without a measured one, and the table of the computed
against the measured frequencies with their deviations and MAC values:

```python
fem.ComputeHurtyCraigBamptonModes(interfaces, nEigenModes=12, computationMode=HCBstaticModeSelection.RBE3)
damping = fem.ComputeFreeFreeDampingRatios(measuredHz, measuredZeta, verbose=True) #prints the table
mbs.CreateFFRFReducedOrderObject('body', fem, dampingRatios=damping['dampingRatios'], dampingModes='freeFree',
                                 stiffnessProportionalDamping=beta) #Rayleigh for the modes not measured
```

The free-free modes of Hurty-Craig-Bampton modes are accurate up to about the highest eigenfrequency of the
fixed-interface modes kept, `'accurateFrequencyHz'`; a paired measured mode above it gives a warning, and more
eigenmodes extend the range. A basis of static modes only has no such frequency: the range is estimated from the
residual of each free-free mode $\mathbf{x}_j$ with $\omega_j$ in the full matrices, in the energy norm,

$$
  r_j^2 = \frac{\mathbf{f}_j^T (\Km + \sigma \Mm)^{-1} \mathbf{f}_j}{\mathbf{x}_j^T \Km \mathbf{x}_j}, \quad \mathbf{f}_j = \Km \mathbf{x}_j - \omega_j^2 \Mm \mathbf{x}_j
$$

with $\sigma$ the square of the lowest $\omega_j$ (and the ties of `TieSurfaces` as constraints); the error of an
approximate mode lies mostly in the higher modes, so $r_j^2/2$ estimates the relative error of its frequency, and
the range ends at the last of the lowest modes estimated within `accuracyTolerance`, by default 5 percent, about the
uncertainty of measured damping ratios. The residuals of all free-free modes are returned as `'residuals'`. Rigid RBE2 interfaces stiffen the free-free modes of a coarse mesh in addition, some
percent in the higher modes of the test ([freeFreeDampingTest.py](../../python/TestModels/ffrf/freeFreeDampingTest.py)).
The same ratios on the eigenmodes of the reduced matrices, those of the body held at its first interface, give the
free body of the test up to almost four times the measured damping ratios.

`ComputeCampbellDiagram` of the `FEMmodel` gives the eigenfrequencies of the free mesh over the speed about a global
axis, one per pair of eigenvalues $\pm \mathrm{i}\omega$, without the zero ones of rigid body motions, sorted at
each speed or with `trackModes=True` following the modes. It solves the equations of the frame turning with the mesh
below, without bearings ($\Km_b = \mathbf{0}$); by default it maps each mode to the fixed frame by its
circumferential harmonic (`GetCircumferentialHarmonics`), which needs a mesh of revolution about the axis, and with
`useCorotationalFrame=True` it gives the frequencies of the turning frame, for any mesh, where the free translations
normal to the axis turn at the speed. The tilts of a free mesh normal to the axis come out at low frequencies that grow
with the speed, as the linear kinematics lack the centrifugal moment on a tilted section (below). It calls `exudyn.analysis.ComputeCampbellDiagramFromMatrices`, which also gives the whirl directions, damping
ratios and the MAC of the tracking. Campbell diagrams of rotors modelled in a `MainSystem` are computed by
`exudyn.analysis.ComputeCampbellDiagram`; a spinning reduced body is linearized about its steady motion, deformed by
its centrifugal loads, with `steadyMotion=True` (`exudyn.analysis.ComputeSteadyMotion`,
[flexibleRotorSteadyMotionTest.py](../../python/TestModels/analysis/flexibleRotorSteadyMotionTest.py)); the stiffening
of the prestress of the deformed body is in the reduced body only with the matrices of the next section.

(sec-theory-cms-stiffening)=
### The stiffening of rotating bodies

A body spinning with $\Omega$ is loaded by its centrifugal forces, and their prestress changes its stiffness. Three
effects act on the modes of the body:
- **Spin softening and the gyroscopic coupling** come from the kinetic energy of the turning frame and are always in
  the reduced body: the centrifugal force grows with the displacement normal to the axis, which lowers the
  stiffness by $\Omega^2\Mm_\perp$, and the Coriolis forces couple the modes and split the whirl of a rotor into a
  forward and a backward branch. Alone, the spin softening lets a blade spun beyond its first in-plane bending
  frequency become unstable (Kane, Ryan, Banerjee 1987).
- **Stress stiffening** is the stiffness $\Km_G(\boldsymbol{\sigma}_0)$ of the tension of the centrifugal
  prestress, which comes from the strain energy at second order and is not in the linear reduced body: a blade
  stiffens in bending as $\omega^2 = \omega_0^2 + S\,\Omega^2$ with the Southwell coefficient $S$, more than the
  spin softening takes away; the umbrella mode of a disk rises with the speed; and the hoop and radial stresses of a
  tilted disk give the centrifugal moment on the tilted section that the linear kinematics lack, which raises the
  conical whirl of a rotor with a disk towards that of a beam with rigid sections.
- **A large prestress** (a soft or thin blade or disk, strains of percents) makes the stiffening nonlinear in
  $\Omega^2$: the tangent grows faster, the mode shapes change with the speed, and the static stretch of the body is no
  longer proportional to $\Omega^2$.

The reduced body takes the stress stiffening in one of two forms, both computed by the `FEMmodel` for the mode basis
and passed to [](#sec-item-objectffrfreducedorder) by `mbs.CreateFFRFReducedOrderObject`
([](#sec-mainsystemextensions-createffrfreducedorderobject)):

| | geometric stiffening | parametric stiffening |
|---|---|---|
| computed by | `FEMmodel.ComputeGeometricStiffeningMatrices` | `FEMmodel.ComputeParametricStiffeningMatrices` |
| stored in | `fem.geometricStiffening` | `fem.parametricStiffening` |
| the body | `CreateFFRFReducedOrderObject(..., geometricStiffening=True)` | `CreateFFRFReducedOrderObject(..., parametricStiffening=True)` |
| object parameters | `geometricStiffnessMatrices` | `parametricStiffnessMatrices`, `parametricStiffnessOffsets`, `parametricStiffnessReferenceSpeed`, `parametricStiffnessAxis` |
| Campbell diagram | `ComputeCampbellDiagram(reduced=True, geometricStiffening=True)` | `ComputeCampbellDiagram(reduced=True, parametricStiffening=True)` |
| stiffness | $\bar{\Km} + \sum_k p_k\bar{\Km}_k$, $p_k$ the six products $\omega_i\omega_j$ | $\bar{\Km}_0 + \sum_k p^k\bar{\Km}_k$, $p = (\omega_\mathrm{a}/\Omega_\mathrm{ref})^2$ |
| speed | the angular velocity of the frame about all axes | the spin $\omega_\mathrm{a}$ about one body axis |
| static state | the linear stretch of the static shape in the basis | the nonlinear stretch of the mesh, by the static offsets $\fv_k$ |
| for | a small prestress: the derivative of the stiffness at zero prestress, linear in $\Omega^2$; a body turning about several axes | a large prestress, fitted over the speed; a rotor or blade spinning about its axis, tilting slowly |

Both contain the stiffening of the spin about the axis and are not used together. Neither contains the prestress of
the angular and translational accelerations of the frame, nor the stiffening of other loads. The matrices belong to
the basis they are computed for, and a new basis clears them: a body with all its data computed in its own basis does
not depend on the signs of its modes - in
[ffrfParametricStiffeningRotorTest.py](../../python/TestModels/ffrf/ffrfParametricStiffeningRotorTest.py) a rotor
with three modes flipped moves the same to 1e-13 -, while stiffening matrices of another basis, even of a second
eigensolution of the same mesh, whose modes may differ in sign or, for a repeated eigenvalue, in their orientation,
change its motion by percents.

**Geometric stiffening.** The linear reduced body has the spin softening and the gyroscopic terms of a spinning
frame, but not the stiffness of the centrifugal prestress. `GetInertiaLoadVectors` gives the nodal loads of the unit
load parameters of a moving frame - the six products $\omega_i\omega_j$ of its angular velocity, its angular and its
translational acceleration -, and `ComputeGeometricStiffeningMatrices` the stiffness of the prestress of each,
projected on the mode basis, $\bar{\Km}_k = \boldsymbol{\Psi}\tp (\partial\Km_T/\partial\uv \cdot \uv_k)
\boldsymbol{\Psi}$, with $\uv_k$ the linear static response to the unit load and the derivative of the tangent of
the mesh from the element formulas of the solid elements with nonlinear kinematics (`MeshEvaluator`), for all element types, exact for
St. Venant-Kirchhoff. The stiffness of the body spinning with $\Omega$ about $z$ is then
$\bar{\Km} + \Omega^2\bar{\Km}_3$. The support of $\uv_k$ follows the frame of the basis: the first interface
clamped for Hurty-Craig-Bampton modes with `frame='firstInterface'` (a blade or an arm), inertia relief otherwise (a
rotor or a free body). The basis should hold the static shape of the rotation, `ComputeInertiaReliefModes` of the
column of `GetInertiaLoadVectors` for a free body, `ComputeStaticResponseModes` with the root clamped for a blade,
else the reduced body misses the centrifugal stretch and its
stresses (a warning if it misses that of every axis). The matrices are stored in `geometricStiffening`, saved with
the file and cleared by a new basis. In [femGeometricStiffeningTest.py](../../python/TestModels/fem/femGeometricStiffeningTest.py)
a clamped blade gets the Southwell coefficient 1.20 of its flapwise bending (Euler-Bernoulli 1.193), and the umbrella
mode of the disk of a rotor rises by 3 percent at 1500 rad/s. In the simulation the stiffness of the reduced body
becomes $\bar{\Km} + \sum_k p_k\bar{\Km}_k$ with $p_k$ the products $\omega_i\omega_j$ of the angular velocity
of its frame in body coordinates: `mbs.CreateFFRFReducedOrderObject(..., geometricStiffening=True)` passes the six
matrices of the $\omega_i\omega_j$ to `geometricStiffnessMatrices` of `ObjectFFRFreducedOrder`, whose Jacobian
contains them and their derivatives by the rotation of the frame, see
[](#sec-objectffrfreducedorder-geometricstiffening). In
[ffrfGeometricStiffeningTest.py](../../python/TestModels/ffrf/ffrfGeometricStiffeningTest.py) a beam spun up
beyond its first bending frequency follows `ObjectBeamGeometricallyExact2D`, where the linear reduced body
diverges - in [ffrfSpinUpSolidTest.py](../../python/TestModels/ffrf/ffrfSpinUpSolidTest.py) it follows
`ObjectSolidFEM` of the same mesh in the frame of the hub (`LoadDistributed` of type `FrameMotion`) within 0.5
percent of the largest tip deflection -, its flapwise frequency at a constant speed is that of the Euler-Bernoulli beam within 0.3 percent, and the
backward conical whirl of a rotor with a disk rises by 16 percent at 1500 rad/s; the rotor struck sideways moves
alike with frame `'none'`, the tilt in the modes, and in the mean-axis frame, the tilt in the frame, with the
stiffening, but not without it.

`ComputeCampbellDiagram(reduced=True)` gives the diagram of the free reduced body: the equations of the turning frame
projected on `modeBasis`, a dense eigenproblem of size $2m$ per speed, mapped to the fixed frame by the harmonics of
the modes of the mesh; `geometricStiffening=True` adds $\Omega^2\bar{\Km}_k$ of the square of the speed about the
axis, the stiffness of `ObjectFFRFreducedOrder` with `geometricStiffnessMatrices`. The mesh itself has no stiffening
there; its tangent at the centrifugal state of one speed comes from `ComputeMassAndStiffnessMatrices(prestressState=...)`.
In [femReducedCampbellTest.py](../../python/TestModels/fem/femReducedCampbellTest.py) a free rotor with 16 free-free
modes and the inertia-relief mode follows the full mesh within 2e-4 without stiffening and the prestressed full mesh
within 3e-3 with it at 1500 rad/s, where the stiffening raises the bending modes by 3.5 to 12 percent; in the
turning frame the diagram has the eigenvalues of the linearized object.

**Large prestress.** The geometric stiffening matrices are the derivative of the stiffness at zero prestress; a soft
or thin blade or disk stretches so far that its tangent grows faster than $\Omega^2$ and its mode shapes change with
the speed. `ComputeParametricStiffeningMatrices(speeds)` solves the nonlinear static centrifugal state
$\uv_0(\Omega_s)$ of the mesh at each speed - the centrifugal load at the deformed position, the support that of the
basis, as in `ComputeGeometricStiffeningMatrices` -, takes the tangent $\Km_T(\uv_0(\Omega_s))$ there without the
spin softening, which comes from the kinetic energy of the reduced body, and fits the reduced stiffness as a
polynomial of the degree $d$ (`degree`, default 3) in $p = (\Omega/\Omega_{\rm ref})^2$, $\Omega_{\rm ref}$ the
largest speed (`referenceSpeed`),

$$
  \bar{\Km}(p) = \bar{\Km}_0 + p\,\bar{\Km}_1 + \ldots + p^d\,\bar{\Km}_d \, ,
$$

$\bar{\Km}_0$ the reduced linear stiffness, $\bar{\Km}_1, \ldots, \bar{\Km}_d$ the least-squares fit of
$(\bar{\Km}_T(p_s) - \bar{\Km}_0)/p_s$; $d$ speeds give the interpolation. For a small prestress the higher terms are
negligible and $\bar{\Km}_1/\Omega_{\rm ref}^2$ is the geometric stiffening matrix of the axis; one speed gives the
secant $(\bar{\Km}_T(\Omega_1) - \bar{\Km}_0)/\Omega_1^2$ of Holzinger et al. The tangent alone misses the static
state: $\bar{\Km}(p)\,\qv$ is stiffer than the secant of the mesh, and the steady stretch of the reduced body is
percents short. The static offset $\fv(p) = p\,\fv_1 + \ldots + p^d\fv_d$ (`offsets`) is fitted the same way from
$\bar{\Km}(p_s)\,\qv_{0,s} - \tPsi^T\fv_{\rm int}(\uv_0(\Omega_s))$, $\qv_{0,s}$ the reduced static state, so that the
reduced elastic force $\bar{\Km}(p)\,\qv - \fv(p)$ is that of the mesh at its static state. The
reference stays the undeformed mesh: the static states are added to the basis where they are not in its span, and
for a basis with the rigid body motions also their rotations, so that the rigid motions of the deformed mesh stay
zero modes. As the modes change with the speed, `basisFunction`, e.g.
`lambda fem: fem.ComputeHurtyCraigBamptonModes(interfaces, 8, computationMode=HCBstaticModeSelection.RBE2, frame='firstInterface')`,
is called with the linear stiffness and with the tangent of each speed, and the basis becomes the leading part of
the singular value decomposition of all these modes, weighted by their mass and by $1/\omega$. The result is stored in
`parametricStiffening`, saved with the file and cleared by a new basis; `ComputeCampbellDiagram(reduced=True,
parametricStiffening=True)` takes it. In
[femParametricStiffeningTest.py](../../python/TestModels/fem/femParametricStiffeningTest.py) a blade stretched by 6
percent follows the full mesh with the tangent at its static state within 6e-4 at four speeds with a global basis of
25 modes and the degree 2, within 9e-5 with the degree 3, where the geometric stiffening matrices are 18 percent low
and a basis of 16 Hurty-Craig-Bampton modes of the linear stiffness with the fitted stiffness 18 percent high; the
degree 3 through three speeds is closer than the degree 2 also between and beyond them, by 4 to 10 times on this
blade.

In the simulation `mbs.CreateFFRFReducedOrderObject(..., parametricStiffening=True)` passes the fit to
`ObjectFFRFreducedOrder`: $\bar{\Km}_1, \ldots, \bar{\Km}_d$ stacked to `parametricStiffnessMatrices` ($\bar{\Km}_0$
is its `stiffnessMatrixReduced`), $\fv_1, \ldots, \fv_d$ as the rows of `parametricStiffnessOffsets`,
$\Omega_{\rm ref}$ as `parametricStiffnessReferenceSpeed` and the axis of the fit as the unit vector
`parametricStiffnessAxis` in body coordinates. The elastic force of the modal coordinates becomes
$\bar{\Km}(p)\,\qv - \fv(p)$ with $p = (\omega_\mathrm{a}/\Omega_{\rm ref})^2$ and $\omega_\mathrm{a}$ the spin about the
body axis, the component of the angular velocity of the frame in body coordinates along it; the Jacobian of the object
contains $\bar{\Km}(p)$ and the derivative by the rotation parameters and their velocities through $p$, see
[](#sec-objectffrfreducedorder-parametricstiffening). The angular velocity across the axis, of a tilting or nutating
rotor, does not change the stiffness; the geometric stiffening is the form for a body turning fast about several
axes. In [femParametricStiffeningTest.py](../../python/TestModels/fem/femParametricStiffeningTest.py) the steady motion
of the blade has the static state of the mesh within 1e-4 (without the offsets it is 4.4 percent short), linearized
there the eigenvalues of the reduced Campbell diagram. In
[ffrfParametricStiffeningRotorTest.py](../../python/TestModels/ffrf/ffrfParametricStiffeningRotorTest.py) a disk rotor
of steel and a soft bladed rotor on spring bearings, unbalanced, spin, nutate and whirl; tilted by 30 degrees about
$x$ and 20 degrees about $y$ - the frame tilted, or the mesh tilted in the body frame with the axis of the stiffening
along the tilted axis - they move as the rotors along $z$, turned, to 1e-11; without the stiffening the modal
coordinates of the disk rotor differ by half their size and those of the soft rotor by ten times.

A rotor as one reduced body whose frame turns with it - held but for the rotation about the axis, its modes holding
the rigid motions (`frame='none'`), on bearings at the interfaces - has its modal coordinates in the rotating frame,
and so have the eigenvalues of `ComputeLinearizedMotion` and `ComputeCampbellDiagram`: a mode of the circumferential
harmonic $n$ (1 for the bending modes, 0 for the axial, torsional and umbrella modes) that turns with $s = \pm 1$ at
$f$ in the rotating frame has $|f + s\,n\,\Omega/(2\pi)|$ in the fixed frame;
`exudyn.analysis.ComputeCampbellDiagram(..., rotatingFrameBody=oBody)` gives the diagram of the fixed frame, with $n$
from the mesh displacements of each mode and the whirl in the fixed frame. The equations are those of the full
mesh in the rotating frame,

$$
  \Mm\ddot\qv + 2\Omega\,\mathbf{X}\Mm\dot\qv + (\Km + \Km_b - \Omega^2\Mm_\perp)\qv = \mathbf{0} \, ,
$$

with $\mathbf{X}\Mm$ of `GetGyroscopicMatrix`, the bearing springs $\Km_b$ on the weighted averages of the seat nodes,
the spin softening $\Mm_\perp$ (the mass matrix of the displacements normal to the axis) and without the stress
stiffening of the centrifugal prestress; the bearings are isotropic, as orthotropic bearings turn in the rotating frame and make the equations periodic. The
linear kinematics have no centrifugal moment on a tilted section, which the stress stiffening gives: the gyroscopic
splitting of a disk is right to first order in the speed, and at higher speeds the whirl frequencies fall below those
of a beam with rigid sections, by a quarter for the backward whirl of a thin disk at 225 m/s at its rim, and the
umbrella mode of the disk does not rise with the speed
([ffrfRotorCampbellTest.py](../../python/TestModels/analysis/ffrfRotorCampbellTest.py)).

**The rotors of Holzinger et al.** The three rotors of Holzinger, Zwoelfer, Trainotti and Gerstmayr (Multibody System
Dynamics 68, 2026) are examples on the Ansys meshes of the paper, with the bearings, unbalances and sensors of its
scripts: the high-speed rotor with two disks on soft bearings and the rotor with a thick disk in
[ffrfRotorWithDisks.py](../../python/Examples/ffrfRotorWithDisks.py), the three-bladed rotor with a damaged bearing in
[ffrfBladedRotor.py](../../python/Examples/ffrfBladedRotor.py). Each compares the reduced body without stiffening, the
reduced body with the secant stiffness of the speed of the paper's tangent stiffness
(`ComputeParametricStiffeningMatrices` with one speed and the degree 1, the approach of the paper) and the full mesh
with nonlinear kinematics in the frame turning with the speed: `ObjectSolidFEM` with `LoadDistributed` of type
`FrameMotion`, or with the centrifugal and Coriolis forces of the mass matrix in an `ObjectGenericODE2` for the
bladed rotor, whose bearings and gravity turn in that frame. Bearings fixed in space are seen from the turning frame
with the damping of the fixed frame, $-d\,(\dot\uv + \Omega\,\mathbf{e}_z \times \uv)$, a circulatory stiffness
$d\,\Omega$; for isotropic bearings the steady whirl of an unbalance is the static solution in that frame, a few
seconds per speed for the full mesh. In time, the full mesh in the turning frame follows the same mesh turning in the
fixed frame, at about half the cost per step
([solidFEMRotorTurningFrameTest.py](../../python/TestModels/solids/solidFEMRotorTurningFrameTest.py)). Its angle about
the axis is held by two opposite nodes whose tangential displacements are equal (a `CoordinateConstraint` between
them), which leaves the lateral motion free. A single node with its tangential displacement fixed in the turning frame
gives the same static solution, but ties the lateral motion of the node to the angle: the polar inertia then acts in
one lateral direction only, as in an anisotropic rotor, and above the rigid-body critical speeds the transient grows
(an eigenvalue with a positive real part at the static equilibrium). The Hex8 elements of the meshes are converted to Hex20 where Exudyn's Hex8 are
too stiff in bending - the blades, one element thick, would give the first mode at 107 Hz instead of 18 Hz. The references are the results of the
paper's scripts and Ansys data, computed with a newer Exudyn on the original files. With the stiffening the reduced
bodies follow the full mesh: the critical speed of the two-disk rotor is 935 Hz for the full mesh and 940 Hz for the
reduced body (Ansys 937 Hz), 900 Hz without the stiffening, and the steady deflection agrees within 12 percent over
the speed; the rotor with the thick disk has its critical speeds at 38 Hz in both and at 415 Hz (full mesh) and 425 Hz
(reduced body; paper 37 and 422 Hz), up to 300 Hz within 15 percent, while at the second resonance, at 2.5 times the
reference speed, the reduced body gives 1.8 times the peak deflection of the full mesh; without the stiffening it diverges from 300 Hz. In the bladed rotor at 20 Hz
the stiffening brings the axial deflection of the blade tips from 1.1 mm to 2.36 mm, that of Ansys 2.37 mm. The steady
whirl of the two-disk rotor is tested in
[ffrfRotorTwoDisksTest.py](../../python/TestModels/ffrf/ffrfRotorTwoDisksTest.py), the import of its mesh in
[ansysTextMeshRotorTest.py](../../python/TestModels/fem/ansysTextMeshRotorTest.py).

(sec-theory-cms-enrichedbasis)=
### The enriched basis of a geometrically nonlinear body

At large deflections the elastic force of the mesh, $\boldsymbol{\Psi}^\mathrm{T}\fv_\mathrm{int}(\boldsymbol{\Psi}\qv)$
with nonlinear kinematics, needs shapes that a linear basis lacks: a bent beam shortens, and a solid couples its
bending to axial and thickness shapes; an interface that turns by $\boldsymbol{\theta}$ moves its nodes by
$(\mathbf{R}(\boldsymbol{\theta})-\mathbf{I})\,\mathbf{r}$, which the linear rotation $\boldsymbol{\theta}\times\mathbf{r}$
of a constraint mode misses by a strain of $\theta^2/2$. The basis is enriched by these shapes and stays constant, so
that the mass matrix, the quadratic velocity vector and the markers of the reduced body stay exact:
- `FEMmodel.ComputeModalDerivatives` gives the static modal derivatives of the modes $\boldsymbol{\psi}_i$,
  $\boldsymbol{\psi}_j$ of the basis, $\Km_0\boldsymbol{\theta}_{ij} = -(\partial\Km_T/\partial\uv\cdot\boldsymbol{\psi}_j)\,\boldsymbol{\psi}_i$,
  with the interfaces clamped or by inertia relief for a free body, from one factorization of $\Km_0$;
  $\boldsymbol{\theta}_{ii}/2$ is the second-order displacement of the load that gives $\boldsymbol{\psi}_i$ linearly;
- `ComputeNonlinearSnapshots` gives nonlinear static states of the mesh: the interfaces turned as rigid surfaces in
  the six directions with both signs and in pairs, the first interface clamped, and the states of given loads; the
  support is that of the body in its model - a basis clamped at its first interface takes snapshots with this
  interface clamped, as by default, since snapshots by inertia relief (`interfaces=[]`) would put its rigid-body
  motion into the basis as soft modes, for which a warning is given;
- `EnrichBasis` removes the part of the shapes in the span of the basis, compresses the rest by the singular value
  decomposition in the mass metric and appends it, mass-orthonormal, with the existing columns unchanged.

In [femEnrichedBasisTest.py](../../python/TestModels/fem/femEnrichedBasisTest.py) a TET10 cantilever of
St. Venant-Kirchhoff material bends under a tip load to 35 percent of its length; with the force of the mesh projected
on the basis, the tip displacement has an error of 84 percent with six eigenmodes, 0.55 percent with the ten modal
derivatives of the lowest four and 0.05 percent with the snapshots of three tip loads as well. The forces and tangents
come from `exudyn.FEM.nonlinear.MeshEvaluator`; `ObjectFFRFreducedOrder` itself has the linear reduced stiffness.

(sec-theory-cms-hyperreduction)=
### The hyper-reduced elastic force

The projected force $\boldsymbol{\Psi}^\mathrm{T}\fv_\mathrm{int}(\boldsymbol{\Psi}\qv)$ evaluates every element of
the mesh. Energy-conserving sampling and weighting (ECSW, Farhat et al.) evaluates a few sampled elements $e$ with
positive weights $\xi_e$ instead,

$$
  \boldsymbol{\Psi}^\mathrm{T}\fv_\mathrm{int}(\boldsymbol{\Psi}\qv) \approx \sum_{e} \xi_e\, \boldsymbol{\Psi}_e^\mathrm{T}\fv_e(\boldsymbol{\Psi}_e\qv) ,
$$

$\boldsymbol{\Psi}_e$ the rows of the basis of the nodes of element $e$. The sampled force is the gradient of
$\sum_e \xi_e U_e$, so that its tangent is symmetric and a time integration conserves the energy as with the mesh; it
serves every elastic material of the solid elements, and the whole elastic force is sampled, the linear part included:
- `FEMmodel.TrainECSW` selects the elements and their weights by non-negative least squares on training states, the
  projected element forces of each state scaled by their sum over the mesh, stopped when the residual falls below a
  tolerance; elements of equal benefit, the mirror images of a symmetric mesh, are taken in a fixed order, so that the
  sampling is the same on every platform; with `linearStiffness=True` the entries of the reduced linear stiffness are trained as well, each relative
  to its diagonal, so that the linear frequencies of the sampled model follow those of the basis; a mesh larger than
  `memoryLimit` allows is trained in blocks of elements; the result is stored in `fem.hyperReduction`, saved with the
  `FEMmodel` and cleared by a new basis;
- `MeshEvaluator.ProjectedElementForces(Psi, Q, elementNumbers)` gives the projected forces of the sampled elements, and
  with their weights the sampled force;
- `ComputeReducedSVKTensors` gives the reduced force of St. Venant-Kirchhoff material as the exact cubic polynomial
  $f_i = K^{(1)}_{ij}q_j + K^{(2)}_{ijk}q_jq_k + K^{(3)}_{ijkl}q_jq_kq_l$, the reference that separates the error of the
  sampling from that of the basis, for a small number of modes.

The training states are those of the application, e.g. the load steps of `ComputeNonlinearSnapshots`; the sample depends
on the basis and the tolerance rather than on the mesh. In
[femHyperReducedForceTest.py](../../python/TestModels/fem/femHyperReducedForceTest.py) the cantilever with four modes
and three modal derivatives is trained on four tip loads: 23 of its 60 elements are sampled at the tolerance $10^{-3}$;
the static tip displacement under two loads apart from the training is within 3 percent of the full mesh, as with the
force of all elements, and the free vibration through a `forceUserFunction` of `ObjectFFRFreducedOrder` (with
`stiffnessMatrixReduced` zero) within 2.5 percent of `ObjectSolidFEM`. On a mesh of 480 elements with 22 modes, 100
elements are sampled at $10^{-3}$ and 158 at $10^{-4}$, the tip within $10^{-3}$ of the mesh, the linear frequencies
within $8.5\cdot10^{-4}$ and $3\cdot10^{-4}$.

In a system, `CreateFFRFReducedOrderObject(..., hyperReduction=True)` adds the reduced body with the sampled force: the
item `ObjectReducedSolidForces` acts on the modal coordinates (the `NodeGenericODE2`) of `ObjectFFRFreducedOrder`,
whose `stiffnessMatrixReduced` is then zero, and evaluates the sampled elements of `fem.hyperReduction` in C++ with the
materials of the training, St. Venant-Kirchhoff or hyperelastic; its Jacobian is the analytic, symmetric tangent
$\sum_e \xi_e\boldsymbol{\Psi}_e^\mathrm{T}\mathbf{K}_e\boldsymbol{\Psi}_e$ - 12 to 150 microseconds per sampled element and the main
cost of a step, so that a cheaper tangent would make it faster - and its output `PotentialEnergy` the
sampled strain energy. The interface markers of `CreateFFRFReducedOrderObject` take the rotation of the best fit of
the interface nodes (`MarkerRotationMode.BestFit`), as the deformation of a large deflection is no longer small. The
damping is still computed from the linear stiffness. Geometric and parametric stiffening are not combined with it: the
sampled force contains them. The coordinates of modal derivatives and snapshots are stiff, so that the default
`newton.absoluteTolerance` of $10^{-10}$ lies at the round-off of their residual; $10^{-6}$ avoids the repeated Newton
iterations. In [femReducedSolidForcesTest.py](../../python/TestModels/fem/femReducedSolidForcesTest.py) the item
gives the force of the Python evaluation to round-off and the free vibration of the cantilever within 2.5 percent of
`ObjectSolidFEM` at a tenth of its CPU time; in
[ffrfSpinUpSolidTest.py](../../python/TestModels/ffrf/ffrfSpinUpSolidTest.py) the spin-up beam with 55 of 60 elements
sampled follows the full mesh within 0.5 percent, as the reduced body with geometric stiffening does. In
[ffrfHyperReducedLinkTest.py](../../python/TestModels/ffrf/ffrfHyperReducedLinkTest.py) a link between two joints,
its basis enriched by the snapshots of its second interface moved in pairs of directions, is bent by 1 rad and twisted
by 0.5 rad while its frame turns by 90 degrees: the end follows the full mesh within 0.7 percent of the length and the
joint torque within 6 percent; with the markers in `MarkerRotationMode.Alternative` the errors are 14 percent and
three times the torque. Bent further with the same basis, trained at 1 rad, the error of the end stays below 2.5 percent up to
3 rad and is 5 percent at 3.5 rad, the error of the torque grows to 23 percent; the markers in
`MarkerRotationMode.Alternative` are within one percent only up to about 0.25 rad and are far off beyond 2 rad. All elements
instead of the sampled ones give the same errors: they are those of the basis, and snapshots at larger amplitudes do
not reduce them.

(sec-theory-cms-stresses)=
## Computation of stresses and strains for CMS modes

The computation of stresses and strains is not directly possible if only knowing nodal displacements, stiffness matrix and mass matrix.
In the following, we assume that we have a vector of nodal displacements $\qv$, reduced coordinates $\pv^{R}$, as well as a reduction matrix $\tPsi^{R}$, compare {eq}`theory-eigenmodes-hcb`,

$$
  \qv \approx \tPsi^{R} \pv^{R} \, .
$$ (theory-eigenmodes-hcb2)

Knowing all nodal displacements of a finite element allows to compute displacement, stress, and strain field within the element. This procedure is usually done within the finite element codes.
In particular, one should know that stress and strain quantities are having a lower order of accuracy than displacements and they may be more accurate in certain points, e.g., integration points. Furthermore, stress and strain quantities may have jumps along element boundaries, which is why they are usually post-processed in order to at least look smoother but in general also are more accurate.

In Exudyn, we have the option to pre-compute stress or strain components at finite element nodes, see the options below.
Due to the fact that the FFRF / CMS formulation is assuming small (linearized) strains only, we are able to superimpose stress and strain for each mode. Independently of the quantity we intend to compute (stress, strain or similar), we use post-processing modes, which allow to represent special output variables.

Having a modal coordinate $\pv^{R}_k$, we define a post-processing mode (pm) such that

$$
  \sv_k^{\mathrm{pm}} = \tPsi^{\mathrm{pm}}_k \pv^{R}_k \, ,
$$
in which $\sv_k^{\mathrm{pm}}$ represents for example the stress component $\sigma_\mathrm{xx}$ for the mode $k$.
Putting together all stress modes for $\sigma_\mathrm{xx}$, $\sigma_\mathrm{yy}$, $\sigma_\mathrm{zz}$, $\sigma_\mathrm{yz}$, $\sigma_\mathrm{xz}$, and $\sigma_\mathrm{xy}$,

$$
  \tPsi^{\sigma_\mathrm{xx}} = \left[\tPsi^{\sigma_\mathrm{xx}}_0, \tPsi^{\sigma_\mathrm{xx}}_1, \ldots,
               \tPsi^{\sigma_\mathrm{xx}}_{m-1}\right] \, ,
$$
we are able to compute $\sigma_\mathrm{xx}$ for all nodes from the relation

$$
  \sv^{\sigma_\mathrm{xx}} = \tPsi^{\sigma_\mathrm{xx}} \pv^{R}
$$
Using the `FEMmodel` member `postProcessingModes`, the `FEM` module, we can define the `matrix` as $\tPsi^{\sigma_\mathrm{ij}}$ for every node of the finite element mesh. In particular, one has to store all stress (or strain) components consecutively for each mode, which means that for mode $k$, $\tPsi$ contains the columns

$$
  \tPsi^{\sigma}_k = \left[\tPsi^{\sigma_\mathrm{xx}}_k, \tPsi^{\sigma_\mathrm{yy}}_k,
                           \tPsi^{\sigma_\mathrm{zz}}_k, \tPsi^{\sigma_\mathrm{yz}}_k,
                           \tPsi^{\sigma_\mathrm{xz}}_k, \tPsi^{\sigma_\mathrm{xy}}_k\right] \, ,
$$
For more details, see the `FEM` module in {ref}`sec-fem-femmodel---init--`, function `ComputePostProcessingModes`.

The post-processing modes are obtained in one of three ways:

- `ComputePostProcessingModes` computes the stresses or strains of each mode with the element formulas of
  `ObjectSolidFEM` and `ObjectSolidElement` in C++, parallel over the modes (`exudyn.cFEM.MeshNodalOutputs`),
  for all element types, averaged at the nodes, with the material of the mesh or of each element set (`material=None`
  takes the materials stored by `SetMaterial`).
- For meshes of `ImportMeshFromNGsolve`, `ComputePostProcessingModes(..., backend='ngsolve')` sets the strains or stresses into the nodal space of NGsolve; the modes agree with those of the first option to rounding, which computes them faster.
- You can compute the post-processing modes within your finite element tool, such as Ansys or Simulia(ABAQUS) and import them manually. There exists no functionality in Exudyn to do so.

In general, one should know that the size of postprocessing modes may be huge. If you have $200\,000$ nodes and 100 modes, the matrix $\tPsi^{\sigma}$ would have the size $200\,000 \times (6 \cdot 100)$, thus leading to $120\,000\,000$ components, close to 1GB of memory. In other words, it could make sense to consider computation of stresses in a post-computing phase.
