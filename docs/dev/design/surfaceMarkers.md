# Markers for 3D surfaces: what is open

The surface, the three surface markers, their contacts with spheres, curves and surfaces and the smooth surfaces over
the nodes of a mesh are built; how they work is in [docs/dev/internals/surfaces.md](../internals/surfaces.md), the
interface elements in [docs/dev/internals/interfaceElements.md](../internals/interfaceElements.md), the user side in
the manual (`theorySurfaces.md`). This note keeps what is not built; what is open for the curves is in
[curveMarkers.md](curveMarkers.md).

## 1. A point sliding on a surface (option, no step)

`ObjectJointSurface`: a position marker on a surface marker, $\mathbf{p} - \mathbf{r}(u, v) = \mathbf{0}$ with $(u, v)$
as algebraic coordinates and their tangential balance, as `ObjectJointCurve` with $s$ (internals/curves.md, section
5); the patch a state switched after the step. A ball joint on a cam, a pin in a slotted surface. Only if a model asks
for it.

## 2. ObjectConnectorInterfaceSpringDamper: friction and a gap that opens

The traction user function covers a smooth nonlinear law; a stick-slip law and a gap that opens and closes need a
state per integration point: a `NodeGenericData` with 3 data coordinates per point (contact state, the last
tangential slip in $u$ and $v$), the law of the primitive contacts per point with its friction regimes, the switching
in `PostNewtonStep` as the surface contacts do (`UpdateContactPointState`). The interface then is a bolted joint or a
press fit whose contact can slip and open. Only with a model that needs it (a bolted flange); the regularized
friction of the user function covers the first uses.

## 3. MarkerSuperElementInterface on ObjectFFRF

`ObjectFFRF` is refused at Assemble. Its mesh nodes are local coordinates in the frame: the amplitudes could be
computed as for the bodies without a frame, but the Jacobian needs $w_i \boldsymbol{\Phi}^{(i)\mathrm{T}}
\mathbf{R}^{\mathrm{T}} \mathbf{A}$ in the columns of the local node coordinates, with the frame rotation
$\mathbf{A}$, and nothing in those of the frame. Option: this case in `ComputeMarkerData` and a test as for
`ObjectGenericODE2`. Not now: `ObjectFFRF` is the full, slow formulation of which `ObjectFFRFreducedOrder` is the
reduced one, and its users take the reduced body.

## 4. Many pairs

The surface contacts are single items that follow their closest points locally. Many patches against many bodies -
the broad phase over the boxes of the patches, the parallel loop over the pairs, the mortar contact of two surfaces -
belong to the contact module ([futureContactModule.md](futureContactModule.md)); the markers give it the boxes of
the patches and the coordinates of each patch without a second representation.
