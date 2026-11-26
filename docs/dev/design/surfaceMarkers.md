# Markers for 3D surfaces: what is open

The surface, the three surface markers and `ObjectContactSphereSurface` are built
([docs/dev/internals/surfaces.md](../internals/surfaces.md)), and so are the interface elements FlexibleIE and
PolynomialIE with `MarkerSuperElementInterface`, `ObjectJointInterface` and `ObjectConnectorInterfaceSpringDamper`
([docs/dev/internals/interfaceElements.md](../internals/interfaceElements.md)). This note keeps what is not built.

## 1. Smooth surfaces over the nodes of a mesh

The deformable patches are the shapes of the elements: the triangles of a mesh are C0 across their edges and their
normal jumps there, which a sliding contact on a curved mesh feels (gears, joints). **Gregory patches** over the surface
nodes of a mesh of `ObjectSolidFEM` or `ObjectFFRFreducedOrder` are G1 everywhere, also at irregular vertices: the
network shares the edge curves and the tangents along them, built from the nodal positions and normals of the mesh;
each patch depends on the nodes of its face and of its neighbours, which are the coordinates of the patch. A patch type of
`MarkerSuperElementSurface`, the same `ComputeSurfaceData` for the contacts. The test: a ball sliding over a curved
mesh, smooth against the faces.

Further, for later: bicubic B-spline patches (C2) on structured grids - extrusions, surfaces of revolution.

## 2. Contacts of curves and surfaces with surfaces

Single items first, with the law of the primitive contacts, the closest point by a local Newton iteration started from
the previous step, the patch switched after a step, as `ObjectContactSphereSurface`:

1. `ObjectContactCurveSurface`: a tube (a curve marker with a radius) against a surface marker; a cylinder is a straight
   tube. The closest points in $(s, u, v)$; a line contact along the tube where it lies on the surface, as
   `ObjectContactCurveCurve` does near parallel.
2. `ObjectContactSurfaceSurface`: the points of a grid of one surface (Gauss points of its patches) against the other,
   a penalty per point - press fits, bolted joints, impacts of plates; a mortar version later.

What handles many patches and many pairs - the broad phase, the parallel loop - goes to the contact module
(`futureContactModule.md`).

## 3. Open points of the built items

- `ObjectConnectorInterfaceSpringDamper`: friction and a gap that opens need a state per integration point (stick,
  the last tangential slip), as data coordinates of the item with the post-Newton switching of the contacts; the
  traction user function covers a smooth nonlinear law today.
- `MarkerSuperElementInterface` on `ObjectGenericODE2` and `ObjectFFRF`: the amplitudes from the mesh nodes would work as
  on `ObjectSolidFEM`, but they are neither stated nor tested.
- `ObjectContactSphereSurface`: the Jacobian is numerical; an analytic one as for `ObjectContactCircleCurve`.
