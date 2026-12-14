def MeshNodalOutputs(positions: ArrayLike, elements: ArrayLike, displacementFields: ArrayLike, material: Any=None, outputVariableType: OutputVariableType=OutputVariableType.StressLocal, elementMaterials: ArrayLike=None, numberOfThreads: int=0) -> NDArray: 
    """The strains or stresses at the nodes of a mesh of solid elements of one type for many displacement fields, with the element formulas of ObjectSolidFEM and ObjectSolidElement in linear kinematics and the default integration rule of the type, at each node averaged over its elements of one material, the first of them in elementMaterials, as the stresses jump between materials; positions: n x 3; elements: rows of the node numbers of one element type in the order of Abaqus, 4 (Tet4, C3D4), 10 (Tet10, C3D10), 8 (Hex8, C3D8), 20 (Hex20, C3D20), 6 (Wedge6, C3D6), 15 (Wedge15, C3D15) or 5 (Pyramid5, C3D5); displacementFields: 3n x m, the fields as columns, x, y, z per node; material: a material item, e.g. MaterialSolidBasic, or its dict (None for strains), or a list of them with elementMaterials, the index of the material of each element; outputVariableType: StrainLocal or StressLocal; numberOfThreads: the threads over the fields, 0 for all cores; returns n x 6m, the six Voigt components (xx, yy, zz, yz, xz, xy) of field j in the columns 6j to 6j+5, the layout of the postprocessing modes of FEMmodel."""
    ...
def MeshJacobians(positions: ArrayLike, elements: ArrayLike) -> tuple[NDArray, NDArray]: 
    """The Jacobian J = dX/d(xi, eta, zeta) of the reference positions of each element of a mesh of solid elements of one type, with the shape functions of ObjectSolidFEM and ObjectSolidElement, at the corners of the element - without the apex of Pyramid5, where det J = 0 for every pyramid - and at its centroid in natural coordinates, the corners first; positions: n x 3; elements: rows of the node numbers of one element type in the order of Abaqus, as for MeshNodalOutputs; returns (determinants, scaledJacobians), each with one row per element and one column per point: det J, and the scaled Jacobian det J/(|J_0| |J_1| |J_2|) of the columns J_k of J, between -1 and 1 and independent of the size of the element, 0 for a zero column; det J > 0 for a positively oriented element, the corners in the order of Abaqus."""
    ...
def ElementTypeInfo(numberOfNodes: int) -> dict: 
    """The table of the solid element type of numberOfNodes nodes, 4 (Tet4), 10 (Tet10), 8 (Hex8), 20 (Hex20), 6 (Wedge6), 15 (Wedge15) or 5 (Pyramid5), as ObjectSolidFEM and ObjectSolidElement use it; returns a dict: name and abaqusName (Tet4 and C3D4, ...), numberOfNodes, numberOfCorners (the corners are the first nodes), nodes (the natural coordinates of ShapeFunctions of the nodes, n x 3), faces (the element nodes of the faces S1, S2, ... of Abaqus, the corners with the normal by the right-hand rule pointing outwards, then the mid nodes of the face edges), defaultPoints (the integration points of the forces for numberOfIntegrationPoints = 0), fullPoints (those of enforceFullIntegration), massPoints (those of the mass and of the distributed loads), pointCounts (the allowed numberOfIntegrationPoints besides 0), plasticityAllowed and historyAllowed (J2 plasticity; a history at the integration points, Maxwell or a user law)."""
    ...
def ShapeFunctions(numberOfNodes: int, localPosition: ArrayLike) -> tuple[NDArray, NDArray]: 
    """The shape functions of the solid elements of ObjectSolidFEM and ObjectSolidElement at the natural coordinates localPosition of an element of numberOfNodes nodes, 4 (Tet4), 10 (Tet10), 8 (Hex8), 20 (Hex20), 6 (Wedge6), 15 (Wedge15) or 5 (Pyramid5), in the node order of Abaqus; the natural coordinates (xi, eta, zeta) are those of the tetrahedron 0 <= xi, eta, zeta, xi + eta + zeta <= 1, of the hexahedron [-1, 1]^3, of the wedge the triangle (xi, eta) times zeta in [-1, 1], of the pyramid the hexahedron [-1, 1]^3 collapsed to the apex at zeta = 1; returns (N, dN), N the n shape functions, dN their derivatives by (xi, eta, zeta), n x 3."""
    ...
def FaceShapeFunctions(numberOfNodes: int, localPosition: ArrayLike) -> tuple[NDArray, NDArray]: 
    """The shape functions of a face of a solid element at its natural coordinates localPosition = (xi, eta), for numberOfNodes 3 or 6 (the triangle, corners at (0,0), (1,0), (0,1)) or 4 or 8 (the bilinear and the serendipity quadrilateral, corners at (-1,-1), (1,-1), (1,1), (-1,1)), the mid nodes of the edges 0-1, 1-2, ... after the corners, as the rows of FEMmodel.GetSolidElementFaceNodes; returns (N, dN), N the n shape functions, dN their derivatives by (xi, eta), n x 2."""
    ...
def LocalPosition(nodePositions: ArrayLike, point: ArrayLike, tolerance: float=1e-13, maxIterations: int=30) -> tuple: 
    """The natural coordinates of ShapeFunctions of a point in a solid element given by its node positions (n x 3, n nodes in the order of Abaqus), the inverse of the map x = sum_i N_i x_i: Newton from the centroid of the element, converged when the distance of the mapped point from point is below tolerance times the size of the element (the largest distance of a node from the first); nodePositions may also be m x n x 3, m elements of one type at once; returns for one element (localPosition, depth, iterations), for m elements the arrays of them: depth the smallest distance of localPosition from the faces of the element, in the barycentric coordinates of the triangles and tetrahedra and in the coordinates on [-1, 1] halved, negative outside the element; iterations the Newton iterations, -1 if not converged in maxIterations or the Jacobian singular (an element turned inside out, or a point far outside)."""
    ...
def FaceClosestPoint(nodePositions: ArrayLike, point: ArrayLike, tolerance: float=1e-13, maxIterations: int=30) -> tuple: 
    """The point of a face of FaceShapeFunctions (n x 3 node positions, n = 3, 4, 6 or 8) closest to point: Gauss-Newton from the centre of the face, each step moved into the face, converged when the step of the natural coordinates is below tolerance; nodePositions may also be m x n x 3, m faces of one size at once; returns for one face (localPosition, distance, iterations), for m faces the arrays of them: localPosition (xi, eta) of the face point, distance its distance from point, iterations -1 if not converged in maxIterations."""
    ...

#stub information for class MeshEvaluator functions
class MeshEvaluator:
    """A MeshEvaluator evaluates the element formulas of ObjectSolidFEM and ObjectSolidElement on a mesh of solid elements of one type without a system and without a time integration: geometrically nonlinear (total Lagrangian), elastic, at rest - no damping, no temperature; the reference data of the elements are computed once, every function is stateless.

    Displacements are 3 values per mesh node, a vector of 3n (x, y, z per node) or n x 3; sparse matrices are returned as the arrays (data, indices, indptr) of a CSR matrix of 3n x 3n, e.g
    for scipy.sparse.csr_matrix((data, indices, indptr), shape=(3*n, 3*n)), with 3 x 3 blocks of all pairs of nodes of an element; the elements run on threads, colored so that the elements at a time share no node and the sums do not depend on the threads
    exudyn.FEM.nonlinear.MeshEvaluator holds one per element type of a FEMmodel.
    """
    def NumberOfElements(self) -> int: 
        """The number of elements."""
        ...
    def NumberOfPoints(self) -> int: 
        """The number of integration points of an element."""
        ...
    def InternalForces(self, u: ArrayLike) -> NDArray: 
        """The internal forces f(u) of the elements, 3n, of the displacements u; the left-hand side of the static equations f(u) = external forces."""
        ...
    def TangentStiffness(self, u: ArrayLike) -> tuple[NDArray, NDArray, NDArray]: 
        """The tangent stiffness K_T(u) = df/du at the displacements u, as CSR arrays (data, indices, indptr); at u = 0 the linear stiffness matrix."""
        ...
    def TangentDirectionalDerivative(self, u: ArrayLike, v: ArrayLike) -> tuple[NDArray, NDArray, NDArray]: 
        """The derivative d/de K_T(u + e v) at e = 0 of the tangent stiffness at the displacements u in the direction v, as CSR arrays (data, indices, indptr); by the central difference of the element tangents with e max|v| = 1e-4 of the largest extent of the positions: exact to round-off for St. Venant-Kirchhoff (MaterialSolidBasic), whose tangent is quadratic in u, of the order e^2 for the other laws."""
        ...
    def GeometricStiffness(self, stress: ArrayLike) -> tuple[NDArray, NDArray, NDArray]: 
        """The geometric stiffness K_G of a given stress, the part sum_g w_g (dN_i/dX . S_g dN_j/dX) I_3 of the tangent stiffness, with the second Piola-Kirchhoff stress S_g of each integration point, as CSR arrays (data, indices, indptr); stress: one row of 6 values (Voigt: xx, yy, zz, yz, xz, xy) per integration point, the points of element 0 first, the layout of IntegrationPointStresses and of initialStress of ObjectSolidFEM."""
        ...
    def IntegrationPointStresses(self, u: ArrayLike) -> NDArray: 
        """The second Piola-Kirchhoff stress (Voigt: xx, yy, zz, yz, xz, xy) at the integration points of the displacements u, one row per point, the points of element 0 first: the stress of GeometricStiffness, the StressLocal of the points of ObjectSolidFEM."""
        ...
    def IntegrationPointPositions(self) -> NDArray: 
        """The reference positions of the integration points, one row of 3 per point, the points of element 0 first."""
        ...
    def StrainEnergy(self, u: ArrayLike) -> float: 
        """The strain energy of the displacements u, whose gradient is InternalForces(u)."""
        ...
    def ProjectedElementForces(self, Psi: ArrayLike, Q: ArrayLike, elementNumbers: list[int]=None) -> NDArray: 
        """The element forces projected on a basis, Psi_e^T f_e(Psi_e q_s) of each element e and snapshot s, Psi_e the rows of the basis Psi (3n x m) of the nodes of the element, q_s the columns of Q (m x N_s), of the elements elementNumbers (indices of the elements of the evaluator, e.g. those sampled by a hyper-reduction; None: all elements); returns one row per element, the m values of snapshot 0, then of snapshot 1, ...; over all elements summed, Psi^T f(Psi q_s)."""
        ...
    def __repr__(self) -> str: 
        """The string representation of the MeshEvaluator."""
        ...
