def ComputeOrthonormalBasisVectors(vector0: ArrayLike) -> NDArray: 
    """The normalized vector0 and two normals to it, as the rows of a 3x3 array (unpacked as [v0, n1, n2] = ...); the normals are not unique; for vector0 = [0,0,0] the rows are vector0 and the x and y axes; computed by EXUmath::ComputeOrthogonalBasisVectors of the C++ code."""
    ...
def ComputeOrthonormalBasis(vector0: ArrayLike) -> NDArray: 
    """The rotation matrix whose columns are the rows of ComputeOrthonormalBasisVectors(vector0): the first column is parallel to vector0; computed by EXUmath::ComputeOrthogonalBasisVectors of the C++ code."""
    ...
def GramSchmidt(vector0: ArrayLike, vector1: ArrayLike) -> NDArray: 
    """The normalized vector0, the normalized part of vector1 normal to vector0, and their cross product, as the rows of a 3x3 array; zero or parallel vectors raise a ValueError; computed by GramSchmidt of PyCUtilities.h of the C++ code."""
    ...
def SymmetricBasis(vector0: ArrayLike, vector1: ArrayLike) -> NDArray: 
    """The rotation matrix of the symmetric basis of two non-parallel vectors: its first two columns lie in the plane of the vectors at 45 degrees to their bisector, the first as close to vector0 as the second to vector1, the third is their cross product; symmetric in the two vectors, independent of their lengths, the rotation of the polar decomposition of the normalized vectors; the frame of the slope nodes and of ObjectANCFBeam and ObjectANCFThinPlate; zero or parallel vectors raise a ValueError; computed by RigidBodyMath::SymmetricBasis of the C++ code."""
    ...
def SymmetricBasisRotationJacobian(vector0: ArrayLike, vector1: ArrayLike) -> NDArray: 
    """The 3x6 rotation Jacobian G of SymmetricBasis(vector0, vector1): the global angular velocity of the basis is G @ [vector0_t, vector1_t], for the time derivatives of the two vectors; computed by RigidBodyMath::SymmetricBasisRotationJacobian of the C++ code."""
    ...
def Skew(vector: ArrayLike) -> NDArray: 
    """The skew symmetric 3x3 matrix of a 3D vector, which gives the cross product: Skew(a) @ b = a x b; for a vector of 3n components the n skew matrices one below the other (3n x 3); for a matrix of 3n rows and m columns the skew matrices of its columns side by side (3n x 3m), as needed for the floating frame of reference formulation; computed by Skew of PyCUtilities.h of the C++ code."""
    ...
def Skew2Vec(skew: ArrayLike) -> NDArray: 
    """The vector of a skew symmetric 3x3 matrix; for a 4x4 matrix of the Lie algebra se(3) the 6 values [u, w], u the translational part (last column) and w the vector of the skew part; computed by Skew2Vec of PyCUtilities.h of the C++ code."""
    ...
def EulerParameters2G(eulerParameters: ArrayLike) -> NDArray: 
    r"""The 3x4 matrix G of Euler parameters, $\tomega = \Gm \dot \pv$ with the global angular velocity; computed by RigidBodyMath::EP2G of the C++ code."""
    ...
def EulerParameters2GLocal(eulerParameters: ArrayLike) -> NDArray: 
    r"""The 3x4 matrix G of Euler parameters for the local (body-fixed) angular velocity, $\LU{b}{\tomega} = \LU{b}{\Gm} \dot \pv$; computed by RigidBodyMath::EP2Glocal of the C++ code."""
    ...
def EulerParameters2RotationMatrix(eulerParameters: ArrayLike) -> NDArray: 
    """The rotation matrix of 4 Euler parameters; computed by RigidBodyMath::EP2RotationMatrix of the C++ code."""
    ...
def RotationMatrix2EulerParameters(rotationMatrix: ArrayLike) -> NDArray: 
    """The 4 Euler parameters of a rotation matrix, normalized, so that an inaccurate rotation matrix gives unit Euler parameters; computed by RigidBodyMath::RotationMatrix2EP of the C++ code."""
    ...
def AngularVelocity2EulerParameters_t(angularVelocity: ArrayLike, eulerParameters: ArrayLike) -> NDArray: 
    r"""The time derivative of the Euler parameters from the global angular velocity, $\dot \pv = \frac{1}{4}\Gm\tp \tomega$, for unit Euler parameters; computed by RigidBodyMath::EP2G of the C++ code."""
    ...
def RotationVector2RotationMatrix(rotationVector: ArrayLike) -> NDArray: 
    """The rotation matrix of a rotation vector, the same as NodeRigidBodyRotVecLG computes; computed by RigidBodyMath::RotationVector2RotationMatrix of the C++ code."""
    ...
def RotationMatrix2RotationVector(rotationMatrix: ArrayLike) -> NDArray: 
    """The rotation vector of a rotation matrix, with an angle in [0, pi]; computed by EXUlie::LogSO3Vector of the C++ code."""
    ...
def ComputeRotationAxisFromRotationVector(rotationVector: ArrayLike) -> NDArray: 
    """The unit rotation axis of a rotation vector; zero for the zero vector; computed by EXUlie::RotationVector2RotationAxis of the C++ code."""
    ...
def ExpSO3(rotationVector: ArrayLike) -> NDArray: 
    """The exponential map of the Lie group SO(3): the rotation matrix of a rotation vector, computed with the sinc function; computed by EXUlie::ExpSO3 of the C++ code."""
    ...
def LogSO3(rotationMatrix: ArrayLike) -> NDArray: 
    """The logarithmic map of the Lie group SO(3): the skew symmetric matrix of the rotation vector of a rotation matrix; computed by EXUlie::LogSO3 of the C++ code."""
    ...
def RotXYZ2RotationMatrix(rot: ArrayLike) -> NDArray: 
    """The rotation matrix of the Tait-Bryan angles rot = [rotX, rotY, rotZ] (in radians), A = Ax*Ay*Az; computed by RigidBodyMath::RotXYZ2RotationMatrix of the C++ code."""
    ...
def RotationMatrix2RotXYZ(rotationMatrix: ArrayLike) -> NDArray: 
    """The Tait-Bryan angles [rotX, rotY, rotZ] of a rotation matrix; at the singularity rotY = pi/2, -pi/2, ...
    
    rotX is set 0; computed by RigidBodyMath::RotationMatrix2RotXYZ of the C++ code
    """
    ...
def RotXYZ2G(rot: ArrayLike) -> NDArray: 
    r"""The 3x3 matrix G of Tait-Bryan angles, $\LU{0}{\tomega} = \Gm \dot \ttheta$ with the global angular velocity; computed by RigidBodyMath::RotXYZ2GTemplate of the C++ code."""
    ...
def RotXYZ2G_t(rot: ArrayLike, rot_t: ArrayLike) -> NDArray: 
    """The time derivative of RotXYZ2G, for the angles rot and their time derivatives rot_t; computed by RigidBodyMath::RotXYZ2G_tTemplate of the C++ code."""
    ...
def RotXYZ2GLocal(rot: ArrayLike) -> NDArray: 
    r"""The 3x3 matrix G of Tait-Bryan angles for the local (body-fixed) angular velocity, $\LU{b}{\tomega} = \LU{b}{\Gm} \dot \ttheta$; computed by RigidBodyMath::RotXYZ2GlocalTemplate of the C++ code."""
    ...
def RotXYZ2GLocal_t(rot: ArrayLike, rot_t: ArrayLike) -> NDArray: 
    """The time derivative of RotXYZ2GLocal, for the angles rot and their time derivatives rot_t; computed by RigidBodyMath::RotXYZ2Glocal_tTemplate of the C++ code."""
    ...
def AngularVelocity2RotXYZ_t(angularVelocity: ArrayLike, rotation: ArrayLike) -> NDArray: 
    """The time derivative of the Tait-Bryan angles rotation from the global angular velocity; a ValueError at the singularity, |cos(rotation[1])| < 1e-14; computed by RigidBodyMath::AngularVelocity2RotXYZ_t of the C++ code."""
    ...
def RotXYZ2EulerParameters(alpha: ArrayLike) -> NDArray: 
    """The 4 Euler parameters of the Tait-Bryan angles alpha, see [Henderson1977]; entry 0 is the scalar part; computed by RigidBodyMath::RotXYZ2EP of the C++ code."""
    ...
def RotationMatrix2RotZYZ(rotationMatrix: ArrayLike, flip: bool=False) -> NDArray: 
    """The Euler angles [Z, Y, Z] (in radians) of a rotation matrix, A = Az*Ay*Az; flip chooses the first angle in quadrant 2 or 3; computed by RigidBodyMath::RotationMatrix2RotZYZ of the C++ code."""
    ...
def RotationMatrixX(angleRad: float) -> NDArray: 
    """The rotation matrix of a rotation by angleRad (in radians) about the x-axis; computed by RigidBodyMath::RotationMatrixX of the C++ code."""
    ...
def RotationMatrixY(angleRad: float) -> NDArray: 
    """The rotation matrix of a rotation by angleRad (in radians) about the y-axis; computed by RigidBodyMath::RotationMatrixY of the C++ code."""
    ...
def RotationMatrixZ(angleRad: float) -> NDArray: 
    """The rotation matrix of a rotation by angleRad (in radians) about the z-axis; computed by RigidBodyMath::RotationMatrixZ of the C++ code."""
    ...
def RotationMatrix2D(angleRad: float) -> NDArray: 
    """The 2x2 rotation matrix of a rotation by angleRad (in radians) in the plane; computed by RotationMatrix2D of PyCUtilities.h of the C++ code."""
    ...
def PointVelocity(HT: HT, twist: Twist, localPoint: ArrayLike) -> NDArray: 
    r"""The velocity of a point fixed in the frame HT, given by its position localPoint in the frame, for the twist of the frame: $\vv + \tomega \times (\Rot\, \pv_{loc})$; computed by RigidBodyMath::PointVelocity of the C++ code."""
    ...
def LocalTwist(HT: HT, twist: Twist) -> Twist: 
    r"""The twist in the components of the frame HT: $[\Rot\tp \vv,\; \Rot\tp \tomega]$; computed by RigidBodyMath::LocalTwist of the C++ code."""
    ...
def RelativeTwist(HT0: HT, twist0: Twist, HT1: HT, twist1: Twist) -> Twist: 
    r"""The velocity of frame 1 relative to frame 0 in the components of frame 0, the time derivative of HT0.Relative(HT1): $[\Rot_0\tp (\vv_1 - \vv_0 - \tomega_0 \times (\pv_1 - \pv_0)),\; \Rot_0\tp (\tomega_1 - \tomega_0)]$; computed by RigidBodyMath::RelativeTwist of the C++ code."""
    ...

#stub information for class KinematicChain functions
class KinematicChain:
    """The KinematicChain is the kinematics of a serial or tree-like robot in C++: per link a joint type, the parent link, preHT (from the link frame of the parent to the joint frame, before the joint motion), localHT (from the joint frame after the joint motion to the link frame), mass, center of mass and inertia tensor in the link frame; the base HT, the tool HT relative to the frame of the last link, and gravity - the data of exudyn.robotics.Robot, whose GetKinematicChain() creates it.

    The joint frame of link i is JointHT_i = LinkHT_parent * preHT_i * HTjoint(q_i), its link frame LinkHT_i = JointHT_i * localHT_i
    Robot.JointHT, Robot.LinkHT, Robot.Jacobian, Robot.StaticTorques, Robot.InverseDynamics and Robot.InverseKinematicsAnalytic are the Python versions of the same algorithms.
    """
    def NumberOfLinks(self) -> int: 
        """The number of links."""
        ...
    def JointHT(self, q: ArrayLike) -> list[HT]: 
        """The global joint frames of all links, after the joint motion, for the joint coordinates q, a list of exu.HT; the Python version is Robot.JointHT."""
        ...
    def LinkHT(self, q: ArrayLike) -> list[HT]: 
        """The global link frames of all links for the joint coordinates q, a list of exu.HT; the Python version is Robot.LinkHT."""
        ...
    def ToolHT(self, q: ArrayLike) -> HT: 
        """The global frame of the tool, the link frame of the last link times the tool HT, for the joint coordinates q."""
        ...
    def Jacobian(self, q: ArrayLike, linkIndex: int=-1, localPosition: ArrayLike=None) -> NDArray: 
        """The 6 x n Jacobian of the point localPosition (None the origin), given in the link frame of link linkIndex (-1 the last link), for the joint coordinates q: rows 0 to 2 the velocity of the point, rows 3 to 5 the angular velocity of the link, per joint velocity; the columns of the joints not between the link and the base are zero; the Python version is Robot.Jacobian, which takes the joint frames and the global position."""
        ...
    def StaticTorques(self, q: ArrayLike) -> NDArray: 
        """The generalized forces of gravity on the joints for the joint coordinates q, the sum over the links j of J_j^T m_j g with the Jacobian J_j of the center of mass of link j, computed in one backward pass over the links (the mass and its first moment summed over the links after each joint); the joint torques that hold the robot are their negative; the Python version is Robot.StaticTorques."""
        ...
    def InverseDynamics(self, q: ArrayLike, q_t: ArrayLike, q_tt: ArrayLike) -> NDArray: 
        """The joint torques and forces that move the chain with the joint accelerations q_tt at the joint coordinates q and velocities q_t against gravity (#3276), M(q) q_tt + h(q, q_t) minus the generalized forces of gravity - at q_t = q_tt = 0 the negative of StaticTorques; by the recursive Newton-Euler algorithm, O(n), with the masses, COMs and inertias; the Python version is Robot.InverseDynamics."""
        ...
    def InverseKinematicsNumerical(self, HT: HT, qInitial: ArrayLike, weights: ArrayLike=None, tolerance: float=1e-10, maxIterations: int=100, restarts: int=0) -> tuple[NDArray, bool, int]: 
        """The numerical inverse kinematics by Levenberg-Marquardt: joint coordinates q with ToolHT(q) equal to HT (exu.HT or 4x4 matrix), starting from qInitial, for any serial chain (also with fewer or more than 6 joints); the error e is the position difference and the rotation vector of R_HT R(q)^T, multiplied by the 6 weights (None: ones; zeros for components that are free), the step (J^T J + lambda I) dq = J^T e with lambda adapted (divided by 10 after a step that lowers |e|, multiplied by 10 until one does); converged for |e| <= tolerance; restarts further starts from qInitial shifted by the fixed sequence pi (2 frac(k sqrt(p_i)) - 1) with the primes p_i for the revolute joints; returns (q, success, iterations), q of the last start if none converged; the Python version is Robot.InverseKinematicsNumerical."""
        ...
    def ArmConfiguration(self, q: ArrayLike) -> list[int]: 
        """The configuration [shoulder, elbow, wrist] of the arm at the joint coordinates q, which tells the solutions of InverseKinematicsAnalytic apart, each +1 or -1 and 0 in the singular configuration between them; from the joint axes omega_i at q, independent of the DH convention: with the wrist center W (the point of the axes 5 and 6; the tool position for 3 links) and the vectors a, b from axis 2 to axis 3 and from axis 3 to W (to axis 4 for the UR) normal to omega_2, shoulder the sign of (W - p_1).
        
        (omega_1 x omega_2), elbow of omega_3 . (a x b), wrist of omega_5 . (omega_4 x omega_6) (0 for 3 links); the Python version is Robot.ArmConfiguration
        """
        ...
    def InverseKinematicsAnalytic(self, HT: HT, qReference: ArrayLike=None, configuration: list[int]=None) -> NDArray: 
        """The analytic inverse kinematics: all joint coordinates q with ToolHT(q) equal to HT (exu.HT or 4x4 matrix), one solution per row, no rows if the pose cannot be reached; for revolute joints in series: 3 links with the axes 2 and 3 parallel (the position of the tool only, up to 4 solutions), 6 links with the axes 2 and 3 parallel and the axes 4, 5, 6 through one point (a spherical wrist: Puma560, KUKA, Staeubli; up to 8), 6 links with the axes 2, 3, 4 parallel and the axes 5 and 6 crossing (UR; up to 8), a ValueError for other robots; by the subproblems of Paden and Kahan on the product of exponentials, every solution checked by the forward kinematics; with qReference the angles nearest to it and the solutions sorted by their distance from it, the nearest first, else in [-pi, pi); an angle that is free in a singular configuration takes its value from qReference (or 0); with configuration [shoulder, elbow, wrist] of ArmConfiguration (each 1, -1, or 0 or None for any; e.g. ArmConfiguration(qReference)) only the solutions of this configuration and of its boundary; the Python version is Robot.InverseKinematicsAnalytic."""
        ...
    def __repr__(self) -> str: 
        """The string representation of the KinematicChain."""
        ...

#stub information for class ConvexShape functions
class ConvexShape:
    """A ConvexShape is a convex primitive in its local frame, for the distance of two shapes by Distance: a sphere about the origin, a capsule (a segment of the given length along the local z axis, centered, with the radius), a cylinder (along the local z axis, centered, with radius and length), a box (centered, with the edge lengths size along x, y, z), a triangle (3 points), the convex hull of points, or a truncated cone (centered along the local z axis, with radius and radius1 at its ends).

    Distance computes it by GJK and EPA, the same functions as the contact items in C++.
    """
    def ShapeType(self) -> str: 
        """The type of the shape, 'Sphere', 'Capsule', 'Cylinder', 'Box', 'Triangle' or 'Points'."""
        ...
    def BoundingRadius(self) -> float: 
        """The radius of a sphere about the origin of the local frame containing the shape."""
        ...
    def __repr__(self) -> str: 
        """The string representation of the ConvexShape."""
        ...

#stub information for class CollisionModel functions
class CollisionModel:
    """A CollisionModel is the collision check of a robot and its environment in C++: a KinematicChain with ConvexShape on its links and base, and obstacles; a link is not checked against its parent; Robot.GetCollisionModel builds it from the collision shapes of the links"""
    def AddLinkShape(self, linkIndex: int, shape: ConvexShape, HT: HT=None) -> None: 
        """Add a shape on link linkIndex (-1 the base) in the frame HT relative to the link frame; None for the link frame."""
        ...
    def AddObstacle(self, shape: ConvexShape, HT: HT=None) -> None: 
        """Add a shape fixed in the world, in the global frame HT."""
        ...
    def ExcludeLinkPair(self, link0: int, link1: int) -> None: 
        """The pair of links is not checked, in addition to each link and its parent; -1 the base."""
        ...
    def ExcludeCollidingPairs(self, q: ArrayLike, margin: float=0.) -> int: 
        """Exclude all pairs of links and base whose shapes are not farther than margin at the joint coordinates q, as the shapes of neighboring links usually overlap at any configuration; returns the number of shape pairs found."""
        ...
    def NumberOfShapes(self) -> int: 
        """The number of shapes on the links and the base and of obstacles."""
        ...
    def MinimumDistance(self, q: ArrayLike) -> float: 
        """The smallest signed distance over all checked pairs at the joint coordinates q, negative for a penetration."""
        ...
    def IsFree(self, q: ArrayLike, margin: float=0.) -> bool: 
        """True if all checked distances at the joint coordinates q are larger than margin."""
        ...
    def IsEdgeFree(self, q0: ArrayLike, q1: ArrayLike, margin: float=0., maxStep: float=0.02) -> bool: 
        """True if the straight motion in joint space from q0 to q1 is free, checked at steps of at most maxStep in any coordinate."""
        ...
    def __repr__(self) -> str: 
        """The string representation of the CollisionModel."""
        ...

#stub information for class Curve functions
class Curve:
    """A Curve is a curve in 3D of polynomial and screw segments, the curve of the curve markers in C++: segment i covers the curve parameter s in [sStart_i, sStart_i + length_i], from s = 0.

    It is given by a matrix with one row per segment, [type, length, data...] (rows padded with zeros): type 3 or 5 a cubic or quintic polynomial in Bernstein form, the n+1 control points of the position (3 values each), then the n+1 control points of the director; type 1 a screw segment, the position p0 (3 values), the rotation matrix R0 of its frame at the start (9 values, by rows) and the curvature vector omega in that frame (3 values), with the frame R(s) = R0 exp(s omega~) and the unit tangent R(s) e_x: a line for omega = 0, a circular arc for omega normal to e_x, a helix otherwise, exact
    The frame is [t, n, b]: the unit tangent t, the unit part n of the director normal to t, and b = t x n; for a screw segment R(s)
    The functions of exudyn.curves write the matrix
    A segment is evaluated at any s, also beyond its ends, where its polynomial or screw continues; the user of a curve keeps the segment and switches it with SwitchSegment.
    """
    def NumberOfSegments(self) -> int: 
        """The number of segments."""
        ...
    def Length(self) -> float: 
        """The curve parameter at the end of the curve, the sum of the lengths of the segments."""
        ...
    def SegmentRange(self, segment: int) -> tuple[float, float]: 
        """The curve parameters (sStart, sEnd) of the start and the end of a segment."""
        ...
    def FindSegment(self, s: float) -> int: 
        """The segment that contains the curve parameter s; the first or the last for s outside the curve."""
        ...
    def SwitchSegment(self, segment: int, s: float, hysteresis: float=0.) -> tuple[int, int]: 
        """The active segment after a converged step, as a joint or a contact switches it: the segment that contains s if s has left the segment by more than hysteresis, else segment; returns (segment, jumps), jumps the number of segments passed, 0 if it stays."""
        ...
    def Evaluate(self, segment: int, s: float) -> dict: 
        """The curve at s, evaluated with the given segment, also beyond its ends, as a dict: 'position' the 4 x 3 array of the position r and its derivatives r', r'', r''' by s, 'frame' the 3 x 3 rotation matrix of the columns t, n, b, 'frame_s' the 3 x 3 array of their derivatives by s (as columns), 'curvature' the curvature vector kappa with frame_s = Skew(kappa) frame, 'curvature_s' its derivative by s; a director parallel to the tangent raises a ValueError."""
        ...
    def Position(self, segment: int, s: float) -> NDArray: 
        """The position at s, evaluated with the given segment, without the frame."""
        ...
    def BoundingBox(self, segment: int) -> tuple[NDArray, NDArray]: 
        """The corners (pMin, pMax) of an axis-aligned box that contains the segment on its range: of a polynomial the box of its Bernstein control points, whose convex hull contains it; of a screw segment the cube with the edge length of the segment about its middle."""
        ...
    def JointJump(self, segment: int, derivative: int) -> float: 
        """The norm of the difference of the derivative of order derivative (0 to 3) of the position by s at the end of segment and the start of segment+1, which tells the continuity of the curve at their joint."""
        ...
    def ClosestPoint(self, point: ArrayLike, segment: int, s: float, tolerance: float=1e-12, maxIterations: int=20) -> tuple[int, float, int]: 
        """The point of the curve closest to point, started at segment and s (the result of the last call, for a point that moves): a Newton iteration on (r - point).
        
        r' = 0, the step limited to a quarter of the segment, continued into the neighbouring segment and stopped at the ends of the curve, converged when the step is below tolerance times the length of the segment; if it fails (the second derivative of the squared distance not positive, or not converged in maxIterations), it starts again from the closest of 9 points of the segment and of its neighbours; returns (segment, s, iterations), iterations -1 if it did not converge
        """
        ...
    def __repr__(self) -> str: 
        """The string representation of the Curve."""
        ...

#stub information for class Surface functions
class Surface:
    """A Surface is a surface in 3D of rectangular patches, the surface of the surface markers in C++: each patch maps (u, v) in [0, 1]^2 to a point.

    It is given by a matrix with one row per patch, [type, data...] (rows padded with zeros): type 1 a plane, the corner p0 and the edges a, b (3 values each), r = p0 + u a + v b; type 2 a part of a cylinder, the center c, the rotation matrix R0 (9 values, by rows) whose third column is the axis, the radius, the angles phi0, phi1, the heights z0, z1 and the orientation of the normal (1 outward, -1 inward), r = c + R0 [rho cos(phi), rho sin(phi), z] with phi from phi0 to phi1 along u and z from z0 to z1 along v; type 3 a part of an ellipsoid, the center c, R0, the semi-axes a, b, c, the longitudes phi0, phi1, the latitudes theta0, theta1 in [-pi/2, pi/2] and the orientation, r = c + R0 [a cos(theta) cos(phi), b cos(theta) sin(phi), c sin(theta)], a sphere for equal semi-axes; type 4 a Bezier patch, the degrees p and q in u and v (1 to 5) and the (p+1)(q+1) control points P_ij, i along u, j along v, in the order of the index i (q+1) + j; type 5 a Gregory triangle, the corners p0, p1, p2 (counterclockwise about the normal) and the unit normals n0, n1, n2 of the surface there, a smooth triangle through the corners with these normals, tangent plane continuous with the triangles of the same corners and normals at its edges, on the collapsed square xi = u (1 - v), eta = v along the edges 0-1 and 0-2
    The normal of a plane and of a Bezier patch is r_u x r_v normalized, so the order of u and v decides its side; of a Gregory triangle (p1 - p0) x (p2 - p0) decides it, also at the corner v = 1; of a cylinder and an ellipsoid it is the normal of the exact surface times the orientation, also at the poles, where r_u vanishes
    The functions of exudyn.surfaces write the matrix
    A patch is evaluated at any (u, v), also outside [0, 1]^2, where its map continues; the closest point stays on the patch.
    """
    def NumberOfPatches(self) -> int: 
        """The number of patches."""
        ...
    def Evaluate(self, patch: int, u: float, v: float) -> dict: 
        """The surface at (u, v) of a patch, also outside [0, 1]^2, as a dict: 'position' r, 'r_u', 'r_v' its derivatives by u and v, 'r_uu', 'r_uv', 'r_vv' the second derivatives, 'normal' the unit normal n, 'normal_u', 'normal_v' its derivatives by u and v; parallel tangents of a plane or Bezier patch, where the normal is not defined, raise a ValueError."""
        ...
    def Position(self, patch: int, u: float, v: float) -> NDArray: 
        """The position at (u, v) of a patch, without the derivatives."""
        ...
    def BoundingBox(self, patch: int) -> tuple[NDArray, NDArray]: 
        """The corners (pMin, pMax) of an axis-aligned box that contains the patch on [0, 1]^2: of a plane the box of its corners, of a Bezier patch the box of its control points, whose convex hull contains it, of a cylinder or ellipsoid patch the box of the corners of its box in the local frame, which follows its angular ranges."""
        ...
    def ClosestPoint(self, point: ArrayLike, patch: int, u: float=0.5, v: float=0.5, tolerance: float=1e-12, maxIterations: int=20) -> tuple[float, float, int]: 
        """The point of the patch closest to point, started at (u, v) (the result of the last call, for a point that moves): a Newton iteration on (r - point).
        
        r_u = 0 and (r - point) . r_v = 0, bounded to [0, 1]^2 (a parameter at a bound stays there while the distance decreases outward), the step limited to a quarter of the patch, converged when the step is below tolerance; a parameter on which r does not depend, at the pole of an ellipsoid, is kept; where the Hessian of the squared distance is not positive, far from the point, the Gauss-Newton matrix of the tangents replaces it; if it fails (both not positive, or not converged in maxIterations), it starts again from the closest of 9 x 9 points of the patch; returns (u, v, iterations), iterations -1 if it did not converge
        """
        ...
    def FindClosestPoint(self, point: ArrayLike, searchDistance: float) -> tuple[int, float, float, float]: 
        """The point of the surface closest to point, among the patches whose boxes are closer to point than searchDistance, each by ClosestPoint started in its middle; returns (patch, u, v, distance), or (-1, 0, 0, -1) if no box is in reach."""
        ...
    def __repr__(self) -> str: 
        """The string representation of the Surface."""
        ...
def Distance(shape0: ConvexShape, HT0: HT, shape1: ConvexShape, HT1: HT, analytic: bool=True) -> tuple[float, NDArray, NDArray, NDArray]: 
    """The signed distance of two ConvexShape in the frames HT0 and HT1 (exu.HT or 4x4 matrix) as a tuple (distance, point0, point1, normal): distance negative for a penetration (minus the penetration depth), point0 and point1 the closest points of the shapes (the deepest points of a penetration), normal the unit vector from shape 0 to shape 1, all global; by GJK on the cores (the sphere a point, the capsule a segment, their radii subtracted) and EPA where the cores overlap, to the rounding for spheres, capsules, boxes, triangles and points; a cylinder, whose curved side GJK and EPA approach slowly, is refined by alternating projections of the closest points (separated) and by moving shape 1 out along the normal (penetrating), to about 1e-12 of the size of the shapes when they are apart and 1e-7 within about 1e-6 of contact; with analytic=True a sphere and a cylinder by the closed formula."""
    ...
def SolidMeshNodalOutputs(positions: ArrayLike, elements: ArrayLike, displacementFields: ArrayLike, material: Any=None, outputVariableType: OutputVariableType=OutputVariableType.StressLocal, elementMaterials: ArrayLike=None, numberOfThreads: int=0) -> NDArray: 
    """The strains or stresses at the nodes of a mesh of solid elements of one type for many displacement fields, with the element formulas of ObjectSolidFEM and ObjectSolidElement in linear kinematics and the default integration rule of the type, at each node averaged over its elements of one material, the first of them in elementMaterials, as the stresses jump between materials; positions: n x 3; elements: rows of the node numbers of one element type in the order of Abaqus, 4 (Tet4, C3D4), 10 (Tet10, C3D10), 8 (Hex8, C3D8), 20 (Hex20, C3D20), 6 (Wedge6, C3D6), 15 (Wedge15, C3D15) or 5 (Pyramid5, C3D5); displacementFields: 3n x m, the fields as columns, x, y, z per node; material: a material item, e.g. MaterialSolidBasic, or its dict (None for strains), or a list of them with elementMaterials, the index of the material of each element; outputVariableType: StrainLocal or StressLocal; numberOfThreads: the threads over the fields, 0 for all cores; returns n x 6m, the six Voigt components (xx, yy, zz, yz, xz, xy) of field j in the columns 6j to 6j+5, the layout of the postprocessing modes of FEMmodel."""
    ...
def SolidMeshJacobians(positions: ArrayLike, elements: ArrayLike) -> tuple[NDArray, NDArray]: 
    """The Jacobian J = dX/d(xi, eta, zeta) of the reference positions of each element of a mesh of solid elements of one type, with the shape functions of ObjectSolidFEM and ObjectSolidElement, at the corners of the element - without the apex of Pyramid5, where det J = 0 for every pyramid - and at its centroid in natural coordinates, the corners first; positions: n x 3; elements: rows of the node numbers of one element type in the order of Abaqus, as for SolidMeshNodalOutputs; returns (determinants, scaledJacobians), each with one row per element and one column per point: det J, and the scaled Jacobian det J/(|J_0| |J_1| |J_2|) of the columns J_k of J, between -1 and 1 and independent of the size of the element, 0 for a zero column; det J > 0 for a positively oriented element, the corners in the order of Abaqus."""
    ...
def SolidShapeFunctions(numberOfNodes: int, localPosition: ArrayLike) -> tuple[NDArray, NDArray]: 
    """The shape functions of the solid elements of ObjectSolidFEM and ObjectSolidElement at the natural coordinates localPosition of an element of numberOfNodes nodes, 4 (Tet4), 10 (Tet10), 8 (Hex8), 20 (Hex20), 6 (Wedge6), 15 (Wedge15) or 5 (Pyramid5), in the node order of Abaqus; the natural coordinates (xi, eta, zeta) are those of the tetrahedron 0 <= xi, eta, zeta, xi + eta + zeta <= 1, of the hexahedron [-1, 1]^3, of the wedge the triangle (xi, eta) times zeta in [-1, 1], of the pyramid the hexahedron [-1, 1]^3 collapsed to the apex at zeta = 1; returns (N, dN), N the n shape functions, dN their derivatives by (xi, eta, zeta), n x 3."""
    ...
def SolidFaceShapeFunctions(numberOfNodes: int, localPosition: ArrayLike) -> tuple[NDArray, NDArray]: 
    """The shape functions of a face of a solid element at its natural coordinates localPosition = (xi, eta), for numberOfNodes 3 or 6 (the triangle, corners at (0,0), (1,0), (0,1)) or 4 or 8 (the bilinear and the serendipity quadrilateral, corners at (-1,-1), (1,-1), (1,1), (-1,1)), the mid nodes of the edges 0-1, 1-2, ...
    
    after the corners, as the rows of FEMmodel.GetSolidElementFaceNodes; returns (N, dN), N the n shape functions, dN their derivatives by (xi, eta), n x 2
    """
    ...
def SolidLocalPosition(nodePositions: ArrayLike, point: ArrayLike, tolerance: float=1e-13, maxIterations: int=30) -> tuple: 
    """The natural coordinates of SolidShapeFunctions of a point in a solid element given by its node positions (n x 3, n nodes in the order of Abaqus), the inverse of the map x = sum_i N_i x_i: Newton from the centroid of the element, converged when the distance of the mapped point from point is below tolerance times the size of the element (the largest distance of a node from the first); nodePositions may also be m x n x 3, m elements of one type at once; returns for one element (localPosition, depth, iterations), for m elements the arrays of them: depth the smallest distance of localPosition from the faces of the element, in the barycentric coordinates of the triangles and tetrahedra and in the coordinates on [-1, 1] halved, negative outside the element; iterations the Newton iterations, -1 if not converged in maxIterations or the Jacobian singular (an element turned inside out, or a point far outside)."""
    ...
def SolidFaceClosestPoint(nodePositions: ArrayLike, point: ArrayLike, tolerance: float=1e-13, maxIterations: int=30) -> tuple: 
    """The point of a face of SolidFaceShapeFunctions (n x 3 node positions, n = 3, 4, 6 or 8) closest to point: Gauss-Newton from the centre of the face, each step moved into the face, converged when the step of the natural coordinates is below tolerance; nodePositions may also be m x n x 3, m faces of one size at once; returns for one face (localPosition, distance, iterations), for m faces the arrays of them: localPosition (xi, eta) of the face point, distance its distance from point, iterations -1 if not converged in maxIterations."""
    ...

#stub information for class SolidMeshEvaluator functions
class SolidMeshEvaluator:
    """A SolidMeshEvaluator evaluates the element formulas of ObjectSolidFEM and ObjectSolidElement on a mesh of solid elements of one type without a system and without a time integration: geometrically nonlinear (total Lagrangian), elastic, at rest - no damping, no temperature; the reference data of the elements are computed once, every function is stateless.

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
        """The derivative d/de K_T(u + e v) at e = 0 of the tangent stiffness at the displacements u in the direction v, as CSR arrays (data, indices, indptr); by the central difference of the element tangents with e max|v| = 1e-4 of the largest extent of the positions: exact to round-off for St.
        
        Venant-Kirchhoff (MaterialSolidBasic), whose tangent is quadratic in u, of the order e^2 for the other laws
        """
        ...
    def GeometricStiffness(self, stress: ArrayLike) -> tuple[NDArray, NDArray, NDArray]: 
        """The geometric stiffness K_G of a given stress, the part sum_g w_g (dN_i/dX.
        
        S_g dN_j/dX) I_3 of the tangent stiffness, with the second Piola-Kirchhoff stress S_g of each integration point, as CSR arrays (data, indices, indptr); stress: one row of 6 values (Voigt: xx, yy, zz, yz, xz, xy) per integration point, the points of element 0 first, the layout of IntegrationPointStresses and of initialStress of ObjectSolidFEM
        """
        ...
    def IntegrationPointStresses(self, u: ArrayLike) -> NDArray: 
        """The second Piola-Kirchhoff stress (Voigt: xx, yy, zz, yz, xz, xy) at the integration points of the displacements u, one row per point, the points of element 0 first: the stress of GeometricStiffness, the StressLocal of the points of ObjectSolidFEM."""
        ...
    def IntegrationPointPositions(self) -> NDArray: 
        """The reference positions of the integration points, one row of 3 per point, the points of element 0 first."""
        ...
    def ProjectedElementForces(self, Psi: ArrayLike, Q: ArrayLike) -> NDArray: 
        """The element forces projected on a basis, Psi_e^T f_e(Psi_e q_s) of each element e and snapshot s, Psi_e the rows of the basis Psi (3n x m) of the nodes of the element, q_s the columns of Q (m x N_s); returns nElements x (N_s m), row e the m values of snapshot 0, then of snapshot 1, ...; summed over the elements, Psi^T f(Psi q_s)."""
        ...
    def StrainEnergy(self, u: ArrayLike) -> float: 
        """The strain energy of the displacements u, whose gradient is InternalForces(u)."""
        ...
    def __repr__(self) -> str: 
        """The string representation of the SolidMeshEvaluator."""
        ...
