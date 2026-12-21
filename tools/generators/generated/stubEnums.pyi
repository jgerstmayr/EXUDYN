
class AccessFunctionType(Enum):
    """The enumeration type AccessFunctionType lists the access functions (jacobians) an object provides for markers, as bits; its values share the bits of MarkerType.

    A marker can be attached to an object only if the object provides the access function the marker needs.
    """
    _None = int
    """no access function"""
    TranslationalVelocity_qt = int
    """for application of forces, position constraints"""
    AngularVelocity_qt = int
    """for application of torques, rotational constraints"""
    Coordinate_q = int
    """for application of generalized forces"""
    DisplacementLineIntegral_q = int
    """for line loads"""
    DisplacementSurfaceIntegral_q = int
    """for surface loads"""
    DisplacementVolumeIntegral_q = int
    """for distributed (body-volume) loads"""
    DisplacementMassIntegral_q = int
    """for distributed (body-mass) loads"""
    DisplacementSurfaceNormalIntegral_q = int
    """for surface loads; pressure acts normal to the surface"""
    SuperElement = int
    """for super elements, using TranslationalVelocity_qt and AngularVelocity_qt"""
    KinematicTree = int
    """for KinematicTree, using TranslationalVelocity_qt and AngularVelocity_qt"""
    OwnMarkersOnly = int
    """the access functions serve only the object's own markers (super element or kinematic tree markers); the general body markers are refused"""
    JacobianTtimesVector_q = int
    """derivative of jacobian^T times vector (provided in markerData.vectorValue)"""

class ComputeItemType(Enum):
    """The enumeration type ComputeItemType selects what mbs.ComputeItem(itemIndex, what, ...) computes for an item at the current state of the system; matrices and vectors refer to the coordinates of the item (its local-to-global ODE2 coordinates, mbs.systemData.GetObjectLTGODE2, or the coordinates of the node); for a marker, those of its objects or nodes, for MarkerSuperElementPosition and MarkerSuperElementRigid on a superelement whose mesh nodes are nodes those of its reference frame and mesh nodes."""
    PositionJacobian = int
    """the position Jacobian, d(velocity)/d(q_t): of a body at localPosition, of a node, of a marker"""
    RotationJacobian = int
    """the rotation Jacobian, d(angular velocity)/d(q_t), global: of a body at localPosition, of a node, of a rigid marker"""
    JacobianTTimesVectorDerivative = int
    """the derivative of the transposed Jacobian times a vector by the coordinates: of a body at localPosition and of a marker, d(J_pos^T f + J_rot^T tau)/dq with vector = [f, tau] (6 values); of a node, d(J_rot^T tau)/dq with vector = tau (3 values); an empty matrix where it is zero"""
    MassWeightedPositionJacobian = int
    """the integral of the density times the position Jacobian over a body, as the mass-proportional load uses it"""
    ODE2LHS = int
    """the left-hand side of the second order equations of an object - a body, or the forces of a connector projected on its markers -, with the sign of ComputeODE2LHS"""
    MassMatrix = int
    """the mass matrix of a body"""
    AlgebraicEquations = int
    """the algebraic equations of a constraint, of a body or of a node with algebraic equations (Euler parameters), at position level"""
    ConstraintJacobian = int
    """the Jacobian of the algebraic equations by the ODE2 coordinates (by the velocities for a constraint at velocity level)"""
    ReactionForces = int
    """the reaction forces C_q^T lambda of a constraint, with the current Lagrange multipliers"""
    Kinematics = int
    """the marker data of a marker, without Jacobians, as a dict: position, velocity, rotationMatrix and angularVelocityLocal where the marker has an orientation, value and value_t for a coordinate marker"""
    CoordinateJacobian = int
    """the Jacobian of a coordinate marker by the coordinates it acts on"""
    JacobianODE2 = int
    """the analytic Jacobian d(ODE2LHS)/dq of a body or connector, where it has one - the one the solver uses; for the others, NumericalJacobian of ODE2LHS"""
    JacobianODE2_t = int
    """the analytic Jacobian d(ODE2LHS)/dq_t of a body or connector, where it has one"""
    AlgebraicEquations_t = int
    """the algebraic equations at velocity level, as with useIndex2Constraints: the time derivative of a position-level constraint, the equations of a velocity-level constraint; of a constraint, a body or a node with algebraic equations"""
    ConstraintDrift = int
    """the drift of the position-level constraints: AlgebraicEquations, zero for the equations of a velocity-level constraint (rolling disc, velocityLevel=True), as the solver checks it with checkConstraintDrift"""

class ConfigurationType(Enum):
    """The enumeration type  ConfigurationType is used for selecting a configuration for reading or writing information to the module.

    Specifically, the ConfigurationType.Current configuration is usually used at the end of a solution process, to obtain result values, or the ConfigurationType.Initial is used to set initial values for a solution process.
    """
    _None = int
    """no configuration; usually not valid, but may be used, e.g., if no configurationType is required"""
    Initial = int
    """initial configuration prior to static or dynamic solver; is computed during mbs.Assemble() or AssembleInitializeSystemCoordinates()"""
    Current = int
    """current configuration during and at the end of the computation of a step (static or dynamic)"""
    Reference = int
    """configuration used to define deformable bodies (reference configuration for finite elements) or joints (configuration for which some joints are defined)"""
    StartOfStep = int
    """during computation, this refers to the solution at the start of the step = end of last step, to which the solver falls back if convergence fails"""
    Visualization = int
    """this is a state completely de-coupled from computation, used for visualization: the state drawn last by a running renderer, the end state after a solve without a running renderer, or a state written by the user, e.g. with SetSolutionState"""
    EndOfEnumList = int
    """this marks the end of the list, usually not important to the user"""

class ContactImpactModel(Enum):
    """The enumeration type ContactImpactModel selects the impact model of the penalty contacts (ObjectContactCoordinate, ObjectContactSphereSphere, ObjectContactSphereTriangle, ...) and of the limit stops and the backlash of ObjectConnectorCoordinateSpringDamperExt, the parameter impactModel; the integers 0, 1 and 2 are accepted for it as well.

    In all models the linear contactDamping is added, if it is not zero.
    """
    Linear = int
    """the linear model: the contact stiffness and only the linear contactDamping"""
    HuntCrossley = int
    """the model of Hunt and Crossley: a damping proportional to the penetration, from the restitution coefficient and the impact velocity"""
    GonthierCarvalhoMartins = int
    """the mixed model of Gonthier et al. and Carvalho and Martins, much more accurate for the coefficient of restitution in the full range (0, 1]"""

class ContactPrimitiveType(Enum):
    """The enumeration type ContactPrimitiveType selects the shape of marker 0 of ObjectContactPrimitiveConvex, the parameter primitiveType; the integers 0 to 3 are accepted for it as well."""
    Sphere = int
    """a sphere of the radius"""
    Capsule = int
    """a capsule: the radius and the length between the centers of its half spheres"""
    Cylinder = int
    """a finite cylinder of the radius and the length"""
    Cone = int
    """a truncated cone with the length, the radius at -length/2 and radius1 at +length/2"""

class ContactTypeIndex(Enum):
    """The enumeration type  ContactTypeIndex is used in GeneralContact to select specific contact items, such as spheres, ANCFCable or triangle items."""
    IndexSpheresMarkerBased = int
    """spheres attached to markers"""
    IndexANCFCable2D = int
    """ANCFCable2D contact items"""
    IndexTrigsRigidBodyBased = int
    """triangles attached to rigid body (or rigid body marker)"""
    IndexEndOfEnumList = int
    """signals end of list"""

class CrossSectionType(Enum):
    """The enumeration type  CrossSectionType is used for defining beam cross section types.

    The values are bits; | and & combine them into an int, as in C++.
    """
    def __or__(self, other: CrossSectionType | int) -> int: ...
    def __ror__(self, other: CrossSectionType | int) -> int: ...
    def __and__(self, other: CrossSectionType | int) -> int: ...
    def __rand__(self, other: CrossSectionType | int) -> int: ...
    Polygon = int
    """cross section profile defined by polygon"""
    Circular = int
    """cross section is circle or elliptic"""
    Tube = int
    """cross section is a circular tube: the outer radius crossSectionRadiusY, the inner radius innerRadius"""

class DistributedLoadType(Enum):
    """The enumeration type DistributedLoadType selects the field of LoadDistributed, the parameter distributedLoadType; the integers 0 to 3 are accepted for it as well."""
    Acceleration = int
    """a constant acceleration, the force density rho a; parameters = [ax, ay, az]"""
    Centrifugal = int
    """the centrifugal field of a rotation about an axis, the force density -rho omega x (omega x (x - xA)); parameters = [xA, omega], the point xA on the axis and the angular velocity vector omega"""
    UserFunction = int
    """the field of loadUserFunction"""
    FrameMotion = int
    """the inertia forces of a body described in a moving frame, the force density -rho (aA + omega_t x r + omega x (omega x r) + 2 omega x v) with r = x - xA; parameters = [xA, omega, omega_t, aA], the point xA of the frame, the angular velocity omega and the angular acceleration omega_t of the frame and the acceleration aA of the point xA, all in the frame"""

class DynamicSolverType(Enum):
    """The enumeration type  DynamicSolverType is used for selecting dynamic solvers for simulation."""
    GeneralizedAlpha = int
    """an implicit solver for index 3 problems; intended to be used for solving directly the index 3 constraints using the spectralRadius sufficiently small (usually 0.5 .. 1)"""
    TrapezoidalIndex2 = int
    """an implicit solver for index 3 problems with index2 reduction; uses generalized alpha solver with settings for Newmark with index2 reduction"""
    ExplicitEuler = int
    """an explicit 1st order solver (generally not compatible with constraints)"""
    ExplicitMidpoint = int
    """an explicit 2nd order solver (generally not compatible with constraints)"""
    RK33 = int
    """an explicit 3 stage 3rd order Runge-Kutta method, aka 'Heun third order'; (generally not compatible with constraints)"""
    RK44 = int
    """an explicit 4 stage 4th order Runge-Kutta method, aka 'classical Runge Kutta' (generally not compatible with constraints), compatible with Lie group integration and elimination of CoordinateConstraints"""
    RK67 = int
    """an explicit 7 stage 6th order Runge-Kutta method, see 'On Runge-Kutta Processes of High Order', J. C. Butcher, J. Austr Math Soc 4, (1964); can be used for very accurate (reference) solutions, but without step size control!"""
    ODE23 = int
    """an explicit Runge Kutta method with automatic step size selection with 3rd order of accuracy and 2nd order error estimation, see Bogacki and Shampine, 1989; also known as ODE23 in MATLAB"""
    DOPRI5 = int
    """an explicit Runge Kutta method with automatic step size selection with 5th order of accuracy and 4th order error estimation, see  Dormand and Prince, 'A Family of Embedded Runge-Kutta Formulae.', J. Comp. Appl. Math. 6, 1980"""
    DVERK6 = int
    """[NOT IMPLEMENTED YET] an explicit Runge Kutta solver of 6th order with 5th order error estimation; includes adaptive step selection"""
    VelocityVerlet = int
    """a special explicit time integration scheme, the 'velocity Verlet' method (similar to leap frog method), with second order accuracy for conservative second order differential equations and first order if forces depend on velocities (damping, gyroscopic terms), often used for particle dynamics and contact; implementation uses Explicit Euler for ODE1 equations"""
    TrapezoidalGGL = int
    """an implicit solver for index 3 problems: the trapezoidal rule with the constraints and the velocity constraints at the end of the step, the positions moved onto the constraints by a second multiplier (GGL stabilization); order 2, without numerical damping; automatic step size by the error of the embedded trapezoidal solution"""
    LobattoIIIA4 = int
    """an implicit Runge-Kutta solver for index 3 problems: Lobatto IIIA with three stages (start, middle, end of the step), the constraints and the velocity constraints at the end of the step; order 4 in positions and velocities, without numerical damping; automatic step size by an error estimate of the order of the method"""
    LobattoIIIC4GGL = int
    """an implicit Runge-Kutta solver for index 3 problems: Lobatto IIIC with three implicit stages, the constraints and velocity constraints at each stage with the GGL stabilization; order 4 in positions and velocities, L-stable (damps fast modes); automatic step size as LobattoIIIA4"""
    Radau3 = int
    """an implicit Runge-Kutta solver for index 3 problems: Radau IIA with the stages at 1/3 and the end of the step, the constraints as LobattoIIIA4; order 3, L-stable; automatic step size as LobattoIIIA4"""
    Radau5 = int
    """an implicit Runge-Kutta solver for index 3 problems: Radau IIA with three stages at (4 - sqrt 6)/10, (4 + sqrt 6)/10 and the end of the step, the constraints as LobattoIIIA4; order 5 in positions and velocities, L-stable; automatic step size as LobattoIIIA4"""

class InspectType(Enum):
    """The enumeration type InspectType selects what mbs.Inspect(itemIndex, what) reports about an item; each answer is a list of the enumeration types Exudyn exports, the flags of C++ split into their single members."""
    OutputVariables = int
    """the output variables of an object, node or marker (OutputVariableType), with its current parameters: the energies only where they can be computed"""
    ObjectType = int
    """the type flags of an object (ObjectType): Body, Connector, Constraint, SuperElement, ..."""
    NodeType = int
    """the types a node provides (NodeType): Position, Orientation, RotationEulerParameters, ..."""
    RequestedNodeTypes = int
    """for each node of an object, the node types it requests (NodeType), all of them; for the node of a node marker, a list of requirements, each a list of alternatives of which the node provides one - [[NodeType.Position, NodeType.Position2D]] for MarkerNodePosition"""
    MarkerType = int
    """the types a marker provides (MarkerType)"""
    RequestedMarkerTypes = int
    """for each marker of a connector, constraint or load, the marker types it requests (MarkerType)"""
    AccessFunctions = int
    """the access functions a body offers (AccessFunctionType), which decide the body markers it takes"""

class ItemType(Enum):
    """The enumeration type  ItemType is used for defining types of indices, e.g., in render window and will be also used in item dictionaries in future."""
    _None = int
    """item has no type"""
    Node = int
    """item or index is of type Node"""
    Object = int
    """item or index is of type Object"""
    Marker = int
    """item or index is of type Marker"""
    Load = int
    """item or index is of type Load"""
    Sensor = int
    """item or index is of type Sensor"""

class JointType(Enum):
    """The enumeration type  JointType is used for defining joint types, used in KinematicTree."""
    _None = int
    """node has no type"""
    RevoluteX = int
    """revolute joint type with rotation around local X axis"""
    RevoluteY = int
    """revolute joint type with rotation around local Y axis"""
    RevoluteZ = int
    """revolute joint type with rotation around local Z axis"""
    PrismaticX = int
    """prismatic joint type with translation along local X axis"""
    PrismaticY = int
    """prismatic joint type with translation along local Y axis"""
    PrismaticZ = int
    """prismatic joint type with translation along local Z axis"""

class JournalBearingFilm(Enum):
    """The enumeration type JournalBearingFilm selects the region of the oil film of ObjectJournalBearing over which the pressure is integrated, the parameter filmBoundary; the integers 0 and 1 are accepted for it as well."""
    FixedPiFilm = int
    """the pressure over the half of the circumference from the largest gap in the direction of rotation, whatever the rate of the eccentricity, after Flores et al. (2009): exact in the steady state, but a pure squeeze motion gets a tangential force and the wrong radial force"""
    ZeroPressure = int
    """the positive pressure only, between the two angles where it vanishes, which move with the rate of the eccentricity: the same steady state as FixedPiFilm, and the exact force of a squeeze motion"""

class JournalBearingModel(Enum):
    """The enumeration type JournalBearingModel selects the model of the oil film of ObjectJournalBearing, the parameter bearingModel; the integers 0 and 1 are accepted for it as well."""
    Short = int
    """the infinitely short bearing of Ocvirk, for a length/diameter ratio below about 0.5"""
    Long = int
    """the infinitely long bearing of Sommerfeld, with the half-film (Guembel) condition"""

class KeyCode(Enum):
    """The enumeration type  KeyCode is used for special key codes in keyPressUserFunction."""
    SPACE = int
    """space key"""
    ENTER = int
    """enter (return) key"""
    TAB = int
    """"""
    BACKSPACE = int
    """"""
    RIGHT = int
    """cursor right"""
    LEFT = int
    """cursor left"""
    DOWN = int
    """cursor down"""
    UP = int
    """cursor up"""
    F1 = int
    """function key F1"""
    F2 = int
    """function key F2"""
    F3 = int
    """function key F3"""
    F4 = int
    """function key F4"""
    F5 = int
    """function key F5"""
    F6 = int
    """function key F6"""
    F7 = int
    """function key F7"""
    F8 = int
    """function key F8"""
    F9 = int
    """function key F9"""
    F10 = int
    """function key F10"""

class LinearSolverType(Enum):
    """The enumeration type  LinearSolverType is used for selecting linear solver types, which are dense or sparse solvers.

    The values are bits; | and & combine them into an int, as in C++.
    """
    def __or__(self, other: LinearSolverType | int) -> int: ...
    def __ror__(self, other: LinearSolverType | int) -> int: ...
    def __and__(self, other: LinearSolverType | int) -> int: ...
    def __rand__(self, other: LinearSolverType | int) -> int: ...
    _None = int
    """no value; used, e.g., if no solver is selected"""
    EXUdense = int
    """use dense matrices and according solvers for densly populated matrices (usually the CPU time grows cubically with the number of unknowns)"""
    EigenSparse = int
    """use sparse matrices and according solvers; additional overhead for very small multibody systems; specifically, memory allocation is performed during a factorization process"""
    EigenSparseSymmetric = int
    """use sparse matrices and according solvers; NOTE: this is the symmetric mode, which assumes symmetric system matrices; this is EXPERIMENTAL and should only be used of user knows that the system matrices are (nearly) symmetric; does not work with scaled GeneralizedAlpha matrices; does not work with constraints, as it must be symmetric positive definite"""
    EigenDense = int
    """use Eigen's LU factorization with partial pivoting (faster than EXUdense) or full pivot (if linearSolver.ignoreSingularJacobian=True; is much slower, but can resolve overdetermined and underdetermined problems!); NOTE: in the default partial pivoting mode a singular matrix is NOT detected - Eigen provides no invertibility check there - so the solver continues with an undefined result instead of reporting a singular jacobian; use EXUdense or EigenSparse if that must be reported, or full pivot (ignoreSingularJacobian=True), which resolves the singular system by least squares on purpose"""
    PardisoMKL = int
    """use sparse matrices as EigenSparse, factorized and solved by Intel MKL PARDISO, which the user installs into the Python environment (pip install mkl, or conda install mkl; x86-64 only) and which Exudyn loads at run time; faster than EigenSparse for frequent factorizations of large systems (full Newton, contact), slower in the back-substitution; the residual is checked after the first factorization of a pattern and periodically, and a failure falls back to SparseLU with a warning; exudyn.special.solver.PardisoInfo() tells whether MKL is found, and exudyn.special.solver holds the settings; EXPERIMENTAL"""

class MarkerRotationMode(Enum):
    """The enumeration type MarkerRotationMode selects how MarkerSuperElementRigid computes the rotation of its mesh nodes, the parameter rotationMode; the integers 0 to 2 are accepted for it as well."""
    Standard = int
    """DEPRECATED (since 1.13.796, removed in 2029): use Alternative, or BestFit for large rotations of the interface. the displacements weighted by the squared distances of the nodes; half the bending rotation of a flat face"""
    Alternative = int
    """the rotation vector of the displacements weighted by the inertia of the node set, as a rotation by the exponential map; for bodies with a reference frame such as ObjectFFRFreducedOrder, where the interface turns little relative to the frame"""
    BestFit = int
    """the best-fit rotation of the nodes, the rotation of the polar decomposition of their weighted positions; for large rotations of the interface on superelements without a reference frame such as ObjectSolidFEM"""

class MarkerType(Enum):
    """The enumeration type MarkerType lists the properties of a marker as bits; a connector or load requests a combination of them (GetRequestedMarkerType), which the marker type must contain.

    The values are bits; | and & combine them into an int, as in C++.
    """
    def __or__(self, other: MarkerType | int) -> int: ...
    def __ror__(self, other: MarkerType | int) -> int: ...
    def __and__(self, other: MarkerType | int) -> int: ...
    def __rand__(self, other: MarkerType | int) -> int: ...
    _None = int
    """no type is used"""
    Body = int
    """marker is attached to a body (must also be Object)"""
    Node = int
    """marker is attached to a node"""
    Object = int
    """marker is attached to an object"""
    SuperElement = int
    """marker only applicable to super elements; accesses (virtual) nodes of super elements"""
    KinematicTree = int
    """marker only applicable to KinematicTree; accesses (virtual) nodes of KinematicTree"""
    Position = int
    """can measure position, apply distance constraint"""
    Orientation = int
    """can measure rotation, apply general rigid body constraint (if Position is set)"""
    Coordinate = int
    """access any coordinate (always available)"""
    Coordinates = int
    """access all coordinates (always available)"""
    BodyLine = int
    """line load (vector load applied to line)"""
    BodySurface = int
    """surface load / connector (e.g. for revolute joint with FE-mesh)"""
    BodyVolume = int
    """volume load, usually gravity"""
    BodyMass = int
    """mass proportional load, usually gravity"""
    BodySurfaceNormal = int
    """surface pressure (uses scalar load)"""
    MultiNodal = int
    """multinodal marker uses a weighting matrix to transform node values into the marker value"""
    ReducedCoordinates = int
    """marker uses reduced (modal) coordinates of a super element"""
    ODE1 = int
    """marker addresses ODE1 coordinate(s) (standard is ODE2)"""
    JacobianDerivativeNonZero = int
    """the derivative of the marker jacobian is non-zero (e.g. for rotations)"""
    JacobianDerivativeAvailable = int
    """the derivative of the marker jacobian is implemented"""
    HasPostNewton = int
    """the PostNewton function has to be called"""
    Beam2DShape = int
    """access to 2D beam shape"""
    Beam3DShape = int
    """access to 3D beam shape"""
    Curve = int
    """a curve with the curve parameter s, evaluated by ComputeCurveData (MarkerRigidCurve)"""
    Surface = int
    """a surface of patches with the parameters (u, v), evaluated by ComputeSurfaceData (MarkerRigidSurface)"""
    UserType0 = int
    """a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value"""
    UserType1 = int
    """a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value"""
    UserType2 = int
    """a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value"""
    UserType3 = int
    """a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value"""

class NodeType(Enum):
    """The enumeration type  NodeType is used for defining node types for 3D rigid bodies.

    The values are bits; | and & combine them into an int, as in C++.
    """
    def __or__(self, other: NodeType | int) -> int: ...
    def __ror__(self, other: NodeType | int) -> int: ...
    def __and__(self, other: NodeType | int) -> int: ...
    def __rand__(self, other: NodeType | int) -> int: ...
    _None = int
    """node has no type"""
    Ground = int
    """ground node"""
    Position2D = int
    """2D position node"""
    Orientation2D = int
    """node with 2D rotation"""
    Point2DSlope1 = int
    """2D node with 1 slope vector"""
    Position = int
    """3D position node"""
    Orientation = int
    """3D orientation node"""
    RigidBody = int
    """node that can be used for rigid bodies"""
    RotationEulerParameters = int
    """node with 3D orientations that are modelled with Euler parameters (unit quaternions)"""
    RotationRxyz = int
    """node with 3D orientations that are modelled with Tait-Bryan angles"""
    RotationRotationVector = int
    """node with 3D orientations that are modelled with the rotation vector"""
    LieGroupWithDirectUpdate = int
    """node to be solved with Lie group methods, without data coordinates"""
    GenericODE2 = int
    """node with general ODE2 variables"""
    GenericODE1 = int
    """node with general ODE1 variables"""
    GenericAE = int
    """node with general algebraic variables"""
    GenericData = int
    """node with general data variables"""
    PointSlope1 = int
    """node with 1 slope vector"""
    PointSlope12 = int
    """node with 2 slope vectors in x and y direction"""
    PointSlope23 = int
    """node with 2 slope vectors in y and z direction"""
    UserType0 = int
    """a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value"""
    UserType1 = int
    """a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value"""
    UserType2 = int
    """a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value"""
    UserType3 = int
    """a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value"""

class OutputVariableType(Enum):
    """The enumeration type  OutputVariableType is used for selecting output values, e.g., for GetObjectOutput(...) or for selecting variables for contour plot.

    Available output variables and the interpreation of the output variable can be found at the object definitions.

    The OutputVariableType does not provide information about the size of the output variable, which can be either scalar or a list (vector)
    For vector output quantities, the contour plot option offers an additional parameter for selection of the component of the OutputVariableType
    The components are usually out of {0,1,2}, representing {x,y,z} components (e.g., of displacements, velocities, ...), or {0,1,2,3,4,5} representing {xx,yy,zz,yz,xz,xy} components (e.g., of strain or stress)
    In order to compute a norm, chose component=-1, which will result in the quadratic norm for other vectors and to a norm specified for stresses (if no norm is defined for an outputVariable, it does not compute anything) The values are bits; | and & combine them into an int, as in C++.
    """
    def __or__(self, other: OutputVariableType | int) -> int: ...
    def __ror__(self, other: OutputVariableType | int) -> int: ...
    def __and__(self, other: OutputVariableType | int) -> int: ...
    def __rand__(self, other: OutputVariableType | int) -> int: ...
    _None = int
    """no value; used, e.g., to select no output variable in contour plot"""
    Distance = int
    """e.g., measure distance in spring damper connector"""
    Position = int
    """measure 3D position, e.g., of node or body"""
    Displacement = int
    """measure displacement; usually difference between current position and reference position"""
    DisplacementLocal = int
    """measure local displacement, e.g., in local joint coordinates"""
    Velocity = int
    """measure (translational) velocity of node or object"""
    VelocityLocal = int
    """measure local (translational) velocity, e.g., in local body or joint coordinates"""
    Acceleration = int
    """measure (translational) acceleration of node or object"""
    AccelerationLocal = int
    """measure (translational) acceleration of node or object in local coordinates"""
    RotationMatrix = int
    """measure rotation matrix of rigid body node or object"""
    Rotation = int
    """measure, e.g., scalar rotation of 2D body, Euler angles of a 3D object or rotation within a joint; the Tait-Bryan angles (xyz) of a 3D rotation are unique for a rotation about x or z up to plus/minus 180 degrees and about y up to plus/minus 90 degrees, where they are singular; for larger rotations see RotationVector"""
    AngularVelocity = int
    """measure angular velocity of node or object"""
    AngularVelocityLocal = int
    """measure local (body-fixed) angular velocity of node or object"""
    AngularAcceleration = int
    """measure angular acceleration of node or object"""
    AngularAccelerationLocal = int
    """measure angular acceleration of node or object in local coordinates"""
    CoordinatesTotal = int
    """measure the total coordinates (including reference configuration) of a node or object; otherwise the same as Coordinates"""
    Coordinates = int
    """measure the coordinates of a node or object; coordinates just contain displacements, but not the reference (position or rotation) values - see also definition of respective nodes or objects"""
    Coordinates_t = int
    """measure the time derivative of coordinates (= velocity coordinates) of a node or object"""
    Coordinates_tt = int
    """measure the second time derivative of coordinates (= acceleration coordinates) of a node or object"""
    SlidingCoordinate = int
    """measure sliding coordinate in sliding joint"""
    Director1 = int
    """measure a director (e.g., of a rigid body frame), or a slope vector in local 1 or x-direction"""
    Director2 = int
    """measure a director (e.g., of a rigid body frame), or a slope vector in local 2 or y-direction"""
    Director3 = int
    """measure a director (e.g., of a rigid body frame), or a slope vector in local 3 or z-direction"""
    Force = int
    """measure global force, e.g., in joint or beam (resultant force), or generalized forces; see description of according object"""
    ForceLocal = int
    """measure local force, e.g., in joint or beam (resultant force)"""
    Torque = int
    """measure torque, e.g., in joint or beam (resultant couple/moment)"""
    TorqueLocal = int
    """measure local torque, e.g., in joint or beam (resultant couple/moment)"""
    Strain = int
    """measure global strain, e.g., the Euler-Almansi strain of a solid finite element in global coordinates"""
    Stress = int
    """measure global stress, e.g., the Cauchy stress of a solid finite element in global coordinates; choosing component==-1 will result in the computation of the Mises stress"""
    StrainLocal = int
    """measure local strain, e.g., axial strain in cross section frame of beam or Green-Lagrange strain"""
    StressLocal = int
    """measure local stress, e.g., axial stress in cross section frame of beam or Second Piola-Kirchoff stress; choosing component==-1 will result in the computation of the Mises stress"""
    StrainPlasticLocal = int
    """measure the plastic part of a local strain, e.g., the plastic Green-Lagrange strain of a solid finite element with plasticity, as StrainLocal; choosing component==-1 will result in the equivalent strain"""
    Temperature = int
    """measure the temperature, e.g., the prescribed temperature of a solid finite element at a local position or a mesh node"""
    HistoryLocal = int
    """measure the history variables of a material law, e.g., those of MaterialSolidUser at the integration points of a solid finite element, at a local position or a mesh node; the component chooses one of them"""
    CurvatureLocal = int
    """measure local curvature; may be scalar or vectorial: twist and curvature of beam in cross section frame"""
    ConstraintEquation = int
    """evaluates constraint equation (=current deviation or drift of constraint equation)"""
    KineticEnergy = int
    """measure kinetic energy of a body, position independent"""
    PotentialEnergy = int
    """measure potential (=elastic) energy of a body or connector, position independent"""
    HomogeneousTransformation = int
    """measure the homogeneous transformation of a node, body point or marker: its rotation matrix A and position p as the 4x4 matrix [A p; 0 1]; the Get...Output functions return it as exu.HT, a sensor stores its 16 components row by row; every item with Position and RotationMatrix provides it"""
    HomogeneousTransformationLocal = int
    """measure the homogeneous transformation of a frame relative to another, e.g., of joint frame J1 in joint frame J0: the 4x4 matrix [A p; 0 1] with the relative rotation matrix A and the relative position p in the first frame; returned and stored as HomogeneousTransformation"""
    RotationVector = int
    """measure a rotation of any size, by sensors only: the rotation vector of the rotation matrix of a node, body point, marker or kinematic tree link, or of the rotation of joint frame J1 relative to J0 of a connector with HomogeneousTransformationLocal, continued from the last stored row of the sensor to the vector along the same axis closest to it, so that a joint or a body is followed over several turns; needs storeInternal=True, and the item must turn less than half a turn between two writes of the sensor; for a fixed axis its length is the angle turned in total, for a changing axis it depends on the path; mbs.Get...Output does not provide it"""
    ForceCoordinates = int
    """measure the generalized forces on the coordinates of a body by SensorBody: the forces of the connectors, constraints, loads and GeneralContacts acting on its coordinates, a vector of the size of its coordinates, in their order; for mass points, rigid bodies, FFRF bodies and superelements"""
    Info = int
    """measure the values special to an item, a vector whose components the page of the item lists, e.g. the eccentricity ratio, the attitude angle and the Sommerfeld number of ObjectJournalBearing; its components have names, which the legends of the scopes and PlotSensor show if the sensor has no componentNames"""
    Pressure = int
    """measure the pressure of an item, in Pa: e.g. the pressures of the two chambers of ObjectConnectorHydraulicActuatorSimple, or the largest pressure of the film of ObjectJournalBearing"""
    Flow = int
    """measure the volume flow of an item, in m^3/s: e.g. the flows through the two valves of ObjectConnectorHydraulicActuatorSimple into its chambers, or the side flow of the film of ObjectJournalBearing"""
    UserType0 = int
    """a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value"""
    UserType1 = int
    """a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value"""
    UserType2 = int
    """a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value"""
    UserType3 = int
    """a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value"""

class PressureMode(Enum):
    """The enumeration type PressureMode selects the faces on which LoadSurfacePressure acts, the parameter pressureMode; the integers 0 to 2 are accepted for it as well."""
    Reference = int
    """the faces of the reference configuration, a constant load"""
    BodyFixed = int
    """the faces of the reference configuration turning and moving with the floating frame of the body, for ObjectFFRF and ObjectFFRFreducedOrder"""
    Follower = int
    """the faces of the current configuration: the load follows the deformed faces"""

class TextureFlags(Enum):
    """The enumeration type TextureFlags lists the options of a texture, passed to SC.renderer.AddTexture; with none, a texture is filtered linearly, repeated outside the texture coordinates 0 to 1, and multiplied with the color of the triangle, as OpenGL does by default.

    The values are bits; | and & combine them into an int, as in C++.
    """
    def __or__(self, other: TextureFlags | int) -> int: ...
    def __ror__(self, other: TextureFlags | int) -> int: ...
    def __and__(self, other: TextureFlags | int) -> int: ...
    def __rand__(self, other: TextureFlags | int) -> int: ...
    Nearest = int
    """the nearest pixel instead of linear interpolation; sharp pixels, e.g. for a checkerboard or a pixel image"""
    Clamp = int
    """texture coordinates outside 0 to 1 take the color of the border instead of repeating the texture"""
    Replace = int
    """the texture replaces the color of the triangle instead of being multiplied with it; the triangle color and the lighting are not applied"""

class TextureInterpretation(Enum):
    """The enumeration type TextureInterpretation says how SC.renderer.AddTexture interprets an image and how the renderers draw it; the channels of the image are converted to those of the interpretation: a grey image gives equal R, G and B, an image without alpha gets A=1; an image with colors cannot be interpreted as Grey."""
    Grey = int
    """one channel, the brightness; multiplied with the color of the triangle it shades a colored surface"""
    RGB = int
    """three channels, the color; opaque"""
    RGBA = int
    """four channels, the color and A the opacity; transparent where A < 1, multiplied with the alpha of the triangle"""
    RGBAMask = int
    """four channels, the color and A a mask: a pixel with A < 0.5 is not drawn, the others are opaque; for cut-out shapes without the sorting that transparency needs"""

#stub information for class MatrixContainer functions
class MatrixContainer:
    """The MatrixContainer is a versatile representation for dense and sparse matrices.

    NOTE: if the MatrixContainer is constructed from a numpy array or a list of lists, both representing a dense matrix, it will go into dense mode; if it is initialized with a scipy sparse csr matrix, it will go into sparse mode
    Examples:
    """
    @overload
    def Initialize(self, numberOfRows: int, numberOfColumns: int, useDenseMatrix: bool=True) -> None: 
        """Initialize MatrixContainer with number of rows and columns and set dense/sparse mode."""
        ...
    @overload
    def SetWithDenseMatrix(self, pyArray: ArrayLike, useDenseMatrix: bool=False, factor: float=1.) -> None: 
        """Set MatrixContainer with dense numpy array of size (n x m); array (=matrix) contains values and matrix size information; if useDenseMatrix=True, matrix will be stored internally as dense matrix, otherwise it will be converted and stored as sparse matrix (which may speed up computations for larger problems); pyArray is multiplied with given factor."""
        ...
    @overload
    def SetWithSparseMatrix(self, sparseMatrix: Any, numberOfRows: int=exudyn.InvalidIndex(), numberOfColumns: int=exudyn.InvalidIndex(), useDenseMatrix: bool=False, factor: float=1.) -> None: 
        """Set with scipy sparse csr_matrix (NOT: csc_matrix!) or with internal sparse triplet format (denoted as CSR): 'sparseMatrix' either contains a scipy matrix create with csr_matrix or a list of lists of sparse triplets (row, col, value) or the list of lists converted into numpy array; numberOfRowsInit and numberOfColumnsInit denote the size of the matrices, which are ignored in case of a scipy sparse matrix; if useDenseMatrix=True, matrix will be converted and stored internally as dense matrix, otherwise it will be stored as sparse matrix triplets; the values of sparseMatrix are multiplied with the given factor before storing."""
        ...
    @overload
    def AddSparseMatrix(self, sparseMatrix: Any, factor: float=1.) -> None: 
        """Add scipy sparse csr_matrix with factor to already initilized MatrixContainer; sparseMatrix must contain according scipy csr format, otherwise the behavior is undefined! This function allows to efficiently add submatrices to the MatrixContainer."""
        ...
    @overload
    def GetPythonObject(self) -> Union[dict,ArrayLike]: 
        """Convert MatrixContainer to numpy array (dense) or dictionary (sparse): containing nr. of rows, nr. of columns, numpy matrix with sparse triplets."""
        ...
    @overload
    def Convert2DenseMatrix(self) -> ArrayLike: 
        """Convert MatrixContainer to dense numpy array (SLOW and may fail for too large sparse matrices)."""
        ...
    @overload
    def UseDenseMatrix(self) -> bool: 
        """Returns True if dense matrix is used, otherwise False."""
        ...
    @overload
    def SetAllZero(self) -> None: 
        """Set all values to zero; dense mode: set all matrix entries to zero (slow); sparse mode: set number of triplets to zero (fast)."""
        ...
    @overload
    def SetWithSparseMatrixCSR(self, numberOfRowsInit: int, numberOfColumnsInit: int, pyArrayCSR: Any, useDenseMatrix: bool=False, factor: float=1.) -> None: 
        """DEPRECATED (since 1.11.0, removed in 2029): set with sparse CSR matrix format: numpy array 'pyArrayCSR' contains sparse triplet (row, col, value) per row; numberOfRows and numberOfColumns given extra; if useDenseMatrix=True, matrix will be converted and stored internally as dense matrix, otherwise it will be stored as sparse matrix; the values of pyArrayCSR are multiplied by the given factor."""
        ...

#stub information for class HT functions
class HT:
    """The HT is a homogeneous transformation - a rotation matrix A and a translation p, the 4x4 matrix [A p; 0 1] -, the frame of a rigid body, marker or joint, and the place for transformations of rigid bodies: it converts from and to the coordinates of the rigid body nodes (Euler parameters, Tait-Bryan angles Rxyz, rotation vector), composes, inverts and interpolates.

    It is the C++ class of Exudyn, faster than the 4x4 numpy arrays of exudyn.rigidBodyUtilities: it stores the 12 numbers it needs, and a transformation without rotation (identity, a translation only, a unit matrix) skips the rotation in its products
    The Set functions return the HT itself, so that they chain
    Examples:
    """
    rotation:ArrayLike
    """the 3x3 rotation matrix as read-only numpy view of the HT, without a copy: it follows later changes of the HT, np.array(H.rotation) copies it; setting it keeps the translation."""
    translation:ArrayLike
    """the translation as read-only numpy view of the HT, as rotation; setting it keeps the rotation."""
    @overload
    def Set(self, rotation: ArrayLike=None, translation: ArrayLike=None, eulerParameters: ArrayLike=None, Rxyz: ArrayLike=None, rotationVector: ArrayLike=None) -> HT: 
        """Set the parts given, a part that is None stays: the rotation from at most one of a 3x3 matrix, Euler parameters, Tait-Bryan angles Rxyz and a rotation vector, and the translation; returns the HT (`returns a reference`)."""
        ...
    @overload
    def SetRotationX(self, angle: float) -> HT: 
        """Set a rotation about the x-axis by angle (in radians) and zero translation; returns the HT (`returns a reference`)."""
        ...
    @overload
    def SetRotationY(self, angle: float) -> HT: 
        """Set a rotation about the y-axis by angle (in radians) and zero translation; returns the HT (`returns a reference`)."""
        ...
    @overload
    def SetRotationZ(self, angle: float) -> HT: 
        """Set a rotation about the z-axis by angle (in radians) and zero translation; returns the HT (`returns a reference`)."""
        ...
    @overload
    def SetRotationAxis(self, axis: ArrayLike, angle: float) -> HT: 
        """Set a rotation by angle (in radians) about axis, a 3D vector of any length but zero, and zero translation; returns the HT (`returns a reference`)."""
        ...
    @overload
    def GetEP(self) -> ArrayLike: 
        """The rotation as the 4 Euler parameters [ep0,ep1,ep2,ep3], the rotation parameters of NodeRigidBodyEP, a numpy array."""
        ...
    @overload
    def GetRxyz(self) -> ArrayLike: 
        """The rotation as the 3 Tait-Bryan angles [rotX,rotY,rotZ] (rotation about x, then y, then z), the rotation parameters of NodeRigidBodyRxyz, a numpy array."""
        ...
    @overload
    def GetRotationVector(self) -> ArrayLike: 
        """The rotation as rotation vector (axis times angle), the rotation parameters of NodeRigidBodyRotVecLG, a numpy array."""
        ...
    @overload
    def GetCoordinatesEP(self) -> ArrayLike: 
        """The 7 coordinates of NodeRigidBodyEP: the translation and the Euler parameters, e.g. for referenceCoordinates, a numpy array."""
        ...
    @overload
    def GetCoordinatesRxyz(self) -> ArrayLike: 
        """The 6 coordinates of NodeRigidBodyRxyz: the translation and the Tait-Bryan angles, a numpy array."""
        ...
    @overload
    def GetCoordinatesRotationVector(self) -> ArrayLike: 
        """The 6 coordinates of NodeRigidBodyRotVecLG: the translation and the rotation vector, a numpy array."""
        ...
    @overload
    def SetCoordinatesEP(self, coordinates: ArrayLike) -> HT: 
        """Set from the 7 coordinates of NodeRigidBodyEP, translation and Euler parameters, as given by GetCoordinates... or by a node; returns the HT (`returns a reference`)."""
        ...
    @overload
    def SetCoordinatesRxyz(self, coordinates: ArrayLike) -> HT: 
        """Set from the 6 coordinates of NodeRigidBodyRxyz, translation and Tait-Bryan angles, as given by GetCoordinates... or by a node; returns the HT (`returns a reference`)."""
        ...
    @overload
    def SetCoordinatesRotationVector(self, coordinates: ArrayLike) -> HT: 
        """Set from the 6 coordinates of NodeRigidBodyRotVecLG, translation and rotation vector, as given by GetCoordinates... or by a node; returns the HT (`returns a reference`)."""
        ...
    @overload
    def RotationAngle(self) -> float: 
        """The angle of the rotation in radians, 0 to pi: the length of the rotation vector."""
        ...
    @overload
    def RotationAxis(self, raiseError: bool=True) -> ArrayLike: 
        """The unit axis of the rotation, from the rotation vector; for no rotation an error, or [0,0,0] if raiseError=False."""
        ...
    @overload
    def Relative(self, other: HT) -> HT: 
        """The frame of other seen from this one, H.Inverse()*other, without computing the inverse: what a joint computes between the frames of its two markers."""
        ...
    @overload
    def InterpolateSO3(self, other: HT, factor: float) -> HT: 
        """The transformation between this one (factor=0) and other (factor=1): the translation linear and the rotation on SO(3), about one fixed axis with the angle in proportion."""
        ...
    @overload
    def InterpolateSE3(self, other: HT, factor: float) -> HT: 
        """The transformation between this one (factor=0) and other (factor=1) on SE(3): a screw motion, in which translation and rotation are coupled, as a rigid body moves with constant twist."""
        ...
    @overload
    def LogSE3(self) -> ArrayLike: 
        """The logarithm on SE(3): the motion vector [U, Omega], 6 components as numpy array, from which SetExpSE3 gives this HT back; Omega is the rotation vector, U the translation in the coordinates of the screw motion."""
        ...
    @overload
    def SetExpSE3(self, vector: ArrayLike) -> HT: 
        """Set from the exponential map on SE(3) of the motion vector [U, Omega], 6 components: the screw motion of constant twist; returns the HT (`returns a reference`)."""
        ...
    @overload
    def LogR3xSO3(self) -> ArrayLike: 
        """The logarithm on R3xSO(3): the translation and the rotation vector, each on its own, 6 components as numpy array - the same numbers as GetCoordinatesRotationVector()."""
        ...
    @overload
    def SetExpR3xSO3(self, vector: ArrayLike) -> HT: 
        """Set from the exponential map on R3xSO(3) of [U, Omega], 6 components: the translation U and the rotation of the rotation vector Omega, each on its own; returns the HT (`returns a reference`)."""
        ...
    @overload
    def HT44(self) -> ArrayLike: 
        """The 4x4 matrix [A p; 0 1] as numpy array."""
        ...
    @overload
    def Inverse(self) -> HT: 
        """The inverse transformation [A^T, -A^T p], an HT."""
        ...
    @overload
    def HasNoRotation(self) -> bool: 
        """True if the rotation is the unit matrix - set without rotation (identity, a translation only, a product of such) or given as the exact unit matrix from Python -, which its products then skip; a unit matrix computed in C++ is not checked."""
        ...
    @overload
    def __mul__(self, other: Union[HT, ArrayLike]) -> Union[HT, ArrayLike]: 
        """H1*H2, the composition of two transformations, an HT; H*v, the transformed point A*v+p of a 3D vector, a numpy array."""
        ...
    @overload
    def __eq__(self, other: HT) -> bool: 
        """True if rotation and translation are equal, component by component."""
        ...
    @overload
    def __matmul__(self, other: Union[HT, ArrayLike]) -> Union[HT, ArrayLike]: 
        """H1@H2, the composition of two transformations as H1*H2, an HT; H@x for any other x as numpy computes it with the 4x4 matrix, e.g. H@[x,y,z,1]."""
        ...
    @overload
    def __copy__(self) -> HT: 
        """A copy, for copy.copy(H)."""
        ...
    @overload
    def __deepcopy__(self, memo: Any) -> HT: 
        """A copy, for copy.deepcopy(H) and objects holding an HT."""
        ...
    @overload
    def __getitem__(self, key: Any) -> Any: 
        """H[key]: numpy indexing of the 4x4 matrix [A p; 0 1], e.g. H[0:3,3] for the translation; the result is a copy."""
        ...
    @overload
    def __setitem__(self, key: Any, value: Any) -> None: 
        """H[key] = value: numpy indexing of the 4x4 matrix for writing the rotation and the translation, e.g. H[0:3,3] = p; writing the last row [0,0,0,1] raises."""
        ...
    @overload
    def __array__(self, dtype: Any=None, copy: Any=None) -> ArrayLike: 
        """The 4x4 matrix [A p; 0 1] as numpy array, for np.array(H) and wherever numpy takes the HT."""
        ...
    @overload
    def __repr__(self) -> str: 
        """The string representation of the HT."""
        ...

#stub information for class Twist functions
class Twist:
    """The Twist is the velocity of a frame: the velocity of its origin and its angular velocity, both in global components, the 6D velocity at the origin of the frame.

    With the HT of the frame it gives the velocity of a point fixed in the frame, the twist in the components of the frame and the twist of one frame relative to another: PointVelocity, LocalTwist and RelativeTwist of exudyn.cUtilities and exudyn.symbolics.kinematics
    The forceUserFunction of ObjectConnectorUser gets the HT and the Twist of each marker.
    """
    velocity:ArrayLike
    """the velocity of the origin of the frame, global components, as read-only numpy view of the Twist, without a copy: it follows later changes of the Twist, np.array(twist.velocity) copies it."""
    angularVelocity:ArrayLike
    """the angular velocity of the frame, global components, as read-only numpy view of the Twist, as velocity."""
    @overload
    def __eq__(self, other: Twist) -> bool: 
        """True if velocity and angular velocity are equal, component by component."""
        ...
    @overload
    def __add__(self, other: Twist) -> Twist: 
        """Twist0 + twist1, the sum of the velocities and of the angular velocities, a Twist."""
        ...
    @overload
    def __sub__(self, other: Twist) -> Twist: 
        """Twist1 - twist0, the difference of the velocities and of the angular velocities, a Twist: LocalTwist(HT0, twist1 - twist0) gives [A0^T (v1 - v0), A0^T (omega1 - omega0)]."""
        ...
    @overload
    def __copy__(self) -> Twist: 
        """A copy, for copy.copy(twist)."""
        ...
    @overload
    def __deepcopy__(self, memo: Any) -> Twist: 
        """A copy, for copy.deepcopy(twist)."""
        ...
    @overload
    def __repr__(self) -> str: 
        """The string representation of the Twist."""
        ...

#stub information for class ConnectorMarker functions
class ConnectorMarker:
    """A ConnectorMarker is one marker of ObjectConnectorUser in its markerAccessUserFunction and postNewtonStepUserFunction, which get one per marker: it reads the marker in the configuration of the call - its position, velocity, rotation and coordinates, and for a body marker positions and velocities anywhere on its body - and applies forces and torques through the Jacobians of the marker.

    A force and a torque act on the marker as a load does, in global coordinates; the functions applied in one call add up
    A function that the marker does not provide raises a ValueError; a ConnectorMarker is valid during the call it was passed to only.
    """
    @overload
    def GetMarkerNumber(self) -> int: 
        """The number of the marker in mbs."""
        ...
    @overload
    def GetObjectNumber(self) -> int: 
        """The number of the object of the marker, -1 for a marker without an object."""
        ...
    @overload
    def GetNodeNumber(self) -> int: 
        """The number of the node of the marker, -1 for a marker without a node."""
        ...
    @overload
    def GetPosition(self) -> ArrayLike: 
        """The global position of a Position marker, as numpy array."""
        ...
    @overload
    def GetVelocity(self) -> ArrayLike: 
        """The global velocity of a Position marker, as numpy array."""
        ...
    @overload
    def GetRotationMatrix(self) -> ArrayLike: 
        """The rotation matrix of an Orientation marker, 3x3 numpy array, from the marker to the global frame."""
        ...
    @overload
    def GetAngularVelocity(self) -> ArrayLike: 
        """The global angular velocity of an Orientation marker, as numpy array."""
        ...
    @overload
    def GetAngularVelocityLocal(self) -> ArrayLike: 
        """The angular velocity of an Orientation marker in the frame of the marker, as numpy array."""
        ...
    @overload
    def GetCoordinates(self) -> ArrayLike: 
        """The coordinates of a Coordinate or Coordinates marker, as numpy array."""
        ...
    @overload
    def GetCoordinates_t(self) -> ArrayLike: 
        """The velocities of the coordinates of a Coordinate or Coordinates marker, as numpy array."""
        ...
    @overload
    def GetBodyPosition(self, localPosition: ArrayLike) -> ArrayLike: 
        """The global position of the point at localPosition of the body of a body marker, as numpy array; localPosition is in the coordinates of the body, not of the marker."""
        ...
    @overload
    def GetBodyVelocity(self, localPosition: ArrayLike) -> ArrayLike: 
        """The global velocity of the point at localPosition of the body of a body marker, as numpy array."""
        ...
    @overload
    def ApplyForce(self, force: ArrayLike) -> None: 
        """Apply the global force (3 components) at a Position marker: the generalized force is the transposed position Jacobian of the marker times the force."""
        ...
    @overload
    def ApplyTorque(self, torque: ArrayLike) -> None: 
        """Apply the global torque (3 components) to an Orientation marker: the generalized force is the transposed rotation Jacobian of the marker times the torque."""
        ...
    @overload
    def ApplyBodyForce(self, force: ArrayLike, localPosition: ArrayLike) -> None: 
        """Apply the global force (3 components) at the point localPosition of the body of a body marker, e.g. at a contact point searched along a flexible body; localPosition is in the coordinates of the body."""
        ...
    @overload
    def ApplyCoordinateForces(self, forces: ArrayLike) -> None: 
        """Apply forces to the coordinates of a Coordinate or Coordinates marker, one per coordinate of the marker."""
        ...

#stub information for class GraphicsMaterialList functions
class GraphicsMaterialList:
    """The GraphicsMaterialList contains the list of materials (material properties) for visualization; currently, only the raytracer uses materials.

    Materials can be accessed via the variable materials in renderer of SystemContainer.
    """
    @overload
    def Reset(self) -> None: 
        """Reset materials to 10 default materials."""
        ...
    @overload
    def Append(self, material: Any) -> int: 
        """Add single material as dict or VSettingsMaterial to list; returns index of newly added material."""
        ...
    @overload
    def New(self) -> VSettingsMaterial: 
        """Get new default material, which can be modified or appended to materials list."""
        ...
    @overload
    def Set(self, indexOrName: int, material: Any) -> None: 
        """Set material with index 'materialIndex' as dict or VSettingsMaterial."""
        ...
    @overload
    def Get(self, indexOrName: int) -> None: 
        """Get material with index 'materialIndex' as VSettingsMaterial."""
        ...
    @overload
    def GetDict(self, indexOrName: int) -> None: 
        """Get material with index 'materialIndex' as dict."""
        ...

#stub information for class Vector3DList functions
class Vector3DList:
    """The Vector3DList is used to represent lists of 3D vectors.

    This is used to transfer such lists from Python to C++.
    
    
    
    Usage:
    
    - Create empty ``Vector3DList`` with ``x = Vector3DList()``
    - Create ``Vector3DList`` with list of numpy arrays:``x = Vector3DList([ numpy.array([1.,2.,3.]), numpy.array([4.,5.,6.]) ])``
    - Create ``Vector3DList`` with list of lists ``x = Vector3DList([[1.,2.,3.], [4.,5.,6.]])``
    - Append item: ``x.Append([0.,2.,4.])``
    - Copy: ``y = Vector3DList(x)``; iterate: ``for v in x: ...``
    - Convert into list of numpy arrays: ``x.GetPythonObject()``
    """
    @overload
    def Append(self, pyArray: [float,float,float]) -> None: 
        """Add single array or list to Vector3DList; array or list must have appropriate dimension!."""
        ...
    @overload
    def GetPythonObject(self) -> List[[float,float,float]]: 
        """Convert Vector3DList into (copied) list of numpy arrays."""
        ...

#stub information for class Vector2DList functions
class Vector2DList:
    """The Vector2DList is used to represent lists of 2D vectors.

    This is used to transfer such lists from Python to C++.
    
    
    
    Usage:
    - Create empty ``Vector2DList`` with ``x = Vector2DList()``
    - Create ``Vector2DList`` with list of numpy arrays:
    
      ``x = Vector2DList([ numpy.array([1.,2.]), numpy.array([4.,5.]) ])``
    - Create ``Vector2DList`` with list of lists ``x = Vector2DList([[1.,2.], [4.,5.]])``
    - Append item: ``x.Append([0.,2.])``
    - Convert into list of numpy arrays: ``x.GetPythonObject()``
    - similar to Vector3DList !
    """
    @overload
    def Append(self, pyArray: [float,float]) -> None: 
        """Add single array or list to Vector2DList; array or list must have appropriate dimension!."""
        ...
    @overload
    def GetPythonObject(self) -> List[[float,float]]: 
        """Convert Vector2DList into (copied) list of numpy arrays."""
        ...

#stub information for class Vector6DList functions
class Vector6DList:
    """The Vector6DList is used to represent lists of 6D vectors.

    This is used to transfer such lists from Python to C++.
    
    
    
    Usage:
    - Create empty ``Vector6DList`` with ``x = Vector6DList()``
    - Convert into list of numpy arrays: ``x.GetPythonObject()``
    - similar to Vector3DList !
    """
    @overload
    def Append(self, pyArray: [float,float,float,float,float,float]) -> None: 
        """Add single array or list to Vector6DList; array or list must have appropriate dimension!."""
        ...
    @overload
    def GetPythonObject(self) -> List[[float,float,float,float,float,float]]: 
        """Convert Vector6DList into (copied) list of numpy arrays."""
        ...

#stub information for class Matrix3DList functions
class Matrix3DList:
    """The Matrix3DList is used to represent lists of 3D Matrices.

    
    This is used to transfer such lists from Python to C++.
    
    
    
    Usage:
    - Create empty ``Matrix3DList`` with ``x = Matrix3DList()``
    - Create ``Matrix3DList`` with list of numpy arrays:
    
      ``x = Matrix3DList([ numpy.eye(3), numpy.array([[1.,2.,3.],[4.,5.,6.],[7.,8.,9.]]) ])``
    - Create ``Matrix3DList`` with one matrix ``x = Matrix3DList(13.*numpy.eye(3))``
    - Append item: ``x.Append(numpy.eye(3))``
    - Convert into list of numpy arrays: ``x.GetPythonObject()``
    - similar to Vector3DList !
    """
    @overload
    def Append(self, pyArray: NDArray[Shape2D[3,3], float]) -> None: 
        """Add single 3D array or list of lists to Matrix3DList; array or lists must have appropriate dimension!."""
        ...
    @overload
    def GetPythonObject(self) -> List[NDArray[Shape2D[3,3], float]]: 
        """Convert Matrix3DList into (copied) list of 3x3 numpy arrays."""
        ...

#stub information for class Matrix6DList functions
class Matrix6DList:
    """The Matrix6DList is used to represent lists of 6D Matrices.

    
    This is used to transfer such lists from Python to C++.
    
    
    
    Usage:
    - Create empty ``Matrix6DList`` with ``x = Matrix6DList()``
    - Create ``Matrix6DList`` with list of numpy arrays:
    
      ``x = Matrix6DList([ numpy.eye(6), 2*numpy.eye(6) ])``
    - Append item: ``x.Append(numpy.eye(6))``
    - Convert into list of numpy arrays: ``x.GetPythonObject()``
    - similar to Matrix3DList !
    """
    @overload
    def Append(self, pyArray: NDArray[Shape2D[6,6], float]) -> None: 
        """Add single 6D array or list of lists to Matrix6DList; array or lists must have appropriate dimension!."""
        ...
    @overload
    def GetPythonObject(self) -> List[NDArray[Shape2D[6,6], float]]: 
        """Convert Matrix6DList into (copied) list of 6x6 numpy arrays."""
        ...

#stub information for class BeamSection functions
class BeamSection:
    """The mechanical data of a 2D or 3D beam section, in the local coordinates of the
    section: :math:`X` along the beam axis, the neutral fiber of bending, and :math:`Y`, :math:`Z` in the cross section.

    ObjectANCFBeam and
    ObjectBeamGeometricallyExact take it as sectionData; an entry a beam cannot represent, e.g
    an off-diagonal entry for
    ObjectANCFBeam, raises an error when the beam is created.
    """
    def __init__(self, stiffnessMatrix: ArrayLike | None = None, dampingMatrix: ArrayLike | None = None, massPerLength: float | None = None, inertia: ArrayLike | None = None) -> None: ...
    stiffnessMatrix:ArrayLike
    r""":math:`{}^{c}{\Cm} \in \Rcal^{6 \times 6}\,` [SI:Nm:math:`^2`, Nm and N (mixed)] the sectional stiffness matrix, :math:`\vp{{}^{c}{\nv}}{{}^{c}{\mv}} = {}^{c}{\Cm} \vp{{}^{c}{\teps}}{{}^{c}{\tkappa}}` with the sectional normal force :math:`{}^{c}{\nv}`, the torque :math:`{}^{c}{\mv}`, the strain :math:`{}^{c}{\teps}` and the curvature :math:`{}^{c}{\tkappa}`, all in the section frame :math:`c`; a list of lists or a numpy array."""
    dampingMatrix:ArrayLike
    r""":math:`{}^{c}{\Dm} \in \Rcal^{6 \times 6}\,` [SI:Nsm:math:`^2`, Nsm and Ns (mixed)] the sectional damping matrix, :math:`\vp{{}^{c}{\nv}}{{}^{c}{\mv}} = {}^{c}{\Dm} \vp{{}^{c}{\tepsDot}}{{}^{c}{\tkappaDot}}`; a simple model, usually not derived from the material, which adjusts the damping of a model to the observed damping; a list of lists or a numpy array."""
    massPerLength:float
    r""":math:`\rho A\,` [SI:kg/m] the mass per unit length of the beam."""
    inertia:ArrayLike
    r""":math:`{}^{c}{\Jm} \in \Rcal^{3 \times 3}\,` [SI:kg:math:`\,`m] the sectional inertia per unit length, of shear-deformable beams; a list of lists or a numpy array."""
    @overload
    def GetDictionary(self) -> dict: 
        """The members in a dict, with numpy arrays for the vectors and matrices."""
        ...
    @overload
    def SetDictionary(self, d: dict) -> None: 
        """Set the members given in the dict d; the others stay; an unknown key raises a ValueError."""
        ...

#stub information for class BeamSectionGeometry functions
class BeamSectionGeometry:
    """The geometry of a 2D or 3D beam section for the visualization of the; beams: a polygon, a circle or ellipse, or a circular tube, drawn along the beam axis; ObjectANCFBeam and; ObjectBeamGeometricallyExact take it as sectionGeometry of their visualization."""
    def __init__(self, crossSectionType: CrossSectionType | None = None, crossSectionRadiusY: float | None = None, crossSectionRadiusZ: float | None = None, innerRadius: float | None = None, polygonalPoints: Vector2DList | List[ArrayLike] | None = None) -> None: ...
    crossSectionType:CrossSectionType
    """the type of the section: Polygon (by polygonalPoints, the default), Circular (the radii crossSectionRadiusY and crossSectionRadiusZ) or Tube (the outer radius crossSectionRadiusY and innerRadius)."""
    crossSectionRadiusY:float
    r""":math:`c_Y\,` [SI:m] the :math:`Y` radius of a circular section, the outer radius of a tube."""
    crossSectionRadiusZ:float
    r""":math:`c_Z\,` [SI:m] the :math:`Z` radius of a circular section; 0 for a circle of radius :math:`c_Y`."""
    innerRadius:float
    r""":math:`r_i\,` [SI:m] the inner radius of a tube, smaller than crossSectionRadiusY."""
    polygonalPoints:Vector2DList
    r""":math:`\mathbf{p}_{pg}\,` [SI:(m,m)] the (:math:`Y`, :math:`Z`) points of a polygonal section in the section coordinates, in the positive direction of rotation; a Vector2DList or a list of 2D points."""
    @overload
    def GetDictionary(self) -> dict: 
        """The members in a dict, with numpy arrays for the vectors and matrices."""
        ...
    @overload
    def SetDictionary(self, d: dict) -> None: 
        """Set the members given in the dict d; the others stay; an unknown key raises a ValueError."""
        ...

#stub information for class PlateSection functions
class PlateSection:
    """The data of a plate section, as ObjectANCFThinPlate takes it: the thickness, the; density, the stiffness coefficients of the membrane strains and of the curvatures, integrated over the thickness, and; the damping factors."""
    def __init__(self, thickness: ArrayLike | float | None = None, density: float | None = None, strainCoefficients: Matrix3DList | List[ArrayLike] | None = None, curvatureCoefficients: Matrix3DList | List[ArrayLike] | None = None, massProportionalDamping: float | None = None, stiffnessProportionalDamping: float | None = None, bendingStiffnessProportionalDamping: float | None = None) -> None: ...
    thickness:ArrayLike
    """:math:`h` [SI:m] the thickness: one value for a constant thickness, or 4 values at the nodes, or 12 values with the gradients along the slopes of the nodes, as the thickness of ObjectANCFThinPlate."""
    density:float
    r""":math:`\rho` [SI:kg/m:math:`^3`] the density, possibly averaged over the thickness."""
    strainCoefficients:List[ArrayLike]
    r""":math:`\Dm_\varepsilon` [SI:N/m] the stiffness coefficients of the in-plane normal and shear strains, integrated over the thickness, a list of 3 x 3 matrices, as strainCoefficients of ObjectANCFThinPlate."""
    curvatureCoefficients:List[ArrayLike]
    r""":math:`\Dm_\kappa` [SI:Nm] the stiffness coefficients of the curvatures, integrated over the thickness, a list of 3 x 3 matrices, as curvatureCoefficients of ObjectANCFThinPlate."""
    massProportionalDamping:float
    r""":math:`\alpha` [SI:1/s] the mass-proportional damping."""
    stiffnessProportionalDamping:float
    r""":math:`\beta_\varepsilon` [SI:s] the stiffness-proportional damping of the membrane."""
    bendingStiffnessProportionalDamping:float
    r""":math:`\beta_\kappa` [SI:s] the stiffness-proportional damping of the bending; negative (the default): that of the membrane, 0 switches it off."""
    @overload
    def GetDictionary(self) -> dict: 
        """The members in a dict, with numpy arrays for the vectors and matrices."""
        ...
    @overload
    def SetDictionary(self, d: dict) -> None: 
        """Set the members given in the dict d; the others stay; an unknown key raises a ValueError."""
        ...
