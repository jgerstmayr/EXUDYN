#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN definition file
#
# Details:  the submodule exudyn.cUtilities: the kinematics of rigid bodies in C++ for Python (#2960); pb holds the
#           page, module the functions, whose C++ bindings go into pybind_manual_classes.h (the compiled submodule
#           exudyn._cUtilities) and whose stubs go into python/exudyn/cUtilities.pyi. The functions are in
#           src/Pymodules/PyCUtilities.h; python/exudyn/cUtilities.py takes them, and exudyn.rigidBodyUtilities
#           calls them under the same names.
#           The calls are recorded by PybindInterface (pybindTypes.py) and replayed by
#           tools/generators/pybindEmitter.py.
#
#           DESCRIPTIONS: read definitions/README.md, section "Writing a
#           description", before writing or changing one - what the text may
#           contain, and how it is checked.
#
# Author:   Johannes Gerstmayr
# Date:     2026-10-11
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from pybindTypes import *

pb = PybindInterface()
module = PybindInterface()

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
pb.AddDocu(r"""The submodule `exudyn.cUtilities` gives Python the kinematics functions of the C++ code of Exudyn: rotation matrices, Euler parameters, Tait-Bryan angles, rotation vectors, skew matrices and basis vectors. They compute with the math functions of `exudyn.cMath` and give the same bits on every platform. `exudyn.rigidBodyUtilities` calls them under the same names; the documentation there says which. A vector is given as list or numpy array, also of shape (3,1) or (1,3); a matrix as list of lists or numpy array; the result is a numpy array. A wrong size raises a `ValueError`.""",
            section='exudyn.cUtilities', sectionLevel=1, sectionLabel='sec-exudyn-cutilities')

module.AddDocu(r"""Usage: `import exudyn.cUtilities as cu` and `cu.RotationMatrixZ(0.1)`. The functions are:""")

#the compiled submodule; 'm' is the submodule in this block, so that the declarations below bind into it
module.CppCode('        {\n        py::module cUtilitiesSubmodule = m.def_submodule("_cUtilities", "the compiled functions of exudyn.cUtilities");\n'
               '        {\n        py::module& m = cUtilitiesSubmodule;\n')

vector = 'ArrayLike'
returnType = 'NDArray'

#name, arguments, defaults, argument types, C++ function computing it, description
functions = [
    ('ComputeOrthonormalBasisVectors', ['vector0'], [], [vector], 'EXUmath::ComputeOrthogonalBasisVectors',
     'the normalized vector0 and two normals to it, as the rows of a 3x3 array (unpacked as [v0, n1, n2] = ...); the normals are not unique; for vector0 = [0,0,0] the rows are vector0 and the x and y axes'),
    ('ComputeOrthonormalBasis', ['vector0'], [], [vector], 'EXUmath::ComputeOrthogonalBasisVectors',
     'the rotation matrix whose columns are the rows of ComputeOrthonormalBasisVectors(vector0): the first column is parallel to vector0'),
    ('GramSchmidt', ['vector0', 'vector1'], [], [vector, vector], 'GramSchmidt of PyCUtilities.h',
     'the normalized vector0, the normalized part of vector1 normal to vector0, and their cross product, as the rows of a 3x3 array; zero or parallel vectors raise a ValueError'),
    ('SymmetricBasis', ['vector0', 'vector1'], [], [vector, vector], 'RigidBodyMath::SymmetricBasis',
     'the rotation matrix of the symmetric basis of two non-parallel vectors: its first two columns lie in the plane of the vectors at 45 degrees to their bisector, the first as close to vector0 as the second to vector1, the third is their cross product; symmetric in the two vectors, independent of their lengths, the rotation of the polar decomposition of the normalized vectors; the frame of the slope nodes and of ObjectANCFBeam and ObjectANCFThinPlate; zero or parallel vectors raise a ValueError'),
    ('SymmetricBasisRotationJacobian', ['vector0', 'vector1'], [], [vector, vector], 'RigidBodyMath::SymmetricBasisRotationJacobian',
     'the 3x6 rotation Jacobian G of SymmetricBasis(vector0, vector1): the global angular velocity of the basis is G @ [vector0_t, vector1_t], for the time derivatives of the two vectors'),
    ('Skew', ['vector'], [], [vector], 'Skew of PyCUtilities.h',
     'the skew symmetric 3x3 matrix of a 3D vector, which gives the cross product: Skew(a) @ b = a x b; for a vector of 3n components the n skew matrices one below the other (3n x 3); for a matrix of 3n rows and m columns the skew matrices of its columns side by side (3n x 3m), as needed for the floating frame of reference formulation'),
    ('Skew2Vec', ['skew'], [], [vector], 'Skew2Vec of PyCUtilities.h',
     'the vector of a skew symmetric 3x3 matrix; for a 4x4 matrix of the Lie algebra se(3) the 6 values [u, w], u the translational part (last column) and w the vector of the skew part'),
    ('EulerParameters2G', ['eulerParameters'], [], [vector], 'RigidBodyMath::EP2G',
     r'the 3x4 matrix G of Euler parameters, $\tomega = \Gm \dot \pv$ with the global angular velocity'),
    ('EulerParameters2GLocal', ['eulerParameters'], [], [vector], 'RigidBodyMath::EP2Glocal',
     r'the 3x4 matrix G of Euler parameters for the local (body-fixed) angular velocity, $\LU{b}{\tomega} = \LU{b}{\Gm} \dot \pv$'),
    ('EulerParameters2RotationMatrix', ['eulerParameters'], [], [vector], 'RigidBodyMath::EP2RotationMatrix',
     'the rotation matrix of 4 Euler parameters'),
    ('RotationMatrix2EulerParameters', ['rotationMatrix'], [], [vector], 'RigidBodyMath::RotationMatrix2EP',
     'the 4 Euler parameters of a rotation matrix, normalized, so that an inaccurate rotation matrix gives unit Euler parameters'),
    ('AngularVelocity2EulerParameters_t', ['angularVelocity', 'eulerParameters'], [], [vector, vector], 'RigidBodyMath::EP2G',
     r'the time derivative of the Euler parameters from the global angular velocity, $\dot \pv = \frac{1}{4}\Gm\tp \tomega$, for unit Euler parameters'),
    ('RotationVector2RotationMatrix', ['rotationVector'], [], [vector], 'RigidBodyMath::RotationVector2RotationMatrix',
     'the rotation matrix of a rotation vector, the same as NodeRigidBodyRotVecLG computes'),
    ('RotationMatrix2RotationVector', ['rotationMatrix'], [], [vector], 'EXUlie::LogSO3Vector',
     'the rotation vector of a rotation matrix, with an angle in [0, pi]'),
    ('ComputeRotationAxisFromRotationVector', ['rotationVector'], [], [vector], 'EXUlie::RotationVector2RotationAxis',
     'the unit rotation axis of a rotation vector; zero for the zero vector'),
    ('ExpSO3', ['rotationVector'], [], [vector], 'EXUlie::ExpSO3',
     'the exponential map of the Lie group SO(3): the rotation matrix of a rotation vector, computed with the sinc function'),
    ('LogSO3', ['rotationMatrix'], [], [vector], 'EXUlie::LogSO3',
     'the logarithmic map of the Lie group SO(3): the skew symmetric matrix of the rotation vector of a rotation matrix'),
    ('RotXYZ2RotationMatrix', ['rot'], [], [vector], 'RigidBodyMath::RotXYZ2RotationMatrix',
     'the rotation matrix of the Tait-Bryan angles rot = [rotX, rotY, rotZ] (in radians), A = Ax*Ay*Az'),
    ('RotationMatrix2RotXYZ', ['rotationMatrix'], [], [vector], 'RigidBodyMath::RotationMatrix2RotXYZ',
     'the Tait-Bryan angles [rotX, rotY, rotZ] of a rotation matrix; at the singularity rotY = pi/2, -pi/2, ... rotX is set 0'),
    ('RotXYZ2G', ['rot'], [], [vector], 'RigidBodyMath::RotXYZ2GTemplate',
     r'the 3x3 matrix G of Tait-Bryan angles, $\LU{0}{\tomega} = \Gm \dot \ttheta$ with the global angular velocity'),
    ('RotXYZ2G_t', ['rot', 'rot_t'], [], [vector, vector], 'RigidBodyMath::RotXYZ2G_tTemplate',
     'the time derivative of RotXYZ2G, for the angles rot and their time derivatives rot_t'),
    ('RotXYZ2GLocal', ['rot'], [], [vector], 'RigidBodyMath::RotXYZ2GlocalTemplate',
     r'the 3x3 matrix G of Tait-Bryan angles for the local (body-fixed) angular velocity, $\LU{b}{\tomega} = \LU{b}{\Gm} \dot \ttheta$'),
    ('RotXYZ2GLocal_t', ['rot', 'rot_t'], [], [vector, vector], 'RigidBodyMath::RotXYZ2Glocal_tTemplate',
     'the time derivative of RotXYZ2GLocal, for the angles rot and their time derivatives rot_t'),
    ('AngularVelocity2RotXYZ_t', ['angularVelocity', 'rotation'], [], [vector, vector], 'RigidBodyMath::AngularVelocity2RotXYZ_t',
     'the time derivative of the Tait-Bryan angles rotation from the global angular velocity; a ValueError at the singularity, |cos(rotation[1])| < 1e-14'),
    ('RotXYZ2EulerParameters', ['alpha'], [], [vector], 'RigidBodyMath::RotXYZ2EP',
     'the 4 Euler parameters of the Tait-Bryan angles alpha, see [CITE:Henderson1977]; entry 0 is the scalar part'),
    ('RotationMatrix2RotZYZ', ['rotationMatrix', 'flip'], ['', 'False'], [vector, 'bool'], 'RigidBodyMath::RotationMatrix2RotZYZ',
     'the Euler angles [Z, Y, Z] (in radians) of a rotation matrix, A = Az*Ay*Az; flip chooses the first angle in quadrant 2 or 3'),
    ('RotationMatrixX', ['angleRad'], [], ['float'], 'RigidBodyMath::RotationMatrixX',
     'the rotation matrix of a rotation by angleRad (in radians) about the x-axis'),
    ('RotationMatrixY', ['angleRad'], [], ['float'], 'RigidBodyMath::RotationMatrixY',
     'the rotation matrix of a rotation by angleRad (in radians) about the y-axis'),
    ('RotationMatrixZ', ['angleRad'], [], ['float'], 'RigidBodyMath::RotationMatrixZ',
     'the rotation matrix of a rotation by angleRad (in radians) about the z-axis'),
    ('RotationMatrix2D', ['angleRad'], [], ['float'], 'RotationMatrix2D of PyCUtilities.h',
     'the 2x2 rotation matrix of a rotation by angleRad (in radians) in the plane'),
    ]

for (name, argList, defaultArgs, argTypes, cFunction, description) in functions:
    module.DefPyFunctionAccess(cClass='', pyName=name, cName='PyCUtilities::' + name,
                               description=description + '; computed by ' + cFunction + ' of the C++ code',
                               argList=argList,
                               defaultArgs=defaultArgs,
                               argTypes=argTypes,
                               returnType=returnType,
                               )

#the twist functions on exudyn.HT and exudyn.Twist (#3174); exudyn.symbolics.kinematics calls them for numbers
twistFunctions = [
    ('PointVelocity', ['HT', 'twist', 'localPoint'], ['HT', 'Twist', vector], 'NDArray', 'RigidBodyMath::PointVelocity',
     r'the velocity of a point fixed in the frame HT, given by its position localPoint in the frame, for the twist of the frame: $\vv + \tomega \times (\Rot\, \pv_{loc})$'),
    ('LocalTwist', ['HT', 'twist'], ['HT', 'Twist'], 'Twist', 'RigidBodyMath::LocalTwist',
     r'the twist in the components of the frame HT: $[\Rot\tp \vv,\; \Rot\tp \tomega]$'),
    ('RelativeTwist', ['HT0', 'twist0', 'HT1', 'twist1'], ['HT', 'Twist', 'HT', 'Twist'], 'Twist', 'RigidBodyMath::RelativeTwist',
     r'the velocity of frame 1 relative to frame 0 in the components of frame 0, the time derivative of HT0.Relative(HT1): $[\Rot_0\tp (\vv_1 - \vv_0 - \tomega_0 \times (\pv_1 - \pv_0)),\; \Rot_0\tp (\tomega_1 - \tomega_0)]$'),
    ]

for (name, argList, argTypes, twistReturnType, cFunction, description) in twistFunctions:
    module.DefPyFunctionAccess(cClass='', pyName=name, cName='PyCUtilities::' + name,
                               description=description + '; computed by ' + cFunction + ' of the C++ code',
                               argList=argList,
                               argTypes=argTypes,
                               returnType=twistReturnType,
                               )

#the kinematic chain of a robot (#3259); exudyn.robotics.Robot.GetKinematicChain() creates it
classStr = 'PyKinematicChain'
module.DefPyStartClass(classStr, 'KinematicChain', 'The KinematicChain is the kinematics of a serial or tree-like robot in C++: per link a joint type, the parent link, preHT (from the link frame of the parent to the joint frame, before the joint motion), localHT (from the joint frame after the joint motion to the link frame), mass, center of mass and inertia tensor in the link frame; the base HT, the tool HT relative to the frame of the last link, and gravity - the data of exudyn.robotics.Robot, whose GetKinematicChain() creates it. The joint frame of link i is JointHT_i = LinkHT_parent * preHT_i * HTjoint(q_i), its link frame LinkHT_i = JointHT_i * localHT_i. Robot.JointHT, Robot.LinkHT, Robot.Jacobian, Robot.StaticTorques, Robot.InverseDynamics and Robot.InverseKinematicsAnalytic are the Python versions of the same algorithms.',
                       subSection=True, labelName='sec:cutilities-kinematicchain', forbidPythonConstructor=True)
module.DefStartTable('KinematicChain')
module.CppCode('        .def(py::init<const py::object&, const py::object&, const py::object&, const py::object&, const py::object&, const py::object&, const py::object&, const py::object&, const py::object&, const py::object&>(), py::arg("jointTypes"), py::arg("preHTs") = py::none(), py::arg("localHTs") = py::none(), py::arg("parents") = py::none(), py::arg("masses") = py::none(), py::arg("COMs") = py::none(), py::arg("baseHT") = py::none(), py::arg("toolHT") = py::none(), py::arg("gravity") = py::none(), py::arg("inertias") = py::none())\n')
module.AddDocuList(['KinematicChain(jointTypes, preHTs=None, localHTs=None, parents=None, masses=None, COMs=None, baseHT=None, toolHT=None, gravity=None, inertias=None): jointTypes a list of Rx, Ry, Rz, Px, Py, Pz (revolute about or prismatic along an axis of the joint frame), preHTs and localHTs a list of one exu.HT (or 4x4 matrix) per link, None the identities, parents the parent link per link (-1 the base, a link before it), None a serial chain, masses and COMs (the centers of mass in the link frames) None for zero, baseHT and toolHT None for the identity, gravity a 3D vector, inertias the 3x3 inertia tensors at the centers of mass in the link frames, None for zero'])
for (name, argList, defaultArgs, argTypes, kcReturnType, description) in [
    ('NumberOfLinks', [], [], [], 'int', 'the number of links'),
    ('JointHT', ['q'], [], [vector], 'list[HT]', 'the global joint frames of all links, after the joint motion, for the joint coordinates q, a list of exu.HT; the Python version is Robot.JointHT'),
    ('LinkHT', ['q'], [], [vector], 'list[HT]', 'the global link frames of all links for the joint coordinates q, a list of exu.HT; the Python version is Robot.LinkHT'),
    ('ToolHT', ['q'], [], [vector], 'HT', 'the global frame of the tool, the link frame of the last link times the tool HT, for the joint coordinates q'),
    ('Jacobian', ['q', 'linkIndex', 'localPosition'], ['', '-1', 'py::none()'], [vector, 'int', vector], 'NDArray',
     'the 6 x n Jacobian of the point localPosition (None the origin), given in the link frame of link linkIndex (-1 the last link), for the joint coordinates q: rows 0 to 2 the velocity of the point, rows 3 to 5 the angular velocity of the link, per joint velocity; the columns of the joints not between the link and the base are zero; the Python version is Robot.Jacobian, which takes the joint frames and the global position'),
    ('StaticTorques', ['q'], [], [vector], 'NDArray', 'the generalized forces of gravity on the joints for the joint coordinates q, the sum over the links j of J_j^T m_j g with the Jacobian J_j of the center of mass of link j, computed in one backward pass over the links (the mass and its first moment summed over the links after each joint); the joint torques that hold the robot are their negative; the Python version is Robot.StaticTorques'),
    ('InverseDynamics', ['q', 'q_t', 'q_tt'], [], [vector, vector, vector], 'NDArray', 'the joint torques and forces that move the chain with the joint accelerations q_tt at the joint coordinates q and velocities q_t against gravity (#3276), M(q) q_tt + h(q, q_t) minus the generalized forces of gravity - at q_t = q_tt = 0 the negative of StaticTorques; by the recursive Newton-Euler algorithm, O(n), with the masses, COMs and inertias; the Python version is Robot.InverseDynamics'),
    ('InverseKinematicsNumerical', ['HT', 'qInitial', 'weights', 'tolerance', 'maxIterations', 'restarts'], ['', '', 'py::none()', '1e-10', '100', '0'], ['HT', vector, vector, 'float', 'int', 'int'], 'tuple[NDArray, bool, int]',
     'the numerical inverse kinematics by Levenberg-Marquardt: joint coordinates q with ToolHT(q) equal to HT (exu.HT or 4x4 matrix), starting from qInitial, for any serial chain (also with fewer or more than 6 joints); the error e is the position difference and the rotation vector of R_HT R(q)^T, multiplied by the 6 weights (None: ones; zeros for components that are free), the step (J^T J + lambda I) dq = J^T e with lambda adapted (divided by 10 after a step that lowers |e|, multiplied by 10 until one does); converged for |e| <= tolerance; restarts further starts from qInitial shifted by the fixed sequence pi (2 frac(k sqrt(p_i)) - 1) with the primes p_i for the revolute joints; returns (q, success, iterations), q of the last start if none converged; the Python version is Robot.InverseKinematicsNumerical'),
    ('ArmConfiguration', ['q'], [], [vector], 'list[int]', 'the configuration [shoulder, elbow, wrist] of the arm at the joint coordinates q, which tells the solutions of InverseKinematicsAnalytic apart, each +1 or -1 and 0 in the singular configuration between them; from the joint axes omega_i at q, independent of the DH convention: with the wrist center W (the point of the axes 5 and 6; the tool position for 3 links) and the vectors a, b from axis 2 to axis 3 and from axis 3 to W (to axis 4 for the UR) normal to omega_2, shoulder the sign of (W - p_1) . (omega_1 x omega_2), elbow of omega_3 . (a x b), wrist of omega_5 . (omega_4 x omega_6) (0 for 3 links); the Python version is Robot.ArmConfiguration'),
    ('InverseKinematicsAnalytic', ['HT', 'qReference', 'configuration'], ['', 'py::none()', 'py::none()'], ['HT', vector, 'list[int]'], 'NDArray',
     'the analytic inverse kinematics: all joint coordinates q with ToolHT(q) equal to HT (exu.HT or 4x4 matrix), one solution per row, no rows if the pose cannot be reached; for revolute joints in series: 3 links with the axes 2 and 3 parallel (the position of the tool only, up to 4 solutions), 6 links with the axes 2 and 3 parallel and the axes 4, 5, 6 through one point (a spherical wrist: Puma560, KUKA, Staeubli; up to 8), 6 links with the axes 2, 3, 4 parallel and the axes 5 and 6 crossing (UR; up to 8), a ValueError for other robots; by the subproblems of Paden and Kahan on the product of exponentials, every solution checked by the forward kinematics; with qReference the angles nearest to it and the solutions sorted by their distance from it, the nearest first, else in [-pi, pi); an angle that is free in a singular configuration takes its value from qReference (or 0); with configuration [shoulder, elbow, wrist] of ArmConfiguration (each 1, -1, or 0 or None for any; e.g. ArmConfiguration(qReference)) only the solutions of this configuration and of its boundary; the Python version is Robot.InverseKinematicsAnalytic'),
    ]:
    module.DefPyFunctionAccess(cClass=classStr, pyName=name, cName=name, description=description,
                               argList=argList, defaultArgs=defaultArgs, argTypes=argTypes, returnType=kcReturnType)
module.DefPyFunctionAccess(cClass=classStr, pyName='__repr__', cName='[](const PyKinematicChain &item) {\n            return item.ToString(); }',
                           description='the string representation of the KinematicChain', returnType='str', isLambdaFunction=True)
module.DefPyFinishClass('KinematicChain')

#the convex shapes and their distance (#3317), for the contact primitives and the collision check of path planning
classStr = 'PyConvexShape'
module.DefPyStartClass(classStr, 'ConvexShape', 'A ConvexShape is a convex primitive in its local frame, for the distance of two shapes by Distance: a sphere about the origin, a capsule (a segment of the given length along the local z axis, centered, with the radius), a cylinder (along the local z axis, centered, with radius and length), a box (centered, with the edge lengths size along x, y, z), a triangle (3 points), the convex hull of points, or a truncated cone (centered along the local z axis, with radius and radius1 at its ends). Distance computes it by GJK and EPA, the same functions as the contact items in C++.',
                       subSection=True, labelName='sec:cutilities-convexshape', forbidPythonConstructor=True)
module.DefStartTable('ConvexShape')
module.CppCode('        .def(py::init<const STDstring&, Real, Real, const py::object&, const py::object&, Real>(), py::arg("shapeType"), py::arg("radius") = 0., py::arg("length") = 0., py::arg("size") = py::none(), py::arg("points") = py::none(), py::arg("radius1") = 0.)\n')
module.AddDocuList(["ConvexShape(shapeType, radius=0., length=0., size=None, points=None, radius1=0.): shapeType 'Sphere' (radius), 'Capsule' (radius, length >= 0), 'Cylinder' (radius, length), 'Box' (size, the 3 edge lengths), 'Triangle' (points, 3 rows of 3 coordinates), 'Points' (points, n rows of 3 coordinates, their convex hull) or 'Cone' (a truncated cone along the local z axis, centered: radius at z = -length/2, radius1 at z = +length/2, one of them may be 0); a parameter that the type does not use, or a radius, length or size not positive, raises a ValueError"])
module.DefPyFunctionAccess(cClass=classStr, pyName='ShapeType', cName='ShapeType', description="the type of the shape, 'Sphere', 'Capsule', 'Cylinder', 'Box', 'Triangle' or 'Points'",
                           returnType='str')
module.DefPyFunctionAccess(cClass=classStr, pyName='BoundingRadius', cName='BoundingRadius', description='the radius of a sphere about the origin of the local frame containing the shape', returnType='float')
module.DefPyFunctionAccess(cClass=classStr, pyName='__repr__', cName='[](const PyConvexShape &item) {\n            return item.ToString(); }',
                           description='the string representation of the ConvexShape', returnType='str', isLambdaFunction=True)
module.DefPyFinishClass('ConvexShape')

#the collision check of a robot, for path planning (#3380)
classStr = 'PyCollisionModel'
module.DefPyStartClass(classStr, 'CollisionModel', 'A CollisionModel is the collision check of a robot and its environment in C++: a KinematicChain with ConvexShape on its links and base, and obstacles; a link is not checked against its parent; Robot.GetCollisionModel builds it from the collision shapes of the links',
                       subSection=True, labelName='sec:cutilities-collisionmodel', forbidPythonConstructor=True)
module.DefStartTable('CollisionModel')
module.CppCode('        .def(py::init<const PyKinematicChain&>(), py::arg("chain"))\n')
module.AddDocuList(['CollisionModel(chain): the collision model of a KinematicChain, which is copied'])
for (name, argList, defaultArgs, argTypes, cmReturnType, description) in [
    ('AddLinkShape', ['linkIndex', 'shape', 'HT'], ['', '', 'py::none()'], ['int', 'ConvexShape', 'HT'], 'None', 'add a shape on link linkIndex (-1 the base) in the frame HT relative to the link frame; None for the link frame'),
    ('AddObstacle', ['shape', 'HT'], ['', 'py::none()'], ['ConvexShape', 'HT'], 'None', 'add a shape fixed in the world, in the global frame HT'),
    ('ExcludeLinkPair', ['link0', 'link1'], [], ['int', 'int'], 'None', 'the pair of links is not checked, in addition to each link and its parent; -1 the base'),
    ('ExcludeCollidingPairs', ['q', 'margin'], ['', '0.'], [vector, 'float'], 'int', 'exclude all pairs of links and base whose shapes are not farther than margin at the joint coordinates q, as the shapes of neighboring links usually overlap at any configuration; returns the number of shape pairs found'),
    ('NumberOfShapes', [], [], [], 'int', 'the number of shapes on the links and the base and of obstacles'),
    ('MinimumDistance', ['q'], [], [vector], 'float', 'the smallest signed distance over all checked pairs at the joint coordinates q, negative for a penetration'),
    ('IsFree', ['q', 'margin'], ['', '0.'], [vector, 'float'], 'bool', 'True if all checked distances at the joint coordinates q are larger than margin'),
    ('IsEdgeFree', ['q0', 'q1', 'margin', 'maxStep'], ['', '', '0.', '0.02'], [vector, vector, 'float', 'float'], 'bool', 'True if the straight motion in joint space from q0 to q1 is free, checked at steps of at most maxStep in any coordinate'),
    ]:
    module.DefPyFunctionAccess(cClass=classStr, pyName=name, cName=name, description=description,
                               argList=argList, defaultArgs=defaultArgs, argTypes=argTypes, returnType=cmReturnType)
module.DefPyFunctionAccess(cClass=classStr, pyName='__repr__', cName='[](const PyCollisionModel &item) {\n            return item.ToString(); }',
                           description='the string representation of the CollisionModel', returnType='str', isLambdaFunction=True)
module.DefPyFinishClass('CollisionModel')

#the curve of the curve markers (docs/dev/internals/curves.md); exudyn.curves writes the matrix of its segments
classStr = 'PyCurve'
module.DefPyStartClass(classStr, 'Curve', 'A Curve is a curve in 3D of polynomial and screw segments, the curve of the curve markers in C++: segment i covers the curve parameter s in [sStart_i, sStart_i + length_i], from s = 0. It is given by a matrix with one row per segment, [type, length, data...] (rows padded with zeros): type 3 or 5 a cubic or quintic polynomial in Bernstein form, the n+1 control points of the position (3 values each), then the n+1 control points of the director; type 1 a screw segment, the position p0 (3 values), the rotation matrix R0 of its frame at the start (9 values, by rows) and the curvature vector omega in that frame (3 values), with the frame R(s) = R0 exp(s omega~) and the unit tangent R(s) e_x: a line for omega = 0, a circular arc for omega normal to e_x, a helix otherwise, exact. The frame is [t, n, b]: the unit tangent t, the unit part n of the director normal to t, and b = t x n; for a screw segment R(s). The functions of exudyn.curves write the matrix. A segment is evaluated at any s, also beyond its ends, where its polynomial or screw continues; the user of a curve keeps the segment and switches it with SwitchSegment.',
                       subSection=True, labelName='sec:cutilities-curve', forbidPythonConstructor=True)
module.DefStartTable('Curve')
module.CppCode('        .def(py::init<const py::object&>(), py::arg("segments"))\n')
module.AddDocuList(['Curve(segments): the curve of the matrix segments, one row per segment as above; a wrong type, a length that is not positive, too few columns, a non-zero padding or a frame R0 that is no rotation matrix raises a ValueError'])
for (name, cName, argList, defaultArgs, argTypes, curveReturnType, description) in [
    ('NumberOfSegments', 'NumberOfSegments', [], [], [], 'int', 'the number of segments'),
    ('Length', 'Length', [], [], [], 'float', 'the curve parameter at the end of the curve, the sum of the lengths of the segments'),
    ('SegmentRange', 'SegmentRange', ['segment'], [], ['int'], 'tuple[float, float]', 'the curve parameters (sStart, sEnd) of the start and the end of a segment'),
    ('FindSegment', 'FindSegment', ['s'], [], ['float'], 'int', 'the segment that contains the curve parameter s; the first or the last for s outside the curve'),
    ('SwitchSegment', 'SwitchSegmentPy', ['segment', 's', 'hysteresis'], ['', '', '0.'], ['int', 'float', 'float'], 'tuple[int, int]',
     'the active segment after a converged step, as a joint or a contact switches it: the segment that contains s if s has left the segment by more than hysteresis, else segment; returns (segment, jumps), jumps the number of segments passed, 0 if it stays'),
    ('Evaluate', 'EvaluatePy', ['segment', 's'], [], ['int', 'float'], 'dict',
     "the curve at s, evaluated with the given segment, also beyond its ends, as a dict: 'position' the 4 x 3 array of the position r and its derivatives r', r'', r''' by s, 'frame' the 3 x 3 rotation matrix of the columns t, n, b, 'frame_s' the 3 x 3 array of their derivatives by s (as columns), 'curvature' the curvature vector kappa with frame_s = Skew(kappa) frame, 'curvature_s' its derivative by s; a director parallel to the tangent raises a ValueError"),
    ('Position', 'PositionPy', ['segment', 's'], [], ['int', 'float'], 'NDArray', 'the position at s, evaluated with the given segment, without the frame'),
    ('BoundingBox', 'BoundingBoxPy', ['segment'], [], ['int'], 'tuple[NDArray, NDArray]',
     'the corners (pMin, pMax) of an axis-aligned box that contains the segment on its range: of a polynomial the box of its Bernstein control points, whose convex hull contains it; of a screw segment the cube with the edge length of the segment about its middle'),
    ('JointJump', 'JointJumpPy', ['segment', 'derivative'], [], ['int', 'int'], 'float',
     'the norm of the difference of the derivative of order derivative (0 to 3) of the position by s at the end of segment and the start of segment+1, which tells the continuity of the curve at their joint'),
    ('ClosestPoint', 'ClosestPointPy', ['point', 'segment', 's', 'tolerance', 'maxIterations'], ['', '', '', '1e-12', '20'], [vector, 'int', 'float', 'float', 'int'], 'tuple[int, float, int]',
     'the point of the curve closest to point, started at segment and s (the result of the last call, for a point that moves): a Newton iteration on (r - point) . r\' = 0, the step limited to a quarter of the segment, continued into the neighbouring segment and stopped at the ends of the curve, converged when the step is below tolerance times the length of the segment; if it fails (the second derivative of the squared distance not positive, or not converged in maxIterations), it starts again from the closest of 9 points of the segment and of its neighbours; returns (segment, s, iterations), iterations -1 if it did not converge'),
    ]:
    module.DefPyFunctionAccess(cClass=classStr, pyName=name, cName=cName, description=description,
                               argList=argList, defaultArgs=defaultArgs, argTypes=argTypes, returnType=curveReturnType)
module.DefPyFunctionAccess(cClass=classStr, pyName='__repr__', cName='[](const PyCurve &item) {\n            return item.ToString(); }',
                           description='the string representation of the Curve', returnType='str', isLambdaFunction=True)
module.DefPyFinishClass('Curve')

#the surface of the surface markers (docs/dev/internals/surfaces.md); exudyn.surfaces writes the matrix of its patches
classStr = 'PySurface'
module.DefPyStartClass(classStr, 'Surface', 'A Surface is a surface in 3D of rectangular patches, the surface of the surface markers in C++: each patch maps (u, v) in [0, 1]^2 to a point. It is given by a matrix with one row per patch, [type, data...] (rows padded with zeros): type 1 a plane, the corner p0 and the edges a, b (3 values each), r = p0 + u a + v b; type 2 a part of a cylinder, the center c, the rotation matrix R0 (9 values, by rows) whose third column is the axis, the radius, the angles phi0, phi1, the heights z0, z1 and the orientation of the normal (1 outward, -1 inward), r = c + R0 [rho cos(phi), rho sin(phi), z] with phi from phi0 to phi1 along u and z from z0 to z1 along v; type 3 a part of an ellipsoid, the center c, R0, the semi-axes a, b, c, the longitudes phi0, phi1, the latitudes theta0, theta1 in [-pi/2, pi/2] and the orientation, r = c + R0 [a cos(theta) cos(phi), b cos(theta) sin(phi), c sin(theta)], a sphere for equal semi-axes; type 4 a Bezier patch, the degrees p and q in u and v (1 to 5) and the (p+1)(q+1) control points P_ij, i along u, j along v, in the order of the index i (q+1) + j; type 5 a Gregory triangle, the corners p0, p1, p2 (counterclockwise about the normal) and the unit normals n0, n1, n2 of the surface there, a smooth triangle through the corners with these normals, tangent plane continuous with the triangles of the same corners and normals at its edges, on the collapsed square xi = u (1 - v), eta = v along the edges 0-1 and 0-2. The normal of a plane and of a Bezier patch is r_u x r_v normalized, so the order of u and v decides its side; of a Gregory triangle (p1 - p0) x (p2 - p0) decides it, also at the corner v = 1; of a cylinder and an ellipsoid it is the normal of the exact surface times the orientation, also at the poles, where r_u vanishes. The functions of exudyn.surfaces write the matrix. A patch is evaluated at any (u, v), also outside [0, 1]^2, where its map continues; the closest point stays on the patch.',
                       subSection=True, labelName='sec:cutilities-surface', forbidPythonConstructor=True)
module.DefStartTable('Surface')
module.CppCode('        .def(py::init<const py::object&>(), py::arg("patches"))\n')
module.AddDocuList(['Surface(patches): the surface of the matrix patches, one row per patch as above; a wrong type or degree, too few columns, a non-zero padding, parallel edges of a plane, the corners of a Gregory triangle on a line or a normal of it zero, to the other side or along an edge, a radius or semi-axis that is not positive, an empty range, a latitude beyond pi/2, an orientation other than 1 or -1, or a frame R0 that is no rotation matrix raises a ValueError'])
for (name, cName, argList, defaultArgs, argTypes, surfaceReturnType, description) in [
    ('NumberOfPatches', 'NumberOfPatches', [], [], [], 'int', 'the number of patches'),
    ('Evaluate', 'EvaluatePy', ['patch', 'u', 'v'], [], ['int', 'float', 'float'], 'dict',
     "the surface at (u, v) of a patch, also outside [0, 1]^2, as a dict: 'position' r, 'r_u', 'r_v' its derivatives by u and v, 'r_uu', 'r_uv', 'r_vv' the second derivatives, 'normal' the unit normal n, 'normal_u', 'normal_v' its derivatives by u and v; parallel tangents of a plane or Bezier patch, where the normal is not defined, raise a ValueError"),
    ('Position', 'PositionPy', ['patch', 'u', 'v'], [], ['int', 'float', 'float'], 'NDArray', 'the position at (u, v) of a patch, without the derivatives'),
    ('BoundingBox', 'BoundingBoxPy', ['patch'], [], ['int'], 'tuple[NDArray, NDArray]',
     'the corners (pMin, pMax) of an axis-aligned box that contains the patch on [0, 1]^2: of a plane the box of its corners, of a Bezier patch the box of its control points, whose convex hull contains it, of a cylinder or ellipsoid patch the box of the corners of its box in the local frame, which follows its angular ranges'),
    ('ClosestPoint', 'ClosestPointPy', ['point', 'patch', 'u', 'v', 'tolerance', 'maxIterations'], ['', '', '0.5', '0.5', '1e-12', '20'], [vector, 'int', 'float', 'float', 'float', 'int'], 'tuple[float, float, int]',
     'the point of the patch closest to point, started at (u, v) (the result of the last call, for a point that moves): a Newton iteration on (r - point) . r_u = 0 and (r - point) . r_v = 0, bounded to [0, 1]^2 (a parameter at a bound stays there while the distance decreases outward), the step limited to a quarter of the patch, converged when the step is below tolerance; a parameter on which r does not depend, at the pole of an ellipsoid, is kept; where the Hessian of the squared distance is not positive, far from the point, the Gauss-Newton matrix of the tangents replaces it; if it fails (both not positive, or not converged in maxIterations), it starts again from the closest of 9 x 9 points of the patch; returns (u, v, iterations), iterations -1 if it did not converge'),
    ('FindClosestPoint', 'FindClosestPointPy', ['point', 'searchDistance'], [], [vector, 'float'], 'tuple[int, float, float, float]',
     'the point of the surface closest to point, among the patches whose boxes are closer to point than searchDistance, each by ClosestPoint started in its middle; returns (patch, u, v, distance), or (-1, 0, 0, -1) if no box is in reach'),
    ]:
    module.DefPyFunctionAccess(cClass=classStr, pyName=name, cName=cName, description=description,
                               argList=argList, defaultArgs=defaultArgs, argTypes=argTypes, returnType=surfaceReturnType)
module.DefPyFunctionAccess(cClass=classStr, pyName='__repr__', cName='[](const PySurface &item) {\n            return item.ToString(); }',
                           description='the string representation of the Surface', returnType='str', isLambdaFunction=True)
module.DefPyFinishClass('Surface')

#a heading of their own, so that the functions after the classes are not read as functions of the last class
module.AddDocu(r"""The functions of the convex shapes and of the solid meshes are:""", section='Functions of shapes and meshes',
               sectionLevel=2, sectionLabel='sec-cutilities-shapemeshfunctions')
module.DefPyFunctionAccess(cClass='', pyName='Distance', cName='PyCUtilities::Distance',
                           description='the signed distance of two ConvexShape in the frames HT0 and HT1 (exu.HT or 4x4 matrix) as a tuple (distance, point0, point1, normal): distance negative for a penetration (minus the penetration depth), point0 and point1 the closest points of the shapes (the deepest points of a penetration), normal the unit vector from shape 0 to shape 1, all global; by GJK on the cores (the sphere a point, the capsule a segment, their radii subtracted) and EPA where the cores overlap, to the rounding for spheres, capsules, boxes, triangles and points; a cylinder, whose curved side GJK and EPA approach slowly, is refined by alternating projections of the closest points (separated) and by moving shape 1 out along the normal (penetrating), to about 1e-12 of the size of the shapes when they are apart and 1e-7 within about 1e-6 of contact; with analytic=True a sphere and a cylinder by the closed formula',
                           argList=['shape0', 'HT0', 'shape1', 'HT1', 'analytic'], defaultArgs=['', '', '', '', 'true'],
                           argTypes=['ConvexShape', 'HT', 'ConvexShape', 'HT', 'bool'], returnType='tuple[float, NDArray, NDArray, NDArray]')

#the strains and stresses at the nodes of a solid mesh of one element type, e.g. the postprocessing modes of FEMmodel (#3939)
module.DefPyFunctionAccess(cClass='', pyName='SolidMeshNodalOutputs', cName='PyCUtilities::SolidMeshNodalOutputs',
                           description='the strains or stresses at the nodes of a mesh of solid elements of one type for many displacement fields, with the element formulas of ObjectSolidFEM and ObjectSolidElement in linear kinematics and the default integration rule of the type, at each node averaged over its elements of one material, the first of them in elementMaterials, as the stresses jump between materials; positions: n x 3; elements: rows of the node numbers of one element type in the order of Abaqus, 4 (Tet4, C3D4), 10 (Tet10, C3D10), 8 (Hex8, C3D8), 20 (Hex20, C3D20), 6 (Wedge6, C3D6), 15 (Wedge15, C3D15) or 5 (Pyramid5, C3D5); displacementFields: 3n x m, the fields as columns, x, y, z per node; material: a material item, e.g. MaterialSolidBasic, or its dict (None for strains), or a list of them with elementMaterials, the index of the material of each element; outputVariableType: StrainLocal or StressLocal; numberOfThreads: the threads over the fields, 0 for all cores; returns n x 6m, the six Voigt components (xx, yy, zz, yz, xz, xy) of field j in the columns 6j to 6j+5, the layout of the postprocessing modes of FEMmodel',
                           argList=['positions', 'elements', 'displacementFields', 'material', 'outputVariableType', 'elementMaterials', 'numberOfThreads'],
                           defaultArgs=['', '', '', 'py::none()', 'exu.OutputVariableType::StressLocal', 'py::none()', '0'],
                           argTypes=[vector, vector, vector, 'Any', 'OutputVariableType', vector, 'int'], returnType='NDArray')

#the Jacobians of the elements of a solid mesh of one element type, for FEMmodel.CheckMesh
module.DefPyFunctionAccess(cClass='', pyName='SolidMeshJacobians', cName='PyCUtilities::SolidMeshJacobians',
                           description='the Jacobian J = dX/d(xi, eta, zeta) of the reference positions of each element of a mesh of solid elements of one type, with the shape functions of ObjectSolidFEM and ObjectSolidElement, at the corners of the element - without the apex of Pyramid5, where det J = 0 for every pyramid - and at its centroid in natural coordinates, the corners first; positions: n x 3; elements: rows of the node numbers of one element type in the order of Abaqus, as for SolidMeshNodalOutputs; returns (determinants, scaledJacobians), each with one row per element and one column per point: det J, and the scaled Jacobian det J/(|J_0| |J_1| |J_2|) of the columns J_k of J, between -1 and 1 and independent of the size of the element, 0 for a zero column; det J > 0 for a positively oriented element, the corners in the order of Abaqus',
                           argList=['positions', 'elements'],
                           argTypes=[vector, vector], returnType='tuple[NDArray, NDArray]')
#the shape functions of the solid elements and of their faces and their inverse maps, for FEMmodel.GetEmbeddedPoint and TieSurfaces (#3989, #3990)
for (name, argList, defaultArgs, argTypes, returnType, description) in [
    ('SolidShapeFunctions', ['numberOfNodes', 'localPosition'], ['', ''], ['int', vector], 'tuple[NDArray, NDArray]',
     'the shape functions of the solid elements of ObjectSolidFEM and ObjectSolidElement at the natural coordinates localPosition of an element of numberOfNodes nodes, 4 (Tet4), 10 (Tet10), 8 (Hex8), 20 (Hex20), 6 (Wedge6), 15 (Wedge15) or 5 (Pyramid5), in the node order of Abaqus; the natural coordinates (xi, eta, zeta) are those of the tetrahedron 0 <= xi, eta, zeta, xi + eta + zeta <= 1, of the hexahedron [-1, 1]^3, of the wedge the triangle (xi, eta) times zeta in [-1, 1], of the pyramid the hexahedron [-1, 1]^3 collapsed to the apex at zeta = 1; returns (N, dN), N the n shape functions, dN their derivatives by (xi, eta, zeta), n x 3'),
    ('SolidFaceShapeFunctions', ['numberOfNodes', 'localPosition'], ['', ''], ['int', vector], 'tuple[NDArray, NDArray]',
     'the shape functions of a face of a solid element at its natural coordinates localPosition = (xi, eta), for numberOfNodes 3 or 6 (the triangle, corners at (0,0), (1,0), (0,1)) or 4 or 8 (the bilinear and the serendipity quadrilateral, corners at (-1,-1), (1,-1), (1,1), (-1,1)), the mid nodes of the edges 0-1, 1-2, ... after the corners, as the rows of FEMmodel.GetSolidElementFaceNodes; returns (N, dN), N the n shape functions, dN their derivatives by (xi, eta), n x 2'),
    ('SolidLocalPosition', ['nodePositions', 'point', 'tolerance', 'maxIterations'], ['', '', '1e-13', '30'], [vector, vector, 'float', 'int'], 'tuple',
     'the natural coordinates of SolidShapeFunctions of a point in a solid element given by its node positions (n x 3, n nodes in the order of Abaqus), the inverse of the map x = sum_i N_i x_i: Newton from the centroid of the element, converged when the distance of the mapped point from point is below tolerance times the size of the element (the largest distance of a node from the first); nodePositions may also be m x n x 3, m elements of one type at once; returns for one element (localPosition, depth, iterations), for m elements the arrays of them: depth the smallest distance of localPosition from the faces of the element, in the barycentric coordinates of the triangles and tetrahedra and in the coordinates on [-1, 1] halved, negative outside the element; iterations the Newton iterations, -1 if not converged in maxIterations or the Jacobian singular (an element turned inside out, or a point far outside)'),
    ('SolidFaceClosestPoint', ['nodePositions', 'point', 'tolerance', 'maxIterations'], ['', '', '1e-13', '30'], [vector, vector, 'float', 'int'], 'tuple',
     'the point of a face of SolidFaceShapeFunctions (n x 3 node positions, n = 3, 4, 6 or 8) closest to point: Gauss-Newton from the centre of the face, each step moved into the face, converged when the step of the natural coordinates is below tolerance; nodePositions may also be m x n x 3, m faces of one size at once; returns for one face (localPosition, distance, iterations), for m faces the arrays of them: localPosition (xi, eta) of the face point, distance its distance from point, iterations -1 if not converged in maxIterations'),
    ]:
    module.DefPyFunctionAccess(cClass='', pyName=name, cName='PyCUtilities::' + name, description=description,
                               argList=argList, defaultArgs=defaultArgs, argTypes=argTypes, returnType=returnType)


#the element formulas of the solid elements on a mesh without a system, for exudyn.FEM.nonlinear.MeshEvaluator (#4052)
classStr = 'PySolidMeshEvaluator'
module.DefPyStartClass(classStr, 'SolidMeshEvaluator', 'A SolidMeshEvaluator evaluates the element formulas of ObjectSolidFEM and ObjectSolidElement on a mesh of solid elements of one type without a system and without a time integration: geometrically nonlinear (total Lagrangian), elastic, at rest - no damping, no temperature; the reference data of the elements are computed once, every function is stateless. Displacements are 3 values per mesh node, a vector of 3n (x, y, z per node) or n x 3; sparse matrices are returned as the arrays (data, indices, indptr) of a CSR matrix of 3n x 3n, e.g. for scipy.sparse.csr_matrix((data, indices, indptr), shape=(3*n, 3*n)), with 3 x 3 blocks of all pairs of nodes of an element; the elements run on threads, colored so that the elements at a time share no node and the sums do not depend on the threads. exudyn.FEM.nonlinear.MeshEvaluator holds one per element type of a FEMmodel.',
                       subSection=True, labelName='sec:cutilities-solidmeshevaluator', forbidPythonConstructor=True)
module.DefStartTable('SolidMeshEvaluator')
module.CppCode('        .def(py::init<const py::object&, const py::object&, const py::object&, const py::object&, Index, bool, bool, Index>(), py::arg("positions"), py::arg("elements"), py::arg("material"), py::arg("elementMaterials") = py::none(), py::arg("numberOfIntegrationPoints") = 0, py::arg("enforceFullIntegration") = false, py::arg("meanDilatation") = false, py::arg("numberOfThreads") = 0)\n')
module.AddDocuList(['SolidMeshEvaluator(positions, elements, material, elementMaterials=None, numberOfIntegrationPoints=0, enforceFullIntegration=False, meanDilatation=False, numberOfThreads=0): positions n x 3; elements rows of the node numbers of one element type in the order of Abaqus, as for SolidMeshNodalOutputs; material a material item, e.g. MaterialSolidBasic, or its dict, or a list of them with elementMaterials, the index of the material of each element; materials with a history (plasticity, viscoelasticity) and MaterialSolidUser are refused; numberOfIntegrationPoints, enforceFullIntegration and meanDilatation as the parameters of ObjectSolidFEM and ObjectSolidElement; numberOfThreads 0 for all cores'])
for (name, argList, argTypes, evaluatorReturnType, description) in [
    ('NumberOfElements', [], [], 'int', 'the number of elements'),
    ('NumberOfPoints', [], [], 'int', 'the number of integration points of an element'),
    ('InternalForces', ['u'], [vector], 'NDArray', 'the internal forces f(u) of the elements, 3n, of the displacements u; the left-hand side of the static equations f(u) = external forces'),
    ('TangentStiffness', ['u'], [vector], 'tuple[NDArray, NDArray, NDArray]', 'the tangent stiffness K_T(u) = df/du at the displacements u, as CSR arrays (data, indices, indptr); at u = 0 the linear stiffness matrix'),
    ('TangentDirectionalDerivative', ['u', 'v'], [vector, vector], 'tuple[NDArray, NDArray, NDArray]', 'the derivative d/de K_T(u + e v) at e = 0 of the tangent stiffness at the displacements u in the direction v, as CSR arrays (data, indices, indptr); by the central difference of the element tangents with e max|v| = 1e-4 of the largest extent of the positions: exact to round-off for St. Venant-Kirchhoff (MaterialSolidBasic), whose tangent is quadratic in u, of the order e^2 for the other laws'),
    ('GeometricStiffness', ['stress'], [vector], 'tuple[NDArray, NDArray, NDArray]', 'the geometric stiffness K_G of a given stress, the part sum_g w_g (dN_i/dX . S_g dN_j/dX) I_3 of the tangent stiffness, with the second Piola-Kirchhoff stress S_g of each integration point, as CSR arrays (data, indices, indptr); stress: one row of 6 values (Voigt: xx, yy, zz, yz, xz, xy) per integration point, the points of element 0 first, the layout of IntegrationPointStresses and of initialStress of ObjectSolidFEM'),
    ('IntegrationPointStresses', ['u'], [vector], 'NDArray', 'the second Piola-Kirchhoff stress (Voigt: xx, yy, zz, yz, xz, xy) at the integration points of the displacements u, one row per point, the points of element 0 first: the stress of GeometricStiffness, the StressLocal of the points of ObjectSolidFEM'),
    ('IntegrationPointPositions', [], [], 'NDArray', 'the reference positions of the integration points, one row of 3 per point, the points of element 0 first'),
    ('ProjectedElementForces', ['Psi', 'Q'], [vector, vector], 'NDArray', 'the element forces projected on a basis, Psi_e^T f_e(Psi_e q_s) of each element e and snapshot s, Psi_e the rows of the basis Psi (3n x m) of the nodes of the element, q_s the columns of Q (m x N_s); returns nElements x (N_s m), row e the m values of snapshot 0, then of snapshot 1, ...; summed over the elements, Psi^T f(Psi q_s)'),
    ('StrainEnergy', ['u'], [vector], 'float', 'the strain energy of the displacements u, whose gradient is InternalForces(u)'),
    ]:
    module.DefPyFunctionAccess(cClass=classStr, pyName=name, cName=name, description=description,
                               argList=argList, argTypes=argTypes, returnType=evaluatorReturnType)
module.DefPyFunctionAccess(cClass=classStr, pyName='__repr__', cName='[](const PySolidMeshEvaluator &item) {\n            return item.ToString(); }',
                           description='the string representation of the SolidMeshEvaluator', returnType='str', isLambdaFunction=True)
module.DefPyFinishClass('SolidMeshEvaluator')

module.CppCode('        }\n        }\n')
module.DefFinishTable()
