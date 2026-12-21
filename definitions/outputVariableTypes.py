#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# Exudyn: the OutputVariableType registrator
#
# One entry per output variable. This is the ONLY place where an output variable is declared:
# the C++ enum, GetOutputVariableTypeString(), IsOutputVariableTypeForReferenceConfiguration()
# and the pybind11 / documentation table are all generated from it. Before this file existed
# those four were kept in step by hand, and they had drifted - CoordinatesTotal had no string
# (issue #2408) and the two energies never reached Python.
#
#           DESCRIPTIONS: read definitions/README.md, section "Writing a
#           description", before writing or changing one - what the text may
#           contain, and how it is checked.
#
# bit:  the position in the 64 bit mask. ALLOCATED ONCE AND NEVER REUSED, so a value written
#       to a file by an older version keeps its meaning. Add a new variable with the next free
#       bit; the emitter refuses duplicates and anything >= 64. The exception: UserType0 to
#       UserType3 take the last four bits and move up for a new variable (files and Python use
#       their names); no bit below them is free.
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++


class OutputVariable:
    """One output variable: its name, its permanently allocated bit, the description shown in
    Python and in the documentation, and whether it can be evaluated in the reference
    configuration."""

    def __init__(self, name, bit, description, referenceConfiguration=False, reserved=False, userType=None):
        self.name = name
        self.bit = bit
        self.description = description
        self.referenceConfiguration = referenceConfiguration
        self.reserved = reserved
        self.userType = userType #index 0-3 of a user type, whose name the user sets (#2989)


#the listing order is the order in which the variables appear in Python and in the generated
#documentation table; the bit is what defines the value, so the two are independent.
outputVariableTypes = [
    OutputVariable('_None', None,
                   'no value; used, e.g., to select no output variable in contour plot'),
    OutputVariable('Distance', 0,
                   'e.g., measure distance in spring damper connector',
                   referenceConfiguration=True),
    OutputVariable('Position', 1,
                   'measure 3D position, e.g., of node or body',
                   referenceConfiguration=True),
    OutputVariable('Displacement', 2,
                   'measure displacement; usually difference between current position and reference position',
                   referenceConfiguration=True),
    OutputVariable('DisplacementLocal', 3,
                   'measure local displacement, e.g., in local joint coordinates',
                   referenceConfiguration=True),
    OutputVariable('Velocity', 4,
                   'measure (translational) velocity of node or object'),
    OutputVariable('VelocityLocal', 5,
                   'measure local (translational) velocity, e.g., in local body or joint coordinates'),
    OutputVariable('Acceleration', 6,
                   'measure (translational) acceleration of node or object'),
    OutputVariable('AccelerationLocal', 7,
                   'measure (translational) acceleration of node or object in local coordinates'),
    OutputVariable('RotationMatrix', 8,
                   'measure rotation matrix of rigid body node or object',
                   referenceConfiguration=True),
    OutputVariable('Rotation', 13,
                   'measure, e.g., scalar rotation of 2D body, Euler angles of a 3D object or rotation within a joint; the Tait-Bryan angles (xyz) of a 3D rotation are unique for a rotation about x or z up to plus/minus 180 degrees and about y up to plus/minus 90 degrees, where they are singular; for larger rotations see RotationVector',
                   referenceConfiguration=True),
    OutputVariable('AngularVelocity', 9,
                   'measure angular velocity of node or object'),
    OutputVariable('AngularVelocityLocal', 10,
                   'measure local (body-fixed) angular velocity of node or object'),
    OutputVariable('AngularAcceleration', 11,
                   'measure angular acceleration of node or object'),
    OutputVariable('AngularAccelerationLocal', 12,
                   'measure angular acceleration of node or object in local coordinates'),
    OutputVariable('CoordinatesTotal', 14,
                   'measure the total coordinates (including reference configuration) of a node or object; otherwise the same as Coordinates'),
    OutputVariable('Coordinates', 15,
                   'measure the coordinates of a node or object; coordinates just contain displacements, but not the reference (position or rotation) values - see also definition of respective nodes or objects',
                   referenceConfiguration=True),
    OutputVariable('Coordinates_t', 16,
                   'measure the time derivative of coordinates (= velocity coordinates) of a node or object'),
    OutputVariable('Coordinates_tt', 17,
                   'measure the second time derivative of coordinates (= acceleration coordinates) of a node or object'),
    OutputVariable('SlidingCoordinate', 18,
                   'measure sliding coordinate in sliding joint',
                   referenceConfiguration=True),
    OutputVariable('Director1', 19,
                   'measure a director (e.g., of a rigid body frame), or a slope vector in local 1 or x-direction',
                   referenceConfiguration=True),
    OutputVariable('Director2', 20,
                   'measure a director (e.g., of a rigid body frame), or a slope vector in local 2 or y-direction',
                   referenceConfiguration=True),
    OutputVariable('Director3', 21,
                   'measure a director (e.g., of a rigid body frame), or a slope vector in local 3 or z-direction',
                   referenceConfiguration=True),
    OutputVariable('Force', 22,
                   'measure global force, e.g., in joint or beam (resultant force), or generalized forces; see description of according object'),
    OutputVariable('ForceLocal', 23,
                   'measure local force, e.g., in joint or beam (resultant force)'),
    OutputVariable('Torque', 24,
                   'measure torque, e.g., in joint or beam (resultant couple/moment)'),
    OutputVariable('TorqueLocal', 25,
                   'measure local torque, e.g., in joint or beam (resultant couple/moment)'),
    OutputVariable('Strain', 26,
                   'measure global strain, e.g., the Euler-Almansi strain of a solid finite element in global coordinates'),
    OutputVariable('Stress', 27,
                   'measure global stress, e.g., the Cauchy stress of a solid finite element in global coordinates; choosing component==-1 will result in the computation of the Mises stress'),
    OutputVariable('StrainLocal', 28,
                   'measure local strain, e.g., axial strain in cross section frame of beam or Green-Lagrange strain'),
    OutputVariable('StressLocal', 29,
                   'measure local stress, e.g., axial stress in cross section frame of beam or Second Piola-Kirchoff stress; choosing component==-1 will result in the computation of the Mises stress'),
    OutputVariable('StrainPlasticLocal', 40,
                   'measure the plastic part of a local strain, e.g., the plastic Green-Lagrange strain of a solid finite element with plasticity, as StrainLocal; choosing component==-1 will result in the equivalent strain'),
    OutputVariable('Temperature', 41,
                   'measure the temperature, e.g., the prescribed temperature of a solid finite element at a local position or a mesh node'),
    OutputVariable('HistoryLocal', 42,
                   'measure the history variables of a material law, e.g., those of MaterialSolidUser at the integration points of a solid finite element, at a local position or a mesh node; the component chooses one of them'),
    OutputVariable('CurvatureLocal', 30,
                   'measure local curvature; may be scalar or vectorial: twist and curvature of beam in cross section frame'),
    OutputVariable('ConstraintEquation', 31,
                   'evaluates constraint equation (=current deviation or drift of constraint equation)',
                   referenceConfiguration=True),
    OutputVariable('KineticEnergy', 32,
                   'measure kinetic energy of a body, position independent'),
    OutputVariable('PotentialEnergy', 33,
                   'measure potential (=elastic) energy of a body or connector, position independent'),
    OutputVariable('HomogeneousTransformation', 34,
                   'measure the homogeneous transformation of a node, body point or marker: its rotation matrix A and position p as the 4x4 matrix [A p; 0 1]; the Get...Output functions return it as exu.HT, a sensor stores its 16 components row by row; every item with Position and RotationMatrix provides it',
                   referenceConfiguration=True),
    OutputVariable('HomogeneousTransformationLocal', 35,
                   'measure the homogeneous transformation of a frame relative to another, e.g., of joint frame J1 in joint frame J0: the 4x4 matrix [A p; 0 1] with the relative rotation matrix A and the relative position p in the first frame; returned and stored as HomogeneousTransformation',
                   referenceConfiguration=True),
    OutputVariable('RotationVector', 36,
                   'measure a rotation of any size, by sensors only: the rotation vector of the rotation matrix of a node, body point, marker or kinematic tree link, or of the rotation of joint frame J1 relative to J0 of a connector with HomogeneousTransformationLocal, continued from the last stored row of the sensor to the vector along the same axis closest to it, so that a joint or a body is followed over several turns; needs storeInternal=True, and the item must turn less than half a turn between two writes of the sensor; for a fixed axis its length is the angle turned in total, for a changing axis it depends on the path; mbs.Get...Output does not provide it',
                   referenceConfiguration=True),
    OutputVariable('ForceCoordinates', 37,
                   'measure the generalized forces on the coordinates of a body by SensorBody: the forces of the connectors, constraints, loads and GeneralContacts acting on its coordinates, a vector of the size of its coordinates, in their order; for mass points, rigid bodies, FFRF bodies and superelements'),
    OutputVariable('Info', 38,
                   'measure the values special to an item, a vector whose components the page of the item lists, e.g. the eccentricity ratio, the attitude angle and the Sommerfeld number of ObjectJournalBearing; its components have names, which the legends of the scopes and PlotSensor show if the sensor has no componentNames'),
    OutputVariable('Pressure', 39,
                   'measure the pressure of an item, in Pa: e.g. the pressures of the two chambers of ObjectConnectorHydraulicActuatorSimple, or the largest pressure of the film of ObjectJournalBearing'),
    OutputVariable('Flow', 43,
                   'measure the volume flow of an item, in m^3/s: e.g. the flows through the two valves of ObjectConnectorHydraulicActuatorSimple into its chambers, or the side flow of the film of ObjectJournalBearing'),
    ] + [OutputVariable('UserType' + str(i), 44 + i, 'a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value', userType=i) for i in range(4)]

#bits allocated to variables that were considered and are not implemented. They are listed so
#that the numbers are never handed out again; the emitter writes them as a comment.
reservedBits = [
    ]

#one module-level constant per variable - OVPosition, OVForceLocal, ... - so an item definition
#names an output variable instead of spelling it as a string. A typo is then a NameError at load
#time rather than a key that silently never matches. Written as a loop and not as 34 hand-kept
#lines, because a second list is exactly what this file exists to remove.
for _variable in outputVariableTypes:
    globals()['OV' + _variable.name] = _variable
del _variable
