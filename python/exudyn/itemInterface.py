#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is the Exudyn item interface
# 
# Details:  automatically generated file for conversion of item (node, object, marker, ...) data to dictionaries
# 
# Author:   Johannes Gerstmayr
# Date:     2019-07-01 (first created)
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn #for exudyn.InvalidIndex() and other exudyn native structures needed in RigidBodySpringDamper
import numpy as np
import copy
from typing import Protocol, Union 


#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'IIDiagMatrix', 'CheckForValidUInt', 'CheckForValidPInt', 'CheckForValidUReal',
    'CheckForValidPReal', 'IsValidNumber', 'CheckForValidNumpyArray', 'userFunctionArgsDict',
    'NodeUserPositionUserFunction', 'NodeUserPositionJacobianUserFunction',
    'NodeUserRotationMatrixUserFunction', 'NodeUserRotationJacobianUserFunction',
    'ObjectGroundGraphicsDataUserFunction', 'ObjectRigidBodyGraphicsDataUserFunction',
    'ObjectRigidBody2DGraphicsDataUserFunction', 'ObjectGenericODE2ForceUserFunction',
    'ObjectGenericODE2MassMatrixUserFunction', 'ObjectGenericODE2JacobianUserFunction',
    'ObjectGenericODE2GraphicsDataUserFunction', 'ObjectGenericODE1RhsUserFunction',
    'ObjectGenericDAEForceUserFunction', 'ObjectGenericDAERhsUserFunction',
    'ObjectGenericDAEMassMatrixUserFunction', 'ObjectGenericDAEConstraintUserFunction',
    'ObjectGenericDAEJacobianUserFunction', 'ObjectGenericDAEPostNewtonStepUserFunction',
    'ObjectUserBodyMassMatrixUserFunction', 'ObjectUserBodyMassIntegralUserFunction',
    'ObjectUserBodyForceUserFunction', 'ObjectUserBodyPositionUserFunction',
    'ObjectUserBodyPositionJacobianUserFunction', 'ObjectUserBodyRotationMatrixUserFunction',
    'ObjectUserBodyRotationJacobianUserFunction', 'ObjectUserBodyOutputVariableUserFunction',
    'ObjectUserBodyGraphicsDataUserFunction', 'ObjectKinematicTreeForceUserFunction',
    'ObjectFFRFForceUserFunction', 'ObjectFFRFMassMatrixUserFunction',
    'ObjectFFRFreducedOrderForceUserFunction', 'ObjectFFRFreducedOrderMassMatrixUserFunction',
    'ObjectANCFCable2DAxialForceUserFunction', 'ObjectANCFCable2DBendingMomentUserFunction',
    'ObjectConnectorSpringDamperSpringForceUserFunction',
    'ObjectConnectorCartesianSpringDamperSpringForceUserFunction',
    'ObjectConnectorRigidBodySpringDamperSpringForceTorqueUserFunction',
    'ObjectConnectorRigidBodySpringDamperPostNewtonStepUserFunction',
    'ObjectConnectorInterfaceSpringDamperTractionUserFunction',
    'ObjectConnectorLinearSpringDamperSpringForceUserFunction',
    'ObjectConnectorTorsionalSpringDamperSpringTorqueUserFunction',
    'ObjectConnectorCoordinateSpringDamperSpringForceUserFunction',
    'ObjectConnectorCoordinateSpringDamperExtSpringForceUserFunction',
    'ObjectConnectorCoordinateSpringDamperExtPostNewtonStepUserFunction',
    'ObjectConnectorUserForceUserFunction', 'ObjectConnectorUserMarkerAccessUserFunction',
    'ObjectConnectorUserPostNewtonStepUserFunction', 'ObjectConnectorUserGraphicsDataUserFunction',
    'ObjectJointUserConstraintUserFunction', 'ObjectJointUserJacobianUserFunction',
    'ObjectJointUserGraphicsDataUserFunction', 'ObjectConnectorCoordinateOffsetUserFunction',
    'ObjectConnectorCoordinateOffsetUserFunction_t',
    'ObjectConnectorCoordinateVectorConstraintUserFunction',
    'ObjectConnectorCoordinateVectorJacobianUserFunction',
    'ObjectContactSphereTriangleContactForceUserFunction',
    'ObjectContactSphereCylinderContactForceUserFunction',
    'ObjectContactSphereCurveContactForceUserFunction',
    'ObjectContactSphereSurfaceContactForceUserFunction',
    'ObjectContactCircleCurveContactForceUserFunction',
    'ObjectContactCurveCurveContactForceUserFunction',
    'ObjectContactCylinderCylinderContactForceUserFunction',
    'ObjectContactConeConeContactForceUserFunction',
    'ObjectContactConeTriangleContactForceUserFunction',
    'ObjectContactConvexConvexContactForceUserFunction',
    'ObjectContactPrimitiveConvexContactForceUserFunction',
    'ObjectContactCylinderTriangleContactForceUserFunction',
    'ObjectJournalBearingForceUserFunction', 'ObjectJointGenericOffsetUserFunction',
    'ObjectJointGenericOffsetUserFunction_t', 'ObjectJointCurveCurveCoordinateUserFunction',
    'ObjectJointCurve2DCurveCoordinateUserFunction', 'MarkerBodyUserPositionUserFunction',
    'MarkerBodyUserPositionJacobianUserFunction', 'MarkerBodyUserRotationMatrixUserFunction',
    'MarkerBodyUserRotationJacobianUserFunction', 'MarkerNodeUserCoordinateUserFunction',
    'MarkerNodeUserCoordinateJacobianUserFunction', 'LoadForceVectorLoadVectorUserFunction',
    'LoadTorqueVectorLoadVectorUserFunction', 'LoadMassProportionalLoadVectorUserFunction',
    'LoadCoordinateLoadUserFunction', 'LoadDistributedLoadUserFunction',
    'LoadSurfacePressureLoadUserFunction', 'SensorUserFunctionSensorUserFunction',
    'MaterialSolidUserStressUserFunction', 'MaterialSolidUserPostNewtonUserFunction', 'VNodePoint',
    'NodePoint', 'Point', 'VPoint', 'VNodePoint2D', 'NodePoint2D', 'Point2D', 'VPoint2D',
    'VNodeRigidBodyEP', 'NodeRigidBodyEP', 'RigidEP', 'VRigidEP', 'VNodeRigidBodyRxyz',
    'NodeRigidBodyRxyz', 'RigidRxyz', 'VRigidRxyz', 'VNodeRigidBodyRotVecLG',
    'NodeRigidBodyRotVecLG', 'RigidRotVecLG', 'VRigidRotVecLG', 'VNodeRigidBody2D',
    'NodeRigidBody2D', 'Rigid2D', 'VRigid2D', 'VNode1D', 'Node1D', 'VNodePoint2DSlope1',
    'NodePoint2DSlope1', 'Point2DS1', 'VPoint2DS1', 'VNodePointSlope1', 'NodePointSlope1',
    'VNodePointSlope12', 'NodePointSlope12', 'VNodePointSlope23', 'NodePointSlope23',
    'VNodeGenericODE2', 'NodeGenericODE2', 'VNodeGenericODE1', 'NodeGenericODE1', 'VNodeGenericAE',
    'NodeGenericAE', 'VNodeGenericData', 'NodeGenericData', 'VNodePointGround', 'NodePointGround',
    'PointGround', 'VPointGround', 'VNodeUser', 'NodeUser', 'VObjectGround', 'ObjectGround',
    'VObjectMassPoint', 'ObjectMassPoint', 'MassPoint', 'VMassPoint', 'VObjectMassPoint2D',
    'ObjectMassPoint2D', 'MassPoint2D', 'VMassPoint2D', 'VObjectMass1D', 'ObjectMass1D', 'Mass1D',
    'VMass1D', 'VObjectRotationalMass1D', 'ObjectRotationalMass1D', 'Rotor1D', 'VRotor1D',
    'VObjectRigidBody', 'ObjectRigidBody', 'RigidBody', 'VRigidBody', 'VObjectRigidBody2D',
    'ObjectRigidBody2D', 'RigidBody2D', 'VRigidBody2D', 'VObjectGenericODE2', 'ObjectGenericODE2',
    'VObjectGenericODE1', 'ObjectGenericODE1', 'VObjectGenericDAE', 'ObjectGenericDAE',
    'VObjectUserBody', 'ObjectUserBody', 'VObjectKinematicTree', 'ObjectKinematicTree',
    'KinematicTree', 'VKinematicTree', 'VObjectFFRF', 'ObjectFFRF', 'VObjectFFRFreducedOrder',
    'ObjectFFRFreducedOrder', 'CMSobject', 'VCMSobject', 'VObjectANCFCable', 'ObjectANCFCable',
    'Cable', 'VCable', 'VObjectANCFCable2D', 'ObjectANCFCable2D', 'Cable2D', 'VCable2D',
    'VObjectALEANCFCable2D', 'ObjectALEANCFCable2D', 'ALECable2D', 'VALECable2D', 'VObjectANCFBeam',
    'ObjectANCFBeam', 'ANCFBeam', 'VANCFBeam', 'VObjectBeamGeometricallyExact2D',
    'ObjectBeamGeometricallyExact2D', 'Beam2D', 'VBeam2D', 'VObjectBeamGeometricallyExact',
    'ObjectBeamGeometricallyExact', 'Beam3D', 'VBeam3D', 'VObjectANCFThinPlate',
    'ObjectANCFThinPlate', 'VObjectSolidTetrahedron', 'ObjectSolidTetrahedron',
    'VObjectSolidElement', 'ObjectSolidElement', 'VObjectSolidFEM', 'ObjectSolidFEM',
    'VObjectReducedSolidForces', 'ObjectReducedSolidForces', 'VObjectConnectorSpringDamper',
    'ObjectConnectorSpringDamper', 'SpringDamper', 'VSpringDamper',
    'VObjectConnectorCartesianSpringDamper', 'ObjectConnectorCartesianSpringDamper',
    'CartesianSpringDamper', 'VCartesianSpringDamper', 'VObjectConnectorRigidBodySpringDamper',
    'ObjectConnectorRigidBodySpringDamper', 'RigidBodySpringDamper', 'VRigidBodySpringDamper',
    'VObjectConnectorInterfaceSpringDamper', 'ObjectConnectorInterfaceSpringDamper',
    'VObjectJointInterface', 'ObjectJointInterface', 'VObjectConnectorLinearSpringDamper',
    'ObjectConnectorLinearSpringDamper', 'LinearSpringDamper', 'VLinearSpringDamper',
    'VObjectConnectorTorsionalSpringDamper', 'ObjectConnectorTorsionalSpringDamper',
    'TorsionalSpringDamper', 'VTorsionalSpringDamper', 'VObjectConnectorCoordinateSpringDamper',
    'ObjectConnectorCoordinateSpringDamper', 'CoordinateSpringDamper', 'VCoordinateSpringDamper',
    'VObjectConnectorCoordinateSpringDamperExt', 'ObjectConnectorCoordinateSpringDamperExt',
    'CoordinateSpringDamperExt', 'VCoordinateSpringDamperExt', 'VObjectConnectorGravity',
    'ObjectConnectorGravity', 'ConnectorGravity', 'VConnectorGravity',
    'VObjectConnectorHydraulicActuatorSimple', 'ObjectConnectorHydraulicActuatorSimple',
    'HydraulicActuatorSimple', 'VHydraulicActuatorSimple', 'VObjectConnectorUser',
    'ObjectConnectorUser', 'VObjectJointUser', 'ObjectJointUser',
    'VObjectConnectorReevingSystemSprings', 'ObjectConnectorReevingSystemSprings',
    'ReevingSystemSprings', 'VReevingSystemSprings', 'VObjectConnectorDistance',
    'ObjectConnectorDistance', 'DistanceConstraint', 'VDistanceConstraint',
    'VObjectConnectorCoordinate', 'ObjectConnectorCoordinate', 'CoordinateConstraint',
    'VCoordinateConstraint', 'VObjectConnectorCoordinateVector', 'ObjectConnectorCoordinateVector',
    'CoordinateVectorConstraint', 'VCoordinateVectorConstraint',
    'VObjectConnectorRollingDiscPenalty', 'ObjectConnectorRollingDiscPenalty', 'RollingDiscPenalty',
    'VRollingDiscPenalty', 'VObjectContactConvexRoll', 'ObjectContactConvexRoll',
    'VObjectContactCoordinate', 'ObjectContactCoordinate', 'VObjectContactCircleCable2D',
    'ObjectContactCircleCable2D', 'VObjectContactFrictionCircleCable2D',
    'ObjectContactFrictionCircleCable2D', 'VObjectContactSphereSphere', 'ObjectContactSphereSphere',
    'VObjectContactSphereTorus', 'ObjectContactSphereTorus', 'VObjectContactSphereTriangle',
    'ObjectContactSphereTriangle', 'VObjectContactSphereCylinder', 'ObjectContactSphereCylinder',
    'VObjectContactSphereCurve', 'ObjectContactSphereCurve', 'VObjectContactSphereSurface',
    'ObjectContactSphereSurface', 'VObjectContactCircleCurve', 'ObjectContactCircleCurve',
    'VObjectContactCurveTriangle', 'ObjectContactCurveTriangle', 'VObjectContactCurveSurface',
    'ObjectContactCurveSurface', 'VObjectContactSurfaceSurface', 'ObjectContactSurfaceSurface',
    'VObjectContactCurveCurve', 'ObjectContactCurveCurve', 'VObjectContactCylinderCylinder',
    'ObjectContactCylinderCylinder', 'VObjectContactConeCone', 'ObjectContactConeCone',
    'VObjectContactConeTriangle', 'ObjectContactConeTriangle', 'VObjectContactConvexConvex',
    'ObjectContactConvexConvex', 'VObjectContactPrimitiveConvex', 'ObjectContactPrimitiveConvex',
    'VObjectContactCylinderTriangle', 'ObjectContactCylinderTriangle', 'VObjectJournalBearing',
    'ObjectJournalBearing', 'VObjectContactCurveCircles', 'ObjectContactCurveCircles',
    'CamFollowerContactPlanar', 'VCamFollowerContactPlanar', 'VObjectJointGeneric',
    'ObjectJointGeneric', 'GenericJoint', 'VGenericJoint', 'VObjectJointRevoluteZ',
    'ObjectJointRevoluteZ', 'RevoluteJointZ', 'VRevoluteJointZ', 'VObjectJointPrismaticX',
    'ObjectJointPrismaticX', 'PrismaticJointX', 'VPrismaticJointX', 'VObjectJointHelicalZ',
    'ObjectJointHelicalZ', 'HelicalJointZ', 'VHelicalJointZ', 'VObjectJointSpherical',
    'ObjectJointSpherical', 'SphericalJoint', 'VSphericalJoint', 'VObjectJointRollingDisc',
    'ObjectJointRollingDisc', 'RollingDiscJoint', 'VRollingDiscJoint', 'VObjectJointRevolute2D',
    'ObjectJointRevolute2D', 'RevoluteJoint2D', 'VRevoluteJoint2D', 'VObjectJointPrismatic2D',
    'ObjectJointPrismatic2D', 'PrismaticJoint2D', 'VPrismaticJoint2D', 'VObjectJointCurve',
    'ObjectJointCurve', 'CurveJoint', 'VCurveJoint', 'VObjectJointCurve2D', 'ObjectJointCurve2D',
    'CurveJoint2D', 'VCurveJoint2D', 'VObjectJointSliding2D', 'ObjectJointSliding2D',
    'SlidingJoint2D', 'VSlidingJoint2D', 'VObjectJointALEMoving2D', 'ObjectJointALEMoving2D',
    'ALEMovingJoint2D', 'VALEMovingJoint2D', 'VMarkerBodyMass', 'MarkerBodyMass',
    'VMarkerBodyPosition', 'MarkerBodyPosition', 'VMarkerBodyRigid', 'MarkerBodyRigid',
    'VMarkerNodePosition', 'MarkerNodePosition', 'VMarkerNodeRigid', 'MarkerNodeRigid',
    'VMarkerNodeCoordinate', 'MarkerNodeCoordinate', 'VMarkerNodeCoordinates',
    'MarkerNodeCoordinates', 'VMarkerNodeODE1Coordinate', 'MarkerNodeODE1Coordinate',
    'VMarkerNodeRotationCoordinate', 'MarkerNodeRotationCoordinate',
    'VMarkerBodiesRelativeTranslationCoordinate', 'MarkerBodiesRelativeTranslationCoordinate',
    'VMarkerBodiesRelativeRotationCoordinate', 'MarkerBodiesRelativeRotationCoordinate',
    'VMarkerRelativeTranslationCoordinate', 'MarkerRelativeTranslationCoordinate',
    'VMarkerRelativeRotationCoordinate', 'MarkerRelativeRotationCoordinate',
    'VMarkerSuperElementPosition', 'MarkerSuperElementPosition', 'VMarkerSuperElementRigid',
    'MarkerSuperElementRigid', 'VMarkerSuperElementInterface', 'MarkerSuperElementInterface',
    'VMarkerKinematicTreeRigid', 'MarkerKinematicTreeRigid', 'VMarkerObjectODE2Coordinates',
    'MarkerObjectODE2Coordinates', 'VMarkerBodyCable2DShape', 'MarkerBodyCable2DShape',
    'VMarkerBodyCable2DCoordinates', 'MarkerBodyCable2DCoordinates', 'VMarkerBodyUser',
    'MarkerBodyUser', 'VMarkerNodeUser', 'MarkerNodeUser', 'VMarkerRigidCurve', 'MarkerRigidCurve',
    'VMarkerRigidSurface', 'MarkerRigidSurface', 'VMarkerShellSurface', 'MarkerShellSurface',
    'VMarkerSuperElementSurface', 'MarkerSuperElementSurface', 'VMarkerBeamCurve',
    'MarkerBeamCurve', 'VMarkerSuperElementCurve', 'MarkerSuperElementCurve', 'VMarkerNodesSurface',
    'MarkerNodesSurface', 'VLoadForceVector', 'LoadForceVector', 'Force', 'VForce',
    'VLoadTorqueVector', 'LoadTorqueVector', 'Torque', 'VTorque', 'VLoadMassProportional',
    'LoadMassProportional', 'Gravity', 'VGravity', 'VLoadCoordinate', 'LoadCoordinate',
    'VLoadDistributed', 'LoadDistributed', 'VLoadSurfacePressure', 'LoadSurfacePressure',
    'VSensorNode', 'SensorNode', 'VSensorObject', 'SensorObject', 'VSensorBody', 'SensorBody',
    'VSensorSuperElement', 'SensorSuperElement', 'VSensorKinematicTree', 'SensorKinematicTree',
    'VSensorMarker', 'SensorMarker', 'VSensorLoad', 'SensorLoad', 'VSensorUserFunction',
    'SensorUserFunction', 'LawDampingRayleigh', 'LawThermalExpansion', 'LawPlasticityJ2',
    'LawViscoelasticMaxwell', 'LawThermalConduction', 'LawThermalCapacity', 'MaterialSolidBasic',
    'MaterialSolidNeoHooke', 'MaterialSolidMooneyRivlin', 'MaterialSolidUser',
    ]


#helper function for the visualization of an item: None for the defaults, its VItem class, or a dict
#with the parameters that differ from the defaults (#2342)
def _ItemVisualization(visualization, visualizationClass):
    if visualization is None:
        return visualizationClass()
    if isinstance(visualization, dict):
        try:
            return visualizationClass(**visualization)
        except TypeError as error:
            raise ValueError('visualization of ' + visualizationClass.__name__[1:] + ': ' + str(error)) from None
    return visualization

#helper function diagonal matrices, not needing numpy
def IIDiagMatrix(rowsColumns, value):
    m = []
    for i in range(rowsColumns):
        m += [rowsColumns*[0]]
        m[i][i] = value
    return m

    
#helper function to check valid range
def CheckForValidUInt(value, parameterName, objectName):
    if value < 0:
        raise ValueError("Error in "+objectName+": (int) parameter "+parameterName + " may not be negative, but received "+str(value))
        return 0
    return value

#helper function to check valid range
def CheckForValidPInt(value, parameterName, objectName):
    if value <= 0:
        raise ValueError("Error in "+objectName+": (int) parameter "+parameterName + " must be positive (> 0), but received "+str(value))
        return 1 #this position is usually not reached
    return value
    
#helper function to check valid range
def CheckForValidUReal(value, parameterName, objectName):
    if value < 0:
        raise ValueError("Error in "+objectName+": (float) parameter "+parameterName + " may not be negative, but received "+str(value))
        return 0.
    return value

#helper function to check valid range
def CheckForValidPReal(value, parameterName, objectName):
    if value <= 0:
        raise ValueError("Error in "+objectName+": (float) parameter "+parameterName + " must be positive (> 0), but received "+str(value))
        return 1. #this position is usually not reached
    return value

#helper: return True, if x is int, float, np.double, np.integer or similar types that can be automatically casted to pybind11
def IsValidNumber(x):
    if (isinstance(x, float) 
        or isinstance(x, int)
        or isinstance(x, np.double)
        or isinstance(x, np.integer)
        ):
        return True
    return False

#helper function to check valid range
def CheckForValidNumpyArray(value):
    if IsValidNumber(value): 
        return value
    else:
        return np.array(value)

#helper function of the items that take sectionData: the section parameters from the section, or as given, those not
#given with their defaults; parameters is a list of (name, value, default, entries of the section)
def _ParametersFromSection(objectName, section, parameters, renamed):
    if section is None:
        return tuple(default if value is None else value for (name, value, default, entries) in parameters)
    given = [name for (name, value, default, entries) in parameters if value is not None]
    given += [name for (name, value) in renamed if value is not None]
    if len(given):
        raise ValueError(objectName + ': sectionData and the section parameters ' + ', '.join(given) + ' given; '
                         + 'give either the section or the parameters')
    expected = 'PlateSection' if any(e.split('[')[0] in ['thickness', 'density', 'strainCoefficients', 'curvatureCoefficients',
                                                             'massProportionalDamping', 'stiffnessProportionalDamping',
                                                             'bendingStiffnessProportionalDamping']
                                     for p in parameters for e in p[3]) else 'BeamSection'
    if not isinstance(section, getattr(exudyn, expected)):
        raise TypeError(objectName + ': sectionData must be a ' + expected + ', but received ' + str(type(section)))
    def Entry(entry):
        parts = entry.replace(']', '').split('[')
        value = getattr(section, parts[0])
        for index in parts[1:]:
            value = value[int(index)]
        return value.item() if isinstance(value, np.generic) else value #a float, not a numpy scalar
    values = []
    used = {} #the diagonal entries used, per matrix
    for (name, value, default, entries) in parameters:
        candidates = [Entry(e) for e in entries]
        for (e, v) in zip(entries[1:], candidates[1:]):
            if v != candidates[0]:
                raise ValueError(objectName + ': ' + name + ' takes ' + ' = '.join(entries) + ', but ' + entries[0]
                                 + ' = ' + str(candidates[0]) + ' and ' + e + ' = ' + str(v))
        for e in entries:
            parts = e.replace(']', '').split('[')
            if len(parts) == 3:
                used.setdefault(parts[0], []).append(int(parts[1]))
        values.append(candidates[0])
    for (matrix, indices) in used.items(): #a coupling of the entries used cannot be represented
        m = getattr(section, matrix)
        for i in indices:
            for j in indices:
                if i != j and m[i][j] != 0:
                    raise ValueError(objectName + ': the entry ' + matrix + '[' + str(i) + '][' + str(j) + '] = '
                                     + str(m[i][j]) + ' of the section couples entries the object uses separately; '
                                     + 'it cannot be represented')
    return tuple(values)


userFunctionArgsDict = {'MainSystem,preStepUserFunction': [['MainSystem', 'Real'], ['mbs', 'arg0'], ['bool']],
        'MainSystem,postStepUserFunction': [['MainSystem', 'Real'], ['mbs', 'arg0'], ['bool']],
        'MainSystem,postNewtonFunction': [['MainSystem', 'Real'], ['mbs', 'arg0'], ['StdVector2D']],
        'NodeUser,positionUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'qRef', 'qTotal', 'q_t', 'parameters'], ['StdVector3D'], ['NodeUserPositionUserFunction']],
        'NodeUser,positionJacobianUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'qRef', 'qTotal', 'q_t', 'parameters'], ['py::object'], ['NodeUserPositionJacobianUserFunction']],
        'NodeUser,rotationMatrixUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'qRef', 'qTotal', 'q_t', 'parameters'], ['py::object'], ['NodeUserRotationMatrixUserFunction']],
        'NodeUser,rotationJacobianUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'qRef', 'qTotal', 'q_t', 'parameters'], ['py::object'], ['NodeUserRotationJacobianUserFunction']],
        'ObjectGround,graphicsDataUserFunction': [['MainSystem', 'Index'], ['mbs', 'itemNumber'], ['py::object'], ['ObjectGroundGraphicsDataUserFunction']],
        'ObjectRigidBody,graphicsDataUserFunction': [['MainSystem', 'Index'], ['mbs', 'itemNumber'], ['py::object'], ['ObjectRigidBodyGraphicsDataUserFunction']],
        'ObjectRigidBody2D,graphicsDataUserFunction': [['MainSystem', 'Index'], ['mbs', 'itemNumber'], ['py::object'], ['ObjectRigidBody2DGraphicsDataUserFunction']],
        'ObjectGenericODE2,forceUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'q', 'q_t'], ['StdVector'], ['ObjectGenericODE2ForceUserFunction']],
        'ObjectGenericODE2,massMatrixUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'q', 'q_t'], ['py::object'], ['ObjectGenericODE2MassMatrixUserFunction']],
        'ObjectGenericODE2,jacobianUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'Real', 'Real'], ['mbs', 't', 'itemNumber', 'q', 'q_t', 'fODE2', 'fODE2_t'], ['py::object'], ['ObjectGenericODE2JacobianUserFunction']],
        'ObjectGenericODE2,graphicsDataUserFunction': [['MainSystem', 'Index'], ['mbs', 'itemNumber'], ['py::object'], ['ObjectGenericODE2GraphicsDataUserFunction']],
        'ObjectGenericODE1,rhsUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector'], ['mbs', 't', 'itemNumber', 'q'], ['StdVector'], ['ObjectGenericODE1RhsUserFunction']],
        'ObjectGenericDAE,forceUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'q', 'q_t', 'y', 'x', 'parameters'], ['StdVector'], ['ObjectGenericDAEForceUserFunction']],
        'ObjectGenericDAE,rhsUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'q', 'q_t', 'y', 'x', 'parameters'], ['StdVector'], ['ObjectGenericDAERhsUserFunction']],
        'ObjectGenericDAE,massMatrixUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'q', 'q_t', 'y', 'x', 'parameters'], ['py::object'], ['ObjectGenericDAEMassMatrixUserFunction']],
        'ObjectGenericDAE,constraintUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector', 'StdVector', 'bool', 'StdVector'], ['mbs', 't', 'itemNumber', 'q', 'q_t', 'y', 'z', 'x', 'velocityLevel', 'parameters'], ['StdVector'], ['ObjectGenericDAEConstraintUserFunction']],
        'ObjectGenericDAE,jacobianUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector', 'StdVector', 'Real', 'Real', 'Real', 'StdVector'], ['mbs', 't', 'itemNumber', 'q', 'q_t', 'y', 'z', 'x', 'factorODE2', 'factorODE2_t', 'factorODE1', 'parameters'], ['py::object'], ['ObjectGenericDAEJacobianUserFunction']],
        'ObjectGenericDAE,postNewtonStepUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'q', 'q_t', 'y', 'z', 'x', 'x0', 'parameters'], ['StdVector'], ['ObjectGenericDAEPostNewtonStepUserFunction']],
        'ObjectUserBody,massMatrixUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'qRef', 'qTotal', 'q_t', 'parameters'], ['py::object'], ['ObjectUserBodyMassMatrixUserFunction']],
        'ObjectUserBody,massIntegralUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'qRef', 'qTotal', 'q_t', 'parameters'], ['py::object'], ['ObjectUserBodyMassIntegralUserFunction']],
        'ObjectUserBody,forceUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'qRef', 'qTotal', 'q_t', 'parameters'], ['StdVector'], ['ObjectUserBodyForceUserFunction']],
        'ObjectUserBody,positionUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector3D', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'localPosition', 'qRef', 'qTotal', 'q_t', 'parameters'], ['StdVector3D'], ['ObjectUserBodyPositionUserFunction']],
        'ObjectUserBody,positionJacobianUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector3D', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'localPosition', 'qRef', 'qTotal', 'q_t', 'parameters'], ['py::object'], ['ObjectUserBodyPositionJacobianUserFunction']],
        'ObjectUserBody,rotationMatrixUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector3D', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'localPosition', 'qRef', 'qTotal', 'q_t', 'parameters'], ['py::object'], ['ObjectUserBodyRotationMatrixUserFunction']],
        'ObjectUserBody,rotationJacobianUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector3D', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'localPosition', 'qRef', 'qTotal', 'q_t', 'parameters'], ['py::object'], ['ObjectUserBodyRotationJacobianUserFunction']],
        'ObjectUserBody,outputVariableUserFunction': [['MainSystem', 'Real', 'Index', 'OutputVariableType', 'StdVector3D', 'StdVector', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'outputVariableType', 'localPosition', 'qRef', 'qTotal', 'q_t', 'q_tt', 'parameters'], ['StdVector'], ['ObjectUserBodyOutputVariableUserFunction']],
        'ObjectUserBody,graphicsDataUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'qRef', 'qTotal', 'q_t', 'parameters'], ['py::object'], ['ObjectUserBodyGraphicsDataUserFunction']],
        'ObjectKinematicTree,forceUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'q', 'q_t'], ['StdVector'], ['ObjectKinematicTreeForceUserFunction']],
        'ObjectFFRF,forceUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'q', 'q_t'], ['StdVector'], ['ObjectFFRFForceUserFunction']],
        'ObjectFFRF,massMatrixUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'q', 'q_t'], ['NumpyMatrix'], ['ObjectFFRFMassMatrixUserFunction']],
        'ObjectFFRFreducedOrder,forceUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'q', 'q_t'], ['StdVector'], ['ObjectFFRFreducedOrderForceUserFunction']],
        'ObjectFFRFreducedOrder,massMatrixUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'q', 'q_t'], ['NumpyMatrix'], ['ObjectFFRFreducedOrderMassMatrixUserFunction']],
        'ObjectANCFCable2D,axialForceUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'Real', 'Real', 'Real', 'Real', 'Real', 'Real', 'Real'], ['mbs', 't', 'itemNumber', 'axialPositionNormalized', 'axialStrain', 'axialStrain_t', 'axialStrainRef', 'axialStiffness', 'axialDamping', 'curvature', 'curvature_t', 'curvatureRef'], ['Real'], ['ObjectANCFCable2DAxialForceUserFunction']],
        'ObjectANCFCable2D,bendingMomentUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'Real', 'Real', 'Real', 'Real', 'Real', 'Real', 'Real'], ['mbs', 't', 'itemNumber', 'axialPositionNormalized', 'curvature', 'curvature_t', 'curvatureRef', 'bendingStiffness', 'bendingDamping', 'axialStrain', 'axialStrain_t', 'axialStrainRef'], ['Real'], ['ObjectANCFCable2DBendingMomentUserFunction']],
        'ObjectConnectorSpringDamper,springForceUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'Real', 'Real', 'Real'], ['mbs', 't', 'itemNumber', 'deltaL', 'deltaL_t', 'stiffness', 'damping', 'force'], ['Real'], ['ObjectConnectorSpringDamperSpringForceUserFunction']],
        'ObjectConnectorCartesianSpringDamper,springForceUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector3D', 'StdVector3D', 'StdVector3D', 'StdVector3D', 'StdVector3D'], ['mbs', 't', 'itemNumber', 'displacement', 'velocity', 'stiffness', 'damping', 'offset'], ['StdVector3D'], ['ObjectConnectorCartesianSpringDamperSpringForceUserFunction']],
        'ObjectConnectorRigidBodySpringDamper,springForceTorqueUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector3D', 'StdVector3D', 'StdVector3D', 'StdVector3D', 'StdMatrix6D', 'StdMatrix6D', 'StdMatrix3D', 'StdMatrix3D', 'StdVector6D'], ['mbs', 't', 'itemNumber', 'displacement', 'rotation', 'velocity', 'angularVelocity', 'stiffness', 'damping', 'rotJ0', 'rotJ1', 'offset'], ['StdVector6D'], ['ObjectConnectorRigidBodySpringDamperSpringForceTorqueUserFunction']],
        'ObjectConnectorRigidBodySpringDamper,postNewtonStepUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector3D', 'StdVector3D', 'StdVector3D', 'StdVector3D', 'StdMatrix6D', 'StdMatrix6D', 'StdMatrix3D', 'StdMatrix3D', 'StdVector6D'], ['mbs', 't', 'itemNumber', 'dataCoordinates', 'displacement', 'rotation', 'velocity', 'angularVelocity', 'stiffness', 'damping', 'rotJ0', 'rotJ1', 'offset'], ['StdVector'], ['ObjectConnectorRigidBodySpringDamperPostNewtonStepUserFunction']],
        'ObjectConnectorInterfaceSpringDamper,tractionUserFunction': [['MainSystem', 'Real', 'Index', 'Index', 'Real', 'Real', 'StdVector3D', 'StdVector3D'], ['mbs', 't', 'itemNumber', 'pointIndex', 'u', 'v', 'displacement', 'velocity'], ['StdVector3D'], ['ObjectConnectorInterfaceSpringDamperTractionUserFunction']],
        'ObjectConnectorLinearSpringDamper,springForceUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'Real', 'Real', 'Real'], ['mbs', 't', 'itemNumber', 'displacement', 'velocity', 'stiffness', 'damping', 'offset'], ['Real'], ['ObjectConnectorLinearSpringDamperSpringForceUserFunction']],
        'ObjectConnectorTorsionalSpringDamper,springTorqueUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'Real', 'Real', 'Real'], ['mbs', 't', 'itemNumber', 'rotation', 'angularVelocity', 'stiffness', 'damping', 'offset'], ['Real'], ['ObjectConnectorTorsionalSpringDamperSpringTorqueUserFunction']],
        'ObjectConnectorCoordinateSpringDamper,springForceUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'Real', 'Real', 'Real'], ['mbs', 't', 'itemNumber', 'displacement', 'velocity', 'stiffness', 'damping', 'offset'], ['Real'], ['ObjectConnectorCoordinateSpringDamperSpringForceUserFunction']],
        'ObjectConnectorCoordinateSpringDamperExt,springForceUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'Real', 'Real', 'Real', 'Real', 'Real', 'Real', 'Real', 'Real', 'Real'], ['mbs', 't', 'itemNumber', 'displacement', 'velocity', 'stiffness', 'damping', 'offset', 'velocityOffset', 'dynamicFrictionForce', 'staticFrictionOffsetForce', 'exponentialDecayStatic', 'viscousFrictionFactor', 'frictionProportionalZone'], ['Real'], ['ObjectConnectorCoordinateSpringDamperExtSpringForceUserFunction']],
        'ObjectConnectorCoordinateSpringDamperExt,postNewtonStepUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'Real', 'Real', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'displacement', 'velocity', 'offset', 'velocityOffset', 'dataCoordinates', 'dataCoordinatesStartOfStep'], ['StdVector'], ['ObjectConnectorCoordinateSpringDamperExtPostNewtonStepUserFunction']],
        'ObjectConnectorUser,forceUserFunction': [['MainSystem', 'Real', 'Index', 'HomogeneousTransformation', 'Twist', 'HomogeneousTransformation', 'Twist', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'HT0', 'twist0', 'HT1', 'twist1', 'dataCoordinates', 'parameters'], ['StdVector'], ['ObjectConnectorUserForceUserFunction']],
        'ObjectConnectorUser,markerAccessUserFunction': [['MainSystem', 'Real', 'Index', 'py::object', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'markers', 'dataCoordinates', 'parameters'], ['void'], ['ObjectConnectorUserMarkerAccessUserFunction']],
        'ObjectConnectorUser,postNewtonStepUserFunction': [['MainSystem', 'Real', 'Index', 'HomogeneousTransformation', 'Twist', 'HomogeneousTransformation', 'Twist', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'HT0', 'twist0', 'HT1', 'twist1', 'dataCoordinates', 'dataCoordinatesStartOfStep', 'parameters'], ['StdVector'], ['ObjectConnectorUserPostNewtonStepUserFunction']],
        'ObjectConnectorUser,graphicsDataUserFunction': [['MainSystem', 'Index'], ['mbs', 'itemNumber'], ['py::object'], ['ObjectConnectorUserGraphicsDataUserFunction']],
        'ObjectJointUser,constraintUserFunction': [['MainSystem', 'Real', 'Index', 'HomogeneousTransformation', 'HomogeneousTransformation', 'StdVector'], ['mbs', 't', 'itemNumber', 'HT0', 'HT1', 'parameters'], ['StdVector'], ['ObjectJointUserConstraintUserFunction']],
        'ObjectJointUser,jacobianUserFunction': [['MainSystem', 'Real', 'Index', 'HomogeneousTransformation', 'HomogeneousTransformation', 'StdVector'], ['mbs', 't', 'itemNumber', 'HT0', 'HT1', 'parameters'], ['py::object'], ['ObjectJointUserJacobianUserFunction']],
        'ObjectJointUser,graphicsDataUserFunction': [['MainSystem', 'Index'], ['mbs', 'itemNumber'], ['py::object'], ['ObjectJointUserGraphicsDataUserFunction']],
        'ObjectConnectorCoordinate,offsetUserFunction': [['MainSystem', 'Real', 'Index', 'Real'], ['mbs', 't', 'itemNumber', 'lOffset'], ['Real'], ['ObjectConnectorCoordinateOffsetUserFunction']],
        'ObjectConnectorCoordinate,offsetUserFunction_t': [['MainSystem', 'Real', 'Index', 'Real'], ['mbs', 't', 'itemNumber', 'lOffset'], ['Real'], ['ObjectConnectorCoordinateOffsetUserFunction_t']],
        'ObjectConnectorCoordinateVector,constraintUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'bool'], ['mbs', 't', 'itemNumber', 'q', 'q_t', 'velocityLevel'], ['StdVector'], ['ObjectConnectorCoordinateVectorConstraintUserFunction']],
        'ObjectConnectorCoordinateVector,jacobianUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'bool'], ['mbs', 't', 'itemNumber', 'q', 'q_t', 'velocityLevel'], ['py::object'], ['ObjectConnectorCoordinateVectorJacobianUserFunction']],
        'ObjectContactSphereTriangle,contactForceUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'StdVector3D', 'StdVector3D', 'Real'], ['mbs', 't', 'itemNumber', 'gap', 'gap_t', 'normal', 'tangentialVelocity', 'impactVelocity'], ['StdVector3D'], ['ObjectContactSphereTriangleContactForceUserFunction']],
        'ObjectContactSphereCylinder,contactForceUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'StdVector3D', 'StdVector3D', 'Real'], ['mbs', 't', 'itemNumber', 'gap', 'gap_t', 'normal', 'tangentialVelocity', 'impactVelocity'], ['StdVector3D'], ['ObjectContactSphereCylinderContactForceUserFunction']],
        'ObjectContactSphereCurve,contactForceUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'StdVector3D', 'StdVector3D', 'Real'], ['mbs', 't', 'itemNumber', 'gap', 'gap_t', 'normal', 'tangentialVelocity', 'impactVelocity'], ['StdVector3D'], ['ObjectContactSphereCurveContactForceUserFunction']],
        'ObjectContactSphereSurface,contactForceUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'StdVector3D', 'StdVector3D', 'Real'], ['mbs', 't', 'itemNumber', 'gap', 'gap_t', 'normal', 'tangentialVelocity', 'impactVelocity'], ['StdVector3D'], ['ObjectContactSphereSurfaceContactForceUserFunction']],
        'ObjectContactCircleCurve,contactForceUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'StdVector3D', 'StdVector3D', 'Real'], ['mbs', 't', 'itemNumber', 'gap', 'gap_t', 'normal', 'tangentialVelocity', 'impactVelocity'], ['StdVector3D'], ['ObjectContactCircleCurveContactForceUserFunction']],
        'ObjectContactCurveCurve,contactForceUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'StdVector3D', 'StdVector3D', 'Real'], ['mbs', 't', 'itemNumber', 'gap', 'gap_t', 'normal', 'tangentialVelocity', 'impactVelocity'], ['StdVector3D'], ['ObjectContactCurveCurveContactForceUserFunction']],
        'ObjectContactCylinderCylinder,contactForceUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'StdVector3D', 'StdVector3D', 'Real'], ['mbs', 't', 'itemNumber', 'gap', 'gap_t', 'normal', 'tangentialVelocity', 'impactVelocity'], ['StdVector3D'], ['ObjectContactCylinderCylinderContactForceUserFunction']],
        'ObjectContactConeCone,contactForceUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'StdVector3D', 'StdVector3D', 'Real'], ['mbs', 't', 'itemNumber', 'gap', 'gap_t', 'normal', 'tangentialVelocity', 'impactVelocity'], ['StdVector3D'], ['ObjectContactConeConeContactForceUserFunction']],
        'ObjectContactConeTriangle,contactForceUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'StdVector3D', 'StdVector3D', 'Real'], ['mbs', 't', 'itemNumber', 'gap', 'gap_t', 'normal', 'tangentialVelocity', 'impactVelocity'], ['StdVector3D'], ['ObjectContactConeTriangleContactForceUserFunction']],
        'ObjectContactConvexConvex,contactForceUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'StdVector3D', 'StdVector3D', 'Real'], ['mbs', 't', 'itemNumber', 'gap', 'gap_t', 'normal', 'tangentialVelocity', 'impactVelocity'], ['StdVector3D'], ['ObjectContactConvexConvexContactForceUserFunction']],
        'ObjectContactPrimitiveConvex,contactForceUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'StdVector3D', 'StdVector3D', 'Real'], ['mbs', 't', 'itemNumber', 'gap', 'gap_t', 'normal', 'tangentialVelocity', 'impactVelocity'], ['StdVector3D'], ['ObjectContactPrimitiveConvexContactForceUserFunction']],
        'ObjectContactCylinderTriangle,contactForceUserFunction': [['MainSystem', 'Real', 'Index', 'Real', 'Real', 'StdVector3D', 'StdVector3D', 'Real'], ['mbs', 't', 'itemNumber', 'gap', 'gap_t', 'normal', 'tangentialVelocity', 'impactVelocity'], ['StdVector3D'], ['ObjectContactCylinderTriangleContactForceUserFunction']],
        'ObjectJournalBearing,forceUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector3D', 'StdVector3D', 'StdVector3D', 'StdVector3D', 'StdVector3D', 'StdVector3D'], ['mbs', 't', 'itemNumber', 'relativePosition', 'relativeVelocity', 'angularVelocityJournal', 'angularVelocityBearing', 'axisBearing', 'axisJournal'], ['StdVector6D'], ['ObjectJournalBearingForceUserFunction']],
        'ObjectJointGeneric,offsetUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector6D'], ['mbs', 't', 'itemNumber', 'offsetUserFunctionParameters'], ['StdVector6D'], ['ObjectJointGenericOffsetUserFunction']],
        'ObjectJointGeneric,offsetUserFunction_t': [['MainSystem', 'Real', 'Index', 'StdVector6D'], ['mbs', 't', 'itemNumber', 'offsetUserFunctionParameters'], ['StdVector6D'], ['ObjectJointGenericOffsetUserFunction_t']],
        'ObjectJointCurve,curveCoordinateUserFunction': [['MainSystem', 'Real', 'Index'], ['mbs', 't', 'itemNumber'], ['Real'], ['ObjectJointCurveCurveCoordinateUserFunction']],
        'ObjectJointCurve2D,curveCoordinateUserFunction': [['MainSystem', 'Real', 'Index'], ['mbs', 't', 'itemNumber'], ['Real'], ['ObjectJointCurve2DCurveCoordinateUserFunction']],
        'MarkerBodyUser,positionUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'qRef', 'qTotal', 'q_t', 'parameters'], ['StdVector3D'], ['MarkerBodyUserPositionUserFunction']],
        'MarkerBodyUser,positionJacobianUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'qRef', 'qTotal', 'q_t', 'parameters'], ['py::object'], ['MarkerBodyUserPositionJacobianUserFunction']],
        'MarkerBodyUser,rotationMatrixUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'qRef', 'qTotal', 'q_t', 'parameters'], ['py::object'], ['MarkerBodyUserRotationMatrixUserFunction']],
        'MarkerBodyUser,rotationJacobianUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'qRef', 'qTotal', 'q_t', 'parameters'], ['py::object'], ['MarkerBodyUserRotationJacobianUserFunction']],
        'MarkerNodeUser,coordinateUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'qRef', 'qTotal', 'q_t', 'parameters'], ['Real'], ['MarkerNodeUserCoordinateUserFunction']],
        'MarkerNodeUser,coordinateJacobianUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'qRef', 'qTotal', 'q_t', 'parameters'], ['StdVector'], ['MarkerNodeUserCoordinateJacobianUserFunction']],
        'LoadForceVector,loadVectorUserFunction': [['MainSystem', 'Real', 'StdVector3D'], ['mbs', 't', 'loadVector'], ['StdVector3D'], ['LoadForceVectorLoadVectorUserFunction']],
        'LoadTorqueVector,loadVectorUserFunction': [['MainSystem', 'Real', 'StdVector3D'], ['mbs', 't', 'loadVector'], ['StdVector3D'], ['LoadTorqueVectorLoadVectorUserFunction']],
        'LoadMassProportional,loadVectorUserFunction': [['MainSystem', 'Real', 'StdVector3D'], ['mbs', 't', 'loadVector'], ['StdVector3D'], ['LoadMassProportionalLoadVectorUserFunction']],
        'LoadCoordinate,loadUserFunction': [['MainSystem', 'Real', 'Real'], ['mbs', 't', 'load'], ['Real'], ['LoadCoordinateLoadUserFunction']],
        'LoadDistributed,loadUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector3D', 'StdVector3D', 'StdVector3D', 'Real', 'StdVector'], ['mbs', 't', 'loadNumber', 'position', 'referencePosition', 'velocity', 'density', 'parameters'], ['StdVector3D'], ['LoadDistributedLoadUserFunction']],
        'LoadSurfacePressure,loadUserFunction': [['MainSystem', 'Real', 'Index', 'Real'], ['mbs', 't', 'loadNumber', 'pressure'], ['Real'], ['LoadSurfacePressureLoadUserFunction']],
        'SensorUserFunction,sensorUserFunction': [['MainSystem', 'Real', 'StdArrayIndex', 'StdVector', 'ConfigurationType'], ['mbs', 't', 'numbers', 'factors', 'configuration'], ['StdVector'], ['SensorUserFunctionSensorUserFunction']],
        'MaterialSolidUser,stressUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector3D', 'StdVector6D', 'StdVector6D', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'X', 'E', 'E_t', 'h0', 'h', 'parameters'], ['StdVector'], ['MaterialSolidUserStressUserFunction']],
        'MaterialSolidUser,postNewtonUserFunction': [['MainSystem', 'Real', 'Index', 'StdVector3D', 'StdVector6D', 'StdVector6D', 'StdVector', 'StdVector', 'StdVector'], ['mbs', 't', 'itemNumber', 'X', 'E', 'E_t', 'h0', 'h', 'parameters'], ['StdVector'], ['MaterialSolidUserPostNewtonUserFunction']]}


class NodeUserPositionUserFunction(Protocol):
    """A user function, which computes the global position of the node from its coordinates: the position interface of the node.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the node belongs

        t (float): time of the configuration asked for

        itemNumber (int): integer number of the node in mbs

        qRef (np.ndarray): the reference coordinates of the node

        qTotal (np.ndarray): the total coordinates of the node - reference plus displacement coordinates - of the configuration asked for

        q_t (np.ndarray): node velocity coordinates of the configuration asked for; zero in the reference configuration

        parameters (np.ndarray): the parameters of the node, see parameters; empty if not given

    Returns:
        np.ndarray: the global position of the node
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, qRef: np.ndarray, qTotal: np.ndarray, q_t: np.ndarray, parameters: np.ndarray) -> np.ndarray: ...

class NodeUserPositionJacobianUserFunction(Protocol):
    r"""A user function of the interface of the node that returns a matrix: the position Jacobian :math:`\Jm_{pos} = \partial \vv / \partial \dot\qv` (3 x n), the rotation matrix (3 x 3) or the rotation Jacobian :math:`\Jm_{rot} = \partial {}^{0}{\tomega} / \partial \dot\qv` (3 x n, global angular velocity).
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the node belongs

        t (float): time of the configuration asked for

        itemNumber (int): integer number of the node in mbs

        qRef (np.ndarray): the reference coordinates of the node

        qTotal (np.ndarray): the total coordinates of the node - reference plus displacement coordinates - of the configuration asked for

        q_t (np.ndarray): node velocity coordinates of the configuration asked for; zero in the reference configuration

        parameters (np.ndarray): the parameters of the node, see parameters; empty if not given

    Returns:
        exudyn.MatrixContainer: the matrix, as numpy array or list of lists
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, qRef: np.ndarray, qTotal: np.ndarray, q_t: np.ndarray, parameters: np.ndarray) -> exudyn.MatrixContainer: ...

class NodeUserRotationMatrixUserFunction(Protocol):
    r"""A user function of the interface of the node that returns a matrix: the position Jacobian :math:`\Jm_{pos} = \partial \vv / \partial \dot\qv` (3 x n), the rotation matrix (3 x 3) or the rotation Jacobian :math:`\Jm_{rot} = \partial {}^{0}{\tomega} / \partial \dot\qv` (3 x n, global angular velocity).
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the node belongs

        t (float): time of the configuration asked for

        itemNumber (int): integer number of the node in mbs

        qRef (np.ndarray): the reference coordinates of the node

        qTotal (np.ndarray): the total coordinates of the node - reference plus displacement coordinates - of the configuration asked for

        q_t (np.ndarray): node velocity coordinates of the configuration asked for; zero in the reference configuration

        parameters (np.ndarray): the parameters of the node, see parameters; empty if not given

    Returns:
        exudyn.MatrixContainer: the matrix, as numpy array or list of lists
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, qRef: np.ndarray, qTotal: np.ndarray, q_t: np.ndarray, parameters: np.ndarray) -> exudyn.MatrixContainer: ...

class NodeUserRotationJacobianUserFunction(Protocol):
    r"""A user function of the interface of the node that returns a matrix: the position Jacobian :math:`\Jm_{pos} = \partial \vv / \partial \dot\qv` (3 x n), the rotation matrix (3 x 3) or the rotation Jacobian :math:`\Jm_{rot} = \partial {}^{0}{\tomega} / \partial \dot\qv` (3 x n, global angular velocity).
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the node belongs

        t (float): time of the configuration asked for

        itemNumber (int): integer number of the node in mbs

        qRef (np.ndarray): the reference coordinates of the node

        qTotal (np.ndarray): the total coordinates of the node - reference plus displacement coordinates - of the configuration asked for

        q_t (np.ndarray): node velocity coordinates of the configuration asked for; zero in the reference configuration

        parameters (np.ndarray): the parameters of the node, see parameters; empty if not given

    Returns:
        exudyn.MatrixContainer: the matrix, as numpy array or list of lists
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, qRef: np.ndarray, qTotal: np.ndarray, q_t: np.ndarray, parameters: np.ndarray) -> exudyn.MatrixContainer: ...

class ObjectGroundGraphicsDataUserFunction(Protocol):
    """A user function, which is called by the visualization thread in order to draw user-defined objects.
    
    The function can be used to generate any ``BodyGraphicsData``, see Section sec-graphicsdata.
    Use ``exudyn.graphics`` functions, see Section sec-module-graphics, to create more complicated objects.
    Note that ``graphicsDataUserFunction`` needs to copy lots of data and is therefore
    inefficient and only designed to enable simpler tests, but not large scale problems.
    
    Args:
        mbs (exudyn.MainSystem): provides reference to mbs, which can be used in user function to access all data of the object

        itemNumber (int): integer number of the object in mbs, allowing easy access

    Returns:
        list: list of ``GraphicsData`` dictionaries, see Section sec-graphicsdata
    """
    def __call__(self, mbs: exudyn.MainSystem, itemNumber: int) -> list: ...

class ObjectRigidBodyGraphicsDataUserFunction(Protocol):
    """A user function, which is called by the visualization thread in order to draw user-defined objects.
    
    The function can be used to generate any ``BodyGraphicsData``, see Section sec-graphicsdata.
    Use ``exudyn.graphics`` functions, see Section sec-module-graphics, to create more complicated objects.
    Note that ``graphicsDataUserFunction`` needs to copy lots of data and is therefore
    inefficient and only designed to enable simpler tests, but not large scale problems.
    
    For an example for ``graphicsDataUserFunction`` see ObjectGround, sec-item-objectground.
    
    Args:
        mbs (exudyn.MainSystem): provides reference to mbs, which can be used in user function to access all data of the object

        itemNumber (int): integer number of the object in mbs, allowing easy access

    Returns:
        list: list of ``GraphicsData`` dictionaries, see Section sec-graphicsdata
    """
    def __call__(self, mbs: exudyn.MainSystem, itemNumber: int) -> list: ...

class ObjectRigidBody2DGraphicsDataUserFunction(Protocol):
    """A user function, which is called by the visualization thread in order to draw user-defined objects.
    
    The function can be used to generate any ``BodyGraphicsData``, see Section sec-graphicsdata.
    Use ``exudyn.graphics`` functions, see Section sec-module-graphics, to create more complicated objects.
    Note that ``graphicsDataUserFunction`` needs to copy lots of data and is therefore
    inefficient and only designed to enable simpler tests, but not large scale problems.
    
    For an example for ``graphicsDataUserFunction`` see ObjectGround, sec-item-objectground.
    
    Args:
        mbs (exudyn.MainSystem): provides reference to mbs, which can be used in user function to access all data of the object

        itemNumber (int): integer number of the object in mbs, allowing easy access

    Returns:
        list: list of ``GraphicsData`` dictionaries, see Section sec-graphicsdata
    """
    def __call__(self, mbs: exudyn.MainSystem, itemNumber: int) -> list: ...

class ObjectGenericODE2ForceUserFunction(Protocol):
    """A user function, which computes a force vector depending on current time and states of object. Can be used to create any kind of mechanical system by using the object states.
    
    Note that itemNumber represents the index of the ObjectGenericODE2 object in mbs, which can be used to retrieve additional data from the object through
    ``mbs.GetObjectParameter(itemNumber, ...)``, see the according description of ``GetObjectParameter``.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        q (np.ndarray): object coordinates (e.g., nodal displacement coordinates) in current configuration, without reference values

        q_t (np.ndarray): object velocity coordinates (time derivative of ``q``) in current configuration

    Returns:
        np.ndarray: returns force vector for object
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, q: np.ndarray, q_t: np.ndarray) -> np.ndarray: ...

class ObjectGenericODE2MassMatrixUserFunction(Protocol):
    """A user function, which computes a mass matrix depending on current time and states of object. Can be used to create any kind of mechanical system by using the object states.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs to

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        q (np.ndarray): object coordinates (e.g., nodal displacement coordinates) in current configuration, without reference values

        q_t (np.ndarray): object velocity coordinates (time derivative of ``q``) in current configuration

    Returns:
        exudyn.MatrixContainer: returns mass matrix for object, as exu.MatrixContainer, numpy array or list of lists; use MatrixContainer sparse format for larger matrices to speed up computations.
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, q: np.ndarray, q_t: np.ndarray) -> exudyn.MatrixContainer: ...

class ObjectGenericODE2JacobianUserFunction(Protocol):
    """A user function, which computes the jacobian of the LHS of the equations of motion, depending on current time, states of object and two.
    
    factors which are used to distinguish between position level and velocity level derivatives.
    Can be used to create any kind of mechanical system by using the object states.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs to

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        q (np.ndarray): object coordinates (e.g., nodal displacement coordinates) in current configuration, without reference values

        q_t (np.ndarray): object velocity coordinates (time derivative of ``q``) in current configuration

        fODE2 (float): factor to be multiplied with the position level jacobian, see {eq}``eq-objectgenericode2-jac``

        fODE2_t (float): factor to be multiplied with the velocity level jacobian, see {eq}``eq-objectgenericode2-jac``

    Returns:
        exudyn.MatrixContainer: returns special jacobian for object, as exu.MatrixContainer, numpy array or list of lists; use MatrixContainer sparse format for larger matrices to speed up computations; NOTE that the format of returnValue must AGREE with (dense/sparse triplet) format of stiffnessMatrix and dampingMatrix; sparse triplets MAY NOT contain zero values!
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, q: np.ndarray, q_t: np.ndarray, fODE2: float, fODE2_t: float) -> exudyn.MatrixContainer: ...

class ObjectGenericODE2GraphicsDataUserFunction(Protocol):
    """A user function, which is called by the visualization thread in order to draw user-defined objects.
    
    The function can be used to generate any ``BodyGraphicsData``, see Section sec-graphicsdata.
    Use ``exudyn.graphics`` functions, see Section sec-module-graphics, to create more complicated objects.
    Note that ``graphicsDataUserFunction`` needs to copy lots of data and is therefore
    inefficient and only designed to enable simpler tests, but not large scale problems.
    
    For an example for ``graphicsDataUserFunction`` see ObjectGround, sec-item-objectground.
    
    Args:
        mbs (exudyn.MainSystem): provides reference to mbs, which can be used in user function to access all data of the object

        itemNumber (int): integer number of the object in mbs, allowing easy access

    Returns:
        list: list of ``GraphicsData`` dictionaries, see Section sec-graphicsdata
    """
    def __call__(self, mbs: exudyn.MainSystem, itemNumber: int) -> list: ...

class ObjectGenericODE1RhsUserFunction(Protocol):
    """A user function, which computes a RHS vector depending on current time and states of the object.
    
    Can be used to create any kind of first order system, especially state space equations (inputs are added via CoordinateLoads to every node).
    Note that itemNumber represents the index of the ObjectGenericODE1 object in mbs, which can be used to retrieve additional data from the object through
    ``mbs.GetObjectParameter(itemNumber, ...)``, see the according description of ``GetObjectParameter``.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        q (np.ndarray): object coordinates (composed from ODE1 nodal coordinates) in current configuration, without reference values

    Returns:
        np.ndarray: returns force vector for object
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, q: np.ndarray) -> np.ndarray: ...

class ObjectGenericDAEForceUserFunction(Protocol):
    r"""A user function, which computes the generalized forces :math:`\fv_u` on the right-hand side of the ODE2 equations from the coordinates of the object.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the object belongs

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs

        q (np.ndarray): :math:`\qv \in \Rcal^{n_2}` the ODE2 coordinates of the object, without reference values

        q_t (np.ndarray): :math:`\dot \qv \in \Rcal^{n_2}` the ODE2 velocities of the object

        y (np.ndarray): :math:`\yv \in \Rcal^{n_1}` the ODE1 coordinates of the object, without reference values

        x (np.ndarray): :math:`\xv \in \Rcal^{n_d}` the data coordinates of the object, constant during the Newton iterations of a step; empty without nodeNumbersData

        parameters (np.ndarray): :math:`\mathbf{p}_{par}` the parameters of the object; empty if not given

    Returns:
        np.ndarray: :math:`\fv_u \in \Rcal^{n_2}`, as list or numpy array
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, q: np.ndarray, q_t: np.ndarray, y: np.ndarray, x: np.ndarray, parameters: np.ndarray) -> np.ndarray: ...

class ObjectGenericDAERhsUserFunction(Protocol):
    r"""A user function, which computes the term :math:`\gv_u` of the right-hand side of the ODE1 equations from the coordinates of the object.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the object belongs

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs

        q (np.ndarray): :math:`\qv \in \Rcal^{n_2}` the ODE2 coordinates of the object, without reference values

        q_t (np.ndarray): :math:`\dot \qv \in \Rcal^{n_2}` the ODE2 velocities of the object

        y (np.ndarray): :math:`\yv \in \Rcal^{n_1}` the ODE1 coordinates of the object, without reference values

        x (np.ndarray): :math:`\xv \in \Rcal^{n_d}` the data coordinates of the object, constant during the Newton iterations of a step; empty without nodeNumbersData

        parameters (np.ndarray): :math:`\mathbf{p}_{par}` the parameters of the object; empty if not given

    Returns:
        np.ndarray: :math:`\gv_u \in \Rcal^{n_1}`, as list or numpy array
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, q: np.ndarray, q_t: np.ndarray, y: np.ndarray, x: np.ndarray, parameters: np.ndarray) -> np.ndarray: ...

class ObjectGenericDAEMassMatrixUserFunction(Protocol):
    r"""A user function, which computes the mass matrix :math:`\Mm` of the ODE2 equations instead of the constant massMatrix.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the object belongs

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs

        q (np.ndarray): :math:`\qv \in \Rcal^{n_2}` the ODE2 coordinates of the object, without reference values

        q_t (np.ndarray): :math:`\dot \qv \in \Rcal^{n_2}` the ODE2 velocities of the object

        y (np.ndarray): :math:`\yv \in \Rcal^{n_1}` the ODE1 coordinates of the object, without reference values

        x (np.ndarray): :math:`\xv \in \Rcal^{n_d}` the data coordinates of the object, constant during the Newton iterations of a step; empty without nodeNumbersData

        parameters (np.ndarray): :math:`\mathbf{p}_{par}` the parameters of the object; empty if not given

    Returns:
        exudyn.MatrixContainer: :math:`\Mm \in \Rcal^{n_2 \times n_2}`, as numpy array, list of lists or exu.MatrixContainer
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, q: np.ndarray, q_t: np.ndarray, y: np.ndarray, x: np.ndarray, parameters: np.ndarray) -> exudyn.MatrixContainer: ...

class ObjectGenericDAEConstraintUserFunction(Protocol):
    r"""A user function, which computes the term :math:`\cv_u` added to the algebraic equations.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the object belongs

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs

        q (np.ndarray): :math:`\qv \in \Rcal^{n_2}` the ODE2 coordinates of the object, without reference values

        q_t (np.ndarray): :math:`\dot \qv \in \Rcal^{n_2}` the ODE2 velocities of the object

        y (np.ndarray): :math:`\yv \in \Rcal^{n_1}` the ODE1 coordinates of the object, without reference values

        z (np.ndarray): :math:`\tlambda \in \Rcal^{n_a}` the algebraic coordinates of the object, the Lagrange multipliers

        x (np.ndarray): :math:`\xv \in \Rcal^{n_d}` the data coordinates of the object, constant during the Newton iterations of a step; empty without nodeNumbersData

        velocityLevel (bool): True if the solver asks for the algebraic equations at velocity level, the time derivative of :math:`\cv_u`

        parameters (np.ndarray): :math:`\mathbf{p}_{par}` the parameters of the object; empty if not given

    Returns:
        np.ndarray: :math:`\cv_u \in \Rcal^{n_a}`, as list or numpy array
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, q: np.ndarray, q_t: np.ndarray, y: np.ndarray, z: np.ndarray, x: np.ndarray, velocityLevel: bool, parameters: np.ndarray) -> np.ndarray: ...

class ObjectGenericDAEJacobianUserFunction(Protocol):
    r"""A user function, which computes the local Jacobian :math:`\Jm_u` of the terms of the user functions, see {eq}``eq-objectgenericdae-jac``.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the object belongs

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs

        q (np.ndarray): :math:`\qv \in \Rcal^{n_2}` the ODE2 coordinates of the object, without reference values

        q_t (np.ndarray): :math:`\dot \qv \in \Rcal^{n_2}` the ODE2 velocities of the object

        y (np.ndarray): :math:`\yv \in \Rcal^{n_1}` the ODE1 coordinates of the object, without reference values

        z (np.ndarray): :math:`\tlambda \in \Rcal^{n_a}` the algebraic coordinates of the object, the Lagrange multipliers

        x (np.ndarray): :math:`\xv \in \Rcal^{n_d}` the data coordinates of the object, constant during the Newton iterations of a step; empty without nodeNumbersData

        factorODE2 (float): :math:`f_{ODE2}`, the factor of the derivatives by :math:`\qv`

        factorODE2_t (float): :math:`f_{ODE2_t}`, the factor of the derivatives by :math:`\dot \qv`

        factorODE1 (float): :math:`f_{ODE1}`, the factor of the derivatives by :math:`\yv`

        parameters (np.ndarray): :math:`\mathbf{p}_{par}` the parameters of the object; empty if not given

    Returns:
        exudyn.MatrixContainer: :math:`\Jm_u \in \Rcal^{n \times n}`, :math:`n = n_2 + n_1 + n_a`, as numpy array or list of lists
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, q: np.ndarray, q_t: np.ndarray, y: np.ndarray, z: np.ndarray, x: np.ndarray, factorODE2: float, factorODE2_t: float, factorODE1: float, parameters: np.ndarray) -> exudyn.MatrixContainer: ...

class ObjectGenericDAEPostNewtonStepUserFunction(Protocol):
    r"""A user function, which updates the data coordinates of the object after each Newton iteration of a step and measures the error of the switch, for discrete controllers, hysteresis and other switching states; also as symbolic user function.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the object belongs

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs

        q (np.ndarray): :math:`\qv \in \Rcal^{n_2}` the ODE2 coordinates of the object, without reference values

        q_t (np.ndarray): :math:`\dot \qv \in \Rcal^{n_2}` the ODE2 velocities of the object

        y (np.ndarray): :math:`\yv \in \Rcal^{n_1}` the ODE1 coordinates of the object, without reference values

        z (np.ndarray): :math:`\tlambda \in \Rcal^{n_a}` the algebraic coordinates of the object, the Lagrange multipliers

        x (np.ndarray): :math:`\xv^{k-1} \in \Rcal^{n_d}` the data coordinates of the previous iteration of the step

        x0 (np.ndarray): :math:`\xv^{0} \in \Rcal^{n_d}` the data coordinates at the start of the step

        parameters (np.ndarray): :math:`\mathbf{p}_{par}` the parameters of the object; empty if not given

    Returns:
        np.ndarray: :math:`[\varepsilon_{PN},\, \Delta t_{recom},\, \xv^{k}]`, as list or numpy array of :math:`2 + n_d` values: the error of the switch, 0 if nothing switched; a step size the solver should reduce to, or a value < 0 for none; the new data coordinates
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, q: np.ndarray, q_t: np.ndarray, y: np.ndarray, z: np.ndarray, x: np.ndarray, x0: np.ndarray, parameters: np.ndarray) -> np.ndarray: ...

class ObjectUserBodyMassMatrixUserFunction(Protocol):
    """A user function, which computes the mass matrix of the body.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        qRef (np.ndarray): the reference coordinates of the nodes, in the order of nodeNumbers

        qTotal (np.ndarray): the total coordinates of the nodes - reference plus displacement coordinates - of the configuration asked for

        q_t (np.ndarray): object velocity coordinates of the configuration asked for

        parameters (np.ndarray): the parameters of the body, see parameters; empty if not given

    Returns:
        exudyn.MatrixContainer: the mass matrix, as numpy array, list of lists or exu.MatrixContainer
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, qRef: np.ndarray, qTotal: np.ndarray, q_t: np.ndarray, parameters: np.ndarray) -> exudyn.MatrixContainer: ...

class ObjectUserBodyMassIntegralUserFunction(Protocol):
    r"""A user function, which computes the mass integral of the position Jacobian, :math:`\Jm_m = \int_V \rho\, \Jm_{pos} \, dV`, the mass-weighted position Jacobian: the generalized force of a load per unit mass :math:`\bv` (LoadMassProportional, gravity) is :math:`\Jm_m\tp \bv`.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs

        qRef (np.ndarray): the reference coordinates of the nodes, in the order of nodeNumbers

        qTotal (np.ndarray): the total coordinates of the nodes - reference plus displacement coordinates - of the configuration asked for

        q_t (np.ndarray): object velocity coordinates of the configuration asked for

        parameters (np.ndarray): the parameters of the body, see parameters; empty if not given

    Returns:
        exudyn.MatrixContainer: the mass-weighted position Jacobian, as numpy array or list of lists
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, qRef: np.ndarray, qTotal: np.ndarray, q_t: np.ndarray, parameters: np.ndarray) -> exudyn.MatrixContainer: ...

class ObjectUserBodyForceUserFunction(Protocol):
    r"""A user function, which computes the generalized forces of the body: elastic forces, the quadratic velocity terms of a rigid body, damping; on the right-hand side, :math:`\Mm \ddot\qv = \fv`.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        qRef (np.ndarray): the reference coordinates of the nodes, in the order of nodeNumbers

        qTotal (np.ndarray): the total coordinates of the nodes - reference plus displacement coordinates - of the configuration asked for

        q_t (np.ndarray): object velocity coordinates of the configuration asked for

        parameters (np.ndarray): the parameters of the body, see parameters; empty if not given

    Returns:
        np.ndarray: the generalized force vector
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, qRef: np.ndarray, qTotal: np.ndarray, q_t: np.ndarray, parameters: np.ndarray) -> np.ndarray: ...

class ObjectUserBodyPositionUserFunction(Protocol):
    """A user function, which computes the global position of the material point at localPosition: the position interface of the body.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): time of the configuration asked for

        itemNumber (int): integer number :math:`i_N` of the object in mbs

        localPosition (np.ndarray): the local position of the point, in the coordinates the body defines (e.g. body-fixed, or the element coordinates of a finite element)

        qRef (np.ndarray): the reference coordinates of the nodes, in the order of nodeNumbers

        qTotal (np.ndarray): the total coordinates of the nodes - reference plus displacement coordinates - of the configuration asked for

        q_t (np.ndarray): object velocity coordinates of the configuration asked for

        parameters (np.ndarray): the parameters of the body, see parameters; empty if not given

    Returns:
        np.ndarray: the global position of the point
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, localPosition: np.ndarray, qRef: np.ndarray, qTotal: np.ndarray, q_t: np.ndarray, parameters: np.ndarray) -> np.ndarray: ...

class ObjectUserBodyPositionJacobianUserFunction(Protocol):
    r"""A user function of the interface of the body that returns a matrix at localPosition: the position Jacobian :math:`\Jm_{pos} = \partial \vv / \partial \dot\qv` (3 x n), the rotation matrix (3 x 3) or the rotation Jacobian :math:`\Jm_{rot} = \partial {}^{0}{\tomega} / \partial \dot\qv` (3 x n, global angular velocity).
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): time of the configuration asked for

        itemNumber (int): integer number :math:`i_N` of the object in mbs

        localPosition (np.ndarray): the local position of the point

        qRef (np.ndarray): the reference coordinates of the nodes, in the order of nodeNumbers

        qTotal (np.ndarray): the total coordinates of the nodes - reference plus displacement coordinates - of the configuration asked for

        q_t (np.ndarray): object velocity coordinates of the configuration asked for

        parameters (np.ndarray): the parameters of the body, see parameters; empty if not given

    Returns:
        exudyn.MatrixContainer: the matrix, as numpy array or list of lists
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, localPosition: np.ndarray, qRef: np.ndarray, qTotal: np.ndarray, q_t: np.ndarray, parameters: np.ndarray) -> exudyn.MatrixContainer: ...

class ObjectUserBodyRotationMatrixUserFunction(Protocol):
    r"""A user function of the interface of the body that returns a matrix at localPosition: the position Jacobian :math:`\Jm_{pos} = \partial \vv / \partial \dot\qv` (3 x n), the rotation matrix (3 x 3) or the rotation Jacobian :math:`\Jm_{rot} = \partial {}^{0}{\tomega} / \partial \dot\qv` (3 x n, global angular velocity).
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): time of the configuration asked for

        itemNumber (int): integer number :math:`i_N` of the object in mbs

        localPosition (np.ndarray): the local position of the point

        qRef (np.ndarray): the reference coordinates of the nodes, in the order of nodeNumbers

        qTotal (np.ndarray): the total coordinates of the nodes - reference plus displacement coordinates - of the configuration asked for

        q_t (np.ndarray): object velocity coordinates of the configuration asked for

        parameters (np.ndarray): the parameters of the body, see parameters; empty if not given

    Returns:
        exudyn.MatrixContainer: the matrix, as numpy array or list of lists
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, localPosition: np.ndarray, qRef: np.ndarray, qTotal: np.ndarray, q_t: np.ndarray, parameters: np.ndarray) -> exudyn.MatrixContainer: ...

class ObjectUserBodyRotationJacobianUserFunction(Protocol):
    r"""A user function of the interface of the body that returns a matrix at localPosition: the position Jacobian :math:`\Jm_{pos} = \partial \vv / \partial \dot\qv` (3 x n), the rotation matrix (3 x 3) or the rotation Jacobian :math:`\Jm_{rot} = \partial {}^{0}{\tomega} / \partial \dot\qv` (3 x n, global angular velocity).
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): time of the configuration asked for

        itemNumber (int): integer number :math:`i_N` of the object in mbs

        localPosition (np.ndarray): the local position of the point

        qRef (np.ndarray): the reference coordinates of the nodes, in the order of nodeNumbers

        qTotal (np.ndarray): the total coordinates of the nodes - reference plus displacement coordinates - of the configuration asked for

        q_t (np.ndarray): object velocity coordinates of the configuration asked for

        parameters (np.ndarray): the parameters of the body, see parameters; empty if not given

    Returns:
        exudyn.MatrixContainer: the matrix, as numpy array or list of lists
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, localPosition: np.ndarray, qRef: np.ndarray, qTotal: np.ndarray, q_t: np.ndarray, parameters: np.ndarray) -> exudyn.MatrixContainer: ...

class ObjectUserBodyOutputVariableUserFunction(Protocol):
    """A user function, which computes the output variables of the body at localPosition that the body does not compute itself: strains, curvatures, stresses, forces and torques of a user element, its potential energy, accelerations, the user types UserType0 to UserType3 (named with exudyn.special.userTypes.SetName); for a type it does not provide, it returns an empty list. A symbolic function distinguishes the types with esym.IfThenElse(outputVariableType == int(exu.OutputVariableType.StrainLocal), ...) and returns the same size for all of them.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): time of the configuration asked for

        itemNumber (int): integer number :math:`i_N` of the object in mbs

        outputVariableType (exudyn.OutputVariableType): the output variable asked for

        localPosition (np.ndarray): the local position of the point

        qRef (np.ndarray): the reference coordinates of the nodes, in the order of nodeNumbers

        qTotal (np.ndarray): the total coordinates of the nodes - reference plus displacement coordinates - of the configuration asked for

        q_t (np.ndarray): object velocity coordinates of the configuration asked for

        q_tt (np.ndarray): object acceleration coordinates of the configuration asked for; zero in the reference configuration

        parameters (np.ndarray): the parameters of the body, see parameters; empty if not given

    Returns:
        np.ndarray: the value as a vector of any size, the same size for every call with the same outputVariableType; empty for a type the function does not provide
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, outputVariableType: exudyn.OutputVariableType, localPosition: np.ndarray, qRef: np.ndarray, qTotal: np.ndarray, q_t: np.ndarray, q_tt: np.ndarray, parameters: np.ndarray) -> np.ndarray: ...

class ObjectUserBodyGraphicsDataUserFunction(Protocol):
    """A user function, which draws the body: it returns a list of graphics data in global coordinates, computed from the coordinates of the visualization configuration; see ``exudyn.graphics``.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): time of the visualization configuration

        itemNumber (int): integer number :math:`i_N` of the object in mbs

        qRef (np.ndarray): the reference coordinates of the nodes, in the order of nodeNumbers

        qTotal (np.ndarray): the total coordinates of the nodes - reference plus displacement coordinates - of the configuration asked for

        q_t (np.ndarray): object velocity coordinates of the configuration asked for

        parameters (np.ndarray): the parameters of the body, see parameters; empty if not given

    Returns:
        list: a list of graphics data (BodyGraphicsData)
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, qRef: np.ndarray, qTotal: np.ndarray, q_t: np.ndarray, parameters: np.ndarray) -> list: ...

class ObjectKinematicTreeForceUserFunction(Protocol):
    """A user function, which computes a force vector applied to the joint coordinates depending on current time and states of object.
    
    Note that itemNumber represents the index of the ObjectKinematicTree object in mbs, which can be used to retrieve additional data from the object through
    ``mbs.GetObjectParameter(itemNumber, ...)``, see the according description of ``GetObjectParameter``.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        q (np.ndarray): object coordinates (e.g., nodal displacement coordinates) in current configuration, without reference values

        q_t (np.ndarray): object velocity coordinates (time derivative of ``q``) in current configuration

    Returns:
        np.ndarray: returns force vector for object
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, q: np.ndarray, q_t: np.ndarray) -> np.ndarray: ...

class ObjectFFRFForceUserFunction(Protocol):
    """A user function, which computes a force vector depending on current time and states of object. Can be used to create any kind of mechanical system by using the object states.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): current time in mbs

        itemNumber (int): integer number of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        q (np.ndarray): object coordinates (nodal displacement coordinates of rigid body and mesh nodes) in current configuration, without reference values

        q_t (np.ndarray): object velocity coordinates (time derivative of ``q``) in current configuration

    Returns:
        np.ndarray: returns force vector for object
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, q: np.ndarray, q_t: np.ndarray) -> np.ndarray: ...

class ObjectFFRFMassMatrixUserFunction(Protocol):
    """A user function, which computes a mass matrix depending on current time and states of object. Can be used to create any kind of mechanical system by using the object states.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): current time in mbs

        itemNumber (int): integer number of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        q (np.ndarray): object coordinates (nodal displacement coordinates of rigid body and mesh nodes) in current configuration, without reference values

        q_t (np.ndarray): object velocity coordinates (time derivative of ``q``) in current configuration

    Returns:
        np.ndarray: returns mass matrix for object
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, q: np.ndarray, q_t: np.ndarray) -> np.ndarray: ...

class ObjectFFRFreducedOrderForceUserFunction(Protocol):
    """A user function, which computes a force vector depending on current time and states of object. Can be used to create any kind of mechanical system by using the object states.
    
    Note that itemNumber represents the index of the ObjectFFRFreducedOrder object in mbs, which can be used to retrieve additional data from the object through
    ``mbs.GetObjectParameter(itemNumber, ...)``, see the according description of ``GetObjectParameter``.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): current time in mbs

        itemNumber (int): integer number of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        q (np.ndarray): FFRF object coordinates (rigid body coordinates and reduced coordinates in a list) in current configuration, without reference values

        q_t (np.ndarray): object velocity coordinates (time derivatives of ``q``) in current configuration

    Returns:
        np.ndarray: returns force vector for object
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, q: np.ndarray, q_t: np.ndarray) -> np.ndarray: ...

class ObjectFFRFreducedOrderMassMatrixUserFunction(Protocol):
    """A user function, which computes a mass matrix depending on current time and states of object. Can be used to create any kind of mechanical system by using the object states.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): current time in mbs

        itemNumber (int): integer number of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        q (np.ndarray): FFRF object coordinates (rigid body coordinates and reduced coordinates in a list) in current configuration, without reference values

        q_t (np.ndarray): object velocity coordinates (time derivatives of ``q``) in current configuration

    Returns:
        np.ndarray: returns mass matrix for object
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, q: np.ndarray, q_t: np.ndarray) -> np.ndarray: ...

class ObjectANCFCable2DAxialForceUserFunction(Protocol):
    r"""A user function, which computes the axial force depending on time, strains and curvatures and.
    
    object parameters (stiffness, damping).
    The object variables are provided to the function using the current values of the ANCFCable2D object.
    Note that itemNumber represents the index of the object in mbs, which can be used to retrieve additional data from the object through
    ``mbs.GetObjectParameter(itemNumber, ...)``, see the according description of ``GetObjectParameter``.
    **NOTE:** this function has a different interface as compared to the bending moment function.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        axialPositionNormalized (float): axial position at the cable where the user function is evaluated; range is [0,1]

        axialStrain (float): :math:`\varepsilon`

        axialStrain_t (float): :math:`\varepsilon_t`

        axialStrainRef (float): :math:`\varepsilon_0 + f\cRef \cdot \varepsilon\cRef`

        axialStiffness (float): as given in object parameters

        axialDamping (float): as given in object parameters

        curvature (float): :math:`K`

        curvature_t (float): :math:`\dot K`

        curvatureRef (float): :math:`K_0 + f\cRef \cdot K\cRef`

    Returns:
        float: scalar value of computed axial force
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, axialPositionNormalized: float, axialStrain: float, axialStrain_t: float, axialStrainRef: float, axialStiffness: float, axialDamping: float, curvature: float, curvature_t: float, curvatureRef: float) -> float: ...

class ObjectANCFCable2DBendingMomentUserFunction(Protocol):
    r"""A user function, which computes the bending moment depending on time, strains and curvatures and.
    
    object parameters (stiffness, damping).
    The object variables are provided to the function using the current values of the ANCFCable2D object.
    Note that itemNumber represents the index of the object in mbs, which can be used to retrieve additional data from the object through
    ``mbs.GetObjectParameter(itemNumber, ...)``, see the according description of ``GetObjectParameter``.
    **NOTE:** this function has a different interface as compared to the axial force function.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        axialPositionNormalized (float): axial position at the cable where the user function is evaluated; range is [0,1]

        curvature (float): :math:`K`

        curvature_t (float): :math:`\dot K`

        curvatureRef (float): :math:`K_0 + f\cRef \cdot K\cRef`

        bendingStiffness (float): as given in object parameters

        bendingDamping (float): as given in object parameters

        axialStrain (float): :math:`\varepsilon`

        axialStrain_t (float): :math:`\varepsilon_t`

        axialStrainRef (float): :math:`\varepsilon_0 + f\cRef \cdot \varepsilon\cRef`

    Returns:
        float: scalar value of computed bending moment
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, axialPositionNormalized: float, curvature: float, curvature_t: float, curvatureRef: float, bendingStiffness: float, bendingDamping: float, axialStrain: float, axialStrain_t: float, axialStrainRef: float) -> float: ...

class ObjectConnectorSpringDamperSpringForceUserFunction(Protocol):
    r"""A user function, which computes the spring force depending on time, object variables (deltaL, deltaL_t) and.
    
    object parameters (stiffness, damping, force).
    The object variables are provided to the function using the current values of the SpringDamper object.
    Note that itemNumber represents the index of the object in mbs, which can be used to retrieve additional data from the object through
    ``mbs.GetObjectParameter(itemNumber, ...)``, see the according description of ``GetObjectParameter``.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        deltaL (float): :math:`L-L_0`, spring elongation

        deltaL_t (float): :math:`(\dot L - \dot L_0)`, spring velocity, including offset

        stiffness (float): copied from object

        damping (float): copied from object

        force (float): copied from object; constant force

    Returns:
        float: scalar value of computed spring force
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, deltaL: float, deltaL_t: float, stiffness: float, damping: float, force: float) -> float: ...

class ObjectConnectorCartesianSpringDamperSpringForceUserFunction(Protocol):
    r"""A user function, which computes the 3D spring force vector depending on time, object variables (deltaL, deltaL_t) and object parameters.
    
    (stiffness, damping, force).
    The object variables are provided to the function using the current values of the SpringDamper object.
    Note that itemNumber represents the index of the object in mbs, which can be used to retrieve additional data from the object through
    ``mbs.GetObjectParameter(itemNumber, ...)``, see the according description of ``GetObjectParameter``.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        displacement (np.ndarray): :math:`\Delta\! {}^{0}{\mathbf{p}}`

        velocity (np.ndarray): :math:`\Delta\! {}^{0}{\vv}`

        stiffness (np.ndarray): copied from object

        damping (np.ndarray): copied from object

        offset (np.ndarray): copied from object

    Returns:
        np.ndarray: list or numpy array of computed spring force
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, displacement: np.ndarray, velocity: np.ndarray, stiffness: np.ndarray, damping: np.ndarray, offset: np.ndarray) -> np.ndarray: ...

class ObjectConnectorRigidBodySpringDamperSpringForceTorqueUserFunction(Protocol):
    r"""A user function, which computes the 6D spring-damper force-torque vector depending on mbs, time, local quantities.
    
    (displacement, rotation, velocity, angularVelocity, stiffness), which are evaluated at current time, which are relative quantities between
    both markers and which are defined in joint J0 coordinates.
    As relative rotations are defined by Tait-Bryan rotation parameters, it is recommended to use this connector for small relative rotations only
    (except for rotations about one axis).
    Furthermore, the user function contains object parameters (stiffness, damping, rotationMarker0/1, offset).
    Note that itemNumber represents the index of the object in mbs, which can be used to retrieve additional data from the object through
    ``mbs.GetObjectParameter(itemNumber, ...)``, see the according description of ``GetObjectParameter``.
    
    Detailed description of the arguments and local quantities:
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        displacement (np.ndarray): :math:`{}^{J0}{\Delta\mathbf{p}}`

        rotation (np.ndarray): :math:`{}^{J0}{\ttheta}`

        velocity (np.ndarray): :math:`{}^{J0}{\Delta\vv}`

        angularVelocity (np.ndarray): :math:`{}^{J0}{\Delta\tomega}`

        stiffness (np.ndarray): copied from object

        damping (np.ndarray): copied from object

        rotJ0 (np.ndarray): rotationMarker0 copied from object

        rotJ1 (np.ndarray): rotationMarker1 copied from object

        offset (np.ndarray): copied from object

    Returns:
        np.ndarray: list or numpy array of computed spring force-torque
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, displacement: np.ndarray, rotation: np.ndarray, velocity: np.ndarray, angularVelocity: np.ndarray, stiffness: np.ndarray, damping: np.ndarray, rotJ0: np.ndarray, rotJ1: np.ndarray, offset: np.ndarray) -> np.ndarray: ...

class ObjectConnectorRigidBodySpringDamperPostNewtonStepUserFunction(Protocol):
    r"""A user function which computes the error of the PostNewtonStep :math:`\varepsilon_{PN}`, a recommended for stepsize reduction :math:`t_{recom}` (use values > 0 to recommend step size or values < 0 else; 0 gives minimum step size).
    
    and the updated dataCoordinates :math:`\dv^k` of ``NodeGenericData`` :math:`n_d`.
    Except from ``dataCoordinates``, the arguments are the same as in ``springForceTorqueUserFunction``.
    The ``postNewtonStepUserFunction`` should be used together with the dataCoordinates in order to implement a active set or switching strategy
    for discontinuous events, such as in contact, friction, plasticity, fracture or similar.
    
    Detailed description of the arguments and local quantities:
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        dataCoordinates (np.ndarray): :math:`\dv^{k-1} = [d_0^{k-1},\; d_1^{k-1},\; \ldots]` for previous post Newton step :math:`k-1`

        displacement (np.ndarray): :math:`{}^{J0}{\Delta\mathbf{p}}`

        rotation (np.ndarray): :math:`{}^{J0}{\ttheta}`

        velocity (np.ndarray): :math:`{}^{J0}{\Delta\vv}`

        angularVelocity (np.ndarray): :math:`{}^{J0}{\Delta\tomega}`

        stiffness (np.ndarray): copied from object

        damping (np.ndarray): copied from object

        rotJ0 (np.ndarray): rotationMarker0 copied from object

        rotJ1 (np.ndarray): rotationMarker1 copied from object

        offset (np.ndarray): copied from object

    Returns:
        np.ndarray: :math:`\left[\varepsilon_{PN},\; t_{recom},\; d_0^{k},\; d_1^{k}, ...\right]` where :math:`k` indicates the current step
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, dataCoordinates: np.ndarray, displacement: np.ndarray, rotation: np.ndarray, velocity: np.ndarray, angularVelocity: np.ndarray, stiffness: np.ndarray, damping: np.ndarray, rotJ0: np.ndarray, rotJ1: np.ndarray, offset: np.ndarray) -> np.ndarray: ...

class ObjectConnectorInterfaceSpringDamperTractionUserFunction(Protocol):
    r"""A user function, which computes the traction of the layer at one integration point, instead of the linear law.
    
    The relative displacement and velocity of the point are given in the axes of the interface - along :math:`u`, along :math:`v`,
    normal -, and so is the traction it returns; the forces are its integral over the interface. With it, a law may be
    nonlinear, a gap may open (no traction in the normal direction under tension), a layer may lose its stiffness.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        pointIndex (int): the index :math:`i` of the integration point

        u (float): the coordinate :math:`u_i` of the point

        v (float): the coordinate :math:`v_i` of the point

        displacement (np.ndarray): :math:`\Delta\mathbf{u}_i`, the relative displacement of the point, side 1 minus side 0, in the axes of the interface

        velocity (np.ndarray): :math:`\Delta\vv_i`, its rate

    Returns:
        np.ndarray: :math:`\mathbf{t}_i`, the traction of the layer on side 1 in the axes of the interface, against the displacement: for the linear law :math:`\mathbf{t}_i = \mathrm{diag}(k_t, k_t, k_n) \Delta\mathbf{u}_i + \mathrm{diag}(d_t, d_t, d_n) \Delta\vv_i`
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, pointIndex: int, u: float, v: float, displacement: np.ndarray, velocity: np.ndarray) -> np.ndarray: ...

class ObjectConnectorLinearSpringDamperSpringForceUserFunction(Protocol):
    r"""A user function, which computes the scalar torque depending on mbs, time, local quantities.
    
    (relative displacement, relative velocity), which are evaluated at current time.
    Furthermore, the user function contains object parameters (stiffness, damping, offset).
    Note that itemNumber represents the index of the object in mbs, which can be used to retrieve additional data from the object through
    ``mbs.GetObjectParameter(itemNumber, ...)``, see the according description of ``GetObjectParameter``.
    
    Detailed description of the arguments and local quantities:
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        displacement (float): :math:`\Delta x`

        velocity (float): :math:`\Delta v`

        stiffness (float): copied from object

        damping (float): copied from object

        offset (float): copied from object

    Returns:
        float: computed force
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, displacement: float, velocity: float, stiffness: float, damping: float, offset: float) -> float: ...

class ObjectConnectorTorsionalSpringDamperSpringTorqueUserFunction(Protocol):
    r"""A user function, which computes the scalar torque depending on mbs, time, local quantities.
    
    (relative rotation, relative angularVelocity), which are evaluated at current time.
    Furthermore, the user function contains object parameters (stiffness, damping, offset).
    Note that itemNumber represents the index of the object in mbs, which can be used to retrieve additional data from the object through
    ``mbs.GetObjectParameter(itemNumber, ...)``, see the according description of ``GetObjectParameter``.
    
    Detailed description of the arguments and local quantities:
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        rotation (float): :math:`\Delta \theta`

        angularVelocity (float): :math:`\Delta \omega`

        stiffness (float): copied from object

        damping (float): copied from object

        offset (float): copied from object

    Returns:
        float: computed torque
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, rotation: float, angularVelocity: float, stiffness: float, damping: float, offset: float) -> float: ...

class ObjectConnectorCoordinateSpringDamperSpringForceUserFunction(Protocol):
    r"""A user function, which computes the scalar spring force depending on time, object variables (displacement, velocity).
    
    and object parameters .
    The object variables are passed to the function using the current values of the CoordinateSpringDamper object.
    Note that itemNumber represents the index of the object in mbs, which can be used to retrieve additional data from the object through
    ``mbs.GetObjectParameter(itemNumber, ...)``, see the according description of ``GetObjectParameter``.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        displacement (float): :math:`\Delta q`

        velocity (float): :math:`\Delta v`

        stiffness (float): copied from object

        damping (float): copied from object

        offset (float): copied from object

    Returns:
        float: scalar value of computed force
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, displacement: float, velocity: float, stiffness: float, damping: float, offset: float) -> float: ...

class ObjectConnectorCoordinateSpringDamperExtSpringForceUserFunction(Protocol):
    r"""A user function, which computes the scalar spring force depending on time, object variables (displacement, velocity).
    
    and several object parameters.
    Note that itemNumber represents the index of the object in mbs, which can be used to retrieve additional data from the object through
    ``mbs.GetObjectParameter(itemNumber, ...)``, see the according description of ``GetObjectParameter``.
    
    Only a subset of object variables is passed to the function using the current values of the CoordinateSpringDamperExt object.
    For parameters that are not passed via the user function interface, use mbs.GetObject(itemNumber) or, e.g.,
    mbs.GetObjectParameter(itemNumber, 'limitStopsUpper') to obtain these parameters inside the user function.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        displacement (float): :math:`\Delta q`

        velocity (float): :math:`\Delta v`

        stiffness (float): copied from object

        damping (float): copied from object

        offset (float): copied from object

        velocityOffset (float): copied from object

        dynamicFrictionForce (float): copied from object

        staticFrictionOffsetForce (float): copied from object

        exponentialDecayStatic (float): copied from object

        viscousFrictionFactor (float): copied from object

        frictionProportionalZone (float): copied from object, also called regularization velocity or regVel

    Returns:
        float: scalar value of computed force
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, displacement: float, velocity: float, stiffness: float, damping: float, offset: float, velocityOffset: float, dynamicFrictionForce: float, staticFrictionOffsetForce: float, exponentialDecayStatic: float, viscousFrictionFactor: float, frictionProportionalZone: float) -> float: ...

class ObjectConnectorCoordinateSpringDamperExtPostNewtonStepUserFunction(Protocol):
    r"""A user function, which updates the data coordinates of the connector after each Newton iteration of a step and measures the error of the switch, for custom limit stops, play or switching laws with a state in the data coordinates; it replaces the built-in switching of the friction, the limit stops and the backlash; also as symbolic user function.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        displacement (float): :math:`q`, the relative coordinate

        velocity (float): :math:`v`, the relative velocity

        offset (float): copied from object

        velocityOffset (float): copied from object

        dataCoordinates (np.ndarray): :math:`\dv^{k-1}` the data coordinates of the previous iteration of the step

        dataCoordinatesStartOfStep (np.ndarray): :math:`\dv^{0}` the data coordinates at the start of the step

    Returns:
        np.ndarray: :math:`[\varepsilon_{PN},\, \Delta t_{recom},\, \dv^{k}]`, as list or numpy array of :math:`2 + n_d` values: :math:`\varepsilon_{PN}` an error of the switch in units of a force, 0 if nothing switched; :math:`\Delta t_{recom}` a step size the solver should reduce to, or a value < 0 for none; :math:`\dv^{k}` the new data coordinates
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, displacement: float, velocity: float, offset: float, velocityOffset: float, dataCoordinates: np.ndarray, dataCoordinatesStartOfStep: np.ndarray) -> np.ndarray: ...

class ObjectConnectorUserForceUserFunction(Protocol):
    r"""A user function, which computes the forces of the connector on its two markers from their frames and twists.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the connector belongs

        t (float): current time in mbs

        itemNumber (int): integer number of the connector in mbs

        HT0 (exudyn.HT): :math:`{}^{0}{\Hm}_{m0}` the frame of marker 0, an exudyn.HT: its translation the global position :math:`{}^{0}{\mathbf{p}}_{m0}`, its rotation the rotation matrix :math:`{}^{0,m0}{\Rot}`, local to global; the unit rotation if requestedMarkerType has no Orientation

        twist0 (exudyn.Twist): the twist of marker 0, an exudyn.Twist: its velocity the global velocity :math:`{}^{0}{\vv}_{m0}`, its angularVelocity the global angular velocity :math:`{}^{0}{\tomega}_{m0}`, zero if requestedMarkerType has no Orientation

        HT1 (exudyn.HT): :math:`{}^{0}{\Hm}_{m1}` the frame of marker 1, as for marker 0

        twist1 (exudyn.Twist): the twist of marker 1, as for marker 0

        dataCoordinates (np.ndarray): :math:`\dv \in \Rcal^{n_d}` the data coordinates of the NodeGenericData nodeNumber, as the postNewtonStepUserFunction last set them; empty without a data node

        parameters (np.ndarray): the parameters of the connector, see parameters; empty if not given

    Returns:
        np.ndarray: the global forces acting on the markers, :math:`[\fv_0,\, \fv_1]` (6 values), or with exu.MarkerType.Orientation in requestedMarkerType also the torques, :math:`[\fv_0,\, \mv_0,\, \fv_1,\, \mv_1]` (12 values), as list or numpy array
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, HT0: exudyn.HT, twist0: exudyn.Twist, HT1: exudyn.HT, twist1: exudyn.Twist, dataCoordinates: np.ndarray, parameters: np.ndarray) -> np.ndarray: ...

class ObjectConnectorUserMarkerAccessUserFunction(Protocol):
    r"""A user function, which reads the markers of the connector and applies forces through them, also at points of their bodies that it computes itself; it cannot be recorded as symbolic user function.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the connector belongs

        t (float): current time in mbs

        itemNumber (int): integer number of the connector in mbs

        markers (list): one exudyn.ConnectorMarker per marker of markerNumbers, in their order: it reads the marker - position, velocity, rotation, coordinates, and for a body marker positions and velocities anywhere on its body - and applies forces and torques to it; valid during the call only

        dataCoordinates (np.ndarray): :math:`\dv \in \Rcal^{n_d}` the data coordinates of the NodeGenericData nodeNumber, as the postNewtonStepUserFunction last set them; empty without a data node

        parameters (np.ndarray): the parameters of the connector, see parameters; empty if not given

    Returns:
        None: nothing; the forces are applied with the ApplyForce, ApplyTorque, ApplyBodyForce and ApplyCoordinateForces functions of the markers
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, markers: list, dataCoordinates: np.ndarray, parameters: np.ndarray) -> None: ...

class ObjectConnectorUserPostNewtonStepUserFunction(Protocol):
    r"""A user function, which updates the data coordinates of the connector after each Newton iteration of a step and measures the error of the switch, for contact, friction and other discontinuous states, from the frames and twists of the markers as the forceUserFunction; also as symbolic user function.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the connector belongs

        t (float): current time in mbs

        itemNumber (int): integer number of the connector in mbs

        HT0 (exudyn.HT): the frame of marker 0, an exudyn.HT, as in the forceUserFunction

        twist0 (exudyn.Twist): the twist of marker 0, an exudyn.Twist, as in the forceUserFunction

        HT1 (exudyn.HT): the frame of marker 1, as for marker 0

        twist1 (exudyn.Twist): the twist of marker 1, as for marker 0

        dataCoordinates (np.ndarray): :math:`\dv^{k-1}` the data coordinates of the previous iteration of the step

        dataCoordinatesStartOfStep (np.ndarray): :math:`\dv^{0}` the data coordinates at the start of the step, to which a state is set back that may not change during the iterations

        parameters (np.ndarray): the parameters of the connector, see parameters; empty if not given

    Returns:
        np.ndarray: :math:`[\varepsilon_{PN},\, \Delta t_{recom},\, \dv^{k}]`, as list or numpy array of :math:`2 + n_d` values: :math:`\varepsilon_{PN}` an error of the switch in units of a force, 0 if nothing switched; :math:`\Delta t_{recom}` a step size the solver should reduce to, or a value < 0 for none; :math:`\dv^{k}` the new data coordinates
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, HT0: exudyn.HT, twist0: exudyn.Twist, HT1: exudyn.HT, twist1: exudyn.Twist, dataCoordinates: np.ndarray, dataCoordinatesStartOfStep: np.ndarray, parameters: np.ndarray) -> np.ndarray: ...

class ObjectConnectorUserGraphicsDataUserFunction(Protocol):
    """A user function, which returns the graphics of the connector in global coordinates.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the connector belongs

        itemNumber (int): integer number of the connector in mbs

    Returns:
        list: a list of graphics data, e.g. of exudyn.graphics, in global coordinates
    """
    def __call__(self, mbs: exudyn.MainSystem, itemNumber: int) -> list: ...

class ObjectJointUserConstraintUserFunction(Protocol):
    r"""A user function, which computes the constraint equations of the joint at position level from the frames of its two markers.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the joint belongs

        t (float): current time in mbs

        itemNumber (int): integer number of the joint in mbs

        HT0 (exudyn.HT): :math:`{}^{0}{\Hm}_{m0}` the frame of marker 0, an exudyn.HT: its translation the global position :math:`{}^{0}{\mathbf{p}}_{m0}`, its rotation the rotation matrix :math:`{}^{0,m0}{\Rot}`, local to global

        HT1 (exudyn.HT): :math:`{}^{0}{\Hm}_{m1}` the frame of marker 1, as for marker 0

        parameters (np.ndarray): the parameters of the joint, see parameters; empty if not given

    Returns:
        np.ndarray: :math:`\cv \in \Rcal^{n_c}` the constraint equations, numberOfConstraints values, as list or numpy array
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, HT0: exudyn.HT, HT1: exudyn.HT, parameters: np.ndarray) -> np.ndarray: ...

class ObjectJointUserJacobianUserFunction(Protocol):
    r"""A user function, which computes the derivative of the constraint equations by the translations and global rotation increments of the two markers.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the joint belongs

        t (float): current time in mbs

        itemNumber (int): integer number of the joint in mbs

        HT0 (exudyn.HT): :math:`{}^{0}{\Hm}_{m0}` the frame of marker 0, an exudyn.HT: its translation the global position :math:`{}^{0}{\mathbf{p}}_{m0}`, its rotation the rotation matrix :math:`{}^{0,m0}{\Rot}`, local to global

        HT1 (exudyn.HT): :math:`{}^{0}{\Hm}_{m1}` the frame of marker 1, as for marker 0

        parameters (np.ndarray): the parameters of the joint, see parameters; empty if not given

    Returns:
        exudyn.MatrixContainer: :math:`\partial \cv / \partial [\mathbf{p}_{m0},\, \ttheta_{m0},\, \mathbf{p}_{m1},\, \ttheta_{m1}] \in \Rcal^{n_c \times 12}` as numpy array or list of lists
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, HT0: exudyn.HT, HT1: exudyn.HT, parameters: np.ndarray) -> exudyn.MatrixContainer: ...

class ObjectJointUserGraphicsDataUserFunction(Protocol):
    """A user function, which returns the graphics of the joint in global coordinates.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the joint belongs

        itemNumber (int): integer number of the joint in mbs

    Returns:
        list: a list of graphics data, e.g. of exudyn.graphics, in global coordinates
    """
    def __call__(self, mbs: exudyn.MainSystem, itemNumber: int) -> list: ...

class ObjectConnectorCoordinateOffsetUserFunction(Protocol):
    r"""A user function, which computes scalar offset for the coordinate constraint, e.g., in order to move a node on a prescribed trajectory.
    
    It is NECESSARY to use sufficiently smooth functions, having **initial offsets** consistent with **initial configuration** of bodies,
    either zero or compatible initial offset-velocity.
    The ``offsetUserFunction`` gives the offset at position level: for the static solver and index 3 time integration
    (GeneralizedAlpha). With ``velocityLevel = True``, for the solvers at velocity level (index 2: ``useIndex2Constraints``,
    TrapezoidalIndex2), the implicit Runge-Kutta methods and the explicit solvers with ``eliminateConstraints``,
    ``offsetUserFunction_t`` is needed in addition; without it these solvers raise an error at their start. The initial
    accelerations, the check of the initial velocities and ``projectInitialVelocities`` of the implicit solvers take the
    derivative by the time from ``offsetUserFunction`` itself, by differences.
    
    Note that itemNumber represents the index of the object in mbs, which can be used to retrieve additional data from the object through
    ``mbs.GetObjectParameter(itemNumber, ...)``, see the according description of ``GetObjectParameter``.
    
    The user function gets time and the offset parameter as an input and returns the computed offset:
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        lOffset (float): :math:`l_\mathrm{off}`

    Returns:
        float: computed offset for given time
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, lOffset: float) -> float: ...

class ObjectConnectorCoordinateOffsetUserFunction_t(Protocol):
    r"""A user function, which computes scalar offset **velocity** for the coordinate constraint.
    
    It is NECESSARY to use sufficiently smooth functions, having **initial offset velocities** consistent with **initial velocities** of bodies.
    The ``offsetUserFunction_t`` is used instead of ``offsetUserFunction`` in case of ``velocityLevel = True``,
    or for index2 time integration. At position level, ``offsetUserFunction_t`` without ``offsetUserFunction`` is an error.
    
    Note that itemNumber represents the index of the object in mbs, which can be used to retrieve additional data from the object through
    ``mbs.GetObjectParameter(itemNumber, ...)``, see the according description of ``GetObjectParameter``.
    
    The user function gets time and the offset parameter as an input and returns the computed offset velocity:
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        lOffset (float): :math:`l_\mathrm{off}`

    Returns:
        float: computed offset velocity for given time
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, lOffset: float) -> float: ...

class ObjectConnectorCoordinateVectorConstraintUserFunction(Protocol):
    """A user function, which computes algebraic equations for the connector based on the marker coordinates stored in ``q`` and ``q_t``.
    
    Depending on ``velocityLevel``, the user function needs to compute either the position-level (``velocityLevel=False``) or
    the velocity level (``velocityLevel=True``) constraint equations.
    Note that for Index 2 solvers, the ``constraintUserFunction`` may be called with ``velocityLevel=True`` but ``jacobianUserFunction``
    is called with ``velocityLevel=False``.
    To define the number of algebraic equations ``nAE``, set ``scalingMarker0`` as a ``numpy.zeros((nAE,1))`` array: with a
    ``constraintUserFunction`` only the number of rows of the scaling matrices is used, not their columns.
    The returned vector of ``constraintUserFunction`` must have size ``nAE``.
    
    Note that itemNumber represents the index of the ObjectGenericODE2 object in mbs, which can be used to retrieve additional data from the object through
    ``mbs.GetObjectParameter(itemNumber, ...)``, see the according description of ``GetObjectParameter``.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs to

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        q (np.ndarray): connector coordinates, subsequently for marker :math:`m0` and marker :math:`m1`, in current configuration

        q_t (np.ndarray): connector velocity coordinates in current configuration

        velocityLevel (bool): velocityLevel as currently stored in connector

    Returns:
        np.ndarray: returns vector (numpy array or list) of evaluated constraint equations for connector
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, q: np.ndarray, q_t: np.ndarray, velocityLevel: bool) -> np.ndarray: ...

class ObjectConnectorCoordinateVectorJacobianUserFunction(Protocol):
    """A user function, which computes the jacobian of the algebraic equations by the marker coordinates ``q`` (by the velocities ``q_t`` if ``velocityLevel=True``).
    
    The jacobian needs to exactly represent the derivative of the constraintUserFunction.
    The returned matrix of ``jacobianUserFunction`` must have ``nAE`` rows and ``len(q)`` :math:`= n_{q_{m0}}+n_{q_{m1}}` columns; the
    connector multiplies its parts by the Jacobians of the markers, which are the identity for ``MarkerNodeCoordinates``
    and ``MarkerObjectODE2Coordinates``, and map the amplitudes of a ``MarkerSuperElementInterface`` to the coordinates of the body.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs to

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        q (np.ndarray): connector coordinates, subsequently for marker :math:`m0` and marker :math:`m1`, in current configuration

        q_t (np.ndarray): connector velocity coordinates in current configuration

        velocityLevel (bool): velocityLevel as currently stored in connector

    Returns:
        exudyn.MatrixContainer: returns the Jacobian of the constraint equations: a numpy array, a list of lists, or an exu.MatrixContainer, dense or with sparse triplets for a large and sparse Jacobian (added into the dense Jacobian of the connector)
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, q: np.ndarray, q_t: np.ndarray, velocityLevel: bool) -> exudyn.MatrixContainer: ...

class ObjectContactSphereTriangleContactForceUserFunction(Protocol):
    r"""A user function which replaces the contact law: it computes the contact force from the gap, its rate, the.
    
    contact normal, the tangential relative velocity and the impact velocity, while the item computes the geometry and
    the contact state. It is called only in contact, as the data node of the last post Newton step says.
    The force is the one on marker 0, the convention of the output variable Force; marker 1 gets its negative. A
    penetration :math:`\delta = -g` pushes marker 0 against the normal: the normal force :math:`f_N > 0` gives :math:`-f_N\, \nv`; a
    friction force on marker 0 acts along the tangential velocity. The tangential velocity includes the rotation of
    marker 0, and a tangential force acts with its torque on marker 0, only if dynamicFriction > 0, which needs a rigid
    marker 0; its value is not used otherwise.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        gap (float): :math:`g`, the signed gap, negative in contact

        gap_t (float): :math:`\dot g`, its rate: the relative velocity along the normal, negative while approaching

        normal (np.ndarray): :math:`{}^{0}{\nv}`, the unit contact normal from marker 0 towards marker 1 (the output Director1)

        tangentialVelocity (np.ndarray): :math:`{}^{0}{\vv}_t`, the velocity of marker 1 relative to marker 0 at the contact point, normal to :math:`{}^{0}{\nv}`

        impactVelocity (float): the velocity of approach at the last impact, from the data node, for impact models

    Returns:
        np.ndarray: the global contact force on marker 0, a list or numpy array of 3 values
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, gap: float, gap_t: float, normal: np.ndarray, tangentialVelocity: np.ndarray, impactVelocity: float) -> np.ndarray: ...

class ObjectContactSphereCylinderContactForceUserFunction(Protocol):
    r"""A user function which replaces the contact law: it computes the contact force from the gap, its rate, the.
    
    contact normal, the tangential relative velocity and the impact velocity, while the item computes the geometry and
    the contact state. It is called only in contact, as the data node of the last post Newton step says.
    The force is the one on marker 0, the convention of the output variable Force; marker 1 gets its negative. A
    penetration :math:`\delta = -g` pushes marker 0 against the normal: the normal force :math:`f_N > 0` gives :math:`-f_N\, \nv`; a
    friction force on marker 0 acts along the tangential velocity. The tangential velocity includes the rotation of
    marker 0, and a tangential force acts with its torque on marker 0, only if dynamicFriction > 0, which needs a rigid
    marker 0; its value is not used otherwise.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        gap (float): :math:`g`, the signed gap, negative in contact

        gap_t (float): :math:`\dot g`, its rate: the relative velocity along the normal, negative while approaching

        normal (np.ndarray): :math:`{}^{0}{\nv}`, the unit contact normal from marker 0 towards marker 1 (the output Director1)

        tangentialVelocity (np.ndarray): :math:`{}^{0}{\vv}_t`, the velocity of marker 1 relative to marker 0 at the contact point, normal to :math:`{}^{0}{\nv}`

        impactVelocity (float): the velocity of approach at the last impact, from the data node, for impact models

    Returns:
        np.ndarray: the global contact force on marker 0, a list or numpy array of 3 values
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, gap: float, gap_t: float, normal: np.ndarray, tangentialVelocity: np.ndarray, impactVelocity: float) -> np.ndarray: ...

class ObjectContactSphereCurveContactForceUserFunction(Protocol):
    r"""A user function which replaces the contact law: it computes the contact force from the gap, its rate, the.
    
    contact normal, the tangential relative velocity and the impact velocity, while the item computes the geometry and
    the contact state. It is called only in contact, as the data node of the last post Newton step says.
    The force is the one on marker 0, the convention of the output variable Force; marker 1 gets its negative. A
    penetration :math:`\delta = -g` pushes marker 0 against the normal: the normal force :math:`f_N > 0` gives :math:`-f_N\, \nv`; a
    friction force on marker 0 acts along the tangential velocity. The tangential velocity includes the rotation of
    marker 0, and a tangential force acts with its torque on marker 0, only if dynamicFriction > 0, which needs a rigid
    marker 0; its value is not used otherwise.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        gap (float): :math:`g`, the signed gap, negative in contact

        gap_t (float): :math:`\dot g`, its rate: the relative velocity along the normal, negative while approaching

        normal (np.ndarray): :math:`{}^{0}{\nv}`, the unit contact normal from marker 0 towards marker 1 (the output Director1)

        tangentialVelocity (np.ndarray): :math:`{}^{0}{\vv}_t`, the velocity of marker 1 relative to marker 0 at the contact point, normal to :math:`{}^{0}{\nv}`

        impactVelocity (float): the velocity of approach at the last impact, from the data node, for impact models

    Returns:
        np.ndarray: the global contact force on marker 0, a list or numpy array of 3 values
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, gap: float, gap_t: float, normal: np.ndarray, tangentialVelocity: np.ndarray, impactVelocity: float) -> np.ndarray: ...

class ObjectContactSphereSurfaceContactForceUserFunction(Protocol):
    r"""A user function which replaces the contact law: it computes the contact force from the gap, its rate, the.
    
    contact normal, the tangential relative velocity and the impact velocity, while the item computes the geometry and
    the contact state. It is called only in contact, as the data node of the last post Newton step says.
    The force is the one on marker 0, the convention of the output variable Force; marker 1 gets its negative. A
    penetration :math:`\delta = -g` pushes marker 0 against the normal: the normal force :math:`f_N > 0` gives :math:`-f_N\, \nv`; a
    friction force on marker 0 acts along the tangential velocity. The tangential velocity includes the rotation of
    marker 0, and a tangential force acts with its torque on marker 0, only if dynamicFriction > 0, which needs a rigid
    marker 0; its value is not used otherwise.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        gap (float): :math:`g`, the signed gap, negative in contact

        gap_t (float): :math:`\dot g`, its rate: the relative velocity along the normal, negative while approaching

        normal (np.ndarray): :math:`{}^{0}{\nv}`, the unit contact normal from marker 0 towards marker 1 (the output Director1)

        tangentialVelocity (np.ndarray): :math:`{}^{0}{\vv}_t`, the velocity of marker 1 relative to marker 0 at the contact point, normal to :math:`{}^{0}{\nv}`

        impactVelocity (float): the velocity of approach at the last impact, from the data node, for impact models

    Returns:
        np.ndarray: the global contact force on marker 0, a list or numpy array of 3 values
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, gap: float, gap_t: float, normal: np.ndarray, tangentialVelocity: np.ndarray, impactVelocity: float) -> np.ndarray: ...

class ObjectContactCircleCurveContactForceUserFunction(Protocol):
    r"""A user function which replaces the contact law: it computes the contact force from the gap, its rate, the.
    
    contact normal, the tangential relative velocity and the impact velocity, while the item computes the geometry and
    the contact state. It is called only in contact, as the data node of the last post Newton step says.
    The force is the one on marker 0, the convention of the output variable Force; marker 1 gets its negative. A
    penetration :math:`\delta = -g` pushes marker 0 against the normal: the normal force :math:`f_N > 0` gives :math:`-f_N\, \nv`; a
    friction force on marker 0 acts along the tangential velocity. The tangential velocity includes the rotation of
    marker 0, and a tangential force acts with its torque on marker 0, only if dynamicFriction > 0, which needs a rigid
    marker 0; its value is not used otherwise.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        gap (float): :math:`g`, the signed gap, negative in contact

        gap_t (float): :math:`\dot g`, its rate: the relative velocity along the normal, negative while approaching

        normal (np.ndarray): :math:`{}^{0}{\nv}`, the unit contact normal from marker 0 towards marker 1 (the output Director1)

        tangentialVelocity (np.ndarray): :math:`{}^{0}{\vv}_t`, the velocity of marker 1 relative to marker 0 at the contact point, normal to :math:`{}^{0}{\nv}`

        impactVelocity (float): the velocity of approach at the last impact, from the data node, for impact models

    Returns:
        np.ndarray: the global contact force on marker 0, a list or numpy array of 3 values
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, gap: float, gap_t: float, normal: np.ndarray, tangentialVelocity: np.ndarray, impactVelocity: float) -> np.ndarray: ...

class ObjectContactCurveCurveContactForceUserFunction(Protocol):
    r"""A user function which replaces the contact law of the point contact and of the points of the line contact: it.
    
    computes the contact force at a contact point from the gap, its rate, the contact normal, the tangential relative
    velocity and the impact velocity, while the item computes the geometry and the contact state. It is called only in
    contact. The force is the one on curve 0, the convention of the output variable Force; curve 1 gets its negative. A
    penetration :math:`\delta = -g` pushes curve 0 against the normal: the normal force :math:`f_N > 0` gives :math:`-f_N\, \nv`; a
    friction force on curve 0 acts along the tangential velocity. At the points of the line contact the force is per
    unit length of curve 0.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        gap (float): :math:`g`, the signed gap at the contact point, negative in contact

        gap_t (float): :math:`\dot g`, its rate: the relative velocity along the normal, negative while approaching

        normal (np.ndarray): :math:`{}^{0}{\nv}`, the unit contact normal from curve 0 towards curve 1

        tangentialVelocity (np.ndarray): :math:`{}^{0}{\vv}_t`, the velocity of tube 1 relative to tube 0 at the contact point, normal to :math:`{}^{0}{\nv}`

        impactVelocity (float): the velocity of approach at the last impact of the closest points, from the data node, for impact models

    Returns:
        np.ndarray: the global contact force on curve 0, a list or numpy array of 3 values
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, gap: float, gap_t: float, normal: np.ndarray, tangentialVelocity: np.ndarray, impactVelocity: float) -> np.ndarray: ...

class ObjectContactCylinderCylinderContactForceUserFunction(Protocol):
    r"""A user function which replaces the contact law: it computes the contact force from the gap, its rate, the.
    
    contact normal, the tangential relative velocity and the impact velocity, while the item computes the geometry and
    the contact state. It is called for each contact point in contact, as its block of the data node from the
    last post Newton step says, and returns the force of that point.
    The force is the one on marker 0 at the contact point, the convention of the output variable Force; marker 1 gets
    its negative. A penetration :math:`\delta = -g` pushes marker 0 against the normal: the normal force :math:`f_N > 0` gives
    :math:`-f_N\, \nv`; a friction force on marker 0 acts along the tangential velocity.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        gap (float): :math:`g`, the signed gap, negative in contact

        gap_t (float): :math:`\dot g`, its rate: the relative velocity along the normal, negative while approaching

        normal (np.ndarray): :math:`{}^{0}{\nv}`, the unit contact normal from marker 0 towards marker 1 (the output Director1)

        tangentialVelocity (np.ndarray): :math:`{}^{0}{\vv}_t`, the velocity of the body of marker 1 relative to that of marker 0 at the contact point, normal to :math:`{}^{0}{\nv}`

        impactVelocity (float): the velocity of approach at the last impact, from the data node, for impact models

    Returns:
        np.ndarray: the global contact force on marker 0, a list or numpy array of 3 values
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, gap: float, gap_t: float, normal: np.ndarray, tangentialVelocity: np.ndarray, impactVelocity: float) -> np.ndarray: ...

class ObjectContactConeConeContactForceUserFunction(Protocol):
    r"""A user function which replaces the contact law: it computes the contact force from the gap, its rate, the.
    
    contact normal, the tangential relative velocity and the impact velocity, while the item computes the geometry and
    the contact state. It is called for each contact point in contact, as its block of the data node from the
    last post Newton step says, and returns the force of that point.
    The force is the one on marker 0 at the contact point, the convention of the output variable Force; marker 1 gets
    its negative. A penetration :math:`\delta = -g` pushes marker 0 against the normal: the normal force :math:`f_N > 0` gives
    :math:`-f_N\, \nv`; a friction force on marker 0 acts along the tangential velocity.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        gap (float): :math:`g`, the signed gap, negative in contact

        gap_t (float): :math:`\dot g`, its rate: the relative velocity along the normal, negative while approaching

        normal (np.ndarray): :math:`{}^{0}{\nv}`, the unit contact normal from marker 0 towards marker 1 (the output Director1)

        tangentialVelocity (np.ndarray): :math:`{}^{0}{\vv}_t`, the velocity of the body of marker 1 relative to that of marker 0 at the contact point, normal to :math:`{}^{0}{\nv}`

        impactVelocity (float): the velocity of approach at the last impact, from the data node, for impact models

    Returns:
        np.ndarray: the global contact force on marker 0, a list or numpy array of 3 values
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, gap: float, gap_t: float, normal: np.ndarray, tangentialVelocity: np.ndarray, impactVelocity: float) -> np.ndarray: ...

class ObjectContactConeTriangleContactForceUserFunction(Protocol):
    r"""A user function which replaces the contact law: it computes the contact force from the gap, its rate, the.
    
    contact normal, the tangential relative velocity and the impact velocity, while the item computes the geometry and
    the contact state. It is called for each contact point in contact, as its block of the data node from the
    last post Newton step says, and returns the force of that point.
    The force is the one on marker 0, the cone, at the contact point, the convention of the output variable Force;
    marker 1 gets its negative. A penetration :math:`\delta = -g` pushes marker 0 against the normal: the normal force
    :math:`f_N > 0` gives :math:`-f_N\, \nv`; a friction force on marker 0 acts along the tangential velocity.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        gap (float): :math:`g`, the signed gap, negative in contact

        gap_t (float): :math:`\dot g`, its rate: the relative velocity along the normal, negative while approaching

        normal (np.ndarray): :math:`{}^{0}{\nv}`, the unit contact normal from the cone (marker 0) towards the triangle (marker 1), the output Director1

        tangentialVelocity (np.ndarray): :math:`{}^{0}{\vv}_t`, the velocity of the body of marker 1 relative to that of marker 0 at the contact point, normal to :math:`{}^{0}{\nv}`

        impactVelocity (float): the velocity of approach at the last impact, from the data node, for impact models

    Returns:
        np.ndarray: the global contact force on marker 0, a list or numpy array of 3 values
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, gap: float, gap_t: float, normal: np.ndarray, tangentialVelocity: np.ndarray, impactVelocity: float) -> np.ndarray: ...

class ObjectContactConvexConvexContactForceUserFunction(Protocol):
    r"""A user function which replaces the contact law: it computes the contact force from the gap, its rate, the.
    
    contact normal, the tangential relative velocity and the impact velocity, while the item computes the geometry and
    the contact state. It is called for each contact point in contact, as its block of the data node from the
    last post Newton step says, and returns the force of that point.
    The force is the one on marker 0 at the contact point, the convention of the output variable Force; marker 1 gets
    its negative. A penetration :math:`\delta = -g` pushes marker 0 against the normal: the normal force :math:`f_N > 0` gives
    :math:`-f_N\, \nv`; a friction force on marker 0 acts along the tangential velocity.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        gap (float): :math:`g`, the signed gap, negative in contact

        gap_t (float): :math:`\dot g`, its rate: the relative velocity along the normal, negative while approaching

        normal (np.ndarray): :math:`{}^{0}{\nv}`, the unit contact normal from marker 0 towards marker 1 (the output Director1)

        tangentialVelocity (np.ndarray): :math:`{}^{0}{\vv}_t`, the velocity of the body of marker 1 relative to that of marker 0 at the contact point, normal to :math:`{}^{0}{\nv}`

        impactVelocity (float): the velocity of approach at the last impact, from the data node, for impact models

    Returns:
        np.ndarray: the global contact force on marker 0, a list or numpy array of 3 values
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, gap: float, gap_t: float, normal: np.ndarray, tangentialVelocity: np.ndarray, impactVelocity: float) -> np.ndarray: ...

class ObjectContactPrimitiveConvexContactForceUserFunction(Protocol):
    r"""A user function which replaces the contact law: it computes the contact force from the gap, its rate, the.
    
    contact normal, the tangential relative velocity and the impact velocity, while the item computes the geometry and
    the contact state. It is called for each contact point in contact, as its block of the data node from the
    last post Newton step says, and returns the force of that point.
    The force is the one on marker 0 at the contact point, the convention of the output variable Force; marker 1 gets
    its negative. A penetration :math:`\delta = -g` pushes marker 0 against the normal: the normal force :math:`f_N > 0` gives
    :math:`-f_N\, \nv`; a friction force on marker 0 acts along the tangential velocity.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        gap (float): :math:`g`, the signed gap, negative in contact

        gap_t (float): :math:`\dot g`, its rate: the relative velocity along the normal, negative while approaching

        normal (np.ndarray): :math:`{}^{0}{\nv}`, the unit contact normal from marker 0 towards marker 1 (the output Director1)

        tangentialVelocity (np.ndarray): :math:`{}^{0}{\vv}_t`, the velocity of the body of marker 1 relative to that of marker 0 at the contact point, normal to :math:`{}^{0}{\nv}`

        impactVelocity (float): the velocity of approach at the last impact, from the data node, for impact models

    Returns:
        np.ndarray: the global contact force on marker 0, a list or numpy array of 3 values
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, gap: float, gap_t: float, normal: np.ndarray, tangentialVelocity: np.ndarray, impactVelocity: float) -> np.ndarray: ...

class ObjectContactCylinderTriangleContactForceUserFunction(Protocol):
    r"""A user function which replaces the contact law: it computes the contact force from the gap, its rate, the.
    
    contact normal, the tangential relative velocity and the impact velocity, while the item computes the geometry and
    the contact state. It is called for each contact point in contact, as its block of the data node from the
    last post Newton step says, and returns the force of that point.
    The force is the one on marker 0, the cylinder, at the contact point, the convention of the output variable Force;
    marker 1 gets its negative. A penetration :math:`\delta = -g` pushes marker 0 against the normal: the normal force
    :math:`f_N > 0` gives :math:`-f_N\, \nv`; a friction force on marker 0 acts along the tangential velocity.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        gap (float): :math:`g`, the signed gap, negative in contact

        gap_t (float): :math:`\dot g`, its rate: the relative velocity along the normal, negative while approaching

        normal (np.ndarray): :math:`{}^{0}{\nv}`, the unit contact normal from the cylinder (marker 0) towards the triangle (marker 1), the output Director1

        tangentialVelocity (np.ndarray): :math:`{}^{0}{\vv}_t`, the velocity of the body of marker 1 relative to that of marker 0 at the contact point, normal to :math:`{}^{0}{\nv}`

        impactVelocity (float): the velocity of approach at the last impact, from the data node, for impact models

    Returns:
        np.ndarray: the global contact force on marker 0, a list or numpy array of 3 values
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, gap: float, gap_t: float, normal: np.ndarray, tangentialVelocity: np.ndarray, impactVelocity: float) -> np.ndarray: ...

class ObjectJournalBearingForceUserFunction(Protocol):
    r"""A user function which replaces the force of the bearing model and of the contact: it computes the force and the.
    
    torque of the film on the journal from the motion of the journal relative to the bearing, while the item computes
    the kinematics; with the full relative position and the axes of both, it also serves a bearing of finite length or
    a misaligned journal. The relative velocity is the one seen from the bearing, as in the built-in models. The force
    and the torque are those on marker 0, the journal, at its center, the convention of the output variable Force;
    marker 1 gets the negative force on the same line of action and the negative torque.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        relativePosition (np.ndarray): :math:`{}^{0}{\dv} = {}^{0}{\mathbf{p}}_{m0} - {}^{0}{\mathbf{p}}_{m1}`, the global vector from the center of the bearing to the center of the journal, with its component along the axis; the eccentricity :math:`{}^{0}{\mathbf{e}}` is its part normal to the axis

        relativeVelocity (np.ndarray): :math:`{}^{0}{\vv}_{m0} - {}^{0}{\vv}_{m1} - {}^{0}{\tomega}_{m1} \times {}^{0}{\dv}`, the velocity of the center of the journal seen from the bearing: the relative velocity of the centers less the velocity of the turning bearing at the center of the journal, in global coordinates

        angularVelocityJournal (np.ndarray): :math:`{}^{0}{\tomega}_{m0}`, the global angular velocity vector of the journal, marker 0

        angularVelocityBearing (np.ndarray): :math:`{}^{0}{\tomega}_{m1}`, the global angular velocity vector of the bearing, marker 1; the angular velocity of the built-in models is :math:`\omega = ({}^{0}{\tomega}_{m0} - {}^{0}{\tomega}_{m1})\tp {}^{0}{\av}`

        axisBearing (np.ndarray): :math:`{}^{0}{\av}`, the global unit axis of the bearing, the local z axis of marker 1

        axisJournal (np.ndarray): the global unit axis of the journal, the local z axis of marker 0

    Returns:
        np.ndarray: the global force and torque of the film on the journal (marker 0), a list or numpy array of 6 values :math:`[f_x, f_y, f_z, \tau_x, \tau_y, \tau_z]`; a model of the force alone returns a zero torque
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, relativePosition: np.ndarray, relativeVelocity: np.ndarray, angularVelocityJournal: np.ndarray, angularVelocityBearing: np.ndarray, axisBearing: np.ndarray, axisJournal: np.ndarray) -> np.ndarray: ...

class ObjectJointGenericOffsetUserFunction(Protocol):
    r"""A user function, which computes scalar offset for relative joint translation and joint rotation for the GenericJoint,.
    
    e.g., in order to move or rotate a body on a prescribed trajectory.
    It is NECESSARY to use sufficiently smooth functions, having **initial offsets** consistent with **initial configuration** of bodies,
    either zero or compatible initial offset-velocity.
    The ``offsetUserFunction`` gives the offset at position level: for the static solver and index 3 time integration
    (GeneralizedAlpha). The solvers at velocity level (index 2: ``useIndex2Constraints``, TrapezoidalIndex2) and the implicit
    Runge-Kutta methods, which take both levels, need ``offsetUserFunction_t`` in addition; without it they raise an error at
    their start. The initial accelerations, the check of the initial velocities and ``projectInitialVelocities`` of the
    implicit solvers take the derivative by the time from ``offsetUserFunction`` itself, by differences.
    
    Note that itemNumber represents the index of the object in mbs, which can be used to retrieve additional data from the object through
    ``mbs.GetObjectParameter(itemNumber, ...)``, see the according description of ``GetObjectParameter``.
    
    The user function gets time and the offsetUserFunctionParameters as an input and returns the computed offset vector
    for all relative translational and rotational joint coordinates:
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        offsetUserFunctionParameters (np.ndarray): :math:`\mathbf{p}_{par}`, set of parameters which can be freely used in user function

    Returns:
        np.ndarray: computed offset vector for given time
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, offsetUserFunctionParameters: np.ndarray) -> np.ndarray: ...

class ObjectJointGenericOffsetUserFunction_t(Protocol):
    r"""A user function, which computes the time derivative of the offset vector of ``offsetUserFunction`` for the GenericJoint.
    
    It is NECESSARY to use sufficiently smooth functions, having **initial offset velocities** consistent with **initial velocities** of bodies.
    The ``offsetUserFunction_t`` gives the offset at velocity level: for index 2 time integration (``useIndex2Constraints``,
    TrapezoidalIndex2) and the implicit Runge-Kutta methods. Its components 0, 1, 2 are the rates of the translations,
    its components 3, 4, 5 the rates of the Tait-Bryan angles of the rotation; a rotational offset needs ``offsetUserFunction``
    as well, whose angles rotate the joint frame. At position level, ``offsetUserFunction_t`` alone is an error.
    
    Note that itemNumber represents the index of the object in mbs, which can be used to retrieve additional data from the object through
    ``mbs.GetObjectParameter(itemNumber, ...)``, see the according description of ``GetObjectParameter``.
    
    The user function gets time and the offsetUserFunctionParameters as an input and returns the computed offset velocity vector
    for all relative translational and rotational joint coordinates:
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

        offsetUserFunctionParameters (np.ndarray): :math:`\mathbf{p}_{par}`, set of parameters which can be freely used in user function

    Returns:
        np.ndarray: computed offset velocity vector for given time
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, offsetUserFunctionParameters: np.ndarray) -> np.ndarray: ...

class ObjectJointCurveCurveCoordinateUserFunction(Protocol):
    """A user function, which prescribes the curve parameter :math:`s` as a function of time: the joint keeps the point of.
    
    marker m0 at the point :math:`s` of the curve with its 3 position equations, and the part of its force along the tangent
    drives marker m0 along the curve.
    
    The function must be smooth and agree with the initial position of marker m0 on the curve; the initial velocity
    of marker m0 must agree with its time derivative.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

    Returns:
        float: the curve parameter :math:`s`
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int) -> float: ...

class ObjectJointCurve2DCurveCoordinateUserFunction(Protocol):
    """A user function, which prescribes the curve parameter :math:`s` as a function of time: the joint keeps the point of.
    
    marker m0 at the point :math:`s` of the curve with its 2 position equations, and the part of its force along the tangent
    drives marker m0 along the curve.
    
    The function must be smooth and agree with the initial position of marker m0 on the curve; the initial velocity
    of marker m0 must agree with its time derivative.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs in which underlying item is defined

        t (float): current time in mbs

        itemNumber (int): integer number of the object in mbs, allowing easy access to all object data via mbs.GetObjectParameter(itemNumber, ...)

    Returns:
        float: the curve parameter :math:`s`
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int) -> float: ...

class MarkerBodyUserPositionUserFunction(Protocol):
    """A user function, which computes the global position of the marker from the coordinates of its bodies.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the marker belongs

        t (float): time of the configuration asked for

        itemNumber (int): integer number of the marker in mbs

        qRef (np.ndarray): the reference coordinates of the nodes of the bodies, body by body in the order of bodyNumbers and of the nodes of each body

        qTotal (np.ndarray): the total coordinates of these nodes - reference plus displacement coordinates - of the configuration asked for

        q_t (np.ndarray): the velocity coordinates of these nodes; zero in the reference configuration

        parameters (np.ndarray): the parameters of the marker, see parameters; empty if not given

    Returns:
        np.ndarray: the global position of the marker
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, qRef: np.ndarray, qTotal: np.ndarray, q_t: np.ndarray, parameters: np.ndarray) -> np.ndarray: ...

class MarkerBodyUserPositionJacobianUserFunction(Protocol):
    r"""A user function of the marker that returns a matrix: the position Jacobian :math:`\Jm_{pos} = \partial \vv / \partial \dot\qv` (3 x n), the rotation matrix (3 x 3) or the rotation Jacobian :math:`\Jm_{rot} = \partial {}^{0}{\tomega} / \partial \dot\qv` (3 x n, global angular velocity).
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the marker belongs

        t (float): time of the configuration asked for

        itemNumber (int): integer number of the marker in mbs

        qRef (np.ndarray): the reference coordinates of the nodes of the bodies, body by body in the order of bodyNumbers and of the nodes of each body

        qTotal (np.ndarray): the total coordinates of these nodes - reference plus displacement coordinates - of the configuration asked for

        q_t (np.ndarray): the velocity coordinates of these nodes; zero in the reference configuration

        parameters (np.ndarray): the parameters of the marker, see parameters; empty if not given

    Returns:
        exudyn.MatrixContainer: the matrix, as numpy array or list of lists
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, qRef: np.ndarray, qTotal: np.ndarray, q_t: np.ndarray, parameters: np.ndarray) -> exudyn.MatrixContainer: ...

class MarkerBodyUserRotationMatrixUserFunction(Protocol):
    r"""A user function of the marker that returns a matrix: the position Jacobian :math:`\Jm_{pos} = \partial \vv / \partial \dot\qv` (3 x n), the rotation matrix (3 x 3) or the rotation Jacobian :math:`\Jm_{rot} = \partial {}^{0}{\tomega} / \partial \dot\qv` (3 x n, global angular velocity).
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the marker belongs

        t (float): time of the configuration asked for

        itemNumber (int): integer number of the marker in mbs

        qRef (np.ndarray): the reference coordinates of the nodes of the bodies, body by body in the order of bodyNumbers and of the nodes of each body

        qTotal (np.ndarray): the total coordinates of these nodes - reference plus displacement coordinates - of the configuration asked for

        q_t (np.ndarray): the velocity coordinates of these nodes; zero in the reference configuration

        parameters (np.ndarray): the parameters of the marker, see parameters; empty if not given

    Returns:
        exudyn.MatrixContainer: the matrix, as numpy array or list of lists
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, qRef: np.ndarray, qTotal: np.ndarray, q_t: np.ndarray, parameters: np.ndarray) -> exudyn.MatrixContainer: ...

class MarkerBodyUserRotationJacobianUserFunction(Protocol):
    r"""A user function of the marker that returns a matrix: the position Jacobian :math:`\Jm_{pos} = \partial \vv / \partial \dot\qv` (3 x n), the rotation matrix (3 x 3) or the rotation Jacobian :math:`\Jm_{rot} = \partial {}^{0}{\tomega} / \partial \dot\qv` (3 x n, global angular velocity).
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the marker belongs

        t (float): time of the configuration asked for

        itemNumber (int): integer number of the marker in mbs

        qRef (np.ndarray): the reference coordinates of the nodes of the bodies, body by body in the order of bodyNumbers and of the nodes of each body

        qTotal (np.ndarray): the total coordinates of these nodes - reference plus displacement coordinates - of the configuration asked for

        q_t (np.ndarray): the velocity coordinates of these nodes; zero in the reference configuration

        parameters (np.ndarray): the parameters of the marker, see parameters; empty if not given

    Returns:
        exudyn.MatrixContainer: the matrix, as numpy array or list of lists
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, qRef: np.ndarray, qTotal: np.ndarray, q_t: np.ndarray, parameters: np.ndarray) -> exudyn.MatrixContainer: ...

class MarkerNodeUserCoordinateUserFunction(Protocol):
    """A user function, which computes the coordinate of the marker from the coordinates of its nodes.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the marker belongs

        t (float): time of the configuration asked for

        itemNumber (int): integer number of the marker in mbs

        qRef (np.ndarray): the reference coordinates of the nodes, in the order of nodeNumbers

        qTotal (np.ndarray): the total coordinates of these nodes - reference plus displacement coordinates - of the configuration asked for

        q_t (np.ndarray): the velocity coordinates of these nodes; zero in the reference configuration

        parameters (np.ndarray): the parameters of the marker, see parameters; empty if not given

    Returns:
        float: the coordinate of the marker, a scalar
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, qRef: np.ndarray, qTotal: np.ndarray, q_t: np.ndarray, parameters: np.ndarray) -> float: ...

class MarkerNodeUserCoordinateJacobianUserFunction(Protocol):
    r"""A user function, which computes the Jacobian of the coordinate of the marker, :math:`\partial c / \partial \qv`.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the marker belongs

        t (float): time of the configuration asked for

        itemNumber (int): integer number of the marker in mbs

        qRef (np.ndarray): the reference coordinates of the nodes, in the order of nodeNumbers

        qTotal (np.ndarray): the total coordinates of these nodes - reference plus displacement coordinates - of the configuration asked for

        q_t (np.ndarray): the velocity coordinates of these nodes; zero in the reference configuration

        parameters (np.ndarray): the parameters of the marker, see parameters; empty if not given

    Returns:
        np.ndarray: the derivative of the coordinate by each coordinate of the nodes
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, qRef: np.ndarray, qTotal: np.ndarray, q_t: np.ndarray, parameters: np.ndarray) -> np.ndarray: ...

class LoadForceVectorLoadVectorUserFunction(Protocol):
    r"""A user function, which computes the force vector depending on time and object parameters, which is hereafter applied to object or node.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which load belongs

        t (float): current time in mbs

        loadVector (np.ndarray): :math:`\fv` copied from object; WARNING: this parameter does not work in combination with static computation, as it is changed by the solver over step time

    Returns:
        np.ndarray: computed force vector
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, loadVector: np.ndarray) -> np.ndarray: ...

class LoadTorqueVectorLoadVectorUserFunction(Protocol):
    r"""A user function, which computes the torque vector depending on time and object parameters, which is hereafter applied to object or node.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which load belongs

        t (float): current time in mbs

        loadVector (np.ndarray): :math:`\ttau` copied from object; WARNING: this parameter does not work in combination with static computation, as it is changed by the solver over step time

    Returns:
        np.ndarray: computed torque vector
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, loadVector: np.ndarray) -> np.ndarray: ...

class LoadMassProportionalLoadVectorUserFunction(Protocol):
    r"""A user function, which computes the mass proporitional load vector depending on time and object parameters, which is hereafter applied to object or node.
    
    Example of user function: functionality same as in ``LoadForceVector``
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which load belongs

        t (float): current time in mbs

        loadVector (np.ndarray): :math:`\bv` copied from object; WARNING: this parameter does not work in combination with static computation, as it is changed by the solver over step time

    Returns:
        np.ndarray: computed load vector
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, loadVector: np.ndarray) -> np.ndarray: ...

class LoadCoordinateLoadUserFunction(Protocol):
    r"""A user function, which computes the scalar load depending on time and the object's ``load`` parameter.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which load belongs

        t (float): current time in mbs

        load (float): :math:`\bv` copied from object; WARNING: this parameter does not work in combination with static computation, as it is changed by the solver over step time

    Returns:
        float: computed load
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, load: float) -> float: ...

class LoadDistributedLoadUserFunction(Protocol):
    r"""A user function, which computes the force density of the field at one point; the body calls it at each of its integration points, a position marker once.
    
    The field of a user function is not scaled by the load factor of a static computation.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which load belongs

        t (float): current time in mbs

        loadNumber (int): integer number of the load in mbs

        position (np.ndarray): :math:`{}^{0}{\mathbf{p}}`, the current global position of the point

        referencePosition (np.ndarray): :math:`{}^{0}{\mathbf{p}}_0`, the global position of the point in the reference configuration

        velocity (np.ndarray): :math:`{}^{0}{\vv}`, the global velocity of the point

        density (float): :math:`\rho`, the density of the material at the point, or ``pointWeight`` for a position marker

        parameters (np.ndarray): the parameters of the load

    Returns:
        np.ndarray: :math:`{}^{0}{\bv} \in \Rcal^3`, the force per reference volume - for a position marker the force -, or with densityWeighted the acceleration, which is multiplied by the density
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, loadNumber: int, position: np.ndarray, referencePosition: np.ndarray, velocity: np.ndarray, density: float, parameters: np.ndarray) -> np.ndarray: ...

class LoadSurfacePressureLoadUserFunction(Protocol):
    """A user function, which computes the pressure depending on time and the parameter ``pressure`` of the load.
    
    The pressure of a user function is not scaled by the load factor of a static computation.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which load belongs

        t (float): current time in mbs

        loadNumber (int): integer number of the load in mbs

        pressure (float): :math:`p` copied from the load

    Returns:
        float: the pressure :math:`p`, positive pushing into the body
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, loadNumber: int, pressure: float) -> float: ...

class SensorUserFunctionSensorUserFunction(Protocol):
    """A user function, which computes a sensor output from other sensor outputs, from items of the system, or from generic time dependent functions.
    
    The configuration in general will be the exudyn.ConfigurationType.Current, but others could be used as well except for SensorMarker.
    
    The user function arguments are as follows:
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which object belongs

        t (float): current time in mbs

        numbers (np.ndarray): list of the sensor numbers, or of the item numbers if itemNumbers is given

        factors (np.ndarray): list of factors that can be freely used for the user function

        configuration (exudyn.ConfigurationType): usually the exudyn.ConfigurationType.Current, but could also be different in user defined functions.

    Returns:
        np.ndarray: returns list or numpy array of sensor output values; size :math:`n_r` is implicitly defined by the returned list and may not be changed during simulation.
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, numbers: np.ndarray, factors: np.ndarray, configuration: exudyn.ConfigurationType) -> np.ndarray: ...

class MaterialSolidUserStressUserFunction(Protocol):
    r"""A user function, which computes the second Piola-Kirchhoff stress of the material at an integration point of a solid element from the strain and the strain rate there.
    
    The strains and the stress are Voigt vectors in the order xx, yy, zz, yz, xz, xy, the strains with the engineering shear :math:`2 E_{yz}`, ... A symbolic function is recorded once and serves all elements and all materials with this function; it is evaluated in the threads of the parallel loops.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the element belongs

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs: the element, or the mesh of an ObjectSolidFEM

        X (np.ndarray): :math:`\mathbf{X}` the position of the integration point in the reference configuration

        E (np.ndarray): :math:`\Em \in \Rcal^6` the Green-Lagrange strain at the point, in a linear element the linearized strain; with thermal expansion that of the elastic part

        E_t (np.ndarray): :math:`\dot \Em \in \Rcal^6` the rate of the strain

        h0 (np.ndarray): :math:`\hv_0 \in \Rcal^{n_h}` the history of the point at the start of the step, :math:`n_h` = numberOfHistoryVariables; empty without history

        h (np.ndarray): :math:`\hv \in \Rcal^{n_h}` the history of the point as stored now: the update of the last converged Newton solve of the step, :math:`\hv_0` before it

        parameters (np.ndarray): :math:`\mathbf{p}_{par}` the vector userParameters of the material

    Returns:
        np.ndarray: :math:`[\Sm,\, \hv_1] \in \Rcal^{6 + n_h}`, the second Piola-Kirchhoff stress and the updated history of the point, as list or numpy array
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, X: np.ndarray, E: np.ndarray, E_t: np.ndarray, h0: np.ndarray, h: np.ndarray, parameters: np.ndarray) -> np.ndarray: ...

class MaterialSolidUserPostNewtonUserFunction(Protocol):
    r"""A user function, which is called at each integration point after a converged Newton solve of a step, to change the switches of the history - stick and slip, a crack open or closed, a damage threshold passed.
    
    The function is called serially, in the main thread; a symbolic function and a Python function are both possible. The solver repeats the Newton solve of the step while the largest error of the points of all elements exceeds ``discontinuous.iterationTolerance``, at most ``discontinuous.maxIterations`` times.
    
    Args:
        mbs (exudyn.MainSystem): provides MainSystem mbs to which the element belongs

        t (float): current time in mbs

        itemNumber (int): integer number :math:`i_N` of the object in mbs: the element, or the mesh of an ObjectSolidFEM

        X (np.ndarray): :math:`\mathbf{X}` the position of the integration point in the reference configuration

        E (np.ndarray): :math:`\Em \in \Rcal^6` the strain at the point, as the stressUserFunction gets it

        E_t (np.ndarray): :math:`\dot \Em \in \Rcal^6` the rate of the strain

        h0 (np.ndarray): :math:`\hv_0 \in \Rcal^{n_h}` the history of the point at the start of the step

        h (np.ndarray): :math:`\hv_1 \in \Rcal^{n_h}` the history of the point returned by the stressUserFunction in the converged Newton solve

        parameters (np.ndarray): :math:`\mathbf{p}_{par}` the vector userParameters of the material

    Returns:
        np.ndarray: :math:`[\varepsilon_{PN},\, \Delta t_{rec},\, \hv_{new}] \in \Rcal^{2 + n_h}`: the error of the point (0 if nothing switched), a recommended step size (:math:`-1`: none; the smallest of all points is taken) and the new history of the point, which the next Newton solve of the step reads as :math:`\hv`, as list or numpy array
    """
    def __call__(self, mbs: exudyn.MainSystem, t: float, itemNumber: int, X: np.ndarray, E: np.ndarray, E_t: np.ndarray, h0: np.ndarray, h: np.ndarray, parameters: np.ndarray) -> np.ndarray: ...

#+++++++++++++++++++++++++++++++
#NODE
class VNodePoint:
    """Visualization data for NodePoint.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size (diameter, dimensions of underlying cube, etc.)  for item; size == -1.f means that default size is used; type: float

        color: Default RGBA color for nodes; 4th value is alpha-transparency; R=-1.f means, that default color is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class NodePoint:
    """A 3D point node for point masses or solid finite elements which has 3 displacement degrees of freedom for ODE2.
    
    Args:
        name: node's unique name; type: str

        referenceCoordinates: reference coordinates of node, e.g. ref. coordinates for finite elements; global position of node without displacement; type: [float,float,float]

        initialCoordinates: initial displacement coordinate; type: [float,float,float]

        initialVelocities: initial velocity coordinate; type: [float,float,float]

        visualization: visualization data, see VNodePoint

    Notes:
        Node has/provides the following types: ``Position``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, referenceCoordinates, initialCoordinates, initialVelocities, Vshow, VdrawSize, Vcolor,) = range(1024, 1031)

    def __init__(self, name = '', referenceCoordinates = [0.,0.,0.], initialCoordinates = [0.,0.,0.], initialVelocities = [0.,0.,0.], visualization = None):
        self.name = name
        self.referenceCoordinates = np.array(referenceCoordinates)
        self.initialCoordinates = np.array(initialCoordinates)
        self.initialVelocities = np.array(initialVelocities)
        self.visualization = _ItemVisualization(visualization, VNodePoint)

    def __iter__(self):
        yield 'nodeType', 'Point'
        yield 'name', self.name
        yield 'referenceCoordinates', self.referenceCoordinates
        yield 'initialCoordinates', self.initialCoordinates
        yield 'initialVelocities', self.initialVelocities
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
Point = NodePoint
VPoint = VNodePoint

class VNodePoint2D:
    """Visualization data for NodePoint2D.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size (diameter, dimensions of underlying cube, etc.)  for item; size == -1.f means that default size is used; type: float

        color: Default RGBA color for nodes; 4th value is alpha-transparency; R=-1.f means, that default color is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class NodePoint2D:
    """A 2D point node for point masses or solid finite elements which has 2 displacement degrees of freedom for ODE2.
    
    Args:
        name: node's unique name; type: str

        referenceCoordinates: reference coordinates of node ==> e.g. ref. coordinates for finite elements; global position of node without displacement; type: [float,float]

        initialCoordinates: initial displacement coordinate; type: [float,float]

        initialVelocities: initial velocity coordinate; type: [float,float]

        visualization: visualization data, see VNodePoint2D

    Notes:
        Node has/provides the following types: ``Position2D``, ``Position``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, referenceCoordinates, initialCoordinates, initialVelocities, Vshow, VdrawSize, Vcolor,) = range(2048, 2055)

    def __init__(self, name = '', referenceCoordinates = [0.,0.], initialCoordinates = [0.,0.], initialVelocities = [0.,0.], visualization = None):
        self.name = name
        self.referenceCoordinates = np.array(referenceCoordinates)
        self.initialCoordinates = np.array(initialCoordinates)
        self.initialVelocities = np.array(initialVelocities)
        self.visualization = _ItemVisualization(visualization, VNodePoint2D)

    def __iter__(self):
        yield 'nodeType', 'Point2D'
        yield 'name', self.name
        yield 'referenceCoordinates', self.referenceCoordinates
        yield 'initialCoordinates', self.initialCoordinates
        yield 'initialVelocities', self.initialVelocities
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
Point2D = NodePoint2D
VPoint2D = VNodePoint2D

class VNodeRigidBodyEP:
    """Visualization data for NodeRigidBodyEP.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size (diameter, dimensions of underlying cube, etc.)  for item; size == -1.f means that default size is used; type: float

        color: Default RGBA color for nodes; 4th value is alpha-transparency; R=-1.f means, that default color is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class NodeRigidBodyEP:
    r"""A 3D rigid body node based on Euler parameters for rigid bodies or beams.
    
    The node has 3 displacement coordinates (representing displacement of reference point :math:`{}^{0}{\rv}`) and four rotation coordinates (Euler parameters = unit quaternions).
    
    Args:
        name: node's unique name; type: str

        referenceCoordinates: reference coordinates (3 position coordinates and 4 Euler parameters) of node ==> e.g. ref. coordinates for finite elements or reference position of rigid body (e.g. for definition of joints); type: array_like

        initialCoordinates: initial displacement coordinates and 4 Euler parameters relative to reference coordinates; type: array_like

        initialVelocities: initial velocity coordinates: time derivatives of initial displacements and Euler parameters; type: array_like

        addConstraintEquation: True: automatically add Euler parameter constraint for node; False: Euler parameter constraint is not added, must be done manually (e.g., with CoordinateVectorConstraint); type: bool

        visualization: visualization data, see VNodeRigidBodyEP

    Notes:
        Node has/provides the following types: ``Position``, ``Orientation``, ``RigidBody``, ``RotationEulerParameters``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, referenceCoordinates, initialCoordinates, initialVelocities, addConstraintEquation, Vshow,
         VdrawSize, Vcolor,) = range(3072, 3080)

    def __init__(self, name = '', referenceCoordinates = [0.,0.,0., 0.,0.,0.,0.], initialCoordinates = [0.,0.,0., 0.,0.,0.,0.], initialVelocities = [0.,0.,0., 0.,0.,0.,0.], addConstraintEquation = True, visualization = None):
        self.name = name
        self.referenceCoordinates = np.array(referenceCoordinates)
        self.initialCoordinates = np.array(initialCoordinates)
        self.initialVelocities = np.array(initialVelocities)
        self.addConstraintEquation = addConstraintEquation
        self.visualization = _ItemVisualization(visualization, VNodeRigidBodyEP)

    def __iter__(self):
        yield 'nodeType', 'RigidBodyEP'
        yield 'name', self.name
        yield 'referenceCoordinates', self.referenceCoordinates
        yield 'initialCoordinates', self.initialCoordinates
        yield 'initialVelocities', self.initialVelocities
        yield 'addConstraintEquation', self.addConstraintEquation
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
RigidEP = NodeRigidBodyEP
VRigidEP = VNodeRigidBodyEP

class VNodeRigidBodyRxyz:
    """Visualization data for NodeRigidBodyRxyz.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size (diameter, dimensions of underlying cube, etc.)  for item; size == -1.f means that default size is used; type: float

        color: Default RGBA color for nodes; 4th value is alpha-transparency; R=-1.f means, that default color is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class NodeRigidBodyRxyz:
    r"""A 3D rigid body node based on Euler / Tait-Bryan angles for rigid bodies or beams.
    
    All coordinates lead to second order differential equations; NOTE: this node has a singularity if the second rotation parameter reaches :math:`\psi_1 = (2k-1) \pi/2`, with :math:`k \in \Ncal` or :math:`-k \in \Ncal`.
    
    Args:
        name: node's unique name; type: str

        referenceCoordinates: reference coordinates (3 position and 3 xyz Euler angles) of node ==> e.g. ref. coordinates for finite elements or reference position of rigid body (e.g. for definition of joints); type: array_like

        initialCoordinates: initial displacement coordinates: ux,uy,uz and 3 Euler angles (xyz) relative to reference coordinates; type: array_like

        initialVelocities: initial velocity coordinate: time derivatives of ux,uy,uz and of 3 Euler angles (xyz); type: array_like

        visualization: visualization data, see VNodeRigidBodyRxyz

    Notes:
        Node has/provides the following types: ``Position``, ``Orientation``, ``RigidBody``, ``RotationRxyz``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, referenceCoordinates, initialCoordinates, initialVelocities, Vshow, VdrawSize, Vcolor,) = range(4096, 4103)

    def __init__(self, name = '', referenceCoordinates = [0.,0.,0., 0.,0.,0.], initialCoordinates = [0.,0.,0., 0.,0.,0.], initialVelocities = [0.,0.,0., 0.,0.,0.], visualization = None):
        self.name = name
        self.referenceCoordinates = np.array(referenceCoordinates)
        self.initialCoordinates = np.array(initialCoordinates)
        self.initialVelocities = np.array(initialVelocities)
        self.visualization = _ItemVisualization(visualization, VNodeRigidBodyRxyz)

    def __iter__(self):
        yield 'nodeType', 'RigidBodyRxyz'
        yield 'name', self.name
        yield 'referenceCoordinates', self.referenceCoordinates
        yield 'initialCoordinates', self.initialCoordinates
        yield 'initialVelocities', self.initialVelocities
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
RigidRxyz = NodeRigidBodyRxyz
VRigidRxyz = VNodeRigidBodyRxyz

class VNodeRigidBodyRotVecLG:
    """Visualization data for NodeRigidBodyRotVecLG.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size (diameter, dimensions of underlying cube, etc.)  for item; size == -1.f means that default size is used; type: float

        color: Default RGBA color for nodes; 4th value is alpha-transparency; R=-1.f means, that default color is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class NodeRigidBodyRotVecLG:
    r"""A 3D rigid body node based on rotation vector and Lie group methods for rigid bodies.
    
    The node has 3 displacement coordinates and three rotation coordinates and can be used in combination with explicit Lie Group time integration methods and the implicit generalized-alpha solver; the static solver cannot update its rotation and refuses it.
    
    Args:
        name: node's unique name; type: str

        referenceCoordinates: reference coordinates (position and rotation vector :math:`\nu`) of node ==> e.g. ref. coordinates for finite elements or reference position of rigid body (e.g. for definition of joints); type: array_like

        initialCoordinates: initial displacement coordinates :math:`\mathbf{u}` and rotation vector :math:`\nu` relative to reference coordinates; type: array_like

        initialVelocities: initial velocity coordinate: time derivatives of displacement and angular velocity vector; type: array_like

        visualization: visualization data, see VNodeRigidBodyRotVecLG

    Notes:
        Node has/provides the following types: ``Position``, ``Orientation``, ``RigidBody``, ``RotationRotationVector``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, referenceCoordinates, initialCoordinates, initialVelocities, Vshow, VdrawSize, Vcolor,) = range(5120, 5127)

    def __init__(self, name = '', referenceCoordinates = [0.,0.,0., 0.,0.,0.], initialCoordinates = [0.,0.,0., 0.,0.,0.], initialVelocities = [0.,0.,0., 0.,0.,0.], visualization = None):
        self.name = name
        self.referenceCoordinates = np.array(referenceCoordinates)
        self.initialCoordinates = np.array(initialCoordinates)
        self.initialVelocities = np.array(initialVelocities)
        self.visualization = _ItemVisualization(visualization, VNodeRigidBodyRotVecLG)

    def __iter__(self):
        yield 'nodeType', 'RigidBodyRotVecLG'
        yield 'name', self.name
        yield 'referenceCoordinates', self.referenceCoordinates
        yield 'initialCoordinates', self.initialCoordinates
        yield 'initialVelocities', self.initialVelocities
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
RigidRotVecLG = NodeRigidBodyRotVecLG
VRigidRotVecLG = VNodeRigidBodyRotVecLG

class VNodeRigidBody2D:
    """Visualization data for NodeRigidBody2D.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size (diameter, dimensions of underlying cube, etc.)  for item; size == -1.f means that default size is used; type: float

        color: Default RGBA color for nodes; 4th value is alpha-transparency; R=-1.f means, that default color is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class NodeRigidBody2D:
    r"""A 2D rigid body node for rigid bodies or beams.
    
    The node has 2 displacement degrees of freedom and one rotation coordinate (rotation around z-axis: :math:`\psi_0`). All coordinates are ODE2, used for second order differetial equations.
    
    Args:
        name: node's unique name; type: str

        referenceCoordinates: reference coordinates (x-pos,y-pos and rotation) of node ==> e.g. ref. coordinates for finite elements; global position of node without displacement; type: [float,float,float]

        initialCoordinates: initial displacement coordinates and angle (relative to reference coordinates); type: [float,float,float]

        initialVelocities: initial velocity coordinates; type: [float,float,float]

        visualization: visualization data, see VNodeRigidBody2D

    Notes:
        Node has/provides the following types: ``Position2D``, ``Orientation2D``, ``Position``, ``Orientation``, ``RigidBody``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, referenceCoordinates, initialCoordinates, initialVelocities, Vshow, VdrawSize, Vcolor,) = range(6144, 6151)

    def __init__(self, name = '', referenceCoordinates = [0.,0.,0.], initialCoordinates = [0.,0.,0.], initialVelocities = [0.,0.,0.], visualization = None):
        self.name = name
        self.referenceCoordinates = np.array(referenceCoordinates)
        self.initialCoordinates = np.array(initialCoordinates)
        self.initialVelocities = np.array(initialVelocities)
        self.visualization = _ItemVisualization(visualization, VNodeRigidBody2D)

    def __iter__(self):
        yield 'nodeType', 'RigidBody2D'
        yield 'name', self.name
        yield 'referenceCoordinates', self.referenceCoordinates
        yield 'initialCoordinates', self.initialCoordinates
        yield 'initialVelocities', self.initialVelocities
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
Rigid2D = NodeRigidBody2D
VRigid2D = VNodeRigidBody2D

class VNode1D:
    """Visualization data for Node1D."""
    def __init__(self):
        pass

    def __iter__(self):
        yield from ()

    def __repr__(self):
        return str(dict(self))

class Node1D:
    """A node with one ODE2 coordinate for one dimensional (1D) problems.
    
    Use e.g. for scalar dynamic equations (Mass1D) and mass-spring-damper mechanisms, representing either translational or rotational degrees of freedom: in most cases, Node1D is equivalent to NodeGenericODE2 using one coordinate, however, it offers a transformation to 3D translational or rotational motion and allows to couple this node to 2D or 3D bodies.
    
    Args:
        name: node's unique name; type: str

        referenceCoordinates: reference coordinate of node (in vector form); type: array_like

        initialCoordinates: initial displacement coordinate (in vector form); type: array_like

        initialVelocities: initial velocity coordinate (in vector form); type: array_like

        visualization: visualization data, see VNode1D

    Notes:
        Node has/provides the following types: ``GenericODE2``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, referenceCoordinates, initialCoordinates, initialVelocities,) = range(7168, 7172)

    def __init__(self, name = '', referenceCoordinates = [0.], initialCoordinates = [0.], initialVelocities = [0.], visualization = None):
        self.name = name
        self.referenceCoordinates = np.array(referenceCoordinates)
        self.initialCoordinates = np.array(initialCoordinates)
        self.initialVelocities = np.array(initialVelocities)
        self.visualization = _ItemVisualization(visualization, VNode1D)

    def __iter__(self):
        yield 'nodeType', '1D'
        yield 'name', self.name
        yield 'referenceCoordinates', self.referenceCoordinates
        yield 'initialCoordinates', self.initialCoordinates
        yield 'initialVelocities', self.initialVelocities

    def __repr__(self):
        return str(dict(self))

class VNodePoint2DSlope1:
    """Visualization data for NodePoint2DSlope1.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size (diameter, dimensions of underlying cube, etc.)  for item; size == -1.f means that default size is used; type: float

        color: Default RGBA color for nodes; 4th value is alpha-transparency; R=-1.f means, that default color is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class NodePoint2DSlope1:
    r"""A 2D point/slope vector node for planar Bernoulli-Euler ANCF (absolute nodal coordinate formulation) beam elements.
    
    The node has 4 displacement degrees of freedom (2 for displacement of point node and 2 for the slope vector 'slopex'); all coordinates lead to second order differential equations; the slope vector defines the directional derivative w.r.t the local axial (x) coordinate, denoted as :math:`()^\prime`; in straight configuration aligned at the global x-axis, the slope vector reads :math:`\rv^\prime=[r_x^\prime\;\;r_y^\prime]^T=[1\;\;0]^T`.
    
    Args:
        name: node's unique name; type: str

        referenceCoordinates: reference coordinates (x-pos,y-pos; x-slopex, y-slopex) of node; global position of node without displacement; type: [float,float,float,float]

        initialCoordinates: initial displacement coordinates: ux, uy and x/y 'displacements' of slopex; type: [float,float,float,float]

        initialVelocities: initial velocity coordinates; type: [float,float,float,float]

        visualization: visualization data, see VNodePoint2DSlope1

    Notes:
        Node has/provides the following types: ``Position2D``, ``Orientation2D``, ``Point2DSlope1``, ``Position``, ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, referenceCoordinates, initialCoordinates, initialVelocities, Vshow, VdrawSize, Vcolor,) = range(8192, 8199)

    def __init__(self, name = '', referenceCoordinates = [0.,0.,1.,0.], initialCoordinates = [0.,0.,0.,0.], initialVelocities = [0.,0.,0.,0.], visualization = None):
        self.name = name
        self.referenceCoordinates = np.array(referenceCoordinates)
        self.initialCoordinates = np.array(initialCoordinates)
        self.initialVelocities = np.array(initialVelocities)
        self.visualization = _ItemVisualization(visualization, VNodePoint2DSlope1)

    def __iter__(self):
        yield 'nodeType', 'Point2DSlope1'
        yield 'name', self.name
        yield 'referenceCoordinates', self.referenceCoordinates
        yield 'initialCoordinates', self.initialCoordinates
        yield 'initialVelocities', self.initialVelocities
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
Point2DS1 = NodePoint2DSlope1
VPoint2DS1 = VNodePoint2DSlope1

class VNodePointSlope1:
    """Visualization data for NodePointSlope1.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size (diameter, dimensions of underlying cube, etc.)  for item; size == -1.f means that default size is used; type: float

        color: Default RGBA color for nodes; 4th value is alpha-transparency; R=-1.f means, that default color is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class NodePointSlope1:
    r"""A 3D point/slope vector node for spatial Bernoulli-Euler ANCF (absolute nodal coordinate formulation) beam elements, with 3 position and 3 slope coordinates, all ODE2; the slope vector is the derivative of the position with respect to the axial coordinate, :math:`[1,\;0,\;0]\tp` for a straight beam along the global :math:`x`-axis.
    
    Args:
        name: node's unique name; type: str

        referenceCoordinates: reference coordinates (x-pos,y-pos,z-pos; x-slopex, y-slopex, z-slopex) of node; global position of node without displacement; type: array_like

        initialCoordinates: initial displacement coordinates: ux, uy, uz and x/y/z 'displacements' of slopex; type: array_like

        initialVelocities: initial velocity coordinates; type: array_like

        visualization: visualization data, see VNodePointSlope1

    Notes:
        Node has/provides the following types: ``Position``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, referenceCoordinates, initialCoordinates, initialVelocities, Vshow, VdrawSize, Vcolor,) = range(9216, 9223)

    def __init__(self, name = '', referenceCoordinates = [0.,0.,0.,1.,0.,0.], initialCoordinates = [0.,0.,0.,0.,0.,0.], initialVelocities = [0.,0.,0.,0.,0.,0.], visualization = None):
        self.name = name
        self.referenceCoordinates = np.array(referenceCoordinates)
        self.initialCoordinates = np.array(initialCoordinates)
        self.initialVelocities = np.array(initialVelocities)
        self.visualization = _ItemVisualization(visualization, VNodePointSlope1)

    def __iter__(self):
        yield 'nodeType', 'PointSlope1'
        yield 'name', self.name
        yield 'referenceCoordinates', self.referenceCoordinates
        yield 'initialCoordinates', self.initialCoordinates
        yield 'initialVelocities', self.initialVelocities
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VNodePointSlope12:
    """Visualization data for NodePointSlope12.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size (diameter, dimensions of underlying cube, etc.)  for item; size == -1.f means that default size is used; type: float

        color: Default RGBA color for nodes; 4th value is alpha-transparency; R=-1.f means, that default color is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class NodePointSlope12:
    r"""A 3D point/slope vector node for thin ANCF (absolute nodal coordinate formulation) plate elements, with 3 position and 2 :math:`\times` 3 slope coordinates, all ODE2; the slope vectors are the derivatives of the position with respect to the two in-plane coordinates of the plate.
    
    Args:
        name: node's unique name; type: str

        referenceCoordinates: reference coordinates (x-pos,y-pos,z-pos; x-slopeX, y-slopeX, z-slopeX; x-slopeY, y-slopeY, z-slopeY) of node; global position of node without displacement; type: array_like

        initialCoordinates: initial displacement coordinates relative to reference coordinates; type: array_like

        initialVelocities: initial velocity coordinates; type: array_like

        visualization: visualization data, see VNodePointSlope12

    Notes:
        Node has/provides the following types: ``Position``, ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, referenceCoordinates, initialCoordinates, initialVelocities, Vshow, VdrawSize, Vcolor,) = range(10240, 10247)

    def __init__(self, name = '', referenceCoordinates = [0.,0.,0.,1.,0.,0.,0.,1.,0.], initialCoordinates = [0.,0.,0.,0.,0.,0.,0.,0.,0.], initialVelocities = [0.,0.,0.,0.,0.,0.,0.,0.,0.], visualization = None):
        self.name = name
        self.referenceCoordinates = np.array(referenceCoordinates)
        self.initialCoordinates = np.array(initialCoordinates)
        self.initialVelocities = np.array(initialVelocities)
        self.visualization = _ItemVisualization(visualization, VNodePointSlope12)

    def __iter__(self):
        yield 'nodeType', 'PointSlope12'
        yield 'name', self.name
        yield 'referenceCoordinates', self.referenceCoordinates
        yield 'initialCoordinates', self.initialCoordinates
        yield 'initialVelocities', self.initialVelocities
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VNodePointSlope23:
    """Visualization data for NodePointSlope23.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size (diameter, dimensions of underlying cube, etc.)  for item; size == -1.f means that default size is used; type: float

        color: Default RGBA color for nodes; 4th value is alpha-transparency; R=-1.f means, that default color is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class NodePointSlope23:
    r"""A 3D point/slope vector node for spatial, shear and cross-section deformable ANCF (absolute nodal coordinate formulation) beam elements, with 3 position and 2 :math:`\times` 3 slope coordinates, all ODE2; the slope vectors are the derivatives of the position with respect to the two cross section coordinates :math:`y` and :math:`z`.
    
    Args:
        name: node's unique name; type: str

        referenceCoordinates: reference coordinates (x-pos,y-pos,z-pos; x-slopey, y-slopey, z-slopey; x-slopez, y-slopez, z-slopez) of node; global position of node without displacement; type: array_like

        initialCoordinates: initial displacement coordinates relative to reference coordinates; type: array_like

        initialVelocities: initial velocity coordinates; type: array_like

        visualization: visualization data, see VNodePointSlope23

    Notes:
        Node has/provides the following types: ``Position``, ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, referenceCoordinates, initialCoordinates, initialVelocities, Vshow, VdrawSize, Vcolor,) = range(11264, 11271)

    def __init__(self, name = '', referenceCoordinates = [0.,0.,0.,0.,1.,0.,0.,0.,1.], initialCoordinates = [0.,0.,0.,0.,0.,0.,0.,0.,0.], initialVelocities = [0.,0.,0.,0.,0.,0.,0.,0.,0.], visualization = None):
        self.name = name
        self.referenceCoordinates = np.array(referenceCoordinates)
        self.initialCoordinates = np.array(initialCoordinates)
        self.initialVelocities = np.array(initialVelocities)
        self.visualization = _ItemVisualization(visualization, VNodePointSlope23)

    def __iter__(self):
        yield 'nodeType', 'PointSlope23'
        yield 'name', self.name
        yield 'referenceCoordinates', self.referenceCoordinates
        yield 'initialCoordinates', self.initialCoordinates
        yield 'initialVelocities', self.initialVelocities
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VNodeGenericODE2:
    """Visualization data for NodeGenericODE2."""
    def __init__(self):
        pass

    def __iter__(self):
        yield from ()

    def __repr__(self):
        return str(dict(self))

class NodeGenericODE2:
    """A node containing a number of ODE2 variables.
    
    Use this node e.g. for scalar dynamic equations (Mass1D), for ObjectGenericODE2 or for the Eulerian coordinate in the ALECable element. NOTE: referenceCoordinates and all initialCoordinates(_t) must be initialized, because no default values exist.
    
    Args:
        name: node's unique name; type: str

        referenceCoordinates: generic reference coordinates of node; must be consistent with numberOfODE2Coordinates; type: array_like

        initialCoordinates: initial displacement coordinates; must be consistent with numberOfODE2Coordinates; type: array_like

        initialCoordinates_t: initial velocity coordinates; must be consistent with numberOfODE2Coordinates; type: array_like

        numberOfODE2Coordinates: number of generic ODE2 coordinates; type: int

        visualization: visualization data, see VNodeGenericODE2

    Notes:
        Node has/provides the following types: ``GenericODE2``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, referenceCoordinates, initialCoordinates, initialCoordinates_t, numberOfODE2Coordinates,) = range(12288, 12293)

    def __init__(self, name = '', referenceCoordinates = [], initialCoordinates = [], initialCoordinates_t = [], numberOfODE2Coordinates = 0, visualization = None):
        self.name = name
        self.referenceCoordinates = np.array(referenceCoordinates)
        self.initialCoordinates = np.array(initialCoordinates)
        self.initialCoordinates_t = np.array(initialCoordinates_t)
        self.numberOfODE2Coordinates = numberOfODE2Coordinates
        self.visualization = _ItemVisualization(visualization, VNodeGenericODE2)

    def __iter__(self):
        yield 'nodeType', 'GenericODE2'
        yield 'name', self.name
        yield 'referenceCoordinates', self.referenceCoordinates
        yield 'initialCoordinates', self.initialCoordinates
        yield 'initialCoordinates_t', self.initialCoordinates_t
        yield 'numberOfODE2Coordinates', self.numberOfODE2Coordinates

    def __repr__(self):
        return str(dict(self))

class VNodeGenericODE1:
    """Visualization data for NodeGenericODE1."""
    def __init__(self):
        pass

    def __iter__(self):
        yield from ()

    def __repr__(self):
        return str(dict(self))

class NodeGenericODE1:
    """A node containing a number of ODE1 variables.
    
    Use this node e.g. for linear state space systems. NOTE: referenceCoordinates and initialCoordinates must be initialized, because no default values exist.
    
    Args:
        name: node's unique name; type: str

        referenceCoordinates: generic reference coordinates of node; must be consistent with numberOfODE1Coordinates; type: array_like

        initialCoordinates: initial displacement coordinates; must be consistent with numberOfODE1Coordinates; type: array_like

        numberOfODE1Coordinates: number of generic ODE1 coordinates; type: int

        visualization: visualization data, see VNodeGenericODE1

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, referenceCoordinates, initialCoordinates, numberOfODE1Coordinates,) = range(13312, 13316)

    def __init__(self, name = '', referenceCoordinates = [], initialCoordinates = [], numberOfODE1Coordinates = 0, visualization = None):
        self.name = name
        self.referenceCoordinates = np.array(referenceCoordinates)
        self.initialCoordinates = np.array(initialCoordinates)
        self.numberOfODE1Coordinates = numberOfODE1Coordinates
        self.visualization = _ItemVisualization(visualization, VNodeGenericODE1)

    def __iter__(self):
        yield 'nodeType', 'GenericODE1'
        yield 'name', self.name
        yield 'referenceCoordinates', self.referenceCoordinates
        yield 'initialCoordinates', self.initialCoordinates
        yield 'numberOfODE1Coordinates', self.numberOfODE1Coordinates

    def __repr__(self):
        return str(dict(self))

class VNodeGenericAE:
    """Visualization data for NodeGenericAE."""
    def __init__(self):
        pass

    def __iter__(self):
        yield from ()

    def __repr__(self):
        return str(dict(self))

class NodeGenericAE:
    """A node containing a number of AE variables.
    
    Use e.g. linear state space systems. NOTE: referenceCoordinates and initialCoordinates must be initialized, because no default values exist.
    
    Args:
        name: node's unique name; type: str

        referenceCoordinates: generic reference coordinates of node; must be consistent with numberOfAECoordinates; type: array_like

        initialCoordinates: initial displacement coordinates; must be consistent with numberOfAECoordinates; type: array_like

        numberOfAECoordinates: number of generic AE coordinates; type: int

        visualization: visualization data, see VNodeGenericAE

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, referenceCoordinates, initialCoordinates, numberOfAECoordinates,) = range(14336, 14340)

    def __init__(self, name = '', referenceCoordinates = [], initialCoordinates = [], numberOfAECoordinates = 0, visualization = None):
        self.name = name
        self.referenceCoordinates = np.array(referenceCoordinates)
        self.initialCoordinates = np.array(initialCoordinates)
        self.numberOfAECoordinates = numberOfAECoordinates
        self.visualization = _ItemVisualization(visualization, VNodeGenericAE)

    def __iter__(self):
        yield 'nodeType', 'GenericAE'
        yield 'name', self.name
        yield 'referenceCoordinates', self.referenceCoordinates
        yield 'initialCoordinates', self.initialCoordinates
        yield 'numberOfAECoordinates', self.numberOfAECoordinates

    def __repr__(self):
        return str(dict(self))

class VNodeGenericData:
    """Visualization data for NodeGenericData."""
    def __init__(self):
        pass

    def __iter__(self):
        yield from ()

    def __repr__(self):
        return str(dict(self))

class NodeGenericData:
    """A node containing a number of data (history) variables.
    
    Use this node e.g. for contact (active set), friction or plasticity (history variables).
    
    Args:
        name: node's unique name; type: str

        initialCoordinates: initial data coordinates; type: array_like

        numberOfDataCoordinates: number of generic data coordinates (history variables); type: int

        visualization: visualization data, see VNodeGenericData

    Notes:
        Node has/provides the following types: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, initialCoordinates, numberOfDataCoordinates,) = range(15360, 15363)

    def __init__(self, name = '', initialCoordinates = [], numberOfDataCoordinates = 0, visualization = None):
        self.name = name
        self.initialCoordinates = np.array(initialCoordinates)
        self.numberOfDataCoordinates = numberOfDataCoordinates
        self.visualization = _ItemVisualization(visualization, VNodeGenericData)

    def __iter__(self):
        yield 'nodeType', 'GenericData'
        yield 'name', self.name
        yield 'initialCoordinates', self.initialCoordinates
        yield 'numberOfDataCoordinates', self.numberOfDataCoordinates

    def __repr__(self):
        return str(dict(self))

class VNodePointGround:
    """Visualization data for NodePointGround.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size (diameter, dimensions of underlying cube, etc.)  for item; size == -1.f means that default size is used; type: float

        color: Default RGBA color for nodes; 4th value is alpha-transparency; R=-1.f means, that default color is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class NodePointGround:
    """A 3D point node fixed to ground which is similar to NodePoint, but it does not generate coordinates.
    
    Applied or reaction forces do not have any effect. This node can be used for 'blind' or 'dummy' ODE2 and ODE1 coordinates to which CoordinateSpringDamper or CoordinateConstraint objects are attached to.
    
    Args:
        name: node's unique name; type: str

        referenceCoordinates: reference coordinates of node ==> e.g. ref. coordinates for finite elements; global position of node without displacement; type: [float,float,float]

        visualization: visualization data, see VNodePointGround

    Notes:
        Node has/provides the following types: ``Ground``, ``Position2D``, ``Position``, ``Orientation``, ``GenericODE2``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, referenceCoordinates, Vshow, VdrawSize, Vcolor,) = range(16384, 16389)

    def __init__(self, name = '', referenceCoordinates = [0.,0.,0.], visualization = None):
        self.name = name
        self.referenceCoordinates = np.array(referenceCoordinates)
        self.visualization = _ItemVisualization(visualization, VNodePointGround)

    def __iter__(self):
        yield 'nodeType', 'PointGround'
        yield 'name', self.name
        yield 'referenceCoordinates', self.referenceCoordinates
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
PointGround = NodePointGround
VPointGround = VNodePointGround

class VNodeUser:
    """Visualization data for NodeUser.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size (diameter, dimensions of underlying cube, etc.)  for item; size == -1.f means that default size is used; type: float

        color: Default RGBA color for nodes; 4th value is alpha-transparency; R=-1.f means, that default color is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class NodeUser:
    """A node with any number of ODE2 coordinates, whose position, and optionally orientation, are computed from its coordinates by Python user functions: a node for elements whose nodes are not in Exudyn, such as an ANCF node with full gradients.
    
    The node markers (MarkerNodePosition, MarkerNodeRigid, MarkerNodeCoordinate), SensorNode, loads on these markers and every connector work on it.
    
    Args:
        name: node's unique name; type: str

        numberOfODE2Coordinates: number of ODE2 coordinates; type: int

        referenceCoordinates: reference coordinates of the node; must have numberOfODE2Coordinates components; type: array_like

        initialCoordinates: initial displacement coordinates; must have numberOfODE2Coordinates components; type: array_like

        initialVelocities: initial velocity coordinates; must have numberOfODE2Coordinates components; type: array_like

        parameters: the parameters of the node, passed to every user function; their meaning is defined by the user functions, see exudyn.advancedUtilities.ParameterLayout; empty by default; type: array_like

        positionUserFunction: A Python user function which computes the global position of the node; it must be given; type: NodeUserPositionUserFunction

        positionJacobianUserFunction: A Python user function which computes the position Jacobian; required if a connector or joint is on the node, else when it is needed; type: NodeUserPositionJacobianUserFunction

        rotationMatrixUserFunction: A Python user function which computes the rotation matrix of the node; optional, for rigid markers; type: NodeUserRotationMatrixUserFunction

        rotationJacobianUserFunction: A Python user function which computes the rotation Jacobian (of the global angular velocity); required if a connector or joint on the node requests the orientation, else when it is needed; type: NodeUserRotationJacobianUserFunction

        visualization: visualization data, see VNodeUser

    Notes:
        Node has/provides the following types: ``Position``, ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, numberOfODE2Coordinates, referenceCoordinates, initialCoordinates, initialVelocities,
         parameters, positionUserFunction, positionJacobianUserFunction, rotationMatrixUserFunction,
         rotationJacobianUserFunction, Vshow, VdrawSize, Vcolor,) = range(17408, 17421)

    def __init__(self, name = '', numberOfODE2Coordinates = 0, referenceCoordinates = [], initialCoordinates = [], initialVelocities = [], parameters = [], positionUserFunction: Union[NodeUserPositionUserFunction, int] = 0, positionJacobianUserFunction: Union[NodeUserPositionJacobianUserFunction, int] = 0, rotationMatrixUserFunction: Union[NodeUserRotationMatrixUserFunction, int] = 0, rotationJacobianUserFunction: Union[NodeUserRotationJacobianUserFunction, int] = 0, visualization = None):
        self.name = name
        self.numberOfODE2Coordinates = numberOfODE2Coordinates
        self.referenceCoordinates = np.array(referenceCoordinates)
        self.initialCoordinates = np.array(initialCoordinates)
        self.initialVelocities = np.array(initialVelocities)
        self.parameters = CheckForValidNumpyArray(parameters)
        self.positionUserFunction = positionUserFunction
        self.positionJacobianUserFunction = positionJacobianUserFunction
        self.rotationMatrixUserFunction = rotationMatrixUserFunction
        self.rotationJacobianUserFunction = rotationJacobianUserFunction
        self.visualization = _ItemVisualization(visualization, VNodeUser)

    def __iter__(self):
        yield 'nodeType', 'User'
        yield 'name', self.name
        yield 'numberOfODE2Coordinates', self.numberOfODE2Coordinates
        yield 'referenceCoordinates', self.referenceCoordinates
        yield 'initialCoordinates', self.initialCoordinates
        yield 'initialVelocities', self.initialVelocities
        yield 'parameters', self.parameters
        yield 'positionUserFunction', self.positionUserFunction
        yield 'positionJacobianUserFunction', self.positionJacobianUserFunction
        yield 'rotationMatrixUserFunction', self.rotationMatrixUserFunction
        yield 'rotationJacobianUserFunction', self.rotationJacobianUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#+++++++++++++++++++++++++++++++
#OBJECT
class VObjectGround:
    """Visualization data for ObjectGround.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        graphicsDataUserFunction: A Python function which returns a bodyGraphicsData object, which is a list of graphics data in a dictionary computed by the user function; type: ObjectGroundGraphicsDataUserFunction

        graphicsData: Structure contains data for body visualization; data is defined in special list / dictionary structure; type: BodyGraphicsData

    """
    def __init__(self, show = True, graphicsDataUserFunction: Union[ObjectGroundGraphicsDataUserFunction, int] = 0, graphicsData = []):
        self.show = show
        self.graphicsDataUserFunction = graphicsDataUserFunction
        self.graphicsData = copy.copy(graphicsData)

    def __iter__(self):
        yield 'show', self.show
        yield 'graphicsDataUserFunction', self.graphicsDataUserFunction
        yield 'graphicsData', self.graphicsData

    def __repr__(self):
        return str(dict(self))

class ObjectGround:
    """A ground object behaving like a rigid body, but having no degrees of freedom.
    
    Used to attach body-connectors without an action. For examples see spring dampers and joints.
    
    Args:
        name: objects's unique name; type: str

        referencePosition: reference point = reference position for ground object; local position is added on top of reference position for a ground object; the translation of referenceHT; type: [float,float,float]

        referenceRotation: the constant ground rotation matrix, which transforms body-fixed (b) to global (0) coordinates; the rotation of referenceHT; type: array_like

        referenceHT: the reference frame of the ground as homogeneous transformation, composed of referenceRotation and referencePosition: a 4x4 matrix, its 16 values row by row or an exu.HT; given together with one of them, both must agree; type: array_like (4x4) or exudyn.HT

        visualization: visualization data, see VObjectGround

    Notes:
        Object has/provides the following types: ``Ground``, ``Body``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, referencePosition, referenceRotation, referenceHT, Vshow, VgraphicsDataUserFunction,
         VgraphicsData,) = range(18432, 18439)

    def __init__(self, name = '', referencePosition = None, referenceRotation = None, referenceHT = None, visualization = None):
        self.name = name
        self.referencePosition = None if referencePosition is None else np.array(referencePosition)
        self.referenceRotation = None if referenceRotation is None else np.array(referenceRotation)
        self.referenceHT = referenceHT
        self.visualization = _ItemVisualization(visualization, VObjectGround)

    def __iter__(self):
        yield 'objectType', 'Ground'
        yield 'name', self.name
        yield 'referencePosition', self.referencePosition
        yield 'referenceRotation', self.referenceRotation
        yield 'referenceHT', self.referenceHT
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VgraphicsDataUserFunction', dict(self.visualization)["graphicsDataUserFunction"]
        yield 'VgraphicsData', dict(self.visualization)["graphicsData"]

    def __repr__(self):
        return str(dict(self))

class VObjectMassPoint:
    """Visualization data for ObjectMassPoint.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        graphicsData: Structure contains data for body visualization; data is defined in special list / dictionary structure; type: BodyGraphicsData

    """
    def __init__(self, show = True, graphicsData = []):
        self.show = show
        self.graphicsData = copy.copy(graphicsData)

    def __iter__(self):
        yield 'show', self.show
        yield 'graphicsData', self.graphicsData

    def __repr__(self):
        return str(dict(self))

class ObjectMassPoint:
    """A 3D mass point which is attached to a position-based node, usually NodePoint.
    
    Args:
        name: objects's unique name; type: str

        mass: mass [SI:kg] of mass point; type: float

        nodeNumber: node number (type NodeIndex) for mass point

        activeBody: flag, which determines if the body is active: an inactive body contributes nothing to the equations - no mass, no forces -, while its node, its markers, its outputs and its drawing work as before; the energies of the system skip it; loads on it act on its node; type: bool

        physicsMass: DEPRECATED (since 1.12.258, removed in 2031): use mass

        visualization: visualization data, see VObjectMassPoint

    Notes:
        Object has/provides the following types: ``Body``, ``SingleNoded``

        Requested Node type: ``Position``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, mass, nodeNumber, activeBody, Vshow, VgraphicsData,) = range(19456, 19462)

    def __init__(self, name = '', mass = 0., nodeNumber = exudyn.InvalidIndex(), activeBody = True, physicsMass = None, visualization = None):
        self.name = name
        self.mass = mass
        self.nodeNumber = nodeNumber
        self.activeBody = activeBody
        self.physicsMass = physicsMass
        self.visualization = _ItemVisualization(visualization, VObjectMassPoint)

    def __iter__(self):
        yield 'objectType', 'MassPoint'
        yield 'name', self.name
        yield 'mass', self.mass
        yield 'nodeNumber', self.nodeNumber
        yield 'activeBody', self.activeBody
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VgraphicsData', dict(self.visualization)["graphicsData"]
        if self.physicsMass is not None:
            yield 'physicsMass', self.physicsMass

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
MassPoint = ObjectMassPoint
VMassPoint = VObjectMassPoint

class VObjectMassPoint2D:
    """Visualization data for ObjectMassPoint2D.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        graphicsData: Structure contains data for body visualization; data is defined in special list / dictionary structure; type: BodyGraphicsData

    """
    def __init__(self, show = True, graphicsData = []):
        self.show = show
        self.graphicsData = copy.copy(graphicsData)

    def __iter__(self):
        yield 'show', self.show
        yield 'graphicsData', self.graphicsData

    def __repr__(self):
        return str(dict(self))

class ObjectMassPoint2D:
    """A 2D mass point which is attached to a position-based 2D node.
    
    Args:
        name: objects's unique name; type: str

        mass: mass [SI:kg] of mass point; type: float

        nodeNumber: node number (type NodeIndex) for mass point

        physicsMass: DEPRECATED (since 1.12.258, removed in 2031): use mass

        visualization: visualization data, see VObjectMassPoint2D

    Notes:
        Object has/provides the following types: ``Body``, ``SingleNoded``

        Requested Node type: ``Position2D`` + ``Position``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, mass, nodeNumber, Vshow, VgraphicsData,) = range(20480, 20485)

    def __init__(self, name = '', mass = 0., nodeNumber = exudyn.InvalidIndex(), physicsMass = None, visualization = None):
        self.name = name
        self.mass = mass
        self.nodeNumber = nodeNumber
        self.physicsMass = physicsMass
        self.visualization = _ItemVisualization(visualization, VObjectMassPoint2D)

    def __iter__(self):
        yield 'objectType', 'MassPoint2D'
        yield 'name', self.name
        yield 'mass', self.mass
        yield 'nodeNumber', self.nodeNumber
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VgraphicsData', dict(self.visualization)["graphicsData"]
        if self.physicsMass is not None:
            yield 'physicsMass', self.physicsMass

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
MassPoint2D = ObjectMassPoint2D
VMassPoint2D = VObjectMassPoint2D

class VObjectMass1D:
    """Visualization data for ObjectMass1D.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        graphicsData: Structure contains data for body visualization; data is defined in special list / dictionary structure; type: BodyGraphicsData

    """
    def __init__(self, show = True, graphicsData = []):
        self.show = show
        self.graphicsData = copy.copy(graphicsData)

    def __iter__(self):
        yield 'show', self.show
        yield 'graphicsData', self.graphicsData

    def __repr__(self):
        return str(dict(self))

class ObjectMass1D:
    """A 1D (translational) mass which is attached to Node1D.
    
    Note, that the mass does not need to have the interpretation as a translational mass.
    
    Args:
        name: objects's unique name; type: str

        mass: mass [SI:kg] of mass; type: float

        nodeNumber: node number (type NodeIndex) for Node1D

        referencePosition: a reference position, used to transform the 1D coordinate to a position; type: [float,float,float]

        referenceRotation: the constant body rotation matrix, which transforms body-fixed (b) to global (0) coordinates; type: array_like

        physicsMass: DEPRECATED (since 1.12.258, removed in 2031): use mass

        visualization: visualization data, see VObjectMass1D

    Notes:
        Object has/provides the following types: ``Body``, ``SingleNoded``

        Requested Node type: ``GenericODE2``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, mass, nodeNumber, referencePosition, referenceRotation, Vshow, VgraphicsData,) = range(21504, 21511)

    def __init__(self, name = '', mass = 0., nodeNumber = exudyn.InvalidIndex(), referencePosition = [0.,0.,0.], referenceRotation = IIDiagMatrix(rowsColumns=3,value=1), physicsMass = None, visualization = None):
        self.name = name
        self.mass = mass
        self.nodeNumber = nodeNumber
        self.referencePosition = np.array(referencePosition)
        self.referenceRotation = np.array(referenceRotation)
        self.physicsMass = physicsMass
        self.visualization = _ItemVisualization(visualization, VObjectMass1D)

    def __iter__(self):
        yield 'objectType', 'Mass1D'
        yield 'name', self.name
        yield 'mass', self.mass
        yield 'nodeNumber', self.nodeNumber
        yield 'referencePosition', self.referencePosition
        yield 'referenceRotation', self.referenceRotation
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VgraphicsData', dict(self.visualization)["graphicsData"]
        if self.physicsMass is not None:
            yield 'physicsMass', self.physicsMass

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
Mass1D = ObjectMass1D
VMass1D = VObjectMass1D

class VObjectRotationalMass1D:
    """Visualization data for ObjectRotationalMass1D.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        graphicsData: Structure contains data for body visualization; data is defined in special list / dictionary structure; type: BodyGraphicsData

    """
    def __init__(self, show = True, graphicsData = []):
        self.show = show
        self.graphicsData = copy.copy(graphicsData)

    def __iter__(self):
        yield 'show', self.show
        yield 'graphicsData', self.graphicsData

    def __repr__(self):
        return str(dict(self))

class ObjectRotationalMass1D:
    r"""A 1D rotational inertia (mass) which is attached to Node1D.
    
    Args:
        name: objects's unique name; type: str

        inertia: inertia components [SI:kgm:math:`^2`] of rotor / rotational mass; type: float

        nodeNumber: node number (type NodeIndex) of Node1D, providing rotation coordinate :math:`\psi_0 = c_0`

        referencePosition: a constant reference position = reference point, used to assign joint constraints accordingly and for drawing; type: [float,float,float]

        referenceRotation: an intermediate rotation matrix, which transforms the 1D coordinate into 3D, see description; type: array_like

        physicsInertia: DEPRECATED (since 1.12.258, removed in 2031): use inertia

        visualization: visualization data, see VObjectRotationalMass1D

    Notes:
        Object has/provides the following types: ``Body``, ``SingleNoded``

        Requested Node type: ``GenericODE2``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, inertia, nodeNumber, referencePosition, referenceRotation, Vshow, VgraphicsData,) = range(22528, 22535)

    def __init__(self, name = '', inertia = 0., nodeNumber = exudyn.InvalidIndex(), referencePosition = [0.,0.,0.], referenceRotation = IIDiagMatrix(rowsColumns=3,value=1), physicsInertia = None, visualization = None):
        self.name = name
        self.inertia = inertia
        self.nodeNumber = nodeNumber
        self.referencePosition = np.array(referencePosition)
        self.referenceRotation = np.array(referenceRotation)
        self.physicsInertia = physicsInertia
        self.visualization = _ItemVisualization(visualization, VObjectRotationalMass1D)

    def __iter__(self):
        yield 'objectType', 'RotationalMass1D'
        yield 'name', self.name
        yield 'inertia', self.inertia
        yield 'nodeNumber', self.nodeNumber
        yield 'referencePosition', self.referencePosition
        yield 'referenceRotation', self.referenceRotation
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VgraphicsData', dict(self.visualization)["graphicsData"]
        if self.physicsInertia is not None:
            yield 'physicsInertia', self.physicsInertia

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
Rotor1D = ObjectRotationalMass1D
VRotor1D = VObjectRotationalMass1D

class VObjectRigidBody:
    """Visualization data for ObjectRigidBody.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        graphicsDataUserFunction: A Python function which returns a bodyGraphicsData object, which is a list of graphics data in a dictionary computed by the user function; the graphics elements need to be defined in the local body coordinates and are transformed by mbs to global coordinates; type: ObjectRigidBodyGraphicsDataUserFunction

        graphicsData: Structure contains data for body visualization; data is defined in special list / dictionary structure; type: BodyGraphicsData

    """
    def __init__(self, show = True, graphicsDataUserFunction: Union[ObjectRigidBodyGraphicsDataUserFunction, int] = 0, graphicsData = []):
        self.show = show
        self.graphicsDataUserFunction = graphicsDataUserFunction
        self.graphicsData = copy.copy(graphicsData)

    def __iter__(self):
        yield 'show', self.show
        yield 'graphicsDataUserFunction', self.graphicsDataUserFunction
        yield 'graphicsData', self.graphicsData

    def __repr__(self):
        return str(dict(self))

class ObjectRigidBody:
    """A 3D rigid body which is attached to a 3D rigid body node.
    
    The rotation parametrization of the rigid body follows the rotation parametrization of the node. Use Euler parameters in the general case (no singularities), with implicit solvers (GeneralizedAlpha or TrapezoidalIndex2) and with explicit solvers, Tait-Bryan angles for special cases, e.g., rotors where no singularities occur if you rotate about :math:`x` or :math:`z` axis, or the Lie-group formulation with rotation vector together with explicit Lie group solvers. REMARK: Use the class ``RigidBodyInertia``, see sec-rigidbodyutilities-rigidbodyinertia---init-- of ``exudyn.rigidBodyUtilities`` to handle inertia, COM and mass.
    
    Args:
        name: objects's unique name; type: str

        mass: mass [SI:kg] of rigid body; type: float

        inertia: inertia components [SI:kgm:math:`^2`]: :math:`[J_{xx}, J_{yy}, J_{zz}, J_{yz}, J_{xz}, J_{xy}]` in body-fixed coordinate system and w.r.t. to the reference point of the body, NOT necessarily w.r.t. to COM; use the class RigidBodyInertia of exudynRigidBodyUtilities.py to handle inertia, COM and mass; type: array_like

        centerOfMass: local position of COM relative to the body's reference point; if the vector of the COM is [0,0,0], the computation will not consider additional terms for the COM and it is faster; type: [float,float,float]

        nodeNumber: node number (type NodeIndex) for rigid body node

        activeBody: flag, which determines if the body is active: an inactive body contributes nothing to the equations - no mass, no forces -, while its node, its markers, its outputs and its drawing work as before; the energies of the system skip it; loads on it act on its node; type: bool

        physicsMass: DEPRECATED (since 1.12.258, removed in 2031): use mass

        physicsInertia: DEPRECATED (since 1.12.258, removed in 2031): use inertia

        physicsCenterOfMass: DEPRECATED (since 1.12.258, removed in 2031): use centerOfMass

        visualization: visualization data, see VObjectRigidBody

    Notes:
        Object has/provides the following types: ``Body``, ``SingleNoded``

        Requested Node type: ``Position`` + ``Orientation`` + ``RigidBody``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, mass, inertia, centerOfMass, nodeNumber, activeBody, Vshow, VgraphicsDataUserFunction,
         VgraphicsData,) = range(23552, 23561)

    def __init__(self, name = '', mass = 0., inertia = [0.,0.,0., 0.,0.,0.], centerOfMass = [0.,0.,0.], nodeNumber = exudyn.InvalidIndex(), activeBody = True, physicsMass = None, physicsInertia = None, physicsCenterOfMass = None, visualization = None):
        self.name = name
        self.mass = mass
        self.inertia = np.array(inertia)
        self.centerOfMass = np.array(centerOfMass)
        self.nodeNumber = nodeNumber
        self.activeBody = activeBody
        self.physicsMass = physicsMass
        self.physicsInertia = physicsInertia
        self.physicsCenterOfMass = physicsCenterOfMass
        self.visualization = _ItemVisualization(visualization, VObjectRigidBody)

    def __iter__(self):
        yield 'objectType', 'RigidBody'
        yield 'name', self.name
        yield 'mass', self.mass
        yield 'inertia', self.inertia
        yield 'centerOfMass', self.centerOfMass
        yield 'nodeNumber', self.nodeNumber
        yield 'activeBody', self.activeBody
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VgraphicsDataUserFunction', dict(self.visualization)["graphicsDataUserFunction"]
        yield 'VgraphicsData', dict(self.visualization)["graphicsData"]
        if self.physicsMass is not None:
            yield 'physicsMass', self.physicsMass
        if self.physicsInertia is not None:
            yield 'physicsInertia', self.physicsInertia
        if self.physicsCenterOfMass is not None:
            yield 'physicsCenterOfMass', self.physicsCenterOfMass

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
RigidBody = ObjectRigidBody
VRigidBody = VObjectRigidBody

class VObjectRigidBody2D:
    """Visualization data for ObjectRigidBody2D.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        graphicsDataUserFunction: A Python function which returns a bodyGraphicsData object, which is a list of graphics data in a dictionary computed by the user function; the graphics elements need to be defined in the local body coordinates and are transformed by mbs to global coordinates; type: ObjectRigidBody2DGraphicsDataUserFunction

        graphicsData: Structure contains data for body visualization; data is defined in special list / dictionary structure; type: BodyGraphicsData

    """
    def __init__(self, show = True, graphicsDataUserFunction: Union[ObjectRigidBody2DGraphicsDataUserFunction, int] = 0, graphicsData = []):
        self.show = show
        self.graphicsDataUserFunction = graphicsDataUserFunction
        self.graphicsData = copy.copy(graphicsData)

    def __iter__(self):
        yield 'show', self.show
        yield 'graphicsDataUserFunction', self.graphicsDataUserFunction
        yield 'graphicsData', self.graphicsData

    def __repr__(self):
        return str(dict(self))

class ObjectRigidBody2D:
    """A 2D rigid body which is attached to a rigid body 2D node.
    
    The body obtains coordinates, position, velocity, etc. from the underlying 2D node.
    
    Args:
        name: objects's unique name; type: str

        mass: mass [SI:kg] of rigid body; type: float

        inertia: inertia [SI:kgm:math:`^2`] of rigid body w.r.t. reference point; this is equal to the center of mass, if centerOfMass = 0; type: float

        centerOfMass: local position of COM relative to the body's reference point; if the vector of the COM is [0,0], the computation will not consider additional terms for the COM and it is faster; type: [float,float]

        nodeNumber: node number (type NodeIndex) for 2D rigid body node

        physicsMass: DEPRECATED (since 1.12.258, removed in 2031): use mass

        physicsInertia: DEPRECATED (since 1.12.258, removed in 2031): use inertia

        physicsCenterOfMass: DEPRECATED (since 1.12.258, removed in 2031): use centerOfMass

        visualization: visualization data, see VObjectRigidBody2D

    Notes:
        Object has/provides the following types: ``Body``, ``SingleNoded``

        Requested Node type: ``Position2D`` + ``Orientation2D`` + ``Position`` + ``Orientation`` + ``RigidBody``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, mass, inertia, centerOfMass, nodeNumber, Vshow, VgraphicsDataUserFunction, VgraphicsData,) = range(24576, 24584)

    def __init__(self, name = '', mass = 0., inertia = 0., centerOfMass = [0.,0.], nodeNumber = exudyn.InvalidIndex(), physicsMass = None, physicsInertia = None, physicsCenterOfMass = None, visualization = None):
        self.name = name
        self.mass = mass
        self.inertia = inertia
        self.centerOfMass = np.array(centerOfMass)
        self.nodeNumber = nodeNumber
        self.physicsMass = physicsMass
        self.physicsInertia = physicsInertia
        self.physicsCenterOfMass = physicsCenterOfMass
        self.visualization = _ItemVisualization(visualization, VObjectRigidBody2D)

    def __iter__(self):
        yield 'objectType', 'RigidBody2D'
        yield 'name', self.name
        yield 'mass', self.mass
        yield 'inertia', self.inertia
        yield 'centerOfMass', self.centerOfMass
        yield 'nodeNumber', self.nodeNumber
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VgraphicsDataUserFunction', dict(self.visualization)["graphicsDataUserFunction"]
        yield 'VgraphicsData', dict(self.visualization)["graphicsData"]
        if self.physicsMass is not None:
            yield 'physicsMass', self.physicsMass
        if self.physicsInertia is not None:
            yield 'physicsInertia', self.physicsInertia
        if self.physicsCenterOfMass is not None:
            yield 'physicsCenterOfMass', self.physicsCenterOfMass

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
RigidBody2D = ObjectRigidBody2D
VRigidBody2D = VObjectRigidBody2D

class VObjectGenericODE2:
    """Visualization data for ObjectGenericODE2.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        color: RGBA color for object; 4th value is alpha-transparency; R=-1.f means, that default color is used; type: [float,float,float,float]

        triangleMesh: the surface of the mesh to draw: a matrix of mesh node numbers, one face per row - the corners counterclockwise seen from outside, then the mid nodes of the edges 0-1, 1-2, ... -, 3 for a flat triangle, 4 for a quadrilateral, 6 for a 6-node triangle and 8 for an 8-node quadrilateral, both drawn curved; a row of fewer nodes than the matrix has columns ends with -1, e.g. the faces of a mesh of tetrahedra and hexahedra in 8 columns; a quadrilateral is drawn as two triangles whose common edge is not drawn as an edge; FEMmodel.GetSurfaceFaceNodes gives it for a mesh; contour plot colors are computed in the local frame; type: array_like

        faceColors: the colors of the faces of triangleMesh, one RGBA row per row of triangleMesh, e.g. a color per material of the mesh (FEMmodel.GetSurfaceFaceColors); empty: all faces in color; a contour plot replaces them; type: array_like

        showNodes: set true, nodes are drawn uniquely via the mesh, eventually using the floating reference frame, even in the visualization of the node is show=False; node numbers are shown with indicator 'NF'; type: bool

        graphicsDataUserFunction: A Python function which returns a bodyGraphicsData object, which is a list of graphics data in a dictionary computed by the user function; the graphics data is draw in global coordinates; it can be used to implement user element visualization, e.g., beam elements or simple mechanical systems; note that this user function may significantly slow down visualization; type: ObjectGenericODE2GraphicsDataUserFunction

    """
    def __init__(self, show = True, color = [-1.,-1.,-1.,-1.], triangleMesh = [], faceColors = [], showNodes = False, graphicsDataUserFunction: Union[ObjectGenericODE2GraphicsDataUserFunction, int] = 0):
        self.show = show
        self.color = np.array(color)
        self.triangleMesh = np.array(triangleMesh)
        self.faceColors = CheckForValidNumpyArray(faceColors)
        self.showNodes = showNodes
        self.graphicsDataUserFunction = graphicsDataUserFunction

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color
        yield 'triangleMesh', self.triangleMesh
        yield 'faceColors', self.faceColors
        yield 'showNodes', self.showNodes
        yield 'graphicsDataUserFunction', self.graphicsDataUserFunction

    def __repr__(self):
        return str(dict(self))

class ObjectGenericODE2:
    r"""A system of :math:`n` second order ordinary differential equations (ODE2), having a mass matrix, damping/gyroscopic matrix, stiffness matrix and generalized forces.
    
    It can combine generic nodes, or node points. User functions can be used to compute mass matrix and generalized forces depending on given coordinates. NOTE: all matrices, vectors, etc. must have the same dimensions :math:`n` or :math:`(n \times n)`, or they must be empty :math:`(0 \times 0)`, except for the mass matrix which always needs to have dimensions :math:`(n \times n)`.
    
    Args:
        name: objects's unique name; type: str

        nodeNumbers: node numbers which provide the coordinates for the object (consecutively as provided in this list); type: ArrayNodeIndex

        massMatrix: mass matrix of object as MatrixContainer (or numpy array / list of lists); type: PyMatrixContainer

        stiffnessMatrix: stiffness matrix of object as MatrixContainer (or numpy array / list of lists); NOTE that (dense/sparse triplets) format must agree with dampingMatrix and jacobianUserFunction; type: PyMatrixContainer

        dampingMatrix: damping matrix of object as MatrixContainer (or numpy array / list of lists); NOTE that (dense/sparse triplets) format must agree with stiffnessMatrix and jacobianUserFunction; type: PyMatrixContainer

        forceVector: generalized force vector added to RHS; type: array_like

        forceUserFunction: A Python user function which computes the generalized user force vector for the ODE2 equations; see description below; type: ObjectGenericODE2ForceUserFunction

        massMatrixUserFunction: A Python user function which computes the mass matrix instead of the constant mass matrix given in :math:`\Mm`; return numpy array or MatrixContainer; see description below; type: ObjectGenericODE2MassMatrixUserFunction

        jacobianUserFunction: A Python user function which computes the jacobian, i.e., the derivative of the left-hand-side object equation w.r.t. the coordinates (times :math:`f_{ODE2}`) and w.r.t. the velocities (times :math:`f_{ODE2_t}`). Terms on the RHS must be subtracted from the LHS equation; the respective terms for the stiffness matrix and damping matrix are automatically added; see description below; type: ObjectGenericODE2JacobianUserFunction

        visualization: visualization data, see VObjectGenericODE2

    Notes:
        Object has/provides the following types: ``Body``, ``MultiNoded``, ``SuperElement``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumbers, massMatrix, stiffnessMatrix, dampingMatrix, forceVector, forceUserFunction,
         massMatrixUserFunction, jacobianUserFunction, coordinateIndexPerNode, tempCoordinates,
         tempCoordinates_t, tempCoordinates_tt, Vshow, Vcolor, VtriangleMesh, VfaceColors, VshowNodes,
         VgraphicsDataUserFunction,) = range(25600, 25619)

    def __init__(self, name = '', nodeNumbers = [], massMatrix = None, stiffnessMatrix = None, dampingMatrix = None, forceVector = [], forceUserFunction: Union[ObjectGenericODE2ForceUserFunction, int] = 0, massMatrixUserFunction: Union[ObjectGenericODE2MassMatrixUserFunction, int] = 0, jacobianUserFunction: Union[ObjectGenericODE2JacobianUserFunction, int] = 0, visualization = None):
        self.name = name
        self.nodeNumbers = copy.copy(nodeNumbers)
        self.massMatrix = massMatrix
        self.stiffnessMatrix = stiffnessMatrix
        self.dampingMatrix = dampingMatrix
        self.forceVector = CheckForValidNumpyArray(forceVector)
        self.forceUserFunction = forceUserFunction
        self.massMatrixUserFunction = massMatrixUserFunction
        self.jacobianUserFunction = jacobianUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectGenericODE2)

    def __iter__(self):
        yield 'objectType', 'GenericODE2'
        yield 'name', self.name
        yield 'nodeNumbers', self.nodeNumbers
        yield 'massMatrix', self.massMatrix
        yield 'stiffnessMatrix', self.stiffnessMatrix
        yield 'dampingMatrix', self.dampingMatrix
        yield 'forceVector', self.forceVector
        yield 'forceUserFunction', self.forceUserFunction
        yield 'massMatrixUserFunction', self.massMatrixUserFunction
        yield 'jacobianUserFunction', self.jacobianUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]
        yield 'VtriangleMesh', dict(self.visualization)["triangleMesh"]
        yield 'VfaceColors', dict(self.visualization)["faceColors"]
        yield 'VshowNodes', dict(self.visualization)["showNodes"]
        yield 'VgraphicsDataUserFunction', dict(self.visualization)["graphicsDataUserFunction"]

    def __repr__(self):
        return str(dict(self))

class VObjectGenericODE1:
    """Visualization data for ObjectGenericODE1."""
    def __init__(self):
        pass

    def __iter__(self):
        yield from ()

    def __repr__(self):
        return str(dict(self))

class ObjectGenericODE1:
    r"""A system of :math:`n` ODE1, having a system matrix, a rhs vector, but mostly it will use a user function to describe special ODE1 systems.
    
    It is based on NodeGenericODE1 nodes. NOTE that all matrices, vectors, etc. must have the same dimensions :math:`n` or :math:`(n \times n)`, or they must be empty :math:`(0 \times 0)`, using [] in Python.
    
    Args:
        name: objects's unique name; type: str

        nodeNumbers: node numbers which provide the coordinates for the object (consecutively as provided in this list); type: ArrayNodeIndex

        systemMatrix: system matrix (state space matrix) of first order ODE; type: array_like

        rhsVector: a constant rhs vector (e.g., for constant input); type: array_like

        rhsUserFunction: A Python user function which computes the right-hand-side (rhs) of the first order ODE; see description below; type: ObjectGenericODE1RhsUserFunction

        visualization: visualization data, see VObjectGenericODE1

    Notes:
        Object has/provides the following types: ``MultiNoded``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumbers, systemMatrix, rhsVector, rhsUserFunction, coordinateIndexPerNode, tempCoordinates,
         tempCoordinates_t,) = range(26624, 26632)

    def __init__(self, name = '', nodeNumbers = [], systemMatrix = [], rhsVector = [], rhsUserFunction: Union[ObjectGenericODE1RhsUserFunction, int] = 0, visualization = None):
        self.name = name
        self.nodeNumbers = copy.copy(nodeNumbers)
        self.systemMatrix = CheckForValidNumpyArray(systemMatrix)
        self.rhsVector = CheckForValidNumpyArray(rhsVector)
        self.rhsUserFunction = rhsUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectGenericODE1)

    def __iter__(self):
        yield 'objectType', 'GenericODE1'
        yield 'name', self.name
        yield 'nodeNumbers', self.nodeNumbers
        yield 'systemMatrix', self.systemMatrix
        yield 'rhsVector', self.rhsVector
        yield 'rhsUserFunction', self.rhsUserFunction

    def __repr__(self):
        return str(dict(self))

class VObjectGenericDAE:
    """Visualization data for ObjectGenericDAE.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class ObjectGenericDAE:
    r"""A system of ODE2, ODE1 and algebraic equations on the coordinates of its nodes: ODE2 nodes, NodeGenericODE1 and NodeGenericAE, whose coordinates are the Lagrange multipliers :math:`\tlambda` of its algebraic equations.
    
    The linear terms are given by matrices, the nonlinear ones by user functions. NOTE that every matrix or vector must have the dimensions of the coordinates it multiplies, or be empty, using [] in Python.
    
    Args:
        name: objects's unique name; type: str

        nodeNumbersODE2: the nodes of the ODE2 coordinates :math:`\qv`, any nodes with ODE2 coordinates; type: ArrayNodeIndex

        nodeNumbersODE1: the NodeGenericODE1 of the ODE1 coordinates :math:`\yv`; type: ArrayNodeIndex

        nodeNumbersAE: the NodeGenericAE of the algebraic coordinates :math:`\tlambda`; their number of coordinates is the number of algebraic equations; type: ArrayNodeIndex

        nodeNumbersData: the NodeGenericData of the data coordinates :math:`\xv`, which the user functions get and the postNewtonStepUserFunction updates; type: ArrayNodeIndex

        massMatrix: the mass matrix; empty: zero, for an object that constrains the coordinates of other items; type: array_like

        dampingMatrix: the damping matrix; type: array_like

        stiffnessMatrix: the stiffness matrix; type: array_like

        forceVector: the constant generalized forces; type: array_like

        couplingMatrixODE1: the term of the ODE1 coordinates in the ODE2 equations; type: array_like

        systemMatrix: the system matrix of the ODE1 equations; type: array_like

        rhsVector: the constant right-hand side of the ODE1 equations; type: array_like

        couplingMatrixODE2: the term of the ODE2 coordinates in the ODE1 equations; type: array_like

        couplingMatrixODE2_t: the term of the ODE2 velocities in the ODE1 equations; type: array_like

        constraintMatrixODE2: the ODE2 coordinates in the algebraic equations; type: array_like

        constraintMatrixODE1: the ODE1 coordinates in the algebraic equations; type: array_like

        constraintVector: the constant term of the algebraic equations; type: array_like

        parameters: the parameters of the object, passed to every user function; see exudyn.advancedUtilities.ParameterLayout; empty by default; type: array_like

        forceUserFunction: A Python user function which computes the nonlinear generalized forces of the ODE2 equations; type: ObjectGenericDAEForceUserFunction

        rhsUserFunction: A Python user function which computes the nonlinear term of the right-hand side of the ODE1 equations; type: ObjectGenericDAERhsUserFunction

        massMatrixUserFunction: A Python user function which computes the mass matrix instead of the constant massMatrix; type: ObjectGenericDAEMassMatrixUserFunction

        constraintUserFunction: A Python user function which computes the nonlinear term of the algebraic equations; type: ObjectGenericDAEConstraintUserFunction

        jacobianUserFunction: A Python user function which computes the local Jacobian of the terms of all user functions, see the Jacobians below; type: ObjectGenericDAEJacobianUserFunction

        postNewtonStepUserFunction: A Python user function which returns the error of the switch, a recommended step size and the new data coordinates after each Newton iteration; needs nodeNumbersData; type: ObjectGenericDAEPostNewtonStepUserFunction

        visualization: visualization data, see VObjectGenericDAE

    Notes:
        Object has/provides the following types: ``Body``, ``MultiNoded``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumbersODE2, nodeNumbersODE1, nodeNumbersAE, nodeNumbersData, massMatrix, dampingMatrix,
         stiffnessMatrix, forceVector, couplingMatrixODE1, systemMatrix, rhsVector, couplingMatrixODE2,
         couplingMatrixODE2_t, constraintMatrixODE2, constraintMatrixODE1, constraintVector, parameters,
         forceUserFunction, rhsUserFunction, massMatrixUserFunction, constraintUserFunction,
         jacobianUserFunction, postNewtonStepUserFunction, tempCoordinates, tempCoordinates_t,
         tempCoordinatesODE1, tempCoordinatesAE, tempCoordinatesData, Vshow,) = range(27648, 27678)

    def __init__(self, name = '', nodeNumbersODE2 = [], nodeNumbersODE1 = [], nodeNumbersAE = [], nodeNumbersData = [], massMatrix = [], dampingMatrix = [], stiffnessMatrix = [], forceVector = [], couplingMatrixODE1 = [], systemMatrix = [], rhsVector = [], couplingMatrixODE2 = [], couplingMatrixODE2_t = [], constraintMatrixODE2 = [], constraintMatrixODE1 = [], constraintVector = [], parameters = [], forceUserFunction: Union[ObjectGenericDAEForceUserFunction, int] = 0, rhsUserFunction: Union[ObjectGenericDAERhsUserFunction, int] = 0, massMatrixUserFunction: Union[ObjectGenericDAEMassMatrixUserFunction, int] = 0, constraintUserFunction: Union[ObjectGenericDAEConstraintUserFunction, int] = 0, jacobianUserFunction: Union[ObjectGenericDAEJacobianUserFunction, int] = 0, postNewtonStepUserFunction: Union[ObjectGenericDAEPostNewtonStepUserFunction, int] = 0, visualization = None):
        self.name = name
        self.nodeNumbersODE2 = copy.copy(nodeNumbersODE2)
        self.nodeNumbersODE1 = copy.copy(nodeNumbersODE1)
        self.nodeNumbersAE = copy.copy(nodeNumbersAE)
        self.nodeNumbersData = copy.copy(nodeNumbersData)
        self.massMatrix = CheckForValidNumpyArray(massMatrix)
        self.dampingMatrix = CheckForValidNumpyArray(dampingMatrix)
        self.stiffnessMatrix = CheckForValidNumpyArray(stiffnessMatrix)
        self.forceVector = CheckForValidNumpyArray(forceVector)
        self.couplingMatrixODE1 = CheckForValidNumpyArray(couplingMatrixODE1)
        self.systemMatrix = CheckForValidNumpyArray(systemMatrix)
        self.rhsVector = CheckForValidNumpyArray(rhsVector)
        self.couplingMatrixODE2 = CheckForValidNumpyArray(couplingMatrixODE2)
        self.couplingMatrixODE2_t = CheckForValidNumpyArray(couplingMatrixODE2_t)
        self.constraintMatrixODE2 = CheckForValidNumpyArray(constraintMatrixODE2)
        self.constraintMatrixODE1 = CheckForValidNumpyArray(constraintMatrixODE1)
        self.constraintVector = CheckForValidNumpyArray(constraintVector)
        self.parameters = CheckForValidNumpyArray(parameters)
        self.forceUserFunction = forceUserFunction
        self.rhsUserFunction = rhsUserFunction
        self.massMatrixUserFunction = massMatrixUserFunction
        self.constraintUserFunction = constraintUserFunction
        self.jacobianUserFunction = jacobianUserFunction
        self.postNewtonStepUserFunction = postNewtonStepUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectGenericDAE)

    def __iter__(self):
        yield 'objectType', 'GenericDAE'
        yield 'name', self.name
        yield 'nodeNumbersODE2', self.nodeNumbersODE2
        yield 'nodeNumbersODE1', self.nodeNumbersODE1
        yield 'nodeNumbersAE', self.nodeNumbersAE
        yield 'nodeNumbersData', self.nodeNumbersData
        yield 'massMatrix', self.massMatrix
        yield 'dampingMatrix', self.dampingMatrix
        yield 'stiffnessMatrix', self.stiffnessMatrix
        yield 'forceVector', self.forceVector
        yield 'couplingMatrixODE1', self.couplingMatrixODE1
        yield 'systemMatrix', self.systemMatrix
        yield 'rhsVector', self.rhsVector
        yield 'couplingMatrixODE2', self.couplingMatrixODE2
        yield 'couplingMatrixODE2_t', self.couplingMatrixODE2_t
        yield 'constraintMatrixODE2', self.constraintMatrixODE2
        yield 'constraintMatrixODE1', self.constraintMatrixODE1
        yield 'constraintVector', self.constraintVector
        yield 'parameters', self.parameters
        yield 'forceUserFunction', self.forceUserFunction
        yield 'rhsUserFunction', self.rhsUserFunction
        yield 'massMatrixUserFunction', self.massMatrixUserFunction
        yield 'constraintUserFunction', self.constraintUserFunction
        yield 'jacobianUserFunction', self.jacobianUserFunction
        yield 'postNewtonStepUserFunction', self.postNewtonStepUserFunction
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VObjectUserBody:
    """Visualization data for ObjectUserBody.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        graphicsData: graphics data in the local coordinates of the body - the coordinates of localPosition -, drawn with every point mapped by positionUserFunction in the visualization configuration; type: BodyGraphicsData

        graphicsDataUserFunction: A Python function which returns a list of graphics data in global coordinates, from the coordinates of the visualization configuration; the only drawing of the body; type: ObjectUserBodyGraphicsDataUserFunction

    """
    def __init__(self, show = True, graphicsData = [], graphicsDataUserFunction: Union[ObjectUserBodyGraphicsDataUserFunction, int] = 0):
        self.show = show
        self.graphicsData = copy.copy(graphicsData)
        self.graphicsDataUserFunction = graphicsDataUserFunction

    def __iter__(self):
        yield 'show', self.show
        yield 'graphicsData', self.graphicsData
        yield 'graphicsDataUserFunction', self.graphicsDataUserFunction

    def __repr__(self):
        return str(dict(self))

class ObjectUserBody:
    """A body whose equations of motion and whose position, and optionally orientation, at a local position are computed by Python user functions: a user finite element or a user rigid body on existing nodes.
    
    As it provides the access functions of a body, the body markers (MarkerBodyPosition, MarkerBodyRigid), SensorBody, the loads on these markers and every connector work on it.
    
    Args:
        name: objects's unique name; type: str

        nodeNumbers: the nodes whose ODE2 coordinates are the coordinates of the body, in this order; type: ArrayNodeIndex

        parameters: the parameters of the body - masses, lengths, stiffnesses -, passed to every user function; their meaning is defined by the user functions, see exudyn.advancedUtilities.ParameterLayout; empty by default; type: array_like

        constantMassMatrix: True: the mass matrix does not depend on the coordinates and the time; massMatrixUserFunction is called once, its result is kept and reused - computed again after a change of a parameter of the body or Assemble -, and the solvers treat the mass matrix as constant; type: bool

        massMatrixUserFunction: A Python user function which computes the mass matrix; it is needed by a dynamic solver and the kinetic energy, not for a static problem; type: ObjectUserBodyMassMatrixUserFunction

        massIntegralUserFunction: A Python user function which computes the mass integral of the position Jacobian; needed for MarkerBodyMass and the loads on it, such as LoadMassProportional (gravity); type: ObjectUserBodyMassIntegralUserFunction

        centerOfMass: the local position of the center of mass; where MarkerBodyMass and the loads on it are drawn; type: [float,float,float]

        forceUserFunction: A Python user function which computes the generalized forces on the right-hand side; zero if not given; type: ObjectUserBodyForceUserFunction

        positionUserFunction: A Python user function which computes the global position of the point at localPosition; type: ObjectUserBodyPositionUserFunction

        positionJacobianUserFunction: A Python user function which computes the position Jacobian at localPosition; type: ObjectUserBodyPositionJacobianUserFunction

        rotationMatrixUserFunction: A Python user function which computes the rotation matrix at localPosition; optional, for rigid markers; type: ObjectUserBodyRotationMatrixUserFunction

        rotationJacobianUserFunction: A Python user function which computes the rotation Jacobian (of the global angular velocity) at localPosition; optional, for rigid markers; type: ObjectUserBodyRotationJacobianUserFunction

        outputVariableUserFunction: A Python user function which computes the output variables at localPosition that the body does not compute itself, e.g. strains, energy, accelerations and UserType0 to UserType3; optional; type: ObjectUserBodyOutputVariableUserFunction

        visualization: visualization data, see VObjectUserBody

    Notes:
        Object has/provides the following types: ``Body``, ``MultiNoded``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumbers, parameters, constantMassMatrix, massMatrixUserFunction, massIntegralUserFunction,
         centerOfMass, forceUserFunction, positionUserFunction, positionJacobianUserFunction,
         rotationMatrixUserFunction, rotationJacobianUserFunction, outputVariableUserFunction, Vshow,
         VgraphicsData, VgraphicsDataUserFunction,) = range(28672, 28688)

    def __init__(self, name = '', nodeNumbers = [], parameters = [], constantMassMatrix = False, massMatrixUserFunction: Union[ObjectUserBodyMassMatrixUserFunction, int] = 0, massIntegralUserFunction: Union[ObjectUserBodyMassIntegralUserFunction, int] = 0, centerOfMass = [0.,0.,0.], forceUserFunction: Union[ObjectUserBodyForceUserFunction, int] = 0, positionUserFunction: Union[ObjectUserBodyPositionUserFunction, int] = 0, positionJacobianUserFunction: Union[ObjectUserBodyPositionJacobianUserFunction, int] = 0, rotationMatrixUserFunction: Union[ObjectUserBodyRotationMatrixUserFunction, int] = 0, rotationJacobianUserFunction: Union[ObjectUserBodyRotationJacobianUserFunction, int] = 0, outputVariableUserFunction: Union[ObjectUserBodyOutputVariableUserFunction, int] = 0, visualization = None):
        self.name = name
        self.nodeNumbers = copy.copy(nodeNumbers)
        self.parameters = CheckForValidNumpyArray(parameters)
        self.constantMassMatrix = constantMassMatrix
        self.massMatrixUserFunction = massMatrixUserFunction
        self.massIntegralUserFunction = massIntegralUserFunction
        self.centerOfMass = np.array(centerOfMass)
        self.forceUserFunction = forceUserFunction
        self.positionUserFunction = positionUserFunction
        self.positionJacobianUserFunction = positionJacobianUserFunction
        self.rotationMatrixUserFunction = rotationMatrixUserFunction
        self.rotationJacobianUserFunction = rotationJacobianUserFunction
        self.outputVariableUserFunction = outputVariableUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectUserBody)

    def __iter__(self):
        yield 'objectType', 'UserBody'
        yield 'name', self.name
        yield 'nodeNumbers', self.nodeNumbers
        yield 'parameters', self.parameters
        yield 'constantMassMatrix', self.constantMassMatrix
        yield 'massMatrixUserFunction', self.massMatrixUserFunction
        yield 'massIntegralUserFunction', self.massIntegralUserFunction
        yield 'centerOfMass', self.centerOfMass
        yield 'forceUserFunction', self.forceUserFunction
        yield 'positionUserFunction', self.positionUserFunction
        yield 'positionJacobianUserFunction', self.positionJacobianUserFunction
        yield 'rotationMatrixUserFunction', self.rotationMatrixUserFunction
        yield 'rotationJacobianUserFunction', self.rotationJacobianUserFunction
        yield 'outputVariableUserFunction', self.outputVariableUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VgraphicsData', dict(self.visualization)["graphicsData"]
        yield 'VgraphicsDataUserFunction', dict(self.visualization)["graphicsDataUserFunction"]

    def __repr__(self):
        return str(dict(self))

class VObjectKinematicTree:
    """Visualization data for ObjectKinematicTree.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        showLinks: set true, if links shall be shown; if graphicsDataList is empty, a standard drawing for links is used (drawing a cylinder from previous joint or base to next joint; size relative to frame size in KinematicTree visualization settings); else graphicsDataList are used per link; NOTE visualization of joint and COM frames can be modified via visualizationSettings.bodies.kinematicTree; type: bool

        showJoints: set true, if joints shall be shown; if graphicsDataList is empty, a standard drawing for joints is used (drawing a cylinder for revolute joints; size relative to frame size in KinematicTree visualization settings); type: bool

        color: RGBA color for object; 4th value is alpha-transparency; R=-1.f means, that default color is used; type: [float,float,float,float]

        graphicsDataList: Structure contains data for link/joint visualization; data is defined as list of BodyGraphicsData where every BodyGraphicsData corresponds to one link/joint; must either be emtpy list or length must agree with number of links; type: BodyGraphicsDataList

    """
    def __init__(self, show = True, showLinks = True, showJoints = True, color = [-1.,-1.,-1.,-1.], graphicsDataList = []):
        self.show = show
        self.showLinks = showLinks
        self.showJoints = showJoints
        self.color = np.array(color)
        self.graphicsDataList = copy.copy(graphicsDataList)

    def __iter__(self):
        yield 'show', self.show
        yield 'showLinks', self.showLinks
        yield 'showJoints', self.showJoints
        yield 'color', self.color
        yield 'graphicsDataList', self.graphicsDataList

    def __repr__(self):
        return str(dict(self))

class ObjectKinematicTree:
    r"""A special object to represent open kinematic trees using minimal coordinate formulation.
    
    The kinematic tree is defined by lists of joint types, parents, inertia parameters (w.r.t. COM), etc. per link (body) and given joint (pre) transformations from the previous joint. Every joint / link is defined by the position and orientation of the previous joint and a coordinate transformation (incl. translation) from the previous link's to this link's joint coordinates. The joint can be combined with a marker, which allows to attach connectors as well as joints to represent closed loop mechanisms. Efficient models can be created by using tree structures in combination with constraints and very long chains should be avoided and replaced by (smaller) jointed chains if possible. The class Robot from exudyn.robotics can also be used to create kinematic trees, which are then exported as KinematicTree or as redundant multibody system. Use specialized settings in VisualizationSettings.bodies.kinematicTree for showing joint frames and other properties.
    
    Args:
        name: objects's unique name; type: str

        nodeNumber: node number (type NodeIndex) of GenericODE2 node containing the coordinates for the kinematic tree; :math:`n` being the number of minimal coordinates

        gravity: gravity vector in inertial coordinates; used to simply apply gravity as LoadMassProportional is not available for KinematicTree; type: [float,float,float]

        baseOffset: offset vector for base, in global coordinates; with a floating base in the coordinates of the base node; type: [float,float,float]

        jacobianMassMatrixDerivative: True: the ODE2 Jacobian of the tree contains the derivative of :math:`\Mm(\qv)\,\ddot\qv` by the joint coordinates, at the current accelerations, which the Newton method of the implicit solvers then has; False: without it, as the Jacobians of the other items; type: bool

        baseNodeNumber: node number (type NodeIndex) of a rigid body node, NodeRigidBodyRotVecLG, NodeRigidBodyEP or NodeRigidBodyRxyz, whose frame is the base of the tree, a floating base; the invalid index (default) is a base fixed in the global frame

        jointTypes: joint types of kinematic Tree joints, using exu.JointType, like exu.JointType.RevoluteZ; must be always set; type: JointTypeList

        linkParents: index of parent joint/link; if no parent exists, the value is :math:`-1`; by default, :math:`p_0=-1` because the :math:`i`th parent index must always fulfill :math:`p_i<i`; must be always set; type: array_like

        jointTransformations: list of constant joint transformations from parent joint coordinates :math:`p_0` to this joint coordinates :math:`j_0`; this allows to adjust the orientation of the joint axes (but it does not affect the joint offset); if no parent exists (:math:`-1`), the base coordinate system :math:`0` is used; must be always set; type: Matrix3DList

        jointOffsets: list of constant joint offsets from parent joint to this joint; :math:`p_0`, :math:`p_1`, :math:`\ldots` denote the parent coordinate systems; this means that the joint offset is added prior to performing the joint transformation; if no parent exists (:math:`-1`), the base coordinate system :math:`0` is used; must be always set; type: Vector3DList

        jointHTs: the joint transformations and the joint offsets at once, as a list of homogeneous transformations from the parent joint to this joint - :math:`\Hm_i` with the rotation :math:`\Tm_i` and the translation :math:`{}^{p_i}{o_i}`, each a 4x4 matrix, its 16 values or an exu.HT; None: not given; given together with jointTransformations or jointOffsets, they must agree; type: list of array_like (4x4) or exudyn.HT

        linkInertiasCOM: list of link inertia tensors w.r.t. COM in joint/link :math:`j_i` coordinates; must be always set; type: Matrix3DList

        linkCOMs: list of vectors for center of mass (COM) in joint/link :math:`j_i` coordinates; must be always set; type: Vector3DList

        linkMasses: masses of links; must be always set; type: array_like

        linkForces: list of 3D force vectors per link in global coordinates acting on joint frame origin; use force-torque couple to realize off-origin forces; defaults to empty list :math:`[]`, adding no forces; type: Vector3DList

        linkTorques: list of 3D torque vectors per link in global coordinates; defaults to empty list :math:`[]`, adding no torques; type: Vector3DList

        jointForceVector: generalized force vector per coordinate added to RHS of EOM; represents a torque around the axis of rotation in revolute joints and a force in prismatic joints; for a revolute joint :math:`i`, the torque :math:`f[i]` acts positive (w.r.t. rotation axis) on link :math:`i` and negative on parent link :math:`p_i`; must be either empty list/array :math:`[]` (default) or have size :math:`n`; type: array_like

        jointPositionOffsetVector: offset for joint coordinates used in P(D) control; acts in positive joint direction similar to jointForceVector; should be modified, e.g., in preStepUserFunction; must be either empty list/array :math:`[]` (default) or have size :math:`n`; type: array_like

        jointVelocityOffsetVector: velocity offset for joint coordinates used in (P)D control; acts in positive joint direction similar to jointForceVector; should be modified, e.g., in preStepUserFunction; must be either empty list/array :math:`[]` (default) or have size :math:`n`; type: array_like

        jointPControlVector: proportional (P) control values per joint (multiplied with position error between joint value and offset :math:`\mathbf{u}_o`); note that more complicated control laws must be implemented with user functions; must be either empty list/array :math:`[]` (default) or have size :math:`n`; type: array_like

        jointDControlVector: derivative (D) control values per joint (multiplied with velocity error between joint velocity and velocity offset :math:`\vv_o`); note that more complicated control laws must be implemented with user functions; must be either empty list/array :math:`[]` (default) or have size :math:`n`; type: array_like

        forceUserFunction: A Python user function which computes the generalized force vector on RHS with identical action as jointForceVector; see description below; type: ObjectKinematicTreeForceUserFunction

        visualization: visualization data, see VObjectKinematicTree

    Notes:
        Object has/provides the following types: ``Body``, ``MultiNoded``, ``SuperElement``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumber, gravity, baseOffset, jacobianMassMatrixDerivative, baseNodeNumber, jointTypes,
         linkParents, jointTransformations, jointOffsets, jointHTs, linkInertiasCOM, linkCOMs, linkMasses,
         linkForces, linkTorques, jointForceVector, jointPositionOffsetVector, jointVelocityOffsetVector,
         jointPControlVector, jointDControlVector, forceUserFunction, Vshow, VshowLinks, VshowJoints, Vcolor,
         VgraphicsDataList,) = range(29696, 29723)

    def __init__(self, name = '', nodeNumber = exudyn.InvalidIndex(), gravity = [0.,0.,0.], baseOffset = [0.,0.,0.], jacobianMassMatrixDerivative = True, baseNodeNumber = exudyn.InvalidIndex(), jointTypes = [], linkParents = [], jointTransformations = None, jointOffsets = None, jointHTs = None, linkInertiasCOM = None, linkCOMs = None, linkMasses = [], linkForces = None, linkTorques = None, jointForceVector = [], jointPositionOffsetVector = [], jointVelocityOffsetVector = [], jointPControlVector = [], jointDControlVector = [], forceUserFunction: Union[ObjectKinematicTreeForceUserFunction, int] = 0, visualization = None):
        self.name = name
        self.nodeNumber = nodeNumber
        self.gravity = np.array(gravity)
        self.baseOffset = np.array(baseOffset)
        self.jacobianMassMatrixDerivative = jacobianMassMatrixDerivative
        self.baseNodeNumber = baseNodeNumber
        self.jointTypes = copy.copy(jointTypes)
        self.linkParents = copy.copy(linkParents)
        self.jointTransformations = jointTransformations
        self.jointOffsets = jointOffsets
        self.jointHTs = jointHTs
        self.linkInertiasCOM = linkInertiasCOM
        self.linkCOMs = linkCOMs
        self.linkMasses = np.array(linkMasses)
        self.linkForces = linkForces
        self.linkTorques = linkTorques
        self.jointForceVector = np.array(jointForceVector)
        self.jointPositionOffsetVector = np.array(jointPositionOffsetVector)
        self.jointVelocityOffsetVector = np.array(jointVelocityOffsetVector)
        self.jointPControlVector = np.array(jointPControlVector)
        self.jointDControlVector = np.array(jointDControlVector)
        self.forceUserFunction = forceUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectKinematicTree)

    def __iter__(self):
        yield 'objectType', 'KinematicTree'
        yield 'name', self.name
        yield 'nodeNumber', self.nodeNumber
        yield 'gravity', self.gravity
        yield 'baseOffset', self.baseOffset
        yield 'jacobianMassMatrixDerivative', self.jacobianMassMatrixDerivative
        yield 'baseNodeNumber', self.baseNodeNumber
        yield 'jointTypes', self.jointTypes
        yield 'linkParents', self.linkParents
        yield 'jointTransformations', self.jointTransformations
        yield 'jointOffsets', self.jointOffsets
        yield 'jointHTs', self.jointHTs
        yield 'linkInertiasCOM', self.linkInertiasCOM
        yield 'linkCOMs', self.linkCOMs
        yield 'linkMasses', self.linkMasses
        yield 'linkForces', self.linkForces
        yield 'linkTorques', self.linkTorques
        yield 'jointForceVector', self.jointForceVector
        yield 'jointPositionOffsetVector', self.jointPositionOffsetVector
        yield 'jointVelocityOffsetVector', self.jointVelocityOffsetVector
        yield 'jointPControlVector', self.jointPControlVector
        yield 'jointDControlVector', self.jointDControlVector
        yield 'forceUserFunction', self.forceUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VshowLinks', dict(self.visualization)["showLinks"]
        yield 'VshowJoints', dict(self.visualization)["showJoints"]
        yield 'Vcolor', dict(self.visualization)["color"]
        yield 'VgraphicsDataList', dict(self.visualization)["graphicsDataList"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
KinematicTree = ObjectKinematicTree
VKinematicTree = VObjectKinematicTree

class VObjectFFRF:
    """Visualization data for ObjectFFRF.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; use visualizationSettings.bodies.deformationScaleFactor to draw scaled (local) deformations; the reference frame node is shown with additional letters RF; type: bool

        color: RGBA color for object; 4th value is alpha-transparency; R=-1.f means, that default color is used; type: [float,float,float,float]

        triangleMesh: the surface of the mesh to draw: a matrix of mesh node numbers, one face per row - the corners counterclockwise seen from outside, then the mid nodes of the edges 0-1, 1-2, ... -, 3 for a flat triangle, 4 for a quadrilateral, 6 for a 6-node triangle and 8 for an 8-node quadrilateral, both drawn curved; a row of fewer nodes than the matrix has columns ends with -1, e.g. the faces of a mesh of tetrahedra and hexahedra in 8 columns; a quadrilateral is drawn as two triangles whose common edge is not drawn as an edge; FEMmodel.GetSurfaceFaceNodes gives it for a mesh; contour plot colors are computed in the local frame; type: array_like

        faceColors: the colors of the faces of triangleMesh, one RGBA row per row of triangleMesh, e.g. a color per material of the mesh (FEMmodel.GetSurfaceFaceColors); empty: all faces in color; a contour plot replaces them; type: array_like

        showNodes: set true, nodes are drawn uniquely via the mesh, eventually using the floating reference frame, even in the visualization of the node is show=False; node numbers are shown with indicator 'NF'; type: bool

    """
    def __init__(self, show = True, color = [-1.,-1.,-1.,-1.], triangleMesh = [], faceColors = [], showNodes = False):
        self.show = show
        self.color = np.array(color)
        self.triangleMesh = np.array(triangleMesh)
        self.faceColors = CheckForValidNumpyArray(faceColors)
        self.showNodes = showNodes

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color
        yield 'triangleMesh', self.triangleMesh
        yield 'faceColors', self.faceColors
        yield 'showNodes', self.showNodes

    def __repr__(self):
        return str(dict(self))

class ObjectFFRF:
    r"""This object is used to represent equations modelled by the FFRF.
    
    It contains a RigidBodyNode (always node 0) and a list of other nodes representing the finite element nodes used in the FFRF. Note that temporary matrices and vectors are subject of change in future. NOTE: Usually you SHOULD NOT USE THIS OBJECT - use the much more efficient ObjectFFRFreducedOrder object with modal reduction instead.
    
    Args:
        name: objects's unique name; type: str

        nodeNumbers: node numbers which provide the coordinates for the object (consecutively as provided in this list); the :math:`(n_\mathrm{nf}+1)` nodes represent the nodes of the FE mesh (except for node 0); the global nodal position needs to be reconstructed from the rigid-body motion of the reference frame; type: ArrayNodeIndex

        massMatrixFF: body-fixed and ONLY flexible coordinates part of mass matrix of object given in Python numpy format (sparse (CSR) or dense, converted to sparse matrix); internally data is stored in triplet format; type: PyMatrixContainer

        stiffnessMatrixFF: body-fixed and ONLY flexible coordinates part of stiffness matrix of object in Python numpy format (sparse (CSR) or dense, converted to sparse matrix); internally data is stored in triplet format; type: PyMatrixContainer

        dampingMatrixFF: body-fixed and ONLY flexible coordinates part of damping matrix of object in Python numpy format (sparse (CSR) or dense, converted to sparse matrix); internally data is stored in triplet format; type: PyMatrixContainer

        forceVector: generalized, force vector added to RHS; the rigid body part :math:`\fv_r` is directly applied to rigid body coordinates while the flexible part :math:`\fv\indf` is transformed from global to local coordinates; note that this force vector only allows to add gravity forces for bodies with COM at the origin of the reference frame; type: array_like

        forceUserFunction: A Python user function which computes the generalized user force vector for the ODE2 equations; note the different coordinate systems for rigid body and flexible part; The function args are mbs, time, objectNumber, coordinates q (without reference values) and coordinate velocities q_t; see description below; type: ObjectFFRFForceUserFunction

        massMatrixUserFunction: A Python user function which computes the TOTAL mass matrix (including reference node) and adds the local constant mass matrix; note the different coordinate systems as described in the FFRF mass matrix; see description below; type: ObjectFFRFMassMatrixUserFunction

        computeFFRFterms: flag decides whether the standard FFRF terms are computed; use this flag for user-defined definition of FFRF terms in mass matrix and quadratic velocity vector; type: bool

        sparseMassMatrix: True: the mass matrix is given to the solver as sparse triplets - the triplets of ``massMatrixFF`` and the nonzero entries of the coupling blocks -, which is much faster for larger meshes; False: as a dense matrix of all coordinates, whose size and work grow with the square of the number of mesh coordinates; the dense matrix is used anyway with a ``massMatrixUserFunction``, with ``computeFFRFterms`` = False or with a dense ``massMatrixFF``; type: bool

        numericalJacobian: False: the object computes its ODE2 Jacobian as sparse triplets - the stiffness, damping and mass matrices and the quadratic velocity terms by the mesh coordinates analytic, by the rotation parameters of the reference frame by local differences -, on Euler parameters and Tait-Bryan angles without a forceUserFunction; True: the system differentiates the object numerically, by all of its coordinates; type: bool

        objectIsInitialized: ALWAYS set to False! flag used to correctly initialize all FFRF matrices; as soon as this flag is False, internal (constant) FFRF matrices are recomputed during Assemble(); type: bool

        visualization: visualization data, see VObjectFFRF

    Notes:
        Object has/provides the following types: ``Body``, ``MultiNoded``, ``SuperElement``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumbers, massMatrixFF, stiffnessMatrixFF, dampingMatrixFF, forceVector, forceUserFunction,
         massMatrixUserFunction, computeFFRFterms, sparseMassMatrix, numericalJacobian,
         coordinateIndexPerNode, objectIsInitialized, mass, inertia, centerOfMass, PHItTM, referencePositions,
         tempVector, tempCoordinates, tempCoordinates_t, tempRefPosSkew, tempVelSkew, Vshow, Vcolor,
         VtriangleMesh, VfaceColors, VshowNodes,) = range(30720, 30748)

    def __init__(self, name = '', nodeNumbers = [], massMatrixFF = None, stiffnessMatrixFF = None, dampingMatrixFF = None, forceVector = [], forceUserFunction: Union[ObjectFFRFForceUserFunction, int] = 0, massMatrixUserFunction: Union[ObjectFFRFMassMatrixUserFunction, int] = 0, computeFFRFterms = True, sparseMassMatrix = True, numericalJacobian = False, objectIsInitialized = False, visualization = None):
        self.name = name
        self.nodeNumbers = copy.copy(nodeNumbers)
        self.massMatrixFF = massMatrixFF
        self.stiffnessMatrixFF = stiffnessMatrixFF
        self.dampingMatrixFF = dampingMatrixFF
        self.forceVector = CheckForValidNumpyArray(forceVector)
        self.forceUserFunction = forceUserFunction
        self.massMatrixUserFunction = massMatrixUserFunction
        self.computeFFRFterms = computeFFRFterms
        self.sparseMassMatrix = sparseMassMatrix
        self.numericalJacobian = numericalJacobian
        self.objectIsInitialized = objectIsInitialized
        self.visualization = _ItemVisualization(visualization, VObjectFFRF)

    def __iter__(self):
        yield 'objectType', 'FFRF'
        yield 'name', self.name
        yield 'nodeNumbers', self.nodeNumbers
        yield 'massMatrixFF', self.massMatrixFF
        yield 'stiffnessMatrixFF', self.stiffnessMatrixFF
        yield 'dampingMatrixFF', self.dampingMatrixFF
        yield 'forceVector', self.forceVector
        yield 'forceUserFunction', self.forceUserFunction
        yield 'massMatrixUserFunction', self.massMatrixUserFunction
        yield 'computeFFRFterms', self.computeFFRFterms
        yield 'sparseMassMatrix', self.sparseMassMatrix
        yield 'numericalJacobian', self.numericalJacobian
        yield 'objectIsInitialized', self.objectIsInitialized
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]
        yield 'VtriangleMesh', dict(self.visualization)["triangleMesh"]
        yield 'VfaceColors', dict(self.visualization)["faceColors"]
        yield 'VshowNodes', dict(self.visualization)["showNodes"]

    def __repr__(self):
        return str(dict(self))

class VObjectFFRFreducedOrder:
    """Visualization data for ObjectFFRFreducedOrder.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; use visualizationSettings.bodies.deformationScaleFactor to draw scaled (local) deformations; the reference frame node is shown with additional letters RF; type: bool

        color: RGBA color for object; 4th value is alpha-transparency; R=-1.f means, that default color is used; type: [float,float,float,float]

        triangleMesh: the surface of the mesh to draw: a matrix of mesh node numbers, one face per row - the corners counterclockwise seen from outside, then the mid nodes of the edges 0-1, 1-2, ... -, 3 for a flat triangle, 4 for a quadrilateral, 6 for a 6-node triangle and 8 for an 8-node quadrilateral, both drawn curved; a row of fewer nodes than the matrix has columns ends with -1, e.g. the faces of a mesh of tetrahedra and hexahedra in 8 columns; a quadrilateral is drawn as two triangles whose common edge is not drawn as an edge; FEMmodel.GetSurfaceFaceNodes gives it for a mesh; contour plot colors are computed in the local frame; type: array_like

        faceColors: the colors of the faces of triangleMesh, one RGBA row per row of triangleMesh, e.g. a color per material of the mesh (FEMmodel.GetSurfaceFaceColors); empty: all faces in color; a contour plot replaces them; type: array_like

        showNodes: set true, nodes are drawn uniquely via the mesh, eventually using the floating reference frame, even in the visualization of the node is show=False; node numbers are shown with indicator 'NF'; type: bool

    """
    def __init__(self, show = True, color = [-1.,-1.,-1.,-1.], triangleMesh = [], faceColors = [], showNodes = False):
        self.show = show
        self.color = np.array(color)
        self.triangleMesh = np.array(triangleMesh)
        self.faceColors = CheckForValidNumpyArray(faceColors)
        self.showNodes = showNodes

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color
        yield 'triangleMesh', self.triangleMesh
        yield 'faceColors', self.faceColors
        yield 'showNodes', self.showNodes

    def __repr__(self):
        return str(dict(self))

class ObjectFFRFreducedOrder:
    r"""This object is used to represent modally reduced flexible bodies using the FFRF and the CMS.
    
    It can be used to model real-life mechanical systems imported from finite element codes or Python tools such as NETGEN/NGsolve, see the ``FEMmodel`` in sec-fem-femmodel---init--. It contains a RigidBodyNode (always node 0) and a NodeGenericODE2 representing the modal coordinates. The object computes the mass matrix and the quadratic velocity vector of the FFRF in C++ (``computeFFRFterms = True``); it is created with its nodes and markers by ``mbs.CreateFFRFReducedOrderObject``, sec-mainsystemextensions-createffrfreducedorderobject, or by ``ObjectFFRFreducedOrderInterface.AddObjectFFRFreducedOrder``, sec-fem-objectffrfreducedorderinterface-addobjectffrfreducedorder. The user functions ``UFmassFFRFreducedOrder`` and ``UFforceFFRFreducedOrder`` of the FEM module compute the same terms in Python, about ten times slower, sec-fem-objectffrfreducedorderinterface-addobjectffrfreducedorderwithuserfunctions.
    
    Args:
        name: objects's unique name; type: str

        nodeNumbers: node numbers of rigid body node and NodeGenericODE2 for modal coordinates; the global nodal position needs to be reconstructed from the rigid-body motion of the reference frame, the modal coordinates and the mode basis; type: ArrayNodeIndex

        massMatrixReduced: body-fixed and ONLY flexible coordinates part of reduced mass matrix; provided as MatrixContainer(sparse/dense matrix); type: PyMatrixContainer

        stiffnessMatrixReduced: body-fixed and ONLY flexible coordinates part of reduced stiffness matrix; provided as MatrixContainer(sparse/dense matrix); type: PyMatrixContainer

        dampingMatrixReduced: body-fixed and ONLY flexible coordinates part of reduced damping matrix; provided as MatrixContainer(sparse/dense matrix); type: PyMatrixContainer

        geometricStiffnessMatrices: the six reduced geometric stiffness matrices :math:`\bar \Km_{\mathrm{G},k}` of the load parameters :math:`p_k = \omega_1^2,\, \omega_2^2,\, \omega_3^2,\, \omega_1\omega_2,\, \omega_2\omega_3,\, \omega_1\omega_3`, with the angular velocity :math:`{}^{b}{\tomega}` of the frame in body coordinates, stacked in this order, as ``FEMmodel.ComputeGeometricStiffeningMatrices`` computes them; they add the stress stiffening of the centrifugal prestress, see the equations of motion; empty: no geometric stiffening; ignored with ``computeFFRFterms = False``; type: array_like

        parametricStiffnessMatrices: the :math:`n` reduced stiffness matrices :math:`\bar \Km_1, \ldots, \bar \Km_n` of the powers :math:`p, \ldots, p^n` of the speed parameter :math:`p = (\omega_\mathrm{a}/\Omega_\mathrm{ref})^2`, with :math:`\omega_\mathrm{a} = {}^{b}{\av}\tp {}^{b}{\tomega}` the spin about the body axis ``parametricStiffnessAxis``, stacked in this order, as the matrices 1 to :math:`n` of ``FEMmodel.ComputeParametricStiffeningMatrices``, whose matrix 0 is ``stiffnessMatrixReduced``; they add the stiffness of a large centrifugal prestress fitted over the speed, see the equations of motion; empty: no parametric stiffening; ignored with ``computeFFRFterms = False``; type: array_like

        parametricStiffnessOffsets: the static offsets :math:`\fv_1, \ldots, \fv_n` of the powers :math:`p, \ldots, p^n` as rows, as the offsets 1 to :math:`n` of ``FEMmodel.ComputeParametricStiffeningMatrices``, so that the reduced elastic force at the static centrifugal state is :math:`\bar \Km(p)\tzeta - \fv(p)`; empty: no offset; type: array_like

        parametricStiffnessReferenceSpeed: the reference speed [SI:rad/s] of the speed parameter :math:`p` of ``parametricStiffnessMatrices``, the largest speed of the fit; must be positive if ``parametricStiffnessMatrices`` is given; type: float

        parametricStiffnessAxis: the unit vector of the axis of rotation of the fit in body coordinates, about which the spin :math:`\omega_\mathrm{a}` of ``parametricStiffnessMatrices`` is measured; type: [float,float,float]

        forceUserFunction: A Python user function which computes the generalized user force vector for the ODE2 equations; see description below; type: ObjectFFRFreducedOrderForceUserFunction

        massMatrixUserFunction: A Python user function which computes the TOTAL mass matrix (including reference node) and adds the local constant mass matrix; see description below; type: ObjectFFRFreducedOrderMassMatrixUserFunction

        computeFFRFterms: flag decides whether the standard FFRF/CMS terms are computed - the mass matrix, the stiffness and damping terms and the quadratic velocity vector; use this flag for a user-defined definition of these terms; type: bool

        numericalJacobian: False: the object computes its ODE2 Jacobian, in parallel with the other objects; True: the system differentiates the object numerically, serially, as with a forceUserFunction or a node other than Euler parameters and Tait-Bryan angles; type: bool

        precomputeMarkerModes: True: MarkerSuperElementPosition and MarkerSuperElementRigid on this body compute their position, rotation and Jacobians from the weighted sums of the modes over their mesh nodes, which are computed once at Assemble, so that their work per evaluation grows with the number of modes only; False: from the mesh nodes on every evaluation, whose work grows with the number of mesh nodes of the marker times the number of modes; both agree up to round-off; with the best-fit rotation (useAlternativeApproach = 2) of a MarkerSuperElementRigid, the matrix of the polar decomposition is a weighted sum of the modes as well; type: bool

        modeBasis: mode basis, which transforms reduced coordinates to (full) nodal coordinates, written as a single vector :math:`[u_{x,n_0},\,u_{y,n_0},\,u_{z,n_0},\,\ldots,\,u_{x,n_n},\,u_{y,n_n},\,u_{z,n_n}]\tp`; type: array_like

        outputVariableModeBasis: mode basis, which transforms reduced coordinates to output variables per mode and per node; :math:`s_{OV}` is the size of the output variable, e.g., 6 for stress modes (:math:`S_{xx},...,S_{xy}`); type: array_like

        outputVariableTypeModeBasis: this must be the output variable type of the outputVariableModeBasis, e.g. exu.OutputVariableType.Stress

        referencePositions: vector containing the reference positions of all flexible nodes, needed for graphics; type: array_like

        objectIsInitialized: ALWAYS set to False! flag used to correctly initialize all FFRF matrices; as soon as this flag is False, some internal (constant) FFRF matrices are recomputed during Assemble(); type: bool

        mass: total mass [SI:kg] of FFRFreducedOrder object; type: float

        inertia: inertia tensor [SI:kgm:math:`^2`] of rigid body w.r.t. to the reference point of the body; type: array_like

        centerOfMass: local position of center of mass (COM); type: [float,float,float]

        mPsiTildePsi: special FFRFreducedOrder matrix, computed in ObjectFFRFreducedOrderInterface; type: array_like

        mPsiTildePsiTilde: special FFRFreducedOrder matrix, computed in ObjectFFRFreducedOrderInterface; type: array_like

        mPhitTPsi: special FFRFreducedOrder matrix, computed in ObjectFFRFreducedOrderInterface; type: array_like

        mPhitTPsiTilde: special FFRFreducedOrder matrix, computed in ObjectFFRFreducedOrderInterface; type: array_like

        mXRefTildePsi: special FFRFreducedOrder matrix, computed in ObjectFFRFreducedOrderInterface; type: array_like

        mXRefTildePsiTilde: special FFRFreducedOrder matrix, computed in ObjectFFRFreducedOrderInterface; type: array_like

        centerOfMassTilde: tilde matrix from local position of COM; autocomputed during initialization; type: array_like

        physicsMass: DEPRECATED (since 1.12.258, removed in 2031): use mass

        physicsInertia: DEPRECATED (since 1.12.258, removed in 2031): use inertia

        physicsCenterOfMass: DEPRECATED (since 1.12.258, removed in 2031): use centerOfMass

        physicsCenterOfMassTilde: DEPRECATED (since 1.12.258, removed in 2031): use centerOfMassTilde

        visualization: visualization data, see VObjectFFRFreducedOrder

    Notes:
        Object has/provides the following types: ``Body``, ``MultiNoded``, ``SuperElement``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumbers, massMatrixReduced, stiffnessMatrixReduced, dampingMatrixReduced,
         geometricStiffnessMatrices, parametricStiffnessMatrices, parametricStiffnessOffsets,
         parametricStiffnessReferenceSpeed, parametricStiffnessAxis, forceUserFunction,
         massMatrixUserFunction, computeFFRFterms, numericalJacobian, precomputeMarkerModes, modeBasis,
         outputVariableModeBasis, outputVariableTypeModeBasis, referencePositions, objectIsInitialized, mass,
         inertia, centerOfMass, mPsiTildePsi, mPsiTildePsiTilde, mPhitTPsi, mPhitTPsiTilde, mXRefTildePsi,
         mXRefTildePsiTilde, centerOfMassTilde, tempUserFunctionForce, Vshow, Vcolor, VtriangleMesh,
         VfaceColors, VshowNodes,) = range(31744, 31780)

    def __init__(self, name = '', nodeNumbers = [], massMatrixReduced = None, stiffnessMatrixReduced = None, dampingMatrixReduced = None, geometricStiffnessMatrices = [], parametricStiffnessMatrices = [], parametricStiffnessOffsets = [], parametricStiffnessReferenceSpeed = 0., parametricStiffnessAxis = [0,0,1], forceUserFunction: Union[ObjectFFRFreducedOrderForceUserFunction, int] = 0, massMatrixUserFunction: Union[ObjectFFRFreducedOrderMassMatrixUserFunction, int] = 0, computeFFRFterms = True, numericalJacobian = False, precomputeMarkerModes = True, modeBasis = [], outputVariableModeBasis = [], outputVariableTypeModeBasis = 0, referencePositions = [], objectIsInitialized = False, mass = 0., inertia = IIDiagMatrix(rowsColumns=3,value=1), centerOfMass = [0.,0.,0.], mPsiTildePsi = [], mPsiTildePsiTilde = [], mPhitTPsi = [], mPhitTPsiTilde = [], mXRefTildePsi = [], mXRefTildePsiTilde = [], centerOfMassTilde = IIDiagMatrix(rowsColumns=3,value=0), physicsMass = None, physicsInertia = None, physicsCenterOfMass = None, physicsCenterOfMassTilde = None, visualization = None):
        self.name = name
        self.nodeNumbers = copy.copy(nodeNumbers)
        self.massMatrixReduced = massMatrixReduced
        self.stiffnessMatrixReduced = stiffnessMatrixReduced
        self.dampingMatrixReduced = dampingMatrixReduced
        self.geometricStiffnessMatrices = CheckForValidNumpyArray(geometricStiffnessMatrices)
        self.parametricStiffnessMatrices = CheckForValidNumpyArray(parametricStiffnessMatrices)
        self.parametricStiffnessOffsets = CheckForValidNumpyArray(parametricStiffnessOffsets)
        self.parametricStiffnessReferenceSpeed = parametricStiffnessReferenceSpeed
        self.parametricStiffnessAxis = np.array(parametricStiffnessAxis)
        self.forceUserFunction = forceUserFunction
        self.massMatrixUserFunction = massMatrixUserFunction
        self.computeFFRFterms = computeFFRFterms
        self.numericalJacobian = numericalJacobian
        self.precomputeMarkerModes = precomputeMarkerModes
        self.modeBasis = CheckForValidNumpyArray(modeBasis)
        self.outputVariableModeBasis = CheckForValidNumpyArray(outputVariableModeBasis)
        self.outputVariableTypeModeBasis = outputVariableTypeModeBasis
        self.referencePositions = CheckForValidNumpyArray(referencePositions)
        self.objectIsInitialized = objectIsInitialized
        self.mass = mass
        self.inertia = np.array(inertia)
        self.centerOfMass = np.array(centerOfMass)
        self.mPsiTildePsi = CheckForValidNumpyArray(mPsiTildePsi)
        self.mPsiTildePsiTilde = CheckForValidNumpyArray(mPsiTildePsiTilde)
        self.mPhitTPsi = CheckForValidNumpyArray(mPhitTPsi)
        self.mPhitTPsiTilde = CheckForValidNumpyArray(mPhitTPsiTilde)
        self.mXRefTildePsi = CheckForValidNumpyArray(mXRefTildePsi)
        self.mXRefTildePsiTilde = CheckForValidNumpyArray(mXRefTildePsiTilde)
        self.centerOfMassTilde = np.array(centerOfMassTilde)
        self.physicsMass = physicsMass
        self.physicsInertia = physicsInertia
        self.physicsCenterOfMass = physicsCenterOfMass
        self.physicsCenterOfMassTilde = physicsCenterOfMassTilde
        self.visualization = _ItemVisualization(visualization, VObjectFFRFreducedOrder)

    def __iter__(self):
        yield 'objectType', 'FFRFreducedOrder'
        yield 'name', self.name
        yield 'nodeNumbers', self.nodeNumbers
        yield 'massMatrixReduced', self.massMatrixReduced
        yield 'stiffnessMatrixReduced', self.stiffnessMatrixReduced
        yield 'dampingMatrixReduced', self.dampingMatrixReduced
        yield 'geometricStiffnessMatrices', self.geometricStiffnessMatrices
        yield 'parametricStiffnessMatrices', self.parametricStiffnessMatrices
        yield 'parametricStiffnessOffsets', self.parametricStiffnessOffsets
        yield 'parametricStiffnessReferenceSpeed', self.parametricStiffnessReferenceSpeed
        yield 'parametricStiffnessAxis', self.parametricStiffnessAxis
        yield 'forceUserFunction', self.forceUserFunction
        yield 'massMatrixUserFunction', self.massMatrixUserFunction
        yield 'computeFFRFterms', self.computeFFRFterms
        yield 'numericalJacobian', self.numericalJacobian
        yield 'precomputeMarkerModes', self.precomputeMarkerModes
        yield 'modeBasis', self.modeBasis
        yield 'outputVariableModeBasis', self.outputVariableModeBasis
        yield 'outputVariableTypeModeBasis', self.outputVariableTypeModeBasis
        yield 'referencePositions', self.referencePositions
        yield 'objectIsInitialized', self.objectIsInitialized
        yield 'mass', self.mass
        yield 'inertia', self.inertia
        yield 'centerOfMass', self.centerOfMass
        yield 'mPsiTildePsi', self.mPsiTildePsi
        yield 'mPsiTildePsiTilde', self.mPsiTildePsiTilde
        yield 'mPhitTPsi', self.mPhitTPsi
        yield 'mPhitTPsiTilde', self.mPhitTPsiTilde
        yield 'mXRefTildePsi', self.mXRefTildePsi
        yield 'mXRefTildePsiTilde', self.mXRefTildePsiTilde
        yield 'centerOfMassTilde', self.centerOfMassTilde
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]
        yield 'VtriangleMesh', dict(self.visualization)["triangleMesh"]
        yield 'VfaceColors', dict(self.visualization)["faceColors"]
        yield 'VshowNodes', dict(self.visualization)["showNodes"]
        if self.physicsMass is not None:
            yield 'physicsMass', self.physicsMass
        if self.physicsInertia is not None:
            yield 'physicsInertia', self.physicsInertia
        if self.physicsCenterOfMass is not None:
            yield 'physicsCenterOfMass', self.physicsCenterOfMass
        if self.physicsCenterOfMassTilde is not None:
            yield 'physicsCenterOfMassTilde', self.physicsCenterOfMassTilde

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
CMSobject = ObjectFFRFreducedOrder
VCMSobject = VObjectFFRFreducedOrder

class VObjectANCFCable:
    """Visualization data for ObjectANCFCable.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; note that all quantities are computed at the beam centerline, even if drawn on surface of cylinder of beam; this effects, e.g., Displacement or Velocity, which is drawn constant over cross section; type: bool

        radius: if radius==0, only the centerline is drawn; else, a cylinder with radius is drawn; circumferential tiling follows general.cylinderTiling and beam axis tiling follows bodies.beams.axialTiling; type: float

        color: RGBA color of the object; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, radius = 0., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.radius = radius
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'radius', self.radius
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectANCFCable:
    r"""A 3D cable finite element using 2 nodes of type NodePointSlope1.
    
    The localPosition of the beam with length :math:`L`=length and height :math:`h` ranges in :math:`X`-direction in range :math:`[0, L]` and in :math:`Y`-direction in range :math:`[-h/2,h/2]` (which is in fact not needed in the EOM). For description see ObjectANCFCable2D, which is almost identical to 3D case. NOTE: this element does not include torsion, therfore a torque cannot be applied along the local x-axis.
    
    Args:
        name: objects's unique name; type: str

        length: [SI:m] reference length of beam; such that the total volume (e.g. for volume load) gives :math:`\rho A L`; must be positive; type: float

        massPerLength: [SI:kg/m] mass per length of beam; type: float

        bendingStiffness: [SI:Nm:math:`^2`] bending stiffness of beam; the bending moment is :math:`m = EI (\kappa - \kappa_0)`, in which :math:`\kappa` is the material measure of curvature; type: float

        axialStiffness: [SI:N] axial stiffness of beam; the axial force is :math:`f_{ax} = EA (\varepsilon -\varepsilon_0)`, in which :math:`\varepsilon = |\rv^\prime|-1` is the axial strain; type: float

        bendingDamping: [SI:Nm:math:`^2`/s] bending damping of beam ; the additional virtual work due to damping is :math:`\delta W_{\dot \kappa} = \int_0^L \dot \kappa \delta \kappa dx`; type: float

        axialDamping: [SI:N/s] axial damping of beam; the additional virtual work due to damping is :math:`\delta W_{\dot\varepsilon} = \int_0^L \dot \varepsilon \delta \varepsilon dx`; type: float

        referenceAxialStrain: [SI:1] reference axial strain of beam (pre-deformation) of beam; without external loading the beam will statically keep the reference axial strain value; type: float

        strainIsRelativeToReference: if set to 1., a pre-deformed reference configuration is considered as the stressless state; if set to 0., the straight configuration plus the values of :math:`\varepsilon_0` and :math:`\kappa_0` serve as a reference geometry; allows also values between 0. and 1.; type: float

        nodeNumbers: two node numbers ANCF cable element; type: NodeIndex2

        useReducedOrderIntegration: 0/false: use Gauss order 9 integration for virtual work of axial forces, order 5 for virtual work of bending moments; 1/true: use Gauss order 7 integration for virtual work of axial forces, order 3 for virtual work of bending moments

        sectionData: a BeamSection which gives massPerLength, bendingStiffness, axialStiffness, bendingDamping, axialDamping; either the section or these parameters, which then default to None, meaning their defaults; type: BeamSection

        physicsLength: DEPRECATED (since 1.12.258, removed in 2031): use length

        physicsMassPerLength: DEPRECATED (since 1.12.258, removed in 2031): use massPerLength

        physicsBendingStiffness: DEPRECATED (since 1.12.258, removed in 2031): use bendingStiffness

        physicsAxialStiffness: DEPRECATED (since 1.12.258, removed in 2031): use axialStiffness

        physicsBendingDamping: DEPRECATED (since 1.12.258, removed in 2031): use bendingDamping

        physicsAxialDamping: DEPRECATED (since 1.12.258, removed in 2031): use axialDamping

        physicsReferenceAxialStrain: DEPRECATED (since 1.12.258, removed in 2031): use referenceAxialStrain

        visualization: visualization data, see VObjectANCFCable

    Notes:
        Object has/provides the following types: ``Body``, ``MultiNoded``

        Requested Node type: ``Position``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, length, massPerLength, bendingStiffness, axialStiffness, bendingDamping, axialDamping,
         referenceAxialStrain, strainIsRelativeToReference, nodeNumbers, useReducedOrderIntegration, Vshow,
         Vradius, Vcolor,) = range(32768, 32782)

    _sectionParameters = ('massPerLength', 'bendingStiffness', 'axialStiffness', 'bendingDamping', 'axialDamping',)

    def __init__(self, name = '', length = 0., massPerLength = None, bendingStiffness = None, axialStiffness = None, bendingDamping = None, axialDamping = None, referenceAxialStrain = 0., strainIsRelativeToReference = 0., nodeNumbers = [exudyn.InvalidIndex(), exudyn.InvalidIndex()], useReducedOrderIntegration = 0, sectionData = None, physicsLength = None, physicsMassPerLength = None, physicsBendingStiffness = None, physicsAxialStiffness = None, physicsBendingDamping = None, physicsAxialDamping = None, physicsReferenceAxialStrain = None, visualization = None):
        (massPerLength, bendingStiffness, axialStiffness, bendingDamping, axialDamping) = _ParametersFromSection('ObjectANCFCable', sectionData, [('massPerLength', massPerLength, 0., ['massPerLength']), ('bendingStiffness', bendingStiffness, 0., ['stiffnessMatrix[4][4]', 'stiffnessMatrix[5][5]']), ('axialStiffness', axialStiffness, 0., ['stiffnessMatrix[0][0]']), ('bendingDamping', bendingDamping, 0., ['dampingMatrix[4][4]', 'dampingMatrix[5][5]']), ('axialDamping', axialDamping, 0., ['dampingMatrix[0][0]'])], [('physicsMassPerLength', physicsMassPerLength), ('physicsBendingStiffness', physicsBendingStiffness), ('physicsAxialStiffness', physicsAxialStiffness), ('physicsBendingDamping', physicsBendingDamping), ('physicsAxialDamping', physicsAxialDamping)])
        self.name = name
        self.length = length
        self.massPerLength = massPerLength
        self.bendingStiffness = bendingStiffness
        self.axialStiffness = axialStiffness
        self.bendingDamping = bendingDamping
        self.axialDamping = axialDamping
        self.referenceAxialStrain = referenceAxialStrain
        self.strainIsRelativeToReference = strainIsRelativeToReference
        self.nodeNumbers = copy.copy(nodeNumbers)
        self.useReducedOrderIntegration = useReducedOrderIntegration
        self.physicsLength = physicsLength
        self.physicsMassPerLength = physicsMassPerLength
        self.physicsBendingStiffness = physicsBendingStiffness
        self.physicsAxialStiffness = physicsAxialStiffness
        self.physicsBendingDamping = physicsBendingDamping
        self.physicsAxialDamping = physicsAxialDamping
        self.physicsReferenceAxialStrain = physicsReferenceAxialStrain
        self.visualization = _ItemVisualization(visualization, VObjectANCFCable)

    def __iter__(self):
        yield 'objectType', 'ANCFCable'
        yield 'name', self.name
        yield 'length', self.length
        yield 'massPerLength', self.massPerLength
        yield 'bendingStiffness', self.bendingStiffness
        yield 'axialStiffness', self.axialStiffness
        yield 'bendingDamping', self.bendingDamping
        yield 'axialDamping', self.axialDamping
        yield 'referenceAxialStrain', self.referenceAxialStrain
        yield 'strainIsRelativeToReference', self.strainIsRelativeToReference
        yield 'nodeNumbers', self.nodeNumbers
        yield 'useReducedOrderIntegration', self.useReducedOrderIntegration
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vradius', dict(self.visualization)["radius"]
        yield 'Vcolor', dict(self.visualization)["color"]
        if self.physicsLength is not None:
            yield 'physicsLength', self.physicsLength
        if self.physicsMassPerLength is not None:
            yield 'physicsMassPerLength', self.physicsMassPerLength
        if self.physicsBendingStiffness is not None:
            yield 'physicsBendingStiffness', self.physicsBendingStiffness
        if self.physicsAxialStiffness is not None:
            yield 'physicsAxialStiffness', self.physicsAxialStiffness
        if self.physicsBendingDamping is not None:
            yield 'physicsBendingDamping', self.physicsBendingDamping
        if self.physicsAxialDamping is not None:
            yield 'physicsAxialDamping', self.physicsAxialDamping
        if self.physicsReferenceAxialStrain is not None:
            yield 'physicsReferenceAxialStrain', self.physicsReferenceAxialStrain

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
Cable = ObjectANCFCable
VCable = VObjectANCFCable

class VObjectANCFCable2D:
    """Visualization data for ObjectANCFCable2D.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawHeight: if beam is drawn with rectangular shape, this is the drawing height; type: float

        color: RGBA color of the object; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawHeight = 0., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawHeight = drawHeight
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawHeight', self.drawHeight
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectANCFCable2D:
    r"""A 2D cable finite element using 2 nodes of type NodePoint2DSlope1.
    
    The localPosition of the beam with length :math:`L`=length and height :math:`h` ranges in :math:`X`-direction in range :math:`[0, L]` and in :math:`Y`-direction in range :math:`[-h/2,h/2]` (which is in fact not needed in the EOM).
    
    Args:
        name: objects's unique name; type: str

        length: [SI:m] reference length of beam; such that the total volume (e.g. for volume load) gives :math:`\rho A L`; must be positive; type: float

        massPerLength: [SI:kg/m] mass per length of beam; type: float

        bendingStiffness: [SI:Nm:math:`^2`] bending stiffness of beam; the bending moment is :math:`m = EI (\kappa - \kappa_0)`, in which :math:`\kappa` is the material measure of curvature; type: float

        axialStiffness: [SI:N] axial stiffness of beam; the axial force is :math:`f_{ax} = EA (\varepsilon -\varepsilon_0)`, in which :math:`\varepsilon = |\rv^\prime|-1` is the axial strain; type: float

        bendingDamping: [SI:Nm:math:`^2`/s] bending damping of beam ; the additional virtual work due to damping is :math:`\delta W_{\dot \kappa} = \int_0^L \dot \kappa \delta \kappa dx`; type: float

        axialDamping: [SI:N/s] axial damping of beam; the additional virtual work due to damping is :math:`\delta W_{\dot\varepsilon} = \int_0^L \dot \varepsilon \delta \varepsilon dx`; type: float

        referenceAxialStrain: [SI:1] reference axial strain of beam (pre-deformation) of beam; without external loading the beam will statically keep the reference axial strain value; type: float

        referenceCurvature: [SI:1/m] reference curvature of beam (pre-deformation) of beam; without external loading the beam will statically keep the reference curvature value; type: float

        strainIsRelativeToReference: if set to 1., a pre-deformed reference configuration is considered as the stressless state; if set to 0., the straight configuration plus the values of :math:`\varepsilon_0` and :math:`\kappa_0` serve as a reference geometry; allows also values between 0. and 1.; type: float

        nodeNumbers: two node numbers ANCF cable element; type: NodeIndex2

        useReducedOrderIntegration: 0/false: use Gauss order 9 integration for virtual work of axial forces, order 5 for virtual work of bending moments; 1/True: use Gauss order 7 integration for virtual work of axial forces, order 3 for virtual work of bending moments; 2: use mixed Lobatto/Gauss integration with exceptional quality of axial strain, however, spurious (hourglass) modes may occur!

        axialForceUserFunction: A Python function which defines the (nonlinear relations) of local strains (including axial strain and bending strain) as well as time derivatives to the local axial force; see description below; type: ObjectANCFCable2DAxialForceUserFunction

        bendingMomentUserFunction: A Python function which defines the (nonlinear relations) of local strains (including axial strain and bending strain) as well as time derivatives to the local bending moment; see description below; type: ObjectANCFCable2DBendingMomentUserFunction

        sectionData: a BeamSection which gives massPerLength, bendingStiffness, axialStiffness, bendingDamping, axialDamping; either the section or these parameters, which then default to None, meaning their defaults; type: BeamSection

        physicsLength: DEPRECATED (since 1.12.258, removed in 2031): use length

        physicsMassPerLength: DEPRECATED (since 1.12.258, removed in 2031): use massPerLength

        physicsBendingStiffness: DEPRECATED (since 1.12.258, removed in 2031): use bendingStiffness

        physicsAxialStiffness: DEPRECATED (since 1.12.258, removed in 2031): use axialStiffness

        physicsBendingDamping: DEPRECATED (since 1.12.258, removed in 2031): use bendingDamping

        physicsAxialDamping: DEPRECATED (since 1.12.258, removed in 2031): use axialDamping

        physicsReferenceAxialStrain: DEPRECATED (since 1.12.258, removed in 2031): use referenceAxialStrain

        physicsReferenceCurvature: DEPRECATED (since 1.12.258, removed in 2031): use referenceCurvature

        visualization: visualization data, see VObjectANCFCable2D

    Notes:
        Requested Node type: ``Position2D`` + ``Orientation2D`` + ``Point2DSlope1`` + ``Position`` + ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, length, massPerLength, bendingStiffness, axialStiffness, bendingDamping, axialDamping,
         referenceAxialStrain, referenceCurvature, strainIsRelativeToReference, nodeNumbers,
         useReducedOrderIntegration, axialForceUserFunction, bendingMomentUserFunction, Vshow, VdrawHeight,
         Vcolor,) = range(33792, 33809)

    _sectionParameters = ('massPerLength', 'bendingStiffness', 'axialStiffness', 'bendingDamping', 'axialDamping',)

    def __init__(self, name = '', length = 0., massPerLength = None, bendingStiffness = None, axialStiffness = None, bendingDamping = None, axialDamping = None, referenceAxialStrain = 0., referenceCurvature = 0., strainIsRelativeToReference = 0., nodeNumbers = [exudyn.InvalidIndex(), exudyn.InvalidIndex()], useReducedOrderIntegration = 0, axialForceUserFunction: Union[ObjectANCFCable2DAxialForceUserFunction, int] = 0, bendingMomentUserFunction: Union[ObjectANCFCable2DBendingMomentUserFunction, int] = 0, sectionData = None, physicsLength = None, physicsMassPerLength = None, physicsBendingStiffness = None, physicsAxialStiffness = None, physicsBendingDamping = None, physicsAxialDamping = None, physicsReferenceAxialStrain = None, physicsReferenceCurvature = None, visualization = None):
        (massPerLength, bendingStiffness, axialStiffness, bendingDamping, axialDamping) = _ParametersFromSection('ObjectANCFCable2D', sectionData, [('massPerLength', massPerLength, 0., ['massPerLength']), ('bendingStiffness', bendingStiffness, 0., ['stiffnessMatrix[5][5]']), ('axialStiffness', axialStiffness, 0., ['stiffnessMatrix[0][0]']), ('bendingDamping', bendingDamping, 0., ['dampingMatrix[5][5]']), ('axialDamping', axialDamping, 0., ['dampingMatrix[0][0]'])], [('physicsMassPerLength', physicsMassPerLength), ('physicsBendingStiffness', physicsBendingStiffness), ('physicsAxialStiffness', physicsAxialStiffness), ('physicsBendingDamping', physicsBendingDamping), ('physicsAxialDamping', physicsAxialDamping)])
        self.name = name
        self.length = length
        self.massPerLength = massPerLength
        self.bendingStiffness = bendingStiffness
        self.axialStiffness = axialStiffness
        self.bendingDamping = bendingDamping
        self.axialDamping = axialDamping
        self.referenceAxialStrain = referenceAxialStrain
        self.referenceCurvature = referenceCurvature
        self.strainIsRelativeToReference = strainIsRelativeToReference
        self.nodeNumbers = copy.copy(nodeNumbers)
        self.useReducedOrderIntegration = useReducedOrderIntegration
        self.axialForceUserFunction = axialForceUserFunction
        self.bendingMomentUserFunction = bendingMomentUserFunction
        self.physicsLength = physicsLength
        self.physicsMassPerLength = physicsMassPerLength
        self.physicsBendingStiffness = physicsBendingStiffness
        self.physicsAxialStiffness = physicsAxialStiffness
        self.physicsBendingDamping = physicsBendingDamping
        self.physicsAxialDamping = physicsAxialDamping
        self.physicsReferenceAxialStrain = physicsReferenceAxialStrain
        self.physicsReferenceCurvature = physicsReferenceCurvature
        self.visualization = _ItemVisualization(visualization, VObjectANCFCable2D)

    def __iter__(self):
        yield 'objectType', 'ANCFCable2D'
        yield 'name', self.name
        yield 'length', self.length
        yield 'massPerLength', self.massPerLength
        yield 'bendingStiffness', self.bendingStiffness
        yield 'axialStiffness', self.axialStiffness
        yield 'bendingDamping', self.bendingDamping
        yield 'axialDamping', self.axialDamping
        yield 'referenceAxialStrain', self.referenceAxialStrain
        yield 'referenceCurvature', self.referenceCurvature
        yield 'strainIsRelativeToReference', self.strainIsRelativeToReference
        yield 'nodeNumbers', self.nodeNumbers
        yield 'useReducedOrderIntegration', self.useReducedOrderIntegration
        yield 'axialForceUserFunction', self.axialForceUserFunction
        yield 'bendingMomentUserFunction', self.bendingMomentUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawHeight', dict(self.visualization)["drawHeight"]
        yield 'Vcolor', dict(self.visualization)["color"]
        if self.physicsLength is not None:
            yield 'physicsLength', self.physicsLength
        if self.physicsMassPerLength is not None:
            yield 'physicsMassPerLength', self.physicsMassPerLength
        if self.physicsBendingStiffness is not None:
            yield 'physicsBendingStiffness', self.physicsBendingStiffness
        if self.physicsAxialStiffness is not None:
            yield 'physicsAxialStiffness', self.physicsAxialStiffness
        if self.physicsBendingDamping is not None:
            yield 'physicsBendingDamping', self.physicsBendingDamping
        if self.physicsAxialDamping is not None:
            yield 'physicsAxialDamping', self.physicsAxialDamping
        if self.physicsReferenceAxialStrain is not None:
            yield 'physicsReferenceAxialStrain', self.physicsReferenceAxialStrain
        if self.physicsReferenceCurvature is not None:
            yield 'physicsReferenceCurvature', self.physicsReferenceCurvature

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
Cable2D = ObjectANCFCable2D
VCable2D = VObjectANCFCable2D

class VObjectALEANCFCable2D:
    """Visualization data for ObjectALEANCFCable2D.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawHeight: if beam is drawn with rectangular shape, this is the drawing height; type: float

        color: RGBA color of the object; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawHeight = 0., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawHeight = drawHeight
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawHeight', self.drawHeight
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectALEANCFCable2D:
    r"""A 2D cable finite element using 2 nodes of type NodePoint2DSlope1 and a axially moving coordinate of type NodeGenericODE2, which adds additional (redundant) motion in axial direction of the beam.
    
    This allows modeling pipes but also axially moving beams. The localPosition of the beam with length :math:`L`=length and height :math:`h` ranges in :math:`X`-direction in range :math:`[0, L]` and in :math:`Y`-direction in range :math:`[-h/2,h/2]` (which is in fact not needed in the EOM).
    
    Args:
        name: objects's unique name; type: str

        length: [SI:m] reference length of beam; such that the total volume (e.g. for volume load) gives :math:`\rho A L`; must be positive; type: float

        massPerLength: [SI:kg/m] total mass per length of beam (including axially moving parts / fluid); type: float

        movingMassFactor: this factor denotes the amount of :math:`\rho A` which is moving; movingMassFactor=1 means, that all mass is moving; movingMassFactor=0 means, that no mass is moving; factor can be used to simulate e.g. pipe conveying fluid, in which :math:`\rho A` is the mass of the pipe+fluid, while :math:`movingMassFactor \cdot \rho A` is the mass per unit length of the fluid; type: float

        bendingStiffness: [SI:Nm:math:`^2`] bending stiffness of beam; the bending moment is :math:`m = EI (\kappa - \kappa_0)`, in which :math:`\kappa` is the material measure of curvature; type: float

        axialStiffness: [SI:N] axial stiffness of beam; the axial force is :math:`f_{ax} = EA (\varepsilon -\varepsilon_0)`, in which :math:`\varepsilon = |\rv^\prime|-1` is the axial strain; type: float

        bendingDamping: [SI:Nm:math:`^2`/s] bending damping of beam ; the additional virtual work due to damping is :math:`\delta W_{\dot \kappa} = \int_0^L \dot \kappa \delta \kappa dx`; type: float

        axialDamping: [SI:N/s] axial damping of beam; the additional virtual work due to damping is :math:`\delta W_{\dot\varepsilon} = \int_0^L \dot \varepsilon \delta \varepsilon dx`; type: float

        referenceAxialStrain: [SI:1] reference axial strain of beam (pre-deformation) of beam; without external loading the beam will statically keep the reference axial strain value; type: float

        referenceCurvature: [SI:1/m] reference curvature of beam (pre-deformation) of beam; without external loading the beam will statically keep the reference curvature value; type: float

        useCouplingTerms: true: correct case, where all coupling terms due to moving mass are respected; false: only include constant mass for ALE node coordinate, but deactivate other coupling terms (behaves like ANCFCable2D then); type: bool

        addALEvariation: true: correct case, where additional terms related to variation of strain and curvature are added; type: bool

        nodeNumbers: two node numbers ANCF cable element, third node=ALE GenericODE2 node; type: NodeIndex3

        useReducedOrderIntegration: 0/false: use Gauss order 9 integration for virtual work of axial forces, order 5 for virtual work of bending moments; 1/true: use Gauss order 7 integration for virtual work of axial forces, order 3 for virtual work of bending moments

        strainIsRelativeToReference: if set to 1., a pre-deformed reference configuration is considered as the stressless state; if set to 0., the straight configuration plus the values of :math:`\varepsilon_0` and :math:`\kappa_0` serve as a reference geometry; allows also values between 0. and 1.; type: float

        sectionData: a BeamSection which gives massPerLength, bendingStiffness, axialStiffness, bendingDamping, axialDamping; either the section or these parameters, which then default to None, meaning their defaults; type: BeamSection

        physicsLength: DEPRECATED (since 1.12.258, removed in 2031): use length

        physicsMassPerLength: DEPRECATED (since 1.12.258, removed in 2031): use massPerLength

        physicsMovingMassFactor: DEPRECATED (since 1.12.258, removed in 2031): use movingMassFactor

        physicsBendingStiffness: DEPRECATED (since 1.12.258, removed in 2031): use bendingStiffness

        physicsAxialStiffness: DEPRECATED (since 1.12.258, removed in 2031): use axialStiffness

        physicsBendingDamping: DEPRECATED (since 1.12.258, removed in 2031): use bendingDamping

        physicsAxialDamping: DEPRECATED (since 1.12.258, removed in 2031): use axialDamping

        physicsReferenceAxialStrain: DEPRECATED (since 1.12.258, removed in 2031): use referenceAxialStrain

        physicsReferenceCurvature: DEPRECATED (since 1.12.258, removed in 2031): use referenceCurvature

        physicsUseCouplingTerms: DEPRECATED (since 1.12.258, removed in 2031): use useCouplingTerms

        physicsAddALEvariation: DEPRECATED (since 1.12.258, removed in 2031): use addALEvariation

        visualization: visualization data, see VObjectALEANCFCable2D

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, length, massPerLength, movingMassFactor, bendingStiffness, axialStiffness, bendingDamping,
         axialDamping, referenceAxialStrain, referenceCurvature, useCouplingTerms, addALEvariation,
         nodeNumbers, useReducedOrderIntegration, strainIsRelativeToReference, Vshow, VdrawHeight, Vcolor,) = range(34816, 34834)

    _sectionParameters = ('massPerLength', 'bendingStiffness', 'axialStiffness', 'bendingDamping', 'axialDamping',)

    def __init__(self, name = '', length = 0., massPerLength = None, movingMassFactor = 1., bendingStiffness = None, axialStiffness = None, bendingDamping = None, axialDamping = None, referenceAxialStrain = 0., referenceCurvature = 0., useCouplingTerms = True, addALEvariation = True, nodeNumbers = [exudyn.InvalidIndex(), exudyn.InvalidIndex(), exudyn.InvalidIndex()], useReducedOrderIntegration = 0, strainIsRelativeToReference = 0., sectionData = None, physicsLength = None, physicsMassPerLength = None, physicsMovingMassFactor = None, physicsBendingStiffness = None, physicsAxialStiffness = None, physicsBendingDamping = None, physicsAxialDamping = None, physicsReferenceAxialStrain = None, physicsReferenceCurvature = None, physicsUseCouplingTerms = None, physicsAddALEvariation = None, visualization = None):
        (massPerLength, bendingStiffness, axialStiffness, bendingDamping, axialDamping) = _ParametersFromSection('ObjectALEANCFCable2D', sectionData, [('massPerLength', massPerLength, 0., ['massPerLength']), ('bendingStiffness', bendingStiffness, 0., ['stiffnessMatrix[5][5]']), ('axialStiffness', axialStiffness, 0., ['stiffnessMatrix[0][0]']), ('bendingDamping', bendingDamping, 0., ['dampingMatrix[5][5]']), ('axialDamping', axialDamping, 0., ['dampingMatrix[0][0]'])], [('physicsMassPerLength', physicsMassPerLength), ('physicsBendingStiffness', physicsBendingStiffness), ('physicsAxialStiffness', physicsAxialStiffness), ('physicsBendingDamping', physicsBendingDamping), ('physicsAxialDamping', physicsAxialDamping)])
        self.name = name
        self.length = length
        self.massPerLength = massPerLength
        self.movingMassFactor = movingMassFactor
        self.bendingStiffness = bendingStiffness
        self.axialStiffness = axialStiffness
        self.bendingDamping = bendingDamping
        self.axialDamping = axialDamping
        self.referenceAxialStrain = referenceAxialStrain
        self.referenceCurvature = referenceCurvature
        self.useCouplingTerms = useCouplingTerms
        self.addALEvariation = addALEvariation
        self.nodeNumbers = copy.copy(nodeNumbers)
        self.useReducedOrderIntegration = useReducedOrderIntegration
        self.strainIsRelativeToReference = strainIsRelativeToReference
        self.physicsLength = physicsLength
        self.physicsMassPerLength = physicsMassPerLength
        self.physicsMovingMassFactor = physicsMovingMassFactor
        self.physicsBendingStiffness = physicsBendingStiffness
        self.physicsAxialStiffness = physicsAxialStiffness
        self.physicsBendingDamping = physicsBendingDamping
        self.physicsAxialDamping = physicsAxialDamping
        self.physicsReferenceAxialStrain = physicsReferenceAxialStrain
        self.physicsReferenceCurvature = physicsReferenceCurvature
        self.physicsUseCouplingTerms = physicsUseCouplingTerms
        self.physicsAddALEvariation = physicsAddALEvariation
        self.visualization = _ItemVisualization(visualization, VObjectALEANCFCable2D)

    def __iter__(self):
        yield 'objectType', 'ALEANCFCable2D'
        yield 'name', self.name
        yield 'length', self.length
        yield 'massPerLength', self.massPerLength
        yield 'movingMassFactor', self.movingMassFactor
        yield 'bendingStiffness', self.bendingStiffness
        yield 'axialStiffness', self.axialStiffness
        yield 'bendingDamping', self.bendingDamping
        yield 'axialDamping', self.axialDamping
        yield 'referenceAxialStrain', self.referenceAxialStrain
        yield 'referenceCurvature', self.referenceCurvature
        yield 'useCouplingTerms', self.useCouplingTerms
        yield 'addALEvariation', self.addALEvariation
        yield 'nodeNumbers', self.nodeNumbers
        yield 'useReducedOrderIntegration', self.useReducedOrderIntegration
        yield 'strainIsRelativeToReference', self.strainIsRelativeToReference
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawHeight', dict(self.visualization)["drawHeight"]
        yield 'Vcolor', dict(self.visualization)["color"]
        if self.physicsLength is not None:
            yield 'physicsLength', self.physicsLength
        if self.physicsMassPerLength is not None:
            yield 'physicsMassPerLength', self.physicsMassPerLength
        if self.physicsMovingMassFactor is not None:
            yield 'physicsMovingMassFactor', self.physicsMovingMassFactor
        if self.physicsBendingStiffness is not None:
            yield 'physicsBendingStiffness', self.physicsBendingStiffness
        if self.physicsAxialStiffness is not None:
            yield 'physicsAxialStiffness', self.physicsAxialStiffness
        if self.physicsBendingDamping is not None:
            yield 'physicsBendingDamping', self.physicsBendingDamping
        if self.physicsAxialDamping is not None:
            yield 'physicsAxialDamping', self.physicsAxialDamping
        if self.physicsReferenceAxialStrain is not None:
            yield 'physicsReferenceAxialStrain', self.physicsReferenceAxialStrain
        if self.physicsReferenceCurvature is not None:
            yield 'physicsReferenceCurvature', self.physicsReferenceCurvature
        if self.physicsUseCouplingTerms is not None:
            yield 'physicsUseCouplingTerms', self.physicsUseCouplingTerms
        if self.physicsAddALEvariation is not None:
            yield 'physicsAddALEvariation', self.physicsAddALEvariation

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
ALECable2D = ObjectALEANCFCable2D
VALECable2D = VObjectALEANCFCable2D

class VObjectANCFBeam:
    """Visualization data for ObjectANCFBeam.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; geometry is defined by sectionGeometry; type: bool

        sectionGeometry: the shape of the cross section for drawing, a BeamSectionGeometry

        color: RGBA color of the object; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, sectionGeometry = exudyn.BeamSectionGeometry(), color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.sectionGeometry = sectionGeometry
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'sectionGeometry', self.sectionGeometry
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectANCFBeam:
    r"""A 3D beam finite element based on the absolute nodal coordinate formulation, using two nodes (linear) or three nodes (quadratic).
    
    The localPosition :math:`x` of the beam ranges from :math:`-L/2` (at node 0) to :math:`L/2` (at the last node); the middle node of the quadratic element is at :math:`x = 0`. The axial coordinate is :math:`x` (first coordinate) and the cross section is spanned by local :math:`y`/:math:`z` axes; assuming dimensions :math:`w_y` and :math:`w_z` in cross section, the local position range is :math:`\in [[-L/2,L/2],\, [-wy/2,wy/2],\, [-wz/2,wz/2] ]`.
    
    Args:
        name: objects's unique name; type: str

        nodeNumbers: two node numbers (linear element) or three node numbers, left, middle and right (quadratic element); type: ArrayNodeIndex

        length: [SI:m] reference length of beam; such that the total volume (e.g. for volume load) gives :math:`\rho A L`; must be positive; type: float

        sectionData: the mass, inertia, stiffness and damping of the beam section, a BeamSection

        crossSectionPenaltyFactor: [SI:1] additional penalty factors for cross section deformation, which are in total :math:`k_{cs} = [f_{yy}\cdot EA,\, f_{zz}\cdot EA,\, f_{yz}\cdot (GA_y+GA_z)]\tp`; type: [float,float,float]

        crossSectionDamping: [SI:1] viscous damping according to penalty factors for cross section deformation; the damping is relative to the stiffness and should be thus usually much smaller than 1; the viscous damping factors read  :math:`d_{cs} = [d_{fyy}\cdot EA,\, d_{fzz}\cdot EA,\, d_{fyz}\cdot (GA_y+GA_z)]\tp`; type: [float,float,float]

        referenceAxialShearStrain: [SI:1] reference axial and shear strains, constant in the element: the strains without stress, which the beam keeps without loads; e.g. a thermal or piezoelectric elongation; type: [float,float,float]

        referenceTwistCurvature: [SI:1/m] reference twist and curvatures, constant in the element: a precurved or pretwisted beam, or the curvature of a heated bimetal or of a piezo layer; type: [float,float,float]

        strainIsRelativeToReference: 1: the reference configuration of the nodes is the stress-free state (to which the reference strains and curvatures add); 0: the straight beam with unit cross section vectors is; values between 0 and 1 blend the two; type: float

        physicsLength: DEPRECATED (since 1.12.258, removed in 2031): use length

        visualization: visualization data, see VObjectANCFBeam

    Notes:
        Object has/provides the following types: ``Body``, ``MultiNoded``

        Requested Node type: ``Position`` + ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumbers, length, sectionData, crossSectionPenaltyFactor, crossSectionDamping,
         referenceAxialShearStrain, referenceTwistCurvature, strainIsRelativeToReference, Vshow,
         VsectionGeometry, Vcolor,) = range(35840, 35852)

    def __init__(self, name = '', nodeNumbers = [], length = 0., sectionData = exudyn.BeamSection(), crossSectionPenaltyFactor = [1.,1.,1.], crossSectionDamping = [0.,0.,0.], referenceAxialShearStrain = [0.,0.,0.], referenceTwistCurvature = [0.,0.,0.], strainIsRelativeToReference = 0., physicsLength = None, visualization = None):
        self.name = name
        self.nodeNumbers = copy.copy(nodeNumbers)
        self.length = length
        self.sectionData = sectionData
        self.crossSectionPenaltyFactor = np.array(crossSectionPenaltyFactor)
        self.crossSectionDamping = np.array(crossSectionDamping)
        self.referenceAxialShearStrain = np.array(referenceAxialShearStrain)
        self.referenceTwistCurvature = np.array(referenceTwistCurvature)
        self.strainIsRelativeToReference = strainIsRelativeToReference
        self.physicsLength = physicsLength
        self.visualization = _ItemVisualization(visualization, VObjectANCFBeam)

    def __iter__(self):
        yield 'objectType', 'ANCFBeam'
        yield 'name', self.name
        yield 'nodeNumbers', self.nodeNumbers
        yield 'length', self.length
        yield 'sectionData', self.sectionData
        yield 'crossSectionPenaltyFactor', self.crossSectionPenaltyFactor
        yield 'crossSectionDamping', self.crossSectionDamping
        yield 'referenceAxialShearStrain', self.referenceAxialShearStrain
        yield 'referenceTwistCurvature', self.referenceTwistCurvature
        yield 'strainIsRelativeToReference', self.strainIsRelativeToReference
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VsectionGeometry', dict(self.visualization)["sectionGeometry"]
        yield 'Vcolor', dict(self.visualization)["color"]
        if self.physicsLength is not None:
            yield 'physicsLength', self.physicsLength

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
ANCFBeam = ObjectANCFBeam
VANCFBeam = VObjectANCFBeam

class VObjectBeamGeometricallyExact2D:
    """Visualization data for ObjectBeamGeometricallyExact2D.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawHeight: if beam is drawn with rectangular shape, this is the drawing height; type: float

        color: RGBA color of the object; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawHeight = 0., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawHeight = drawHeight
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawHeight', self.drawHeight
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectBeamGeometricallyExact2D:
    r"""A 2D geometrically exact beam finite element, using 2 or 3 nodes of type NodeRigidBody2D.
    
    Note that the orientation of the nodes need to follow the cross section orientation in case that includeReferenceRotations=True; e.g., an angle 0 represents the cross section aligned with the :math:`y`-axis, while and angle :math:`\pi/2` means that the cross section points in negative :math:`x`-direction. Pre-curvature can be included with referenceCurvature and axial pre-stress can be considered by using a length different from the reference configuration of the nodes. The localPosition of the beam with length :math:`L`=length and height :math:`h` ranges in :math:`X`-direction in range :math:`[-L/2, L/2]` and in :math:`Y`-direction in range :math:`[-h/2,h/2]` (which is in fact not needed in the EOM).
    
    Args:
        name: objects's unique name; type: str

        nodeNumbers: two node numbers for beam element; type: ArrayNodeIndex

        length: [SI:m] reference length of beam; such that the total volume (e.g. for volume load) gives :math:`\rho A L`; must be positive; type: float

        massPerLength: [SI:kg/m] mass per length of beam; type: float

        crossSectionInertia: [SI:kg m] cross section mass moment of inertia; inertia acting against rotation of cross section; with 0 the rotation coordinates have no mass, which the explicit solvers and ComputeODE2Eigenvalues cannot handle; type: float

        bendingStiffness: [SI:Nm:math:`^2`] bending stiffness of beam; the bending moment is :math:`m = EI (\kappa - \kappa_0)`, in which :math:`\kappa` is the material measure of curvature; type: float

        axialStiffness: [SI:N] axial stiffness of beam; the axial force is :math:`f_{ax} = EA (\varepsilon -\varepsilon_0)`, in which :math:`\varepsilon` is the axial strain; type: float

        shearStiffness: [SI:N] effective shear stiffness of beam, including stiffness correction; type: float

        bendingDamping: [SI:Nm:math:`^2`/s] viscous damping of bending deformation; the additional virtual work due to damping is :math:`\delta W_{\dot \kappa} = \int_0^L \dot \kappa \delta \kappa dx`; type: float

        axialDamping: [SI:N/s] viscous damping of axial deformation; type: float

        shearDamping: [SI:N/s] viscous damping of shear deformation; type: float

        referenceCurvature: [SI:1/m] reference curvature of beam (pre-deformation) of beam; type: float

        includeReferenceRotations: if True, rotation of the cross section at the nodes includes node reference rotations (within referenceCoordinates of NodeRigidBody2D), which are used for the computation of bending strains (this means that a pre-curved beam is stress-free); if False, the reference rotation of the cross section is orthogonal to the reference slope vector. This allows to easily share nodes among several beams with different reference cross section orientation (i.e., only the change of rotation counts).; type: bool

        sectionData: a BeamSection which gives massPerLength, crossSectionInertia, bendingStiffness, axialStiffness, shearStiffness, bendingDamping, axialDamping, shearDamping; either the section or these parameters, which then default to None, meaning their defaults; type: BeamSection

        physicsLength: DEPRECATED (since 1.12.258, removed in 2031): use length

        physicsMassPerLength: DEPRECATED (since 1.12.258, removed in 2031): use massPerLength

        physicsCrossSectionInertia: DEPRECATED (since 1.12.258, removed in 2031): use crossSectionInertia

        physicsBendingStiffness: DEPRECATED (since 1.12.258, removed in 2031): use bendingStiffness

        physicsAxialStiffness: DEPRECATED (since 1.12.258, removed in 2031): use axialStiffness

        physicsShearStiffness: DEPRECATED (since 1.12.258, removed in 2031): use shearStiffness

        physicsBendingDamping: DEPRECATED (since 1.12.258, removed in 2031): use bendingDamping

        physicsAxialDamping: DEPRECATED (since 1.12.258, removed in 2031): use axialDamping

        physicsShearDamping: DEPRECATED (since 1.12.258, removed in 2031): use shearDamping

        physicsReferenceCurvature: DEPRECATED (since 1.12.258, removed in 2031): use referenceCurvature

        visualization: visualization data, see VObjectBeamGeometricallyExact2D

    Notes:
        Object has/provides the following types: ``Body``, ``MultiNoded``

        Requested Node type: ``Position2D`` + ``Orientation2D`` + ``Position`` + ``Orientation`` + ``RigidBody``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumbers, length, massPerLength, crossSectionInertia, bendingStiffness, axialStiffness,
         shearStiffness, bendingDamping, axialDamping, shearDamping, referenceCurvature,
         includeReferenceRotations, Vshow, VdrawHeight, Vcolor,) = range(36864, 36880)

    _sectionParameters = ('massPerLength', 'crossSectionInertia', 'bendingStiffness', 'axialStiffness', 'shearStiffness', 'bendingDamping', 'axialDamping', 'shearDamping',)

    def __init__(self, name = '', nodeNumbers = [], length = 0., massPerLength = None, crossSectionInertia = None, bendingStiffness = None, axialStiffness = None, shearStiffness = None, bendingDamping = None, axialDamping = None, shearDamping = None, referenceCurvature = 0., includeReferenceRotations = False, sectionData = None, physicsLength = None, physicsMassPerLength = None, physicsCrossSectionInertia = None, physicsBendingStiffness = None, physicsAxialStiffness = None, physicsShearStiffness = None, physicsBendingDamping = None, physicsAxialDamping = None, physicsShearDamping = None, physicsReferenceCurvature = None, visualization = None):
        (massPerLength, crossSectionInertia, bendingStiffness, axialStiffness, shearStiffness, bendingDamping, axialDamping, shearDamping) = _ParametersFromSection('ObjectBeamGeometricallyExact2D', sectionData, [('massPerLength', massPerLength, 0., ['massPerLength']), ('crossSectionInertia', crossSectionInertia, 0., ['inertia[2][2]']), ('bendingStiffness', bendingStiffness, 0., ['stiffnessMatrix[5][5]']), ('axialStiffness', axialStiffness, 0., ['stiffnessMatrix[0][0]']), ('shearStiffness', shearStiffness, 0., ['stiffnessMatrix[1][1]']), ('bendingDamping', bendingDamping, 0., ['dampingMatrix[5][5]']), ('axialDamping', axialDamping, 0., ['dampingMatrix[0][0]']), ('shearDamping', shearDamping, 0., ['dampingMatrix[1][1]'])], [('physicsMassPerLength', physicsMassPerLength), ('physicsCrossSectionInertia', physicsCrossSectionInertia), ('physicsBendingStiffness', physicsBendingStiffness), ('physicsAxialStiffness', physicsAxialStiffness), ('physicsShearStiffness', physicsShearStiffness), ('physicsBendingDamping', physicsBendingDamping), ('physicsAxialDamping', physicsAxialDamping), ('physicsShearDamping', physicsShearDamping)])
        self.name = name
        self.nodeNumbers = copy.copy(nodeNumbers)
        self.length = length
        self.massPerLength = massPerLength
        self.crossSectionInertia = crossSectionInertia
        self.bendingStiffness = bendingStiffness
        self.axialStiffness = axialStiffness
        self.shearStiffness = shearStiffness
        self.bendingDamping = bendingDamping
        self.axialDamping = axialDamping
        self.shearDamping = shearDamping
        self.referenceCurvature = referenceCurvature
        self.includeReferenceRotations = includeReferenceRotations
        self.physicsLength = physicsLength
        self.physicsMassPerLength = physicsMassPerLength
        self.physicsCrossSectionInertia = physicsCrossSectionInertia
        self.physicsBendingStiffness = physicsBendingStiffness
        self.physicsAxialStiffness = physicsAxialStiffness
        self.physicsShearStiffness = physicsShearStiffness
        self.physicsBendingDamping = physicsBendingDamping
        self.physicsAxialDamping = physicsAxialDamping
        self.physicsShearDamping = physicsShearDamping
        self.physicsReferenceCurvature = physicsReferenceCurvature
        self.visualization = _ItemVisualization(visualization, VObjectBeamGeometricallyExact2D)

    def __iter__(self):
        yield 'objectType', 'BeamGeometricallyExact2D'
        yield 'name', self.name
        yield 'nodeNumbers', self.nodeNumbers
        yield 'length', self.length
        yield 'massPerLength', self.massPerLength
        yield 'crossSectionInertia', self.crossSectionInertia
        yield 'bendingStiffness', self.bendingStiffness
        yield 'axialStiffness', self.axialStiffness
        yield 'shearStiffness', self.shearStiffness
        yield 'bendingDamping', self.bendingDamping
        yield 'axialDamping', self.axialDamping
        yield 'shearDamping', self.shearDamping
        yield 'referenceCurvature', self.referenceCurvature
        yield 'includeReferenceRotations', self.includeReferenceRotations
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawHeight', dict(self.visualization)["drawHeight"]
        yield 'Vcolor', dict(self.visualization)["color"]
        if self.physicsLength is not None:
            yield 'physicsLength', self.physicsLength
        if self.physicsMassPerLength is not None:
            yield 'physicsMassPerLength', self.physicsMassPerLength
        if self.physicsCrossSectionInertia is not None:
            yield 'physicsCrossSectionInertia', self.physicsCrossSectionInertia
        if self.physicsBendingStiffness is not None:
            yield 'physicsBendingStiffness', self.physicsBendingStiffness
        if self.physicsAxialStiffness is not None:
            yield 'physicsAxialStiffness', self.physicsAxialStiffness
        if self.physicsShearStiffness is not None:
            yield 'physicsShearStiffness', self.physicsShearStiffness
        if self.physicsBendingDamping is not None:
            yield 'physicsBendingDamping', self.physicsBendingDamping
        if self.physicsAxialDamping is not None:
            yield 'physicsAxialDamping', self.physicsAxialDamping
        if self.physicsShearDamping is not None:
            yield 'physicsShearDamping', self.physicsShearDamping
        if self.physicsReferenceCurvature is not None:
            yield 'physicsReferenceCurvature', self.physicsReferenceCurvature

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
Beam2D = ObjectBeamGeometricallyExact2D
VBeam2D = VObjectBeamGeometricallyExact2D

class VObjectBeamGeometricallyExact:
    """Visualization data for ObjectBeamGeometricallyExact.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; geometry is defined by sectionGeometry; type: bool

        sectionGeometry: the shape of the cross section for drawing, a BeamSectionGeometry

        color: RGBA color of the object; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, sectionGeometry = exudyn.BeamSectionGeometry(), color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.sectionGeometry = sectionGeometry
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'sectionGeometry', self.sectionGeometry
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectBeamGeometricallyExact:
    r"""A 3D geometrically exact (shear deformable) beam finite element with two 3D rigid body nodes, interpolated on SE(3).
    
    The localPosition :math:`x` of the beam ranges from :math:`-L/2` (at node 0) to :math:`L/2` (at node 1); the axial coordinate is :math:`x` (first coordinate) and the cross section is spanned by the local :math:`y`- and :math:`z`-axes.
    
    Args:
        name: objects's unique name; type: str

        nodeNumbers: two node numbers for beam element; type: NodeIndex2

        length: [SI:m] reference length of beam; such that the total volume (e.g. for volume load) gives :math:`\rho A L`; must be positive; type: float

        sectionData: the mass, inertia, stiffness and damping of the beam section, a BeamSection

        lumpedMass: True: the lumped mass of the nodes and their quadratic velocity vector, for comparisons; False: the mass matrix of the interpolated velocity field, which represents a rigid motion exactly; type: bool

        physicsLength: DEPRECATED (since 1.12.258, removed in 2031): use length

        visualization: visualization data, see VObjectBeamGeometricallyExact

    Notes:
        Object has/provides the following types: ``Body``, ``MultiNoded``

        Requested Node type: ``Position`` + ``Orientation`` + ``RigidBody``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumbers, length, sectionData, lumpedMass, Vshow, VsectionGeometry, Vcolor,) = range(37888, 37896)

    def __init__(self, name = '', nodeNumbers = [exudyn.InvalidIndex(), exudyn.InvalidIndex()], length = 0., sectionData = exudyn.BeamSection(), lumpedMass = False, physicsLength = None, visualization = None):
        self.name = name
        self.nodeNumbers = copy.copy(nodeNumbers)
        self.length = length
        self.sectionData = sectionData
        self.lumpedMass = lumpedMass
        self.physicsLength = physicsLength
        self.visualization = _ItemVisualization(visualization, VObjectBeamGeometricallyExact)

    def __iter__(self):
        yield 'objectType', 'BeamGeometricallyExact'
        yield 'name', self.name
        yield 'nodeNumbers', self.nodeNumbers
        yield 'length', self.length
        yield 'sectionData', self.sectionData
        yield 'lumpedMass', self.lumpedMass
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VsectionGeometry', dict(self.visualization)["sectionGeometry"]
        yield 'Vcolor', dict(self.visualization)["color"]
        if self.physicsLength is not None:
            yield 'physicsLength', self.physicsLength

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
Beam3D = ObjectBeamGeometricallyExact
VBeam3D = VObjectBeamGeometricallyExact

class VObjectANCFThinPlate:
    """Visualization data for ObjectANCFThinPlate.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; the plate is drawn as n x n quads per element, n = bodies.beams.axialTiling/2, at least 2, on its surfaces if it has a thickness; the outline of the element is drawn as lines if view0.scene.showMeshEdges is set when the graphics data is built (the curved surface is drawn as flat quads, so the renderer cannot find the element edges itself); type: bool

        color: RGBA color of the object; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectANCFThinPlate:
    r"""A 3D thin Kirchhoff plate finite element based on the absolute nodal coordinate formulation, using 4 nodes of type NodePointSlope12.
    
    The geometry as well as (deformed and distorted) reference configuration is given by the nodes. The localPosition follows unit-coordinates in the range [-1,1] for X, Y and Z coordinates; the thickness of the plate is h.
    
    Args:
        name: objects's unique name; type: str

        thickness: [SI:m] thickness of the plate: one value for a constant thickness; 4 values, the thicknesses at the nodes in their order, interpolated bilinearly; or 12 values :math:`[h_0,\, h_{,s,0},\, h_{,t,0},\, \ldots,\, h_3,\, h_{,s,3},\, h_{,t,3}]`, the thickness and its gradients along the slopes of each node, interpolated with the 12 shape functions of the position; with 4 or 12 values, the stiffness is computed from the local thickness, see strainCoefficients; type: array_like

        density: [SI:kg/m:math:`^3`] density of the plate, possibly averaged over thickness; type: float

        massProportionalDamping: mass-proportional damping coefficient :math:`\alpha` [SI:1/s]; adds massmatrix proportional damping forces :math:`\fv_d = \alpha \Mm \dot{\qv}`; type: float

        stiffnessProportionalDamping: membrane stiffness-proportional damping coefficient :math:`\beta_\varepsilon` [SI:s]: Kelvin-Voigt damping :math:`\beta_\varepsilon\, \Dm_\varepsilon\, \dot\teps` added to the membrane forces, in the current configuration; it does not damp a rigid-body motion; type: float

        bendingStiffnessProportionalDamping: bending stiffness-proportional damping coefficient :math:`\beta_\kappa` [SI:s]: Kelvin-Voigt damping :math:`\beta_\kappa\, \Dm_\kappa\, \dot\tkappa` added to the bending moments; if negative (default), :math:`\beta_\varepsilon` of stiffnessProportionalDamping is used, 0 switches it off; type: float

        strainCoefficients: [SI:N/m] stiffness coefficients related to inplane normal and shear strains, integrated over height of the plate, as a list of 3D matrices; for a constant thickness one matrix; for 4 or 12 thickness values, the first matrix divided by thickness[0] is the material matrix of a homogeneous isotropic plate, :math:`\Dm_\varepsilon = \Dm_b\, h` and :math:`\Dm_\kappa = \Dm_b\, h^3/12` at each point, and further matrices are not used; type: Matrix3DList

        curvatureCoefficients: [SI:Nm] stiffness coefficients related to curvatures, integrated over height of the plate, as a list of 3D matrices; used for a constant thickness (one matrix); for 4 or 12 thickness values :math:`\Dm_\kappa` follows from strainCoefficients and the local thickness; type: Matrix3DList

        slopesScalingX: scaling of x-slopes at each element node; flat elements: half of the side length of the element; curved: optimal values such that curved geometry is best approximated; if negative (default) values are used, length is computed from node distances.; type: [float,float,float,float]

        slopesScalingY: scaling of y-slopes at each element node; flat elements: half of the side length of the element; curved: optimal values such that curved geometry is best approximated; if negative (default) values are used, length is computed from node distances.; type: [float,float,float,float]

        nodeNumbers: 4 NodePointSlope12 node numbers, with local (xi,eta) coordinates as [(-1,-1),(1,-1),(1,1),(-1,1)]; type: NodeIndex4

        useReducedOrderIntegration: integration of the virtual work: 0 - Gauss 5 x 5 points for the membrane and the bending terms; 1 - Lobatto 3 x 3 points for the membrane and Gauss 2 x 2 for the bending terms (disjoint points, against membrane locking); 2 - the same as 1

        sectionData: a PlateSection which gives thickness, density, massProportionalDamping, stiffnessProportionalDamping, bendingStiffnessProportionalDamping, strainCoefficients, curvatureCoefficients; either the section or these parameters, which then default to None, meaning their defaults; type: PlateSection

        physicsThickness: DEPRECATED (since 1.12.258, removed in 2031): use thickness

        physicsDensity: DEPRECATED (since 1.12.258, removed in 2031): use density

        physicsMassProportionalDamping: DEPRECATED (since 1.12.258, removed in 2031): use massProportionalDamping

        physicsStrainCoefficients: DEPRECATED (since 1.12.258, removed in 2031): use strainCoefficients

        physicsCurvatureCoefficients: DEPRECATED (since 1.12.258, removed in 2031): use curvatureCoefficients

        visualization: visualization data, see VObjectANCFThinPlate

    Notes:
        Object has/provides the following types: ``Body``, ``MultiNoded``

        Requested Node type: ``Position``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, thickness, density, massProportionalDamping, stiffnessProportionalDamping,
         bendingStiffnessProportionalDamping, strainCoefficients, curvatureCoefficients, slopesScalingX,
         slopesScalingY, nodeNumbers, useReducedOrderIntegration, Vshow, Vcolor,) = range(38912, 38926)

    _sectionParameters = ('thickness', 'density', 'massProportionalDamping', 'stiffnessProportionalDamping', 'bendingStiffnessProportionalDamping', 'strainCoefficients', 'curvatureCoefficients',)

    def __init__(self, name = '', thickness = None, density = None, massProportionalDamping = None, stiffnessProportionalDamping = None, bendingStiffnessProportionalDamping = None, strainCoefficients = None, curvatureCoefficients = None, slopesScalingX = [-1.,-1.,-1.,-1.], slopesScalingY = [-1.,-1.,-1.,-1.], nodeNumbers = [exudyn.InvalidIndex(), exudyn.InvalidIndex(), exudyn.InvalidIndex(), exudyn.InvalidIndex()], useReducedOrderIntegration = 0, sectionData = None, physicsThickness = None, physicsDensity = None, physicsMassProportionalDamping = None, physicsStrainCoefficients = None, physicsCurvatureCoefficients = None, visualization = None):
        (thickness, density, massProportionalDamping, stiffnessProportionalDamping, bendingStiffnessProportionalDamping, strainCoefficients, curvatureCoefficients) = _ParametersFromSection('ObjectANCFThinPlate', sectionData, [('thickness', thickness, [], ['thickness']), ('density', density, 0., ['density']), ('massProportionalDamping', massProportionalDamping, 0., ['massProportionalDamping']), ('stiffnessProportionalDamping', stiffnessProportionalDamping, 0., ['stiffnessProportionalDamping']), ('bendingStiffnessProportionalDamping', bendingStiffnessProportionalDamping, -1., ['bendingStiffnessProportionalDamping']), ('strainCoefficients', strainCoefficients, None, ['strainCoefficients']), ('curvatureCoefficients', curvatureCoefficients, None, ['curvatureCoefficients'])], [('physicsThickness', physicsThickness), ('physicsDensity', physicsDensity), ('physicsMassProportionalDamping', physicsMassProportionalDamping), ('physicsStrainCoefficients', physicsStrainCoefficients), ('physicsCurvatureCoefficients', physicsCurvatureCoefficients)])
        self.name = name
        self.thickness = CheckForValidNumpyArray(thickness)
        self.density = density
        self.massProportionalDamping = massProportionalDamping
        self.stiffnessProportionalDamping = stiffnessProportionalDamping
        self.bendingStiffnessProportionalDamping = bendingStiffnessProportionalDamping
        self.strainCoefficients = strainCoefficients
        self.curvatureCoefficients = curvatureCoefficients
        self.slopesScalingX = np.array(slopesScalingX)
        self.slopesScalingY = np.array(slopesScalingY)
        self.nodeNumbers = copy.copy(nodeNumbers)
        self.useReducedOrderIntegration = useReducedOrderIntegration
        self.physicsThickness = physicsThickness
        self.physicsDensity = physicsDensity
        self.physicsMassProportionalDamping = physicsMassProportionalDamping
        self.physicsStrainCoefficients = physicsStrainCoefficients
        self.physicsCurvatureCoefficients = physicsCurvatureCoefficients
        self.visualization = _ItemVisualization(visualization, VObjectANCFThinPlate)

    def __iter__(self):
        yield 'objectType', 'ANCFThinPlate'
        yield 'name', self.name
        yield 'thickness', self.thickness
        yield 'density', self.density
        yield 'massProportionalDamping', self.massProportionalDamping
        yield 'stiffnessProportionalDamping', self.stiffnessProportionalDamping
        yield 'bendingStiffnessProportionalDamping', self.bendingStiffnessProportionalDamping
        yield 'strainCoefficients', self.strainCoefficients
        yield 'curvatureCoefficients', self.curvatureCoefficients
        yield 'slopesScalingX', self.slopesScalingX
        yield 'slopesScalingY', self.slopesScalingY
        yield 'nodeNumbers', self.nodeNumbers
        yield 'useReducedOrderIntegration', self.useReducedOrderIntegration
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]
        if self.physicsThickness is not None:
            yield 'physicsThickness', self.physicsThickness
        if self.physicsDensity is not None:
            yield 'physicsDensity', self.physicsDensity
        if self.physicsMassProportionalDamping is not None:
            yield 'physicsMassProportionalDamping', self.physicsMassProportionalDamping
        if self.physicsStrainCoefficients is not None:
            yield 'physicsStrainCoefficients', self.physicsStrainCoefficients
        if self.physicsCurvatureCoefficients is not None:
            yield 'physicsCurvatureCoefficients', self.physicsCurvatureCoefficients

    def __repr__(self):
        return str(dict(self))

class VObjectSolidTetrahedron:
    """Visualization data for ObjectSolidTetrahedron.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        color: RGBA color of the object; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectSolidTetrahedron:
    r"""A solid tetrahedral finite element with 4 or 10 nodes of type NodePoint (TET4, TET10), total Lagrangian, geometrically nonlinear, of a material item.
    
    Args:
        name: objects's unique name; type: str

        nodeNumbers: 4 (TET4) or 10 (TET10) NodePoint node numbers, in the node order of Abaqus C3D4 and C3D10; type: ArrayNodeIndex

        materialNumber: the material item, with a solid law; its density, solid law and damping are used; type: MaterialIndex

        numberOfIntegrationPoints: the points of the integration of the forces: 0 the default, 1 for TET4 and 4 for TET10; or 1, 4 or 5

        lumpedMass: True: a diagonal mass matrix, for explicit integration; False: the consistent mass matrix; type: bool

        linearKinematics: True: the linearized strain and the linear elasticity of the small-strain limit of the material, a linear element; type: bool

        meanDilatation: True: the volumetric energy of the material is taken with the mean dilatation of the element, its current volume divided by its reference volume, instead of the determinant of the deformation gradient at each point - for nearly incompressible materials, where the elements lock otherwise; needs MaterialSolidMooneyRivlin, whose energy has an isochoric and a volumetric part, and no nodal temperature; not used with linearKinematics; type: bool

        numericalJacobian: True: the Jacobian of the element by central differences of its forces, a check of the analytic one; type: bool

        temperature: [SI:K] the prescribed temperatures of the nodes, for the thermal expansion of the material (LawThermalExpansion); empty: no thermal strain; type: array_like

        initialStress: [SI:Pa] the initial stress :math:`\Sm_0` at the integration points, 6 values (Voigt: xx, yy, zz, yz, xz, xy) per point, point after point, added to the stress of the law; empty: none; type: array_like

        activeElement: flag, which determines if the element is active: an inactive element contributes nothing to the equations - no mass, no elastic forces -, while its outputs, markers and drawing work as before; a view of an element of a mesh; type: bool

        dataNodeNumber: a NodeGenericData for the history of the material, numberOfIntegrationPoints x 7 data coordinates for LawPlasticityJ2 (the plastic strain and the equivalent plastic strain of each integration point), numberOfIntegrationPoints x 6 per branch for LawViscoelasticMaxwell (the viscous strains); invalid without such a law; type: NodeIndex

        visualization: visualization data, see VObjectSolidTetrahedron

    Notes:
        Object has/provides the following types: ``Body``, ``MultiNoded``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumbers, materialNumber, numberOfIntegrationPoints, lumpedMass, linearKinematics,
         meanDilatation, numericalJacobian, temperature, initialStress, activeElement, dataNodeNumber, Vshow,
         Vcolor,) = range(39936, 39950)

    def __init__(self, name = '', nodeNumbers = [], materialNumber = exudyn.InvalidIndex(), numberOfIntegrationPoints = 0, lumpedMass = False, linearKinematics = False, meanDilatation = False, numericalJacobian = False, temperature = [], initialStress = [], activeElement = True, dataNodeNumber = exudyn.InvalidIndex(), visualization = None):
        self.name = name
        self.nodeNumbers = copy.copy(nodeNumbers)
        self.materialNumber = materialNumber
        self.numberOfIntegrationPoints = numberOfIntegrationPoints
        self.lumpedMass = lumpedMass
        self.linearKinematics = linearKinematics
        self.meanDilatation = meanDilatation
        self.numericalJacobian = numericalJacobian
        self.temperature = CheckForValidNumpyArray(temperature)
        self.initialStress = CheckForValidNumpyArray(initialStress)
        self.activeElement = activeElement
        self.dataNodeNumber = dataNodeNumber
        self.visualization = _ItemVisualization(visualization, VObjectSolidTetrahedron)

    def __iter__(self):
        yield 'objectType', 'SolidTetrahedron'
        yield 'name', self.name
        yield 'nodeNumbers', self.nodeNumbers
        yield 'materialNumber', self.materialNumber
        yield 'numberOfIntegrationPoints', self.numberOfIntegrationPoints
        yield 'lumpedMass', self.lumpedMass
        yield 'linearKinematics', self.linearKinematics
        yield 'meanDilatation', self.meanDilatation
        yield 'numericalJacobian', self.numericalJacobian
        yield 'temperature', self.temperature
        yield 'initialStress', self.initialStress
        yield 'activeElement', self.activeElement
        yield 'dataNodeNumber', self.dataNodeNumber
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectSolidElement:
    """Visualization data for ObjectSolidElement.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        color: RGBA color of the object; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectSolidElement:
    r"""A solid finite element of the types beyond the tetrahedra, total Lagrangian, geometrically nonlinear, of a material item, on nodes of type NodePoint in the node order of Abaqus: the hexahedra with 8 and 20 nodes (Hex8, Hex20; C3D8, C3D20), the wedges with 6 and 15 nodes (Wedge6, Wedge15; C3D6, C3D15) and the pyramid with 5 nodes (Pyramid5, C3D5).
    
    Args:
        name: objects's unique name; type: str

        nodeNumbers: the NodePoint node numbers in the node order of Abaqus; their number gives the element type: 8 (Hex8, C3D8), 20 (Hex20, C3D20), 6 (Wedge6, C3D6), 15 (Wedge15, C3D15) or 5 (Pyramid5, C3D5); type: ArrayNodeIndex

        materialNumber: the material item, with a solid law and without a history; its density, solid law and damping are used; type: MaterialIndex

        numberOfIntegrationPoints: the points of the integration of the forces: 0 the default rule of the type, or its full rule with enforceFullIntegration; or one of the numbers of the type: 8 (:math:`2 \times 2 \times 2`) or 27 (:math:`3 \times 3 \times 3`) for the hexahedra and Pyramid5, 2 or 6 for Wedge6, 6, 9 or 18 for Wedge15

        enforceFullIntegration: False: the forces with the default rule of the type, the reduced rule :math:`2 \times 2 \times 2` of Hex20 (C3D20R) and the full rule of the other types; True: with the full rule of every type, :math:`3 \times 3 \times 3` points of Hex20 (C3D20) - refused together with a numberOfIntegrationPoints other than 0; a single Hex20 element or one row of them needs True, the reduced rule has spurious zero-energy modes there; type: bool

        lumpedMass: True: a diagonal mass matrix, the diagonal of the consistent one scaled to the mass of the element, for explicit integration; False: the consistent mass matrix; type: bool

        linearKinematics: True: the linearized strain and the linear elasticity of the small-strain limit of the material, a linear element; type: bool

        meanDilatation: True: the volumetric energy of the material is taken with the mean dilatation of the element, its current volume divided by its reference volume, instead of the determinant of the deformation gradient at each point - for nearly incompressible materials, where the elements lock otherwise; needs MaterialSolidMooneyRivlin, whose energy has an isochoric and a volumetric part, and no nodal temperature; not used with linearKinematics; type: bool

        numericalJacobian: True: the Jacobian of the element by central differences of its forces, a check of the analytic one; type: bool

        temperature: [SI:K] the prescribed temperatures of the nodes, for the thermal expansion of the material (LawThermalExpansion); empty: no thermal strain; type: array_like

        initialStress: [SI:Pa] the initial stress :math:`\Sm_0` at the integration points, 6 values (Voigt: xx, yy, zz, yz, xz, xy) per point, point after point, added to the stress of the law; empty: none; type: array_like

        activeElement: flag, which determines if the element is active: an inactive element contributes nothing to the equations - no mass, no elastic forces -, while its outputs, markers and drawing work as before; a view of an element of a mesh; type: bool

        visualization: visualization data, see VObjectSolidElement

    Notes:
        Object has/provides the following types: ``Body``, ``MultiNoded``

        Requested Node type: ``Position``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumbers, materialNumber, numberOfIntegrationPoints, enforceFullIntegration, lumpedMass,
         linearKinematics, meanDilatation, numericalJacobian, temperature, initialStress, activeElement,
         Vshow, Vcolor,) = range(40960, 40974)

    def __init__(self, name = '', nodeNumbers = [], materialNumber = exudyn.InvalidIndex(), numberOfIntegrationPoints = 0, enforceFullIntegration = False, lumpedMass = False, linearKinematics = False, meanDilatation = False, numericalJacobian = False, temperature = [], initialStress = [], activeElement = True, visualization = None):
        self.name = name
        self.nodeNumbers = copy.copy(nodeNumbers)
        self.materialNumber = materialNumber
        self.numberOfIntegrationPoints = numberOfIntegrationPoints
        self.enforceFullIntegration = enforceFullIntegration
        self.lumpedMass = lumpedMass
        self.linearKinematics = linearKinematics
        self.meanDilatation = meanDilatation
        self.numericalJacobian = numericalJacobian
        self.temperature = CheckForValidNumpyArray(temperature)
        self.initialStress = CheckForValidNumpyArray(initialStress)
        self.activeElement = activeElement
        self.visualization = _ItemVisualization(visualization, VObjectSolidElement)

    def __iter__(self):
        yield 'objectType', 'SolidElement'
        yield 'name', self.name
        yield 'nodeNumbers', self.nodeNumbers
        yield 'materialNumber', self.materialNumber
        yield 'numberOfIntegrationPoints', self.numberOfIntegrationPoints
        yield 'enforceFullIntegration', self.enforceFullIntegration
        yield 'lumpedMass', self.lumpedMass
        yield 'linearKinematics', self.linearKinematics
        yield 'meanDilatation', self.meanDilatation
        yield 'numericalJacobian', self.numericalJacobian
        yield 'temperature', self.temperature
        yield 'initialStress', self.initialStress
        yield 'activeElement', self.activeElement
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectSolidFEM:
    """Visualization data for ObjectSolidFEM.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        color: RGBA color for object; 4th value is alpha-transparency; R=-1.f means, that default color is used; type: [float,float,float,float]

        triangleMesh: the surface of the mesh to draw: a matrix of mesh node numbers, one face per row of 3, 4, 6 or 8 nodes, as for ObjectGenericODE2; FEMmodel.GetSurfaceFaceNodes gives it; type: array_like

        faceColors: the colors of the faces of triangleMesh, one RGBA row per row of triangleMesh, e.g. a color per material of the mesh (FEMmodel.GetSurfaceFaceColors); empty: all faces in color; a contour plot replaces them; type: array_like

        showNodes: set true, the mesh nodes are drawn, even if the visualization of the node is show=False; node numbers are shown with indicator 'NF'; type: bool

    """
    def __init__(self, show = True, color = [-1.,-1.,-1.,-1.], triangleMesh = [], faceColors = [], showNodes = False):
        self.show = show
        self.color = np.array(color)
        self.triangleMesh = np.array(triangleMesh)
        self.faceColors = CheckForValidNumpyArray(faceColors)
        self.showNodes = showNodes

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color
        yield 'triangleMesh', self.triangleMesh
        yield 'faceColors', self.faceColors
        yield 'showNodes', self.showNodes

    def __repr__(self):
        return str(dict(self))

class ObjectSolidFEM:
    r"""A mesh of solid finite elements on nodes of type NodePoint - tetrahedra with 4 or 10 nodes (Tet4, Tet10), hexahedra with 8 or 20 nodes (Hex8, Hex20), wedges with 6 or 15 nodes (Wedge6, Wedge15) and pyramids with 5 nodes (Pyramid5), of one type or of several -, total Lagrangian, geometrically nonlinear, of material items; the elements of ObjectSolidTetrahedron and ObjectSolidElement in one object, for large meshes.
    
    Args:
        name: objects's unique name; type: str

        nodeNumbers: the NodePoint nodes of the mesh; mesh node :math:`k` is nodeNumbers[k]; type: ArrayNodeIndex

        elementNodes: one element per row, its mesh node numbers in the node order of Abaqus, followed by -1 up to the columns of the matrix in a mesh of several types; the number of its nodes gives the type of an element: 4 (Tet4, C3D4), 10 (Tet10, C3D10), 8 (Hex8, C3D8), 20 (Hex20, C3D20), 6 (Wedge6, C3D6), 15 (Wedge15, C3D15) or 5 (Pyramid5, C3D5); type: array_like

        materialNumbers: the material items, at least one, each with a solid law; of the material of an element its density, solid law, damping and thermal expansion are used, with temperatureNodeNumber also its thermal conduction and capacity; type: ArrayMaterialIndex

        elementMaterials: per element, in the order of the rows of elementNodes, the index of its material in materialNumbers; empty: all elements have materialNumbers[0]; type: array_like

        numberOfIntegrationPoints: the points of the integration of the forces per element: 0 the default rule of the type of each element, or its full rule with enforceFullIntegration; or one of the numbers of the type, which must be one of every type of the mesh: 1, 4 or 5 for the tetrahedra, 8 (:math:`2 \times 2 \times 2`) or 27 (:math:`3 \times 3 \times 3`) for the hexahedra and Pyramid5, 2 or 6 for Wedge6, 6, 9 or 18 for Wedge15

        enforceFullIntegration: False: the forces with the default rule of the type, the reduced rule :math:`2 \times 2 \times 2` of Hex20 (C3D20R) and the full rule of the other types; True: with the full rule of every type, :math:`3 \times 3 \times 3` points of Hex20 (C3D20) - refused together with a numberOfIntegrationPoints other than 0; type: bool

        lumpedMass: True: a diagonal mass matrix, for explicit integration; False: the consistent mass matrix; type: bool

        linearKinematics: True: the linearized strain and the linear elasticity of the small-strain limit of the material, a linear mesh; for materials all without history and user law the element matrices are computed once, but not with thermal expansion and temperatureNodeNumber; type: bool

        meanDilatation: True: the volumetric energy of the material is taken with the mean dilatation of the element, its current volume divided by its reference volume, instead of the determinant of the deformation gradient at each point - for nearly incompressible materials, where the elements lock otherwise; needs MaterialSolidMooneyRivlin, whose energy has an isochoric and a volumetric part, and no nodal temperature; not used with linearKinematics; type: bool

        numericalJacobian: True: the Jacobian of each element by central differences of its forces, a check of the analytic one; the forces are evaluated at the integration points also with linearKinematics; type: bool

        temperature: [SI:K] the prescribed temperatures of the mesh nodes, for the thermal expansion of the material (LawThermalExpansion); empty: no thermal strain, or the temperatures of temperatureNodeNumber; type: array_like

        initialStress: [SI:Pa] the initial stress :math:`\Sm_0` at the integration points, one row of 6 values (Voigt: xx, yy, zz, yz, xz, xy) per point, the points of element 0 first; empty: none; type: array_like

        elementsPerTask: the elements of one task of the parallel loops of the system, in a mesh of several types the cost of this number of elements of the mean cost; a mesh of at most this number of elements is one task; type: int

        temperatureNodeNumber: a NodeGenericODE1 with one coordinate per mesh node, the temperatures :math:`T_k` [SI:K] of the heat equation of the mesh, the reference coordinate of the node plus its coordinate; needs materials with a density and the group thermalCapacity; invalid: no heat equation, the temperatures are those of temperature; type: NodeIndex

        heatSource: [SI:W/m^3] the heat generated per unit reference volume, one value per mesh node or one for the whole mesh; empty: none; needs temperatureNodeNumber; type: array_like

        convectionFaces: the faces with a heat exchange by convection, one row [element, face] per face: the row of elementNodes and the local face of the type of that element in the numbering of Abaqus (0..3 of C3D4/C3D10, 0..5 of C3D8/C3D20, 0..4 of C3D6/C3D15/C3D5), as FEMmodel.GetSolidElementFaces gives them; empty: none, the surface is insulated; needs temperatureNodeNumber; type: array_like

        convectionCoefficients: [SI:W/(m^2 K)] the heat transfer coefficients :math:`h` of convectionFaces, one per face or one for all faces; type: array_like

        ambientTemperatures: [SI:K] the ambient temperatures :math:`T_a` of convectionFaces, one per face or one for all faces; type: array_like

        dataNodeNumbers: one NodeGenericData per element, aligned with the rows of elementNodes, each with the history of the material of the element per integration point of the element (as dataNodeNumber of ObjectSolidTetrahedron), no coordinates for an element of a material without history; empty without such a material; a material with a history for the tetrahedra only; type: ArrayNodeIndex

        visualization: visualization data, see VObjectSolidFEM

    Notes:
        Object has/provides the following types: ``Body``, ``MultiNoded``, ``SuperElement``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumbers, elementNodes, materialNumbers, elementMaterials, numberOfIntegrationPoints,
         enforceFullIntegration, lumpedMass, linearKinematics, meanDilatation, numericalJacobian, temperature,
         initialStress, elementsPerTask, temperatureNodeNumber, heatSource, convectionFaces,
         convectionCoefficients, ambientTemperatures, dataNodeNumbers, Vshow, Vcolor, VtriangleMesh,
         VfaceColors, VshowNodes,) = range(41984, 42009)

    def __init__(self, name = '', nodeNumbers = [], elementNodes = [], materialNumbers = [], elementMaterials = [], numberOfIntegrationPoints = 0, enforceFullIntegration = False, lumpedMass = False, linearKinematics = False, meanDilatation = False, numericalJacobian = False, temperature = [], initialStress = [], elementsPerTask = 64, temperatureNodeNumber = exudyn.InvalidIndex(), heatSource = [], convectionFaces = [], convectionCoefficients = [], ambientTemperatures = [], dataNodeNumbers = [], visualization = None):
        self.name = name
        self.nodeNumbers = copy.copy(nodeNumbers)
        self.elementNodes = np.array(elementNodes)
        self.materialNumbers = copy.copy(materialNumbers)
        self.elementMaterials = copy.copy(elementMaterials)
        self.numberOfIntegrationPoints = numberOfIntegrationPoints
        self.enforceFullIntegration = enforceFullIntegration
        self.lumpedMass = lumpedMass
        self.linearKinematics = linearKinematics
        self.meanDilatation = meanDilatation
        self.numericalJacobian = numericalJacobian
        self.temperature = CheckForValidNumpyArray(temperature)
        self.initialStress = CheckForValidNumpyArray(initialStress)
        self.elementsPerTask = elementsPerTask
        self.temperatureNodeNumber = temperatureNodeNumber
        self.heatSource = CheckForValidNumpyArray(heatSource)
        self.convectionFaces = np.array(convectionFaces)
        self.convectionCoefficients = CheckForValidNumpyArray(convectionCoefficients)
        self.ambientTemperatures = CheckForValidNumpyArray(ambientTemperatures)
        self.dataNodeNumbers = copy.copy(dataNodeNumbers)
        self.visualization = _ItemVisualization(visualization, VObjectSolidFEM)

    def __iter__(self):
        yield 'objectType', 'SolidFEM'
        yield 'name', self.name
        yield 'nodeNumbers', self.nodeNumbers
        yield 'elementNodes', self.elementNodes
        yield 'materialNumbers', self.materialNumbers
        yield 'elementMaterials', self.elementMaterials
        yield 'numberOfIntegrationPoints', self.numberOfIntegrationPoints
        yield 'enforceFullIntegration', self.enforceFullIntegration
        yield 'lumpedMass', self.lumpedMass
        yield 'linearKinematics', self.linearKinematics
        yield 'meanDilatation', self.meanDilatation
        yield 'numericalJacobian', self.numericalJacobian
        yield 'temperature', self.temperature
        yield 'initialStress', self.initialStress
        yield 'elementsPerTask', self.elementsPerTask
        yield 'temperatureNodeNumber', self.temperatureNodeNumber
        yield 'heatSource', self.heatSource
        yield 'convectionFaces', self.convectionFaces
        yield 'convectionCoefficients', self.convectionCoefficients
        yield 'ambientTemperatures', self.ambientTemperatures
        yield 'dataNodeNumbers', self.dataNodeNumbers
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]
        yield 'VtriangleMesh', dict(self.visualization)["triangleMesh"]
        yield 'VfaceColors', dict(self.visualization)["faceColors"]
        yield 'VshowNodes', dict(self.visualization)["showNodes"]

    def __repr__(self):
        return str(dict(self))

class VObjectReducedSolidForces:
    """Visualization data for ObjectReducedSolidForces.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; the item draws nothing; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class ObjectReducedSolidForces:
    r"""The elastic force of a geometrically nonlinear reduced body by energy-conserving sampling and weighting (ECSW): a few solid elements of its mesh with positive weights, evaluated at the displacements of the mode basis of their nodes and projected on it, acting on the modal coordinates of the reduced body; the whole elastic force of an ``ObjectFFRFreducedOrder`` with ``stiffnessMatrixReduced`` zero, for every elastic material of the solid elements.
    
    Args:
        name: objects's unique name; type: str

        nodeNumber: the NodeGenericODE2 of the :math:`m` modal coordinates :math:`\qv` of the reduced body, which the item shares with it; type: NodeIndex

        referencePositions: the reference positions of the nodes of the elements in the frame of the body, one row of 3 per node; type: array_like

        modeBasis: the rows of the mode basis :math:`\boldsymbol{\Psi}` of the reduced body at the nodes of referencePositions, 3 rows (x, y, z) per node in their order, :math:`m` columns; type: array_like

        elementNodes: the sampled elements, one per row, the numbers of their nodes in referencePositions in the node order of Abaqus, followed by -1 up to the columns of the matrix for elements of several types; the number of its nodes gives the type of an element: 4 (Tet4), 10 (Tet10), 8 (Hex8), 20 (Hex20), 6 (Wedge6), 15 (Wedge15) or 5 (Pyramid5); type: array_like

        elementWeights: the positive weight of each element, in the order of the rows of elementNodes; type: array_like

        materialNumbers: the material items, at least one, each with an elastic solid law; their damping and thermal expansion are not used; type: ArrayMaterialIndex

        elementMaterials: per element, in the order of the rows of elementNodes, the index of its material in materialNumbers; empty: all elements have materialNumbers[0]; type: array_like

        numberOfIntegrationPoints: the points of the integration of the forces per element, as in ObjectSolidFEM: 0 the default rule of the type of each element, or its full rule with enforceFullIntegration; or one of the numbers of the type, which must be one of every type of the elements

        enforceFullIntegration: False: the forces with the default rule of the type, the reduced rule :math:`2 \times 2 \times 2` of Hex20 and the full rule of the other types; True: with the full rule of every type, as in ObjectSolidFEM; type: bool

        visualization: visualization data, see VObjectReducedSolidForces

    Notes:
        Object has/provides the following types: ``Body``, ``SingleNoded``

        Requested Node type: ``GenericODE2``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumber, referencePositions, modeBasis, elementNodes, elementWeights, materialNumbers,
         elementMaterials, numberOfIntegrationPoints, enforceFullIntegration, Vshow,) = range(43008, 43019)

    def __init__(self, name = '', nodeNumber = exudyn.InvalidIndex(), referencePositions = [], modeBasis = [], elementNodes = [], elementWeights = [], materialNumbers = [], elementMaterials = [], numberOfIntegrationPoints = 0, enforceFullIntegration = False, visualization = None):
        self.name = name
        self.nodeNumber = nodeNumber
        self.referencePositions = CheckForValidNumpyArray(referencePositions)
        self.modeBasis = CheckForValidNumpyArray(modeBasis)
        self.elementNodes = np.array(elementNodes)
        self.elementWeights = CheckForValidNumpyArray(elementWeights)
        self.materialNumbers = copy.copy(materialNumbers)
        self.elementMaterials = copy.copy(elementMaterials)
        self.numberOfIntegrationPoints = numberOfIntegrationPoints
        self.enforceFullIntegration = enforceFullIntegration
        self.visualization = _ItemVisualization(visualization, VObjectReducedSolidForces)

    def __iter__(self):
        yield 'objectType', 'ReducedSolidForces'
        yield 'name', self.name
        yield 'nodeNumber', self.nodeNumber
        yield 'referencePositions', self.referencePositions
        yield 'modeBasis', self.modeBasis
        yield 'elementNodes', self.elementNodes
        yield 'elementWeights', self.elementWeights
        yield 'materialNumbers', self.materialNumbers
        yield 'elementMaterials', self.elementMaterials
        yield 'numberOfIntegrationPoints', self.numberOfIntegrationPoints
        yield 'enforceFullIntegration', self.enforceFullIntegration
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VObjectConnectorSpringDamper:
    """Visualization data for ObjectConnectorSpringDamper.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size = diameter of spring; size == -1.f means that default connector size is used; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectConnectorSpringDamper:
    """An simple spring-damper element with additional force, connecting to position-based markers.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers used in connector; type: ArrayMarkerIndex

        referenceLength: reference length [SI:m] of spring; type: float

        stiffness: stiffness [SI:N/m] of spring; force acts against (length-initialLength); type: float

        damping: damping [SI:N/(m s)] of damper; force acts against d/dt(length); type: float

        force: added constant force [SI:N] of spring; scalar force; f=1 is equivalent to reducing initialLength by 1/stiffness; f > 0: tension; f < 0: compression; can be used to model actuator force; type: float

        velocityOffset: velocity offset [SI:m/s] of damper, being equivalent to time change of reference length; type: float

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        springForceUserFunction: A Python function which defines the spring force with parameters; the Python function will only be evaluated, if activeConnector is true, otherwise the SpringDamper is inactive; see description below; type: ObjectConnectorSpringDamperSpringForceUserFunction

        visualization: visualization data, see VObjectConnectorSpringDamper

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, referenceLength, stiffness, damping, force, velocityOffset, activeConnector,
         springForceUserFunction, Vshow, VdrawSize, Vcolor,) = range(44032, 44044)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], referenceLength = 0., stiffness = 0., damping = 0., force = 0., velocityOffset = 0., activeConnector = True, springForceUserFunction: Union[ObjectConnectorSpringDamperSpringForceUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.referenceLength = referenceLength
        self.stiffness = stiffness
        self.damping = damping
        self.force = force
        self.velocityOffset = velocityOffset
        self.activeConnector = activeConnector
        self.springForceUserFunction = springForceUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectConnectorSpringDamper)

    def __iter__(self):
        yield 'objectType', 'ConnectorSpringDamper'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'referenceLength', self.referenceLength
        yield 'stiffness', self.stiffness
        yield 'damping', self.damping
        yield 'force', self.force
        yield 'velocityOffset', self.velocityOffset
        yield 'activeConnector', self.activeConnector
        yield 'springForceUserFunction', self.springForceUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
SpringDamper = ObjectConnectorSpringDamper
VSpringDamper = VObjectConnectorSpringDamper

class VObjectConnectorCartesianSpringDamper:
    """Visualization data for ObjectConnectorCartesianSpringDamper.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size = diameter of spring; size == -1.f means that default connector size is used; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectConnectorCartesianSpringDamper:
    """An 3D spring-damper element, providing springs and dampers in three (global) directions (x,y,z); the connector can be attached to position-based markers.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers used in connector; type: ArrayMarkerIndex

        stiffness: stiffness [SI:N/m] of springs; act against relative displacements in 0, 1, and 2-direction; type: [float,float,float]

        damping: damping [SI:N/(m s)] of dampers; act against relative velocities in 0, 1, and 2-direction; type: [float,float,float]

        offset: offset between two springs; type: [float,float,float]

        velocityOffset: velocity offset of the dampers, subtracted from the relative velocity, e.g. to drive a damper with a velocity instead of a user function; type: [float,float,float]

        springForceUserFunction: A Python function which computes the 3D force vector between the two marker points, if activeConnector=True; see description below; type: ObjectConnectorCartesianSpringDamperSpringForceUserFunction

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectConnectorCartesianSpringDamper

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, stiffness, damping, offset, velocityOffset, springForceUserFunction,
         activeConnector, Vshow, VdrawSize, Vcolor,) = range(45056, 45067)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], stiffness = [0.,0.,0.], damping = [0.,0.,0.], offset = [0.,0.,0.], velocityOffset = [0.,0.,0.], springForceUserFunction: Union[ObjectConnectorCartesianSpringDamperSpringForceUserFunction, int] = 0, activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.stiffness = np.array(stiffness)
        self.damping = np.array(damping)
        self.offset = np.array(offset)
        self.velocityOffset = np.array(velocityOffset)
        self.springForceUserFunction = springForceUserFunction
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectConnectorCartesianSpringDamper)

    def __iter__(self):
        yield 'objectType', 'ConnectorCartesianSpringDamper'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'stiffness', self.stiffness
        yield 'damping', self.damping
        yield 'offset', self.offset
        yield 'velocityOffset', self.velocityOffset
        yield 'springForceUserFunction', self.springForceUserFunction
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
CartesianSpringDamper = ObjectConnectorCartesianSpringDamper
VCartesianSpringDamper = VObjectConnectorCartesianSpringDamper

class VObjectConnectorRigidBodySpringDamper:
    """Visualization data for ObjectConnectorRigidBodySpringDamper.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size = diameter of spring; size == -1.f means that default connector size is used; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectConnectorRigidBodySpringDamper:
    """An 3D spring-damper element acting on relative displacements and relative rotations of two rigid body (position+orientation) markers.
    
    It represents a penalty-based rigid joint (or prismatic, revolute, etc.)
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers used in connector; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData (size depends on application) for dataCoordinates for user functions (e.g., implementing contact/friction user function); type: NodeIndex

        stiffness: stiffness [SI:N/m or Nm/rad] of translational, torsional and coupled springs; act against relative displacements in x, y, and z-direction as well as the relative angles (calculated as Euler angles); in the simplest case, the first 3 diagonal values correspond to the local stiffness in x,y,z direction and the last 3 diagonal values correspond to the rotational stiffness around x,y and z axis; type: array_like

        damping: damping [SI:N/(m/s) or Nm/(rad/s)] of translational, torsional and coupled dampers; very similar to stiffness, however, the rotational velocity is computed from the angular velocity vector; type: array_like

        rotationMarker0: DEPRECATED (since 1.12.244, removed in 2031): give the rotation to marker 0 as its localHT, e.g. MarkerBodyRigid(bodyNumber=b, localHT=exu.HT(rotation=A, translation=p)). local rotation matrix for marker 0; stiffness, damping, etc. components are measured in local coordinates relative to rotationMarker0; type: array_like

        rotationMarker1: DEPRECATED (since 1.12.244, removed in 2031): give the rotation to marker 1 as its localHT, e.g. MarkerBodyRigid(bodyNumber=b, localHT=exu.HT(rotation=A, translation=p)). local rotation matrix for marker 1; stiffness, damping, etc. components are measured in local coordinates relative to rotationMarker1; type: array_like

        offset: translational and rotational offset considered in the spring force calculation; type: array_like

        velocityOffset: translational and angular velocity offset in joint 0 coordinates, subtracted from the relative velocities in the damper force; e.g. to drive a damper with a velocity instead of a user function; type: array_like

        useIntrinsicFormulation: if True, the joint uses the intrinsic formulation, which is independent on order of markers, using a mid-point and mid-rotation for evaluation and application of connector forces and torques; this uses a Lie group formulation; in this case, the force/torque vector is computed from the stiffness matrix times the 6-vector of the SE3 matrix logarithm between the two marker positions/rotations, see the equations; type: bool

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        springForceTorqueUserFunction: A Python function which computes the 6D force-torque vector (3D force + 3D torque) between the two rigid body markers, if activeConnector=True; see description below; type: ObjectConnectorRigidBodySpringDamperSpringForceTorqueUserFunction

        postNewtonStepUserFunction: A Python function which computes the error of the PostNewtonStep; see description below; type: ObjectConnectorRigidBodySpringDamperPostNewtonStepUserFunction

        intrinsicFormulation: DEPRECATED (since 1.12.258, removed in 2031): use useIntrinsicFormulation

        visualization: visualization data, see VObjectConnectorRigidBodySpringDamper

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position`` + ``Orientation``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, stiffness, damping, rotationMarker0, rotationMarker1, offset,
         velocityOffset, useIntrinsicFormulation, activeConnector, springForceTorqueUserFunction,
         postNewtonStepUserFunction, Vshow, VdrawSize, Vcolor,) = range(46080, 46096)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), stiffness = IIDiagMatrix(rowsColumns=6,value=0.), damping = IIDiagMatrix(rowsColumns=6,value=0.), rotationMarker0 = IIDiagMatrix(rowsColumns=3,value=1), rotationMarker1 = IIDiagMatrix(rowsColumns=3,value=1), offset = [0.,0.,0.,0.,0.,0.], velocityOffset = [0.,0.,0.,0.,0.,0.], useIntrinsicFormulation = False, activeConnector = True, springForceTorqueUserFunction: Union[ObjectConnectorRigidBodySpringDamperSpringForceTorqueUserFunction, int] = 0, postNewtonStepUserFunction: Union[ObjectConnectorRigidBodySpringDamperPostNewtonStepUserFunction, int] = 0, intrinsicFormulation = None, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.stiffness = np.array(stiffness)
        self.damping = np.array(damping)
        self.rotationMarker0 = np.array(rotationMarker0)
        self.rotationMarker1 = np.array(rotationMarker1)
        self.offset = np.array(offset)
        self.velocityOffset = np.array(velocityOffset)
        self.useIntrinsicFormulation = useIntrinsicFormulation
        self.activeConnector = activeConnector
        self.springForceTorqueUserFunction = springForceTorqueUserFunction
        self.postNewtonStepUserFunction = postNewtonStepUserFunction
        self.intrinsicFormulation = intrinsicFormulation
        self.visualization = _ItemVisualization(visualization, VObjectConnectorRigidBodySpringDamper)

    def __iter__(self):
        yield 'objectType', 'ConnectorRigidBodySpringDamper'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'stiffness', self.stiffness
        yield 'damping', self.damping
        yield 'rotationMarker0', self.rotationMarker0
        yield 'rotationMarker1', self.rotationMarker1
        yield 'offset', self.offset
        yield 'velocityOffset', self.velocityOffset
        yield 'useIntrinsicFormulation', self.useIntrinsicFormulation
        yield 'activeConnector', self.activeConnector
        yield 'springForceTorqueUserFunction', self.springForceTorqueUserFunction
        yield 'postNewtonStepUserFunction', self.postNewtonStepUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]
        if self.intrinsicFormulation is not None:
            yield 'intrinsicFormulation', self.intrinsicFormulation

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
RigidBodySpringDamper = ObjectConnectorRigidBodySpringDamper
VRigidBodySpringDamper = VObjectConnectorRigidBodySpringDamper

class VObjectConnectorInterfaceSpringDamper:
    """Visualization data for ObjectConnectorInterfaceSpringDamper.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size = diameter of the spheres; size == -1.f means that default connector size is used; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectConnectorInterfaceSpringDamper:
    """An elastic layer between two interfaces: the relative displacement of the two interfaces at integration points over the interface - the nodes of the interface, or points given -, with a normal and a tangential stiffness and damping per point, or a traction user function for nonlinear laws, gaps and contact; on MarkerSuperElementInterface, whose fields give the deformation of the interface at the points, or on a rigid marker on one side, so that two reduced bodies cut at an interface deform as one body.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: the two markers: MarkerSuperElementInterface, or a rigid marker on one side or on both; type: ArrayMarkerIndex

        normalStiffness: the stiffness of the layer normal to the interface, of the whole layer for weights of the sum 1 [SI:N/m]; type: float

        tangentialStiffness: the stiffness of the layer in the plane of the interface [SI:N/m]; type: float

        normalDamping: the damping of the layer normal to the interface [SI:N/(m s)]; type: float

        tangentialDamping: the damping of the layer in the plane of the interface [SI:N/(m s)]; type: float

        integrationPoints: the coordinates of the integration points, one row per point, e.g. the points of exudyn.FEM.InterfaceQuadrature; no rows: the mesh nodes of the interface marker; type: array_like

        integrationWeights: the weights of the integration points; empty with no integrationPoints: the weighting factors of the interface marker; type: array_like

        tractionUserFunction: A Python function which computes the traction at an integration point instead of the linear law; see description below; type: ObjectConnectorInterfaceSpringDamperTractionUserFunction

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector; type: bool

        visualization: visualization data, see VObjectConnectorInterfaceSpringDamper

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position`` + ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, normalStiffness, tangentialStiffness, normalDamping, tangentialDamping,
         integrationPoints, integrationWeights, tractionUserFunction, activeConnector, Vshow, VdrawSize,
         Vcolor,) = range(47104, 47117)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], normalStiffness = 0., tangentialStiffness = 0., normalDamping = 0., tangentialDamping = 0., integrationPoints = [], integrationWeights = [], tractionUserFunction: Union[ObjectConnectorInterfaceSpringDamperTractionUserFunction, int] = 0, activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.normalStiffness = normalStiffness
        self.tangentialStiffness = tangentialStiffness
        self.normalDamping = normalDamping
        self.tangentialDamping = tangentialDamping
        self.integrationPoints = CheckForValidNumpyArray(integrationPoints)
        self.integrationWeights = np.array(integrationWeights)
        self.tractionUserFunction = tractionUserFunction
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectConnectorInterfaceSpringDamper)

    def __iter__(self):
        yield 'objectType', 'ConnectorInterfaceSpringDamper'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'normalStiffness', self.normalStiffness
        yield 'tangentialStiffness', self.tangentialStiffness
        yield 'normalDamping', self.normalDamping
        yield 'tangentialDamping', self.tangentialDamping
        yield 'integrationPoints', self.integrationPoints
        yield 'integrationWeights', self.integrationWeights
        yield 'tractionUserFunction', self.tractionUserFunction
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectJointInterface:
    """Visualization data for ObjectJointInterface.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size = diameter of the spheres; size == -1.f means that default joint size is used; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectJointInterface:
    """A joint of two interfaces: equal positions, equal rotations and equal amplitudes of the interface fields of two MarkerSuperElementInterface, by Lagrange multipliers, so that two reduced bodies cut at an interface deform as one body; with a rigid marker on one side, the fields of the other are held at zero.
    
    The constraint counterpart of ObjectConnectorInterfaceSpringDamper.
    
    Args:
        name: constraint's unique name

        markerNumbers: the two markers: MarkerSuperElementInterface, or a rigid marker on one side; type: ArrayMarkerIndex

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector; type: bool

        visualization: visualization data, see VObjectJointInterface

    Notes:
        Object has/provides the following types: ``Connector``, ``Constraint``

        Requested Marker type: ``Position`` + ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, activeConnector, Vshow, VdrawSize, Vcolor,) = range(48128, 48134)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectJointInterface)

    def __iter__(self):
        yield 'objectType', 'JointInterface'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectConnectorLinearSpringDamper:
    """Visualization data for ObjectConnectorLinearSpringDamper.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size = diameter of spring; size == -1.f means that default connector size is used; type: float

        drawAsCylinder: if this flag is True, the spring-damper is represented as cylinder; this may fit better if the spring-damper represents an actuator; type: bool

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., drawAsCylinder = False, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.drawAsCylinder = drawAsCylinder
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'drawAsCylinder', self.drawAsCylinder
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectConnectorLinearSpringDamper:
    """An linear spring-damper element acting on relative translations along given axis of local joint0 coordinate system.
    
    It connects to position and orientation-based markers; the linear spring-damper is intended to act within prismatic joints or in situations where only one translational axis is free; if the two markers rotate relative to each other, the spring-damper will always act in the local joint0 coordinate system.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers used in connector; type: ArrayMarkerIndex

        stiffness: torsional stiffness [SI:Nm/rad] against relative rotation; type: float

        damping: torsional damping [SI:Nm/(rad/s)]; type: float

        axisMarker0: local axis of spring-damper in marker 0 coordinates; this axis will co-move with marker :math:`m0`; if marker m0 is attached to ground, the spring-damper represents linear equations; type: [float,float,float]

        offset: translational offset considered in the spring force calculation (this can be used as position control input!); type: float

        velocityOffset: velocity offset considered in the damper force calculation (this can be used as velocity control input!); type: float

        force: additional constant force [SI:Nm] added to spring-damper; this can be used to prescribe a force between the two attached bodies (e.g., for actuation and control); type: float

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        springForceUserFunction: A Python function which computes the scalar force between the two rigid body markers along axisMarker0 in :math:`m0` coordinates, if activeConnector=True; see description below; type: ObjectConnectorLinearSpringDamperSpringForceUserFunction

        visualization: visualization data, see VObjectConnectorLinearSpringDamper

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position`` + ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, stiffness, damping, axisMarker0, offset, velocityOffset, force, activeConnector,
         springForceUserFunction, Vshow, VdrawSize, VdrawAsCylinder, Vcolor,) = range(49152, 49166)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], stiffness = 0., damping = 0., axisMarker0 = [1,0,0], offset = 0., velocityOffset = 0., force = 0., activeConnector = True, springForceUserFunction: Union[ObjectConnectorLinearSpringDamperSpringForceUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.stiffness = stiffness
        self.damping = damping
        self.axisMarker0 = np.array(axisMarker0)
        self.offset = offset
        self.velocityOffset = velocityOffset
        self.force = force
        self.activeConnector = activeConnector
        self.springForceUserFunction = springForceUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectConnectorLinearSpringDamper)

    def __iter__(self):
        yield 'objectType', 'ConnectorLinearSpringDamper'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'stiffness', self.stiffness
        yield 'damping', self.damping
        yield 'axisMarker0', self.axisMarker0
        yield 'offset', self.offset
        yield 'velocityOffset', self.velocityOffset
        yield 'force', self.force
        yield 'activeConnector', self.activeConnector
        yield 'springForceUserFunction', self.springForceUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'VdrawAsCylinder', dict(self.visualization)["drawAsCylinder"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
LinearSpringDamper = ObjectConnectorLinearSpringDamper
VLinearSpringDamper = VObjectConnectorLinearSpringDamper

class VObjectConnectorTorsionalSpringDamper:
    """Visualization data for ObjectConnectorTorsionalSpringDamper.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size = diameter of spring; size == -1.f means that default connector size is used; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectConnectorTorsionalSpringDamper:
    r"""An torsional spring-damper element acting on relative rotations around Z-axis of local joint0 coordinate system.
    
    It connects to orientation-based markers; if other rotation axis than the local joint0 Z axis shall be used, the joint rotationMarker0 / rotationMarker1 may be used. The joint perfectly extends a RevoluteJoint with a spring-damper, which can also be used to represent feedback control in an elegant and efficient way, by chosing appropriate user functions. It also allows to measure continuous / infinite rotations by making use of a NodeGeneric which compensates :math:`\pm \pi` jumps in the measured rotation (``OutputVariableType.Rotation``).
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers used in connector; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with 1 dataCoordinate for continuous rotation reconstruction; if this node is left to invalid index, it will not be used; type: NodeIndex

        stiffness: torsional stiffness [SI:Nm/rad] against relative rotation; type: float

        damping: torsional damping [SI:Nm/(rad/s)]; type: float

        rotationMarker0: DEPRECATED (since 1.12.244, removed in 2031): give the rotation to marker 0 as its localHT, e.g. MarkerBodyRigid(bodyNumber=b, localHT=exu.HT(rotation=A, translation=p)). local rotation matrix for marker 0; transforms joint into marker coordinates; type: array_like

        rotationMarker1: DEPRECATED (since 1.12.244, removed in 2031): give the rotation to marker 1 as its localHT, e.g. MarkerBodyRigid(bodyNumber=b, localHT=exu.HT(rotation=A, translation=p)). local rotation matrix for marker 1; transforms joint into marker coordinates; type: array_like

        offset: rotational offset considered in the spring torque calculation (this can be used as rotation control input!); type: float

        velocityOffset: angular velocity offset considered in the damper torque calculation (this can be used as angular velocity control input!); type: float

        torque: additional constant torque [SI:Nm] added to spring-damper; this can be used to prescribe a torque between the two attached bodies (e.g., for actuation and control); type: float

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        springTorqueUserFunction: A Python function which computes the scalar torque between the two rigid body markers in local joint0 coordinates, if activeConnector=True; see description below; type: ObjectConnectorTorsionalSpringDamperSpringTorqueUserFunction

        visualization: visualization data, see VObjectConnectorTorsionalSpringDamper

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Orientation``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, stiffness, damping, rotationMarker0, rotationMarker1, offset,
         velocityOffset, torque, activeConnector, springTorqueUserFunction, Vshow, VdrawSize, Vcolor,) = range(50176, 50191)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), stiffness = 0., damping = 0., rotationMarker0 = IIDiagMatrix(rowsColumns=3,value=1), rotationMarker1 = IIDiagMatrix(rowsColumns=3,value=1), offset = 0., velocityOffset = 0., torque = 0., activeConnector = True, springTorqueUserFunction: Union[ObjectConnectorTorsionalSpringDamperSpringTorqueUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.stiffness = stiffness
        self.damping = damping
        self.rotationMarker0 = np.array(rotationMarker0)
        self.rotationMarker1 = np.array(rotationMarker1)
        self.offset = offset
        self.velocityOffset = velocityOffset
        self.torque = torque
        self.activeConnector = activeConnector
        self.springTorqueUserFunction = springTorqueUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectConnectorTorsionalSpringDamper)

    def __iter__(self):
        yield 'objectType', 'ConnectorTorsionalSpringDamper'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'stiffness', self.stiffness
        yield 'damping', self.damping
        yield 'rotationMarker0', self.rotationMarker0
        yield 'rotationMarker1', self.rotationMarker1
        yield 'offset', self.offset
        yield 'velocityOffset', self.velocityOffset
        yield 'torque', self.torque
        yield 'activeConnector', self.activeConnector
        yield 'springTorqueUserFunction', self.springTorqueUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
TorsionalSpringDamper = ObjectConnectorTorsionalSpringDamper
VTorsionalSpringDamper = VObjectConnectorTorsionalSpringDamper

class VObjectConnectorCoordinateSpringDamper:
    """Visualization data for ObjectConnectorCoordinateSpringDamper.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size = diameter of spring; size == -1.f means that default connector size is used; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectConnectorCoordinateSpringDamper:
    """A 1D (scalar) spring-damper element acting on single ODE2 coordinates and connecting to coordinate-based markers.
    
    NOTE that the coordinate markers only measure the coordinate (=displacement), but the reference position is not included as compared to position-based markers!; the spring-damper can also act on rotational coordinates.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers used in connector; type: ArrayMarkerIndex

        stiffness: stiffness [SI:N/m] of spring; acts against relative value of coordinates; type: float

        damping: damping [SI:N/(m s)] of damper; acts against relative velocity of coordinates; type: float

        offset: offset between two coordinates (reference length of springs), see equation; type: float

        velocityOffset: velocity offset of the damper, subtracted from the relative velocity, see equation; e.g. to drive a damper with a velocity instead of a user function; type: float

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        springForceUserFunction: A Python function which defines the spring force with 8 parameters, see equations section / see description below; type: ObjectConnectorCoordinateSpringDamperSpringForceUserFunction

        visualization: visualization data, see VObjectConnectorCoordinateSpringDamper

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Coordinate``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, stiffness, damping, offset, velocityOffset, activeConnector,
         springForceUserFunction, Vshow, VdrawSize, Vcolor,) = range(51200, 51211)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], stiffness = 0., damping = 0., offset = 0., velocityOffset = 0., activeConnector = True, springForceUserFunction: Union[ObjectConnectorCoordinateSpringDamperSpringForceUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.stiffness = stiffness
        self.damping = damping
        self.offset = offset
        self.velocityOffset = velocityOffset
        self.activeConnector = activeConnector
        self.springForceUserFunction = springForceUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectConnectorCoordinateSpringDamper)

    def __iter__(self):
        yield 'objectType', 'ConnectorCoordinateSpringDamper'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'stiffness', self.stiffness
        yield 'damping', self.damping
        yield 'offset', self.offset
        yield 'velocityOffset', self.velocityOffset
        yield 'activeConnector', self.activeConnector
        yield 'springForceUserFunction', self.springForceUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
CoordinateSpringDamper = ObjectConnectorCoordinateSpringDamper
VCoordinateSpringDamper = VObjectConnectorCoordinateSpringDamper

class VObjectConnectorCoordinateSpringDamperExt:
    """Visualization data for ObjectConnectorCoordinateSpringDamperExt.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size = diameter of spring; size == -1.f means that default connector size is used; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectConnectorCoordinateSpringDamperExt:
    r"""A 1D (scalar) spring-damper element acting on single ODE2 coordinates, same as ObjectConnectorCoordinateSpringDamper but with extended features: friction, limit stops and a backlash (play), whose switching states are kept in a data node.
    
    It has different user function interface and additional data node as compared to ObjectConnectorCoordinateSpringDamper, but otherwise behaves very similar. The CoordinateSpringDamperExt is very useful for a single axis of a robot, a drive or a gear stage, also modelled with a KinematicTree, as it can add friction, limits and play based on physical properties. It is highly recommended, to use the bristle model for friction with frictionProportionalZone=0 in case of implicit integrators (GeneralizedAlpha) as it converges better.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers used in connector; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData for 3 data coordinates (friction mode, last sticking position, limit stop state), 4 with backlash (and the flank state), 6 with an impactModel of the limit stops or the backlash (and the two impact velocities), see description for details; must exist in case of bristle friction model, limit stops, backlash or postNewtonStepUserFunction; type: NodeIndex

        stiffness: stiffness [SI:N/m] of spring; acts against relative value of coordinates; type: float

        damping: damping [SI:N/(m s)] of damper; acts against relative velocity of coordinates; type: float

        offset: offset between two coordinates (reference length of springs), see equation; it can be used to represent the pre-scribed drive coordinate; type: float

        velocityOffset: velocity offset of the damper force, see equation; also passed to springForceUserFunction; type: float

        factor0: marker 0 coordinate is multiplied with factor0; type: float

        factor1: marker 1 coordinate is multiplied with factor1; type: float

        dynamicFrictionForce: dynamic (dry, Coulomb) friction force [SI:N] against relative velocity when sliding; assuming a normal force :math:`f_N`, the friction force can be interpreted as :math:`f_\mu = \mu f_N`; type: float

        staticFrictionOffsetForce: static (dry) friction offset force [SI:N]; assuming a normal force :math:`f_N`, the friction force is limited by :math:`f_\mu \le (\mu_{so} + \mu_d) f_N = f_{\mu_d} + f_{\mu_{so}}`; type: float

        stickingStiffness: stiffness of bristles in sticking case  [SI:N/m]; type: float

        stickingDamping: damping of bristles in sticking case  [SI:N/(m/s)]; type: float

        exponentialDecayStatic: relative velocity for exponential decay of static friction offset force [SI:m/s] against relative velocity; at :math:`\Delta v = v_\mathrm{exp}`, the static friction offset force is reduced to 36.8%; type: float

        viscousFrictionFactor: viscous friction factor [SI:N s/m]: the friction force part proportional to the relative velocity, acting against it in the sliding case; without dry friction and with frictionProportionalZone = 0, a damping on the relative velocity; type: float

        frictionProportionalZone: if non-zero, a regularized Stribeck model is used, regularizing friction force around zero velocity - leading to zero friction force in case of zero velocity; this does not require a data node at all; if zero, the bristle model is used, which requires a data node which contains previous friction state and last sticking position; type: float

        limitStopsUpper: upper (maximum) value [SI:m] of coordinate before limit is activated; defined relative to the two marker coordinates; type: float

        limitStopsLower: lower (minimum) value [SI:m] of coordinate before limit is activated; defined relative to the two marker coordinates; type: float

        limitStopsStiffness: stiffness [SI:N/m] of limit stop (contact stiffness), added to stiffness in contact; the contact law of impactModel, which never pulls; type: float

        limitStopsDamping: damping [SI:N/(m/s)] of limit stop (contact damping), added to damping in contact; the contact law of impactModel, which never pulls; type: float

        useLimitStops: if True, limit stops are considered and parameters must be set accordingly; furthermore, the data node is needed; type: bool

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        springForceUserFunction: A Python function which defines the spring force with 14 arguments, replacing the built-in law with its friction, limit stops and backlash, see equations section / see description below; type: ObjectConnectorCoordinateSpringDamperExtSpringForceUserFunction

        backlash: width [SI:m] of the play about the offset, between the flanks at :math:`x_\mathrm{off} \pm b/2`; 0 means no backlash; with backlash, the data node has 4 data coordinates; type: float

        backlashStiffness: stiffness [SI:N/m] of the flank contact of the backlash, added to stiffness in contact (e.g. the mesh stiffness of a gear less the remaining stiffness inside the play); the contact law of impactModel, which never pulls; type: float

        backlashDamping: damping [SI:N/(m/s)] of the flank contact of the backlash, added to damping in contact; it acts on the velocity relative to the flanks, :math:`v - v_\mathrm{off}`; type: float

        impactModel: the impact model of the limit stops and the flanks of the backlash, see ContactImpactModel: Linear (only limitStopsDamping and backlashDamping), HuntCrossley or GonthierCarvalhoMartins, the latter much more accurate regarding the coefficient of restitution in the full range (0, 1]; the integers 0, 1, 2 are accepted as well; with HuntCrossley or GonthierCarvalhoMartins, the data node has 6 data coordinates

        restitutionCoefficient: coefficient of restitution [SI:1] of the limit stops and the flanks, used by the impact models HuntCrossley and GonthierCarvalhoMartins; 0 < :math:`e_\mathrm{res}` <= 1; type: float

        minimumImpactVelocity: lower bound [SI:m/s] of the impact velocity in the impact models; a larger damping at low impact velocities and in permanent contact; type: float

        postNewtonStepUserFunction: A Python function which updates the data coordinates after each Newton iteration and returns the error of the switch and a recommended step size, replacing the built-in switching of friction, limit stops and backlash; needs nodeNumber; see the section on the Post Newton Step; type: ObjectConnectorCoordinateSpringDamperExtPostNewtonStepUserFunction

        fDynamicFriction: DEPRECATED (since 1.12.258, removed in 2031): use dynamicFrictionForce

        fStaticFrictionOffset: DEPRECATED (since 1.12.258, removed in 2031): use staticFrictionOffsetForce

        fViscousFriction: DEPRECATED (since 1.12.258, removed in 2031): use viscousFrictionFactor

        visualization: visualization data, see VObjectConnectorCoordinateSpringDamperExt

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Coordinate``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, stiffness, damping, offset, velocityOffset, factor0, factor1,
         dynamicFrictionForce, staticFrictionOffsetForce, stickingStiffness, stickingDamping,
         exponentialDecayStatic, viscousFrictionFactor, frictionProportionalZone, limitStopsUpper,
         limitStopsLower, limitStopsStiffness, limitStopsDamping, useLimitStops, activeConnector,
         springForceUserFunction, backlash, backlashStiffness, backlashDamping, impactModel,
         restitutionCoefficient, minimumImpactVelocity, postNewtonStepUserFunction, Vshow, VdrawSize, Vcolor,) = range(52224, 52257)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), stiffness = 0., damping = 0., offset = 0., velocityOffset = 0., factor0 = 1., factor1 = 1., dynamicFrictionForce = 0., staticFrictionOffsetForce = 0., stickingStiffness = 0., stickingDamping = 0., exponentialDecayStatic = 0.001, viscousFrictionFactor = 0., frictionProportionalZone = 0., limitStopsUpper = 0., limitStopsLower = 0., limitStopsStiffness = 0., limitStopsDamping = 0., useLimitStops = False, activeConnector = True, springForceUserFunction: Union[ObjectConnectorCoordinateSpringDamperExtSpringForceUserFunction, int] = 0, backlash = 0., backlashStiffness = 0., backlashDamping = 0., impactModel = exudyn.ContactImpactModel.Linear, restitutionCoefficient = 1., minimumImpactVelocity = 0., postNewtonStepUserFunction: Union[ObjectConnectorCoordinateSpringDamperExtPostNewtonStepUserFunction, int] = 0, fDynamicFriction = None, fStaticFrictionOffset = None, fViscousFriction = None, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.stiffness = stiffness
        self.damping = damping
        self.offset = offset
        self.velocityOffset = velocityOffset
        self.factor0 = factor0
        self.factor1 = factor1
        self.dynamicFrictionForce = dynamicFrictionForce
        self.staticFrictionOffsetForce = staticFrictionOffsetForce
        self.stickingStiffness = stickingStiffness
        self.stickingDamping = stickingDamping
        self.exponentialDecayStatic = exponentialDecayStatic
        self.viscousFrictionFactor = viscousFrictionFactor
        self.frictionProportionalZone = frictionProportionalZone
        self.limitStopsUpper = limitStopsUpper
        self.limitStopsLower = limitStopsLower
        self.limitStopsStiffness = limitStopsStiffness
        self.limitStopsDamping = limitStopsDamping
        self.useLimitStops = useLimitStops
        self.activeConnector = activeConnector
        self.springForceUserFunction = springForceUserFunction
        self.backlash = backlash
        self.backlashStiffness = backlashStiffness
        self.backlashDamping = backlashDamping
        self.impactModel = impactModel
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.postNewtonStepUserFunction = postNewtonStepUserFunction
        self.fDynamicFriction = fDynamicFriction
        self.fStaticFrictionOffset = fStaticFrictionOffset
        self.fViscousFriction = fViscousFriction
        self.visualization = _ItemVisualization(visualization, VObjectConnectorCoordinateSpringDamperExt)

    def __iter__(self):
        yield 'objectType', 'ConnectorCoordinateSpringDamperExt'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'stiffness', self.stiffness
        yield 'damping', self.damping
        yield 'offset', self.offset
        yield 'velocityOffset', self.velocityOffset
        yield 'factor0', self.factor0
        yield 'factor1', self.factor1
        yield 'dynamicFrictionForce', self.dynamicFrictionForce
        yield 'staticFrictionOffsetForce', self.staticFrictionOffsetForce
        yield 'stickingStiffness', self.stickingStiffness
        yield 'stickingDamping', self.stickingDamping
        yield 'exponentialDecayStatic', self.exponentialDecayStatic
        yield 'viscousFrictionFactor', self.viscousFrictionFactor
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'limitStopsUpper', self.limitStopsUpper
        yield 'limitStopsLower', self.limitStopsLower
        yield 'limitStopsStiffness', self.limitStopsStiffness
        yield 'limitStopsDamping', self.limitStopsDamping
        yield 'useLimitStops', self.useLimitStops
        yield 'activeConnector', self.activeConnector
        yield 'springForceUserFunction', self.springForceUserFunction
        yield 'backlash', self.backlash
        yield 'backlashStiffness', self.backlashStiffness
        yield 'backlashDamping', self.backlashDamping
        yield 'impactModel', self.impactModel
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'postNewtonStepUserFunction', self.postNewtonStepUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]
        if self.fDynamicFriction is not None:
            yield 'fDynamicFriction', self.fDynamicFriction
        if self.fStaticFrictionOffset is not None:
            yield 'fStaticFrictionOffset', self.fStaticFrictionOffset
        if self.fViscousFriction is not None:
            yield 'fViscousFriction', self.fViscousFriction

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
CoordinateSpringDamperExt = ObjectConnectorCoordinateSpringDamperExt
VCoordinateSpringDamperExt = VObjectConnectorCoordinateSpringDamperExt

class VObjectConnectorGravity:
    """Visualization data for ObjectConnectorGravity.
    
    Args:
        show: set true to draw a line between the two markers, e.g. to see which bodies attract each other; type: bool

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = False, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectConnectorGravity:
    """A connector for additing forces due to gravitational fields beween two bodies, which can be used for aerospace and small-scale astronomical problems.
    
    NOTE: DO NOT USE this connector for adding gravitational forces (loads), which should be using LoadMassProportional, which is acting global and always in the same direction.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers used in connector; type: ArrayMarkerIndex

        gravitationalConstant: gravitational constant [SI:m:math:`^3`kg:math:`^{-1}`s:math:`^{-2}`)]; while not recommended, a negative constant gan represent a repulsive force; type: float

        mass0: mass [SI:kg] of object attached to marker :math:`m0`; type: float

        mass1: mass [SI:kg] of object attached to marker :math:`m1`; type: float

        minDistanceRegularization: distance [SI:m] at which a regularization is added in order to avoid singularities, if objects come close; type: float

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectConnectorGravity

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, gravitationalConstant, mass0, mass1, minDistanceRegularization, activeConnector,
         Vshow, Vcolor,) = range(53248, 53257)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], gravitationalConstant = 6.6743e-11, mass0 = 0., mass1 = 0., minDistanceRegularization = 0., activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.gravitationalConstant = gravitationalConstant
        self.mass0 = mass0
        self.mass1 = mass1
        self.minDistanceRegularization = minDistanceRegularization
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectConnectorGravity)

    def __iter__(self):
        yield 'objectType', 'ConnectorGravity'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'gravitationalConstant', self.gravitationalConstant
        yield 'mass0', self.mass0
        yield 'mass1', self.mass1
        yield 'minDistanceRegularization', self.minDistanceRegularization
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
ConnectorGravity = ObjectConnectorGravity
VConnectorGravity = VObjectConnectorGravity

class VObjectConnectorHydraulicActuatorSimple:
    """Visualization data for ObjectConnectorHydraulicActuatorSimple.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        cylinderRadius: radius for drawing of cylinder; type: float

        rodRadius: radius for drawing of rod; type: float

        pistonRadius: radius for drawing of piston (if drawn transparent); type: float

        pistonLength: radius for drawing of piston (if drawn transparent); type: float

        rodMountRadius: radius for drawing of rod mount sphere; type: float

        baseMountRadius: radius for drawing of base mount sphere; type: float

        baseMountLength: radius for drawing of base mount sphere; type: float

        colorCylinder: RGBA cylinder color; if R==-1, use default connector color; type: [float,float,float,float]

        colorPiston: RGBA piston color; type: [float,float,float,float]

    """
    def __init__(self, show = True, cylinderRadius = 0.05, rodRadius = 0.03, pistonRadius = 0.04, pistonLength = 0.001, rodMountRadius = 0., baseMountRadius = 0., baseMountLength = 0., colorCylinder = [-1.,-1.,-1.,-1.], colorPiston = [0.8,0.8,0.8,1.]):
        self.show = show
        self.cylinderRadius = cylinderRadius
        self.rodRadius = rodRadius
        self.pistonRadius = pistonRadius
        self.pistonLength = pistonLength
        self.rodMountRadius = rodMountRadius
        self.baseMountRadius = baseMountRadius
        self.baseMountLength = baseMountLength
        self.colorCylinder = np.array(colorCylinder)
        self.colorPiston = np.array(colorPiston)

    def __iter__(self):
        yield 'show', self.show
        yield 'cylinderRadius', self.cylinderRadius
        yield 'rodRadius', self.rodRadius
        yield 'pistonRadius', self.pistonRadius
        yield 'pistonLength', self.pistonLength
        yield 'rodMountRadius', self.rodMountRadius
        yield 'baseMountRadius', self.baseMountRadius
        yield 'baseMountLength', self.baseMountLength
        yield 'colorCylinder', self.colorCylinder
        yield 'colorPiston', self.colorPiston

    def __repr__(self):
        return str(dict(self))

class ObjectConnectorHydraulicActuatorSimple:
    r"""A basic hydraulic actuator with pressure build up equations, double-acting, or single-acting with chamberCrossSection1 = 0.
    
    The actuator follows a valve input value, which results in a in- or outflow of fluid depending on the pressure difference. Valve values are set by parameters, e.g. with the ``MainSystem`` ``PreStepUserFunction(...)``. Optional end stops at the stroke limits 0 and strokeLength, with a data node.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers used in connector; type: ArrayMarkerIndex

        nodeNumbers: the node number of a NodeGenericODE1 for the 2 hydraulic pressures (reference values for this node must be zero), and, with end stops (:math:`k_{st} > 0`), the node number of a NodeGenericData for the state of the stops, with 1 data coordinate, 2 with an impactModel other than Linear; type: ArrayNodeIndex

        offsetLength: offset length [SI:m] of cylinder, representing minimal distance between the two bushings at stroke=0; type: float

        strokeLength: stroke length [SI:m] of cylinder, representing maximum extension relative to :math:`L_o`; the measured distance between the markers is :math:`L_s+L_o`; type: float

        chamberCrossSection0: cross section [SI:m:math:`^2`] of chamber (inner cylinder) at piston head (nut) side (0); type: float

        chamberCrossSection1: cross section [SI:m:math:`^2`] of chamber at piston rod side (1); usually smaller than chamberCrossSection0; 0, the default, for a single-acting cylinder, whose rod side has no pressure force; type: float

        hoseVolume0: hose volume [SI:m:math:`^3`] at piston head (nut) side (0); as the effective bulk modulus would go to infinity at stroke length zero, the hose volume must be greater than zero; type: float

        hoseVolume1: hose volume [SI:m:math:`^3`] at piston rod side (1); as the effective bulk modulus would go to infinity at max. stroke length, the hose volume must be greater than zero; type: float

        valveOpening0: relative opening of valve :math:`[-1 \ldots 1]` [SI:1] at piston head (nut) side (0); positive value is valve opening towards system pressure, negative value is valve opening towards tank pressure; zero means closed valve; type: float

        valveOpening1: relative opening of valve :math:`[-1 \ldots 1]` [SI:1] at piston rod side (1); positive value is valve opening towards system pressure, negative value is valve opening towards tank pressure; zero means closed valve; type: float

        actuatorDamping: damping [SI:N/(m:math:`\,`s)] of hydraulic actuator (against actuator axial velocity); type: float

        oilBulkModulus: bulk modulus of oil [SI:N/(m:math:`^2`)]; type: float

        cylinderBulkModulus: bulk modulus of cylinder [SI:N/(m:math:`^2`)]; in fact, this is value represents the effect of the cylinder stiffness on the effective bulk modulus; type: float

        hoseBulkModulus: bulk modulus of hose [SI:N/(m:math:`^2`)]; in fact, this is value represents the effect of the hose stiffness on the effective bulk modulus; type: float

        nominalFlow: nominal flow of oil through valve [SI:m:math:`^3`/s]; type: float

        systemPressure: system pressure [SI:N/(m:math:`^2`)]; type: float

        tankPressure: tank pressure [SI:N/(m:math:`^2`)]; type: float

        transitionPressureDifference: pressure difference [SI:N/(m:math:`^2`)] over a valve below which the square root of the flow characteristic is replaced by a cubic polynomial with a finite derivative at 0; the default 1e4 (0.1 bar) changes the flow only near a chamber at the system or tank pressure; type: float

        limitStopsStiffness: stiffness [SI:N/m] of the end stops at the stroke 0 and strokeLength; 0: no end stops; with end stops, nodeNumbers needs the data node; type: float

        limitStopsDamping: damping [SI:N/(m/s)] of the end stops, in contact only; the stops never pull; type: float

        impactModel: the impact model of the end stops, see ContactImpactModel: Linear (only limitStopsDamping), HuntCrossley or GonthierCarvalhoMartins; the integers 0, 1, 2 are accepted as well; with HuntCrossley or GonthierCarvalhoMartins, the data node has 2 data coordinates

        restitutionCoefficient: coefficient of restitution [SI:1] of the end stops, used by the impact models HuntCrossley and GonthierCarvalhoMartins; 0 < :math:`e_\mathrm{res}` <= 1; type: float

        minimumImpactVelocity: lower bound [SI:m/s] of the impact velocity in the impact models; a larger damping at low impact velocities and in permanent contact; type: float

        useChamberVolumeChange: if True, the pressure build up equations include the change of oil stiffness due to change of chamber volume; type: bool

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectConnectorHydraulicActuatorSimple

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumbers, offsetLength, strokeLength, chamberCrossSection0,
         chamberCrossSection1, hoseVolume0, hoseVolume1, valveOpening0, valveOpening1, actuatorDamping,
         oilBulkModulus, cylinderBulkModulus, hoseBulkModulus, nominalFlow, systemPressure, tankPressure,
         transitionPressureDifference, limitStopsStiffness, limitStopsDamping, impactModel,
         restitutionCoefficient, minimumImpactVelocity, useChamberVolumeChange, activeConnector, Vshow,
         VcylinderRadius, VrodRadius, VpistonRadius, VpistonLength, VrodMountRadius, VbaseMountRadius,
         VbaseMountLength, VcolorCylinder, VcolorPiston,) = range(54272, 54308)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumbers = [], offsetLength = 0., strokeLength = 0., chamberCrossSection0 = 0., chamberCrossSection1 = 0., hoseVolume0 = 0., hoseVolume1 = 0., valveOpening0 = 0., valveOpening1 = 0., actuatorDamping = 0., oilBulkModulus = 0., cylinderBulkModulus = 0., hoseBulkModulus = 0., nominalFlow = 0., systemPressure = 0., tankPressure = 0., transitionPressureDifference = 10000., limitStopsStiffness = 0., limitStopsDamping = 0., impactModel = exudyn.ContactImpactModel.Linear, restitutionCoefficient = 1., minimumImpactVelocity = 0., useChamberVolumeChange = False, activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumbers = copy.copy(nodeNumbers)
        self.offsetLength = offsetLength
        self.strokeLength = strokeLength
        self.chamberCrossSection0 = chamberCrossSection0
        self.chamberCrossSection1 = chamberCrossSection1
        self.hoseVolume0 = hoseVolume0
        self.hoseVolume1 = hoseVolume1
        self.valveOpening0 = valveOpening0
        self.valveOpening1 = valveOpening1
        self.actuatorDamping = actuatorDamping
        self.oilBulkModulus = oilBulkModulus
        self.cylinderBulkModulus = cylinderBulkModulus
        self.hoseBulkModulus = hoseBulkModulus
        self.nominalFlow = nominalFlow
        self.systemPressure = systemPressure
        self.tankPressure = tankPressure
        self.transitionPressureDifference = transitionPressureDifference
        self.limitStopsStiffness = limitStopsStiffness
        self.limitStopsDamping = limitStopsDamping
        self.impactModel = impactModel
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.useChamberVolumeChange = useChamberVolumeChange
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectConnectorHydraulicActuatorSimple)

    def __iter__(self):
        yield 'objectType', 'ConnectorHydraulicActuatorSimple'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumbers', self.nodeNumbers
        yield 'offsetLength', self.offsetLength
        yield 'strokeLength', self.strokeLength
        yield 'chamberCrossSection0', self.chamberCrossSection0
        yield 'chamberCrossSection1', self.chamberCrossSection1
        yield 'hoseVolume0', self.hoseVolume0
        yield 'hoseVolume1', self.hoseVolume1
        yield 'valveOpening0', self.valveOpening0
        yield 'valveOpening1', self.valveOpening1
        yield 'actuatorDamping', self.actuatorDamping
        yield 'oilBulkModulus', self.oilBulkModulus
        yield 'cylinderBulkModulus', self.cylinderBulkModulus
        yield 'hoseBulkModulus', self.hoseBulkModulus
        yield 'nominalFlow', self.nominalFlow
        yield 'systemPressure', self.systemPressure
        yield 'tankPressure', self.tankPressure
        yield 'transitionPressureDifference', self.transitionPressureDifference
        yield 'limitStopsStiffness', self.limitStopsStiffness
        yield 'limitStopsDamping', self.limitStopsDamping
        yield 'impactModel', self.impactModel
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'useChamberVolumeChange', self.useChamberVolumeChange
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VcylinderRadius', dict(self.visualization)["cylinderRadius"]
        yield 'VrodRadius', dict(self.visualization)["rodRadius"]
        yield 'VpistonRadius', dict(self.visualization)["pistonRadius"]
        yield 'VpistonLength', dict(self.visualization)["pistonLength"]
        yield 'VrodMountRadius', dict(self.visualization)["rodMountRadius"]
        yield 'VbaseMountRadius', dict(self.visualization)["baseMountRadius"]
        yield 'VbaseMountLength', dict(self.visualization)["baseMountLength"]
        yield 'VcolorCylinder', dict(self.visualization)["colorCylinder"]
        yield 'VcolorPiston', dict(self.visualization)["colorPiston"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
HydraulicActuatorSimple = ObjectConnectorHydraulicActuatorSimple
VHydraulicActuatorSimple = VObjectConnectorHydraulicActuatorSimple

class VObjectConnectorUser:
    """Visualization data for ObjectConnectorUser.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        graphicsDataUserFunction: A Python function which returns a list of graphics data in global coordinates, drawn for the connector, e.g. a spring as a line; it is called in the main thread and may slow down the visualization; type: ObjectConnectorUserGraphicsDataUserFunction

    """
    def __init__(self, show = True, graphicsDataUserFunction: Union[ObjectConnectorUserGraphicsDataUserFunction, int] = 0):
        self.show = show
        self.graphicsDataUserFunction = graphicsDataUserFunction

    def __iter__(self):
        yield 'show', self.show
        yield 'graphicsDataUserFunction', self.graphicsDataUserFunction

    def __repr__(self):
        return str(dict(self))

class ObjectConnectorUser:
    """A connector of two markers whose forces are a user function of the frames and twists of the markers - their positions, rotations, velocities and angular velocities -: it returns the forces and torques on the markers, which the connector applies through the marker Jacobians - a spring-damper, a bushing, a contact of two points -, also as symbolic user function.
    
    For forces at points of a body that the function computes itself, as a contact searching the closest point on a flexible body, a second user function reads any number of markers of any type and applies forces through them. A NodeGenericData keeps a state, which a postNewtonStepUserFunction updates, as for contact or friction; its Jacobian is computed numerically.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: the markers: two Position markers for the forceUserFunction; at least one of any type for the markerAccessUserFunction; the user functions get them in this order; type: ArrayMarkerIndex

        requestedMarkerType: the types every marker must provide, checked at Assemble, e.g. exu.MarkerType.Position, or exu.MarkerType.Position | exu.MarkerType.Orientation for torques; exu.MarkerType._None: markers of any type

        nodeNumber: node number of a NodeGenericData, whose data coordinates the user functions get, e.g. the state of a contact; optional, needed for a postNewtonStepUserFunction; type: NodeIndex

        parameters: the parameters of the connector, of any length, passed to the user function; see exudyn.advancedUtilities.ParameterLayout; type: array_like

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector; type: bool

        forceUserFunction: A Python or symbolic user function which returns the forces (and torques) on the two markers from their states; without it and without markerAccessUserFunction, the connector applies no forces; type: ObjectConnectorUserForceUserFunction

        markerAccessUserFunction: A Python user function which reads the markers and applies forces through them, also at points of their bodies it computes, e.g. for a contact on a flexible body; instead of forceUserFunction, not recordable; type: ObjectConnectorUserMarkerAccessUserFunction

        postNewtonStepUserFunction: A Python user function of the frames and twists of the markers which returns the error of the switch, a recommended step size and the new data coordinates of the data node after each Newton iteration, for contact, friction and other discontinuous states; needs nodeNumber; type: ObjectConnectorUserPostNewtonStepUserFunction

        visualization: visualization data, see VObjectConnectorUser

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``_None`` + ``Position``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, requestedMarkerType, nodeNumber, parameters, activeConnector, forceUserFunction,
         markerAccessUserFunction, postNewtonStepUserFunction, Vshow, VgraphicsDataUserFunction,) = range(55296, 55307)

    def __init__(self, name = '', markerNumbers = [], requestedMarkerType = exudyn.MarkerType._None, nodeNumber = exudyn.InvalidIndex(), parameters = [], activeConnector = True, forceUserFunction: Union[ObjectConnectorUserForceUserFunction, int] = 0, markerAccessUserFunction: Union[ObjectConnectorUserMarkerAccessUserFunction, int] = 0, postNewtonStepUserFunction: Union[ObjectConnectorUserPostNewtonStepUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.requestedMarkerType = requestedMarkerType
        self.nodeNumber = nodeNumber
        self.parameters = CheckForValidNumpyArray(parameters)
        self.activeConnector = activeConnector
        self.forceUserFunction = forceUserFunction
        self.markerAccessUserFunction = markerAccessUserFunction
        self.postNewtonStepUserFunction = postNewtonStepUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectConnectorUser)

    def __iter__(self):
        yield 'objectType', 'ConnectorUser'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'requestedMarkerType', self.requestedMarkerType
        yield 'nodeNumber', self.nodeNumber
        yield 'parameters', self.parameters
        yield 'activeConnector', self.activeConnector
        yield 'forceUserFunction', self.forceUserFunction
        yield 'markerAccessUserFunction', self.markerAccessUserFunction
        yield 'postNewtonStepUserFunction', self.postNewtonStepUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VgraphicsDataUserFunction', dict(self.visualization)["graphicsDataUserFunction"]

    def __repr__(self):
        return str(dict(self))

class VObjectJointUser:
    """Visualization data for ObjectJointUser.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        graphicsDataUserFunction: A Python function which returns a list of graphics data in global coordinates, drawn for the joint, e.g. a cylinder along the axis of a revolute joint; it is called in the main thread and may slow down the visualization; type: ObjectJointUserGraphicsDataUserFunction

    """
    def __init__(self, show = True, graphicsDataUserFunction: Union[ObjectJointUserGraphicsDataUserFunction, int] = 0):
        self.show = show
        self.graphicsDataUserFunction = graphicsDataUserFunction

    def __iter__(self):
        yield 'show', self.show
        yield 'graphicsDataUserFunction', self.graphicsDataUserFunction

    def __repr__(self):
        return str(dict(self))

class ObjectJointUser:
    """A joint on two rigid markers whose constraint equations are a Python user function of the frames of the markers, their positions and rotation matrices.
    
    It has 1 to 6 equations, e.g. for a screw joint, a coupling of rotation and translation or a joint whose axes depend on the motion; the reaction forces and torques follow from the Lagrange multipliers, and the derivative of the equations is a second user function.
    
    Args:
        name: constraints's unique name

        markerNumbers: two rigid markers, whose frames the constraintUserFunction gets; type: ArrayMarkerIndex

        numberOfConstraints: the number of constraint equations, 1 to 6

        parameters: the parameters of the joint, of any length, passed to the user functions; see exudyn.advancedUtilities.ParameterLayout; type: array_like

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        constraintUserFunction: A Python user function which computes the constraint equations from the frames of the two markers; needed for an active joint; type: ObjectJointUserConstraintUserFunction

        jacobianUserFunction: A Python user function which computes the derivative of the constraint equations by the translations and rotation increments of the markers; needed for an active joint, it is not approximated numerically; type: ObjectJointUserJacobianUserFunction

        visualization: visualization data, see VObjectJointUser

    Notes:
        Object has/provides the following types: ``Connector``, ``Constraint``

        Requested Marker type: ``Position`` + ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, numberOfConstraints, parameters, activeConnector, constraintUserFunction,
         jacobianUserFunction, Vshow, VgraphicsDataUserFunction,) = range(56320, 56329)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], numberOfConstraints = 1, parameters = [], activeConnector = True, constraintUserFunction: Union[ObjectJointUserConstraintUserFunction, int] = 0, jacobianUserFunction: Union[ObjectJointUserJacobianUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.numberOfConstraints = numberOfConstraints
        self.parameters = CheckForValidNumpyArray(parameters)
        self.activeConnector = activeConnector
        self.constraintUserFunction = constraintUserFunction
        self.jacobianUserFunction = jacobianUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectJointUser)

    def __iter__(self):
        yield 'objectType', 'JointUser'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'numberOfConstraints', self.numberOfConstraints
        yield 'parameters', self.parameters
        yield 'activeConnector', self.activeConnector
        yield 'constraintUserFunction', self.constraintUserFunction
        yield 'jacobianUserFunction', self.jacobianUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VgraphicsDataUserFunction', dict(self.visualization)["graphicsDataUserFunction"]

    def __repr__(self):
        return str(dict(self))

class VObjectConnectorReevingSystemSprings:
    """Visualization data for ObjectConnectorReevingSystemSprings.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        ropeRadius: radius of rope, drawn as one tube along the free spans and the arcs on the sheaves; visualizationSettings.general.cylinderTiling segments around it, connectors.curveTiling segments per full turn of an arc; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, ropeRadius = 0.001, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.ropeRadius = ropeRadius
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'ropeRadius', self.ropeRadius
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectConnectorReevingSystemSprings:
    r"""A rD reeving system defined by a list of torque-free and friction-free sheaves or points that are connected with one rope (modelled as massless spring).
    
    NOTE that the spring can undergo tension AND compression (in order to avoid compression, use a PreStepUserFunction to turn off stiffness and damping in this case!). The force is assumed to be constant all over the rope. The sheaves or connection points are defined by :math:`nr` rigid body markers :math:`[m_0, \, m_1, \, \ldots, \, m_{nr-1}]`. At both ends of the rope there may be a prescribed motion coupled to a coordinate marker each, given by :math:`m_{c0}` and :math:`m_{c1}` .
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of position or rigid body markers used in reeving system and optional two coordinate markers (:math:`m_{c0}, \, m_{c1}`); the first marker :math:`m_0` and the last rigid body marker :math:`m_{nr-1}` represent the ends of the rope and are directly connected to a position; the markers :math:`m_1, \, \ldots, \, m_{nr-2}` can be connected to sheaves, for which a radius and an axis can be prescribed. The coordinate markers are optional and represent prescribed length at the rope ends (marker :math:`m_{c0}` is added length at start, marker :math:`m_{c1}` is added length at end of the rope in the reeving system); type: ArrayMarkerIndex

        hasCoordinateMarkers: flag, which determines, the list of markers (markerNumbers) contains two coordinate markers at the end of the list, representing the prescribed change of length at both ends; type: bool

        coordinateFactors: factors which are multiplied with the values of coordinate markers; this can be used, e.g., to change directions or to transform rotations (revolutions of a sheave) into change of length; type: [float,float]

        stiffnessPerLength: stiffness per length [SI:N/m/m] of rope; in case of cross section :math:`A` and Young's modulus :math:`E`, this parameter results in :math:`E\cdot A`; the effective stiffness of the reeving system is computed as :math:`EA/L` in which :math:`L` is the current length of the rope; type: float

        dampingPerLength: axial damping per length [SI:N/(m/s)/m] of rope; the effective damping coefficient of the reeving system is computed as :math:`DA/L` in which :math:`L` is the current length of the rope; type: float

        dampingTorsional: torsional damping [SI:Nms] between sheaves; this effect can damp rotations around the rope axis, pairwise between sheaves; this parameter is experimental; type: float

        dampingShear: damping of shear motion [SI:Ns] between sheaves; this effect can damp motion perpendicular to the rope between each pair of sheaves; this parameter is experimental; type: float

        regularizationForce: small regularization force [SI:N] in order to avoid large compressive forces; this regularization force can either be :math:`<0` (using a linear tension/compression spring model) or :math:`>0`, which restricts forces in the rope to be always :math:`\ge -F_{reg}`. Note that smaller forces lead to problems in implicit integrators and smaller time steps. For explicit integrators, this force can be chosen close to zero.; type: float

        referenceLength: reference length for computation of roped force; type: float

        sheavesAxes: list of local vectors axes of sheaves; vectors refer to rigid body markers given in list of markerNumbers; first and last axes are ignored, as they represent the attachment of the rope ends; type: Vector3DList

        sheavesRadii: radius for each sheave, related to list of markerNumbers and list of sheaveAxes; first and last radii must always be zero.; type: array_like

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectConnectorReevingSystemSprings

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``_None``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, hasCoordinateMarkers, coordinateFactors, stiffnessPerLength, dampingPerLength,
         dampingTorsional, dampingShear, regularizationForce, referenceLength, sheavesAxes, sheavesRadii,
         activeConnector, Vshow, VropeRadius, Vcolor,) = range(57344, 57360)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], hasCoordinateMarkers = False, coordinateFactors = [1,1], stiffnessPerLength = 0., dampingPerLength = 0., dampingTorsional = 0., dampingShear = 0., regularizationForce = 0.1, referenceLength = 0., sheavesAxes = None, sheavesRadii = [], activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.hasCoordinateMarkers = hasCoordinateMarkers
        self.coordinateFactors = np.array(coordinateFactors)
        self.stiffnessPerLength = stiffnessPerLength
        self.dampingPerLength = dampingPerLength
        self.dampingTorsional = dampingTorsional
        self.dampingShear = dampingShear
        self.regularizationForce = regularizationForce
        self.referenceLength = referenceLength
        self.sheavesAxes = sheavesAxes
        self.sheavesRadii = np.array(sheavesRadii)
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectConnectorReevingSystemSprings)

    def __iter__(self):
        yield 'objectType', 'ConnectorReevingSystemSprings'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'hasCoordinateMarkers', self.hasCoordinateMarkers
        yield 'coordinateFactors', self.coordinateFactors
        yield 'stiffnessPerLength', self.stiffnessPerLength
        yield 'dampingPerLength', self.dampingPerLength
        yield 'dampingTorsional', self.dampingTorsional
        yield 'dampingShear', self.dampingShear
        yield 'regularizationForce', self.regularizationForce
        yield 'referenceLength', self.referenceLength
        yield 'sheavesAxes', self.sheavesAxes
        yield 'sheavesRadii', self.sheavesRadii
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VropeRadius', dict(self.visualization)["ropeRadius"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
ReevingSystemSprings = ObjectConnectorReevingSystemSprings
VReevingSystemSprings = VObjectConnectorReevingSystemSprings

class VObjectConnectorDistance:
    """Visualization data for ObjectConnectorDistance.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: the diameter of the rod drawn between the markers if visualizationSettings.connectors.drawSimplified is False; -1 means a tenth of connectors.defaultSize; with drawSimplified, the connector is a line; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectConnectorDistance:
    """Connector which enforces constant or prescribed distance between two bodies/nodes.
    
    Args:
        name: constraints's unique name

        markerNumbers: list of markers used in connector; type: ArrayMarkerIndex

        distance: prescribed distance [SI:m] of the used markers; must by greater than zero; type: float

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectConnectorDistance

    Notes:
        Object has/provides the following types: ``Connector``, ``Constraint``

        Requested Marker type: ``Position``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, distance, activeConnector, Vshow, VdrawSize, Vcolor,) = range(58368, 58375)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], distance = 0., activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.distance = distance
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectConnectorDistance)

    def __iter__(self):
        yield 'objectType', 'ConnectorDistance'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'distance', self.distance
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
DistanceConstraint = ObjectConnectorDistance
VDistanceConstraint = VObjectConnectorDistance

class VObjectConnectorCoordinate:
    """Visualization data for ObjectConnectorCoordinate.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: diameter of the circles at the markers; -1 means a twentieth of connectors.defaultSize; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectConnectorCoordinate:
    """A coordinate constraint which constrains two (scalar) coordinates of Marker[Node|Body]Coordinates attached to nodes or bodies.
    
    The constraint acts directly on coordinates, but does not include reference values, e.g., of nodal values. This constraint is computationally efficient and should be used to constrain nodal coordinates.
    
    Args:
        name: constraints's unique name

        markerNumbers: list of markers used in connector; type: ArrayMarkerIndex

        offset: An offset between the two values; type: float

        factor1: An additional factor multiplied with value1 used in algebraic equation; type: float

        velocityLevel: If true: connector constrains velocities (only works for ODE2 coordinates!); offset is used between velocities; in this case, the offsetUserFunction_t is considered and offsetUserFunction is ignored; type: bool

        offsetUserFunction: A Python function which defines the time-dependent offset; see description below; type: ObjectConnectorCoordinateOffsetUserFunction

        offsetUserFunction_t: time derivative of offsetUserFunction; needed for velocity level constraints; see description below; type: ObjectConnectorCoordinateOffsetUserFunction_t

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        factorValue1: DEPRECATED (since 1.12.258, removed in 2031): use factor1

        visualization: visualization data, see VObjectConnectorCoordinate

    Notes:
        Object has/provides the following types: ``Connector``, ``Constraint``

        Requested Marker type: ``Coordinate``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, offset, factor1, velocityLevel, offsetUserFunction, offsetUserFunction_t,
         activeConnector, Vshow, VdrawSize, Vcolor,) = range(59392, 59403)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], offset = 0., factor1 = 1., velocityLevel = False, offsetUserFunction: Union[ObjectConnectorCoordinateOffsetUserFunction, int] = 0, offsetUserFunction_t: Union[ObjectConnectorCoordinateOffsetUserFunction_t, int] = 0, activeConnector = True, factorValue1 = None, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.offset = offset
        self.factor1 = factor1
        self.velocityLevel = velocityLevel
        self.offsetUserFunction = offsetUserFunction
        self.offsetUserFunction_t = offsetUserFunction_t
        self.activeConnector = activeConnector
        self.factorValue1 = factorValue1
        self.visualization = _ItemVisualization(visualization, VObjectConnectorCoordinate)

    def __iter__(self):
        yield 'objectType', 'ConnectorCoordinate'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'offset', self.offset
        yield 'factor1', self.factor1
        yield 'velocityLevel', self.velocityLevel
        yield 'offsetUserFunction', self.offsetUserFunction
        yield 'offsetUserFunction_t', self.offsetUserFunction_t
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]
        if self.factorValue1 is not None:
            yield 'factorValue1', self.factorValue1

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
CoordinateConstraint = ObjectConnectorCoordinate
VCoordinateConstraint = VObjectConnectorCoordinate

class VObjectConnectorCoordinateVector:
    """Visualization data for ObjectConnectorCoordinateVector."""
    def __init__(self):
        pass

    def __iter__(self):
        yield from ()

    def __repr__(self):
        return str(dict(self))

class ObjectConnectorCoordinateVector:
    """A constraint which constrains the coordinate vectors of two markers Marker[Node|Object|Body]Coordinates attached to nodes or bodies.
    
    The marker uses the objects LTG-lists to build the according coordinate mappings.
    
    Args:
        name: constraints's unique name

        markerNumbers: list of markers used in connector; type: ArrayMarkerIndex

        scalingMarker0: linear scaling matrix for coordinate vector of marker 0; matrix provided in Python numpy format; type: array_like

        scalingMarker1: linear scaling matrix for coordinate vector of marker 1; matrix provided in Python numpy format; type: array_like

        quadraticTermMarker0: quadratic scaling matrix for coordinate vector of marker 0; matrix provided in Python numpy format; type: array_like

        quadraticTermMarker1: quadratic scaling matrix for coordinate vector of marker 1; matrix provided in Python numpy format; type: array_like

        offset: offset added to constraint equation; only active, if no userFunction is defined; type: array_like

        velocityLevel: If true: connector constrains velocities (only works for ODE2 coordinates!); offset is used between velocities; type: bool

        constraintUserFunction: A Python user function which computes the constraint equations; to define the number of algebraic equations, set scalingMarker0 as a numpy.zeros((nAE,1)) array with nAE being the number algebraic equations; see description below; type: ObjectConnectorCoordinateVectorConstraintUserFunction

        jacobianUserFunction: An optional Python user function which computes the Jacobian of the constraint equations of constraintUserFunction (without it: central differences) by the coordinates of both markers, or by their velocities with velocityLevel = True; see description below; type: ObjectConnectorCoordinateVectorJacobianUserFunction

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectConnectorCoordinateVector

    Notes:
        Object has/provides the following types: ``Connector``, ``Constraint``

        Requested Marker type: ``Coordinate``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, scalingMarker0, scalingMarker1, quadraticTermMarker0, quadraticTermMarker1,
         offset, velocityLevel, constraintUserFunction, jacobianUserFunction, activeConnector,) = range(60416, 60427)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], scalingMarker0 = [], scalingMarker1 = [], quadraticTermMarker0 = [], quadraticTermMarker1 = [], offset = [], velocityLevel = False, constraintUserFunction: Union[ObjectConnectorCoordinateVectorConstraintUserFunction, int] = 0, jacobianUserFunction: Union[ObjectConnectorCoordinateVectorJacobianUserFunction, int] = 0, activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.scalingMarker0 = CheckForValidNumpyArray(scalingMarker0)
        self.scalingMarker1 = CheckForValidNumpyArray(scalingMarker1)
        self.quadraticTermMarker0 = CheckForValidNumpyArray(quadraticTermMarker0)
        self.quadraticTermMarker1 = CheckForValidNumpyArray(quadraticTermMarker1)
        self.offset = CheckForValidNumpyArray(offset)
        self.velocityLevel = velocityLevel
        self.constraintUserFunction = constraintUserFunction
        self.jacobianUserFunction = jacobianUserFunction
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectConnectorCoordinateVector)

    def __iter__(self):
        yield 'objectType', 'ConnectorCoordinateVector'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'scalingMarker0', self.scalingMarker0
        yield 'scalingMarker1', self.scalingMarker1
        yield 'quadraticTermMarker0', self.quadraticTermMarker0
        yield 'quadraticTermMarker1', self.quadraticTermMarker1
        yield 'offset', self.offset
        yield 'velocityLevel', self.velocityLevel
        yield 'constraintUserFunction', self.constraintUserFunction
        yield 'jacobianUserFunction', self.jacobianUserFunction
        yield 'activeConnector', self.activeConnector

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
CoordinateVectorConstraint = ObjectConnectorCoordinateVector
VCoordinateVectorConstraint = VObjectConnectorCoordinateVector

class VObjectConnectorRollingDiscPenalty:
    """Visualization data for ObjectConnectorRollingDiscPenalty.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        discWidth: width of disc for drawing; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, discWidth = 0.1, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.discWidth = discWidth
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'discWidth', self.discWidth
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectConnectorRollingDiscPenalty:
    r"""A (flexible) connector representing a rolling rigid disc (marker 1) on a flat surface (marker 0, ground body, not moving) in global :math:`x`-:math:`y` plane.
    
    The connector is based on a penalty formulation and adds friction and slipping. The contraints works for discs as long as the disc axis and the plane normal vector are not parallel. Parameters may need to be adjusted for better convergence (e.g., dryFrictionProportionalZone). An inclined disc axis rolls as with ObjectJointRollingDisc when the contact is stiff and dryFrictionProportionalZone small. Note that the rolling body must have the reference point at the center of the disc.
    
    Args:
        name: constraints's unique name

        markerNumbers: list of markers used in connector; :math:`m0` represents a point at the plane surface (normal of surface plane defined by planeNormal); the ground can also be a moving rigid body; :math:`m1` represents the rolling body, which has its reference point (=local position [0,0,0]) at the disc center point; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData (size=3) for 3 dataCoordinates, needed for discontinuous iteration (friction and contact); type: NodeIndex

        discRadius: defines the disc radius; type: float

        discAxis: axis of disc defined in marker :math:`m1` frame; type: [float,float,float]

        planeNormal: normal to the contact / rolling plane (ground); note that the plane reference point can be arbitrarily chosen by the location of the marker :math:`m0`; type: [float,float,float]

        dryFrictionAngle: angle [SI:1 (rad)] which defines a rotation of the local tangential coordinates dry friction; this allows to model Mecanum wheels with specified roll angle; type: float

        contactStiffness: normal contact stiffness [SI:N/m]; type: float

        contactDamping: normal contact damping [SI:N/(m s)]; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        dryFriction: dry friction coefficients [SI:1] in local marker 1 joint :math:`J1` coordinates; if :math:`\alpha_t==0`, lateral direction :math:`l=x` and forward direction :math:`f=y`; assuming a normal force :math:`f_n`, the local friction force can be computed as :math:`{}^{J1}{\vp{f_{t,x}}{f_{t,y}}} = \vp{\mu_x f_n}{\mu_y f_n}`; type: [float,float]

        dryFrictionProportionalZone: limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations); type: float

        viscousFriction: viscous friction coefficients [SI:1/(m/s)] in local marker 1 joint :math:`J1` coordinates; proportional to slipping velocity, leading to increasing slipping friction force for increasing slipping velocity; type: [float,float]

        rollingViscousFriction: viscous rolling friction [SI:s/m]: the force acts against the velocity of the trail on ground and is proportional to this velocity and to the contact normal force, for any orientation of the disc axis; see Viscous rolling friction below; type: float

        useLinearProportionalZone: if True, a linear proportional zone is used; the linear zone performs better in implicit time integration as the Jacobian has a constant tangent in the sticking case; type: bool

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        rollingFrictionViscous: DEPRECATED (since 1.12.258, removed in 2031): use rollingViscousFriction

        visualization: visualization data, see VObjectConnectorRollingDiscPenalty

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position`` + ``Orientation``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, discRadius, discAxis, planeNormal, dryFrictionAngle,
         contactStiffness, contactDamping, dryFriction, dryFrictionProportionalZone, viscousFriction,
         rollingViscousFriction, useLinearProportionalZone, activeConnector, Vshow, VdiscWidth, Vcolor,) = range(61440, 61458)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), discRadius = 0., discAxis = [1,0,0], planeNormal = [0,0,1], dryFrictionAngle = 0., contactStiffness = 0., contactDamping = 0., dryFriction = [0,0], dryFrictionProportionalZone = 0., viscousFriction = [0,0], rollingViscousFriction = 0., useLinearProportionalZone = False, activeConnector = True, rollingFrictionViscous = None, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.discRadius = discRadius
        self.discAxis = np.array(discAxis)
        self.planeNormal = np.array(planeNormal)
        self.dryFrictionAngle = dryFrictionAngle
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.dryFriction = np.array(dryFriction)
        self.dryFrictionProportionalZone = dryFrictionProportionalZone
        self.viscousFriction = np.array(viscousFriction)
        self.rollingViscousFriction = rollingViscousFriction
        self.useLinearProportionalZone = useLinearProportionalZone
        self.activeConnector = activeConnector
        self.rollingFrictionViscous = rollingFrictionViscous
        self.visualization = _ItemVisualization(visualization, VObjectConnectorRollingDiscPenalty)

    def __iter__(self):
        yield 'objectType', 'ConnectorRollingDiscPenalty'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'discRadius', self.discRadius
        yield 'discAxis', self.discAxis
        yield 'planeNormal', self.planeNormal
        yield 'dryFrictionAngle', self.dryFrictionAngle
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'dryFriction', self.dryFriction
        yield 'dryFrictionProportionalZone', self.dryFrictionProportionalZone
        yield 'viscousFriction', self.viscousFriction
        yield 'rollingViscousFriction', self.rollingViscousFriction
        yield 'useLinearProportionalZone', self.useLinearProportionalZone
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdiscWidth', dict(self.visualization)["discWidth"]
        yield 'Vcolor', dict(self.visualization)["color"]
        if self.rollingFrictionViscous is not None:
            yield 'rollingFrictionViscous', self.rollingFrictionViscous

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
RollingDiscPenalty = ObjectConnectorRollingDiscPenalty
VRollingDiscPenalty = VObjectConnectorRollingDiscPenalty

class VObjectContactConvexRoll:
    """Visualization data for ObjectContactConvexRoll.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactConvexRoll:
    r"""A contact connector representing a convex roll (marker 1) on a flat surface (marker 0, ground body, not moving) in global :math:`x`-:math:`y` plane.
    
    The connector is similar to ObjectConnectorRollingDiscPenalty, but includes a (strictly) convex shape of the roll defined by a polynomial. It is based on a penalty formulation and adds friction and slipping, of the pressing normal force only. A roll of spherical profile rolls and slides as a sphere in ObjectContactSphereTriangle on a plane; when it rolls, the stick of the friction needs smaller steps than there, e.g. 1e-4 s instead of 2e-4 s for frictionProportionalZone = 1e-4. Note that the rolling body must have the reference point at the center of the disc.
    
    Args:
        name: constraints's unique name

        markerNumbers: list of markers used in connector; :math:`m0` represents the ground, which can undergo translations but not rotations, and :math:`m1` represents the rolling body, which has its reference point (=local position [0,0,0]) at the roll's center point; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData (size=3) for 3 dataCoordinates, needed for discontinuous iteration (friction and contact); type: NodeIndex

        contactStiffness: normal contact stiffness [SI:N/m]; type: float

        contactDamping: normal contact damping [SI:N/(m s)]; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        dynamicFriction: dynamic friction coefficient for friction model, see StribeckFunction in exudyn.physics, sec-module-physics; type: float

        staticFrictionOffset: static friction offset for friction model (static friction = dynamic friction + static offset), see StribeckFunction in exudyn.physics, sec-module-physics; type: float

        viscousFriction: viscous friction coefficient (velocity dependent part) for friction model, see StribeckFunction in exudyn.physics, sec-module-physics; type: float

        exponentialDecayStatic: exponential decay of static friction offset (must not be zero!), see StribeckFunction in exudyn.physics (named expVel there!), sec-module-physics; type: float

        frictionProportionalZone: limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), sec-module-physics; type: float

        rollLength: roll length [m], symmetric w.r.t. centerpoint; type: float

        coefficientsHull: a vector of polynomial coefficients, which provides the polynomial of the CONVEX hull of the roll; :math:`\mathrm{hull}(x) = k_0 x^{n_p-1} + k x^{n_p-2} + \ldots + k_{n_p-2} x  + k_{n_p-1}`; type: array_like

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectContactConvexRoll

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position`` + ``Orientation``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, contactStiffness, contactDamping, dynamicFriction,
         staticFrictionOffset, viscousFriction, exponentialDecayStatic, frictionProportionalZone, rollLength,
         coefficientsHull, coefficientsHullDerivative, coefficientsHullDDerivative, rBoundingSphere, pContact,
         activeConnector, Vshow, Vcolor,) = range(62464, 62483)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), contactStiffness = 0., contactDamping = 0., dynamicFriction = 0., staticFrictionOffset = 0., viscousFriction = 0., exponentialDecayStatic = 0.001, frictionProportionalZone = 0.001, rollLength = 0., coefficientsHull = [], activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.dynamicFriction = dynamicFriction
        self.staticFrictionOffset = staticFrictionOffset
        self.viscousFriction = viscousFriction
        self.exponentialDecayStatic = exponentialDecayStatic
        self.frictionProportionalZone = frictionProportionalZone
        self.rollLength = rollLength
        self.coefficientsHull = CheckForValidNumpyArray(coefficientsHull)
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectContactConvexRoll)

    def __iter__(self):
        yield 'objectType', 'ContactConvexRoll'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'dynamicFriction', self.dynamicFriction
        yield 'staticFrictionOffset', self.staticFrictionOffset
        yield 'viscousFriction', self.viscousFriction
        yield 'exponentialDecayStatic', self.exponentialDecayStatic
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'rollLength', self.rollLength
        yield 'coefficientsHull', self.coefficientsHull
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectContactCoordinate:
    """Visualization data for ObjectContactCoordinate.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size = diameter of spring; size == -1.f means that default connector size is used; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactCoordinate:
    """A penalty-based contact condition for one coordinate: a force upon penetration of the gap between the coordinates of two markers, with the contact law of ObjectContactSphereSphere - linear by default, with a stiffness exponent and impact models; the contact state is kept in a data node (active set strategy).
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: markers define contact gap; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with 1 data coordinate, the gap of the last discontinuous iteration (active set strategy), and a second one, the last impact velocity, if impactModel is not ContactImpactModel.Linear; type: NodeIndex

        contactStiffness: contact (penalty) stiffness [SI:N/m]; acts only upon penetration; type: float

        contactDamping: contact damping [SI:N/(m s)]; acts only upon penetration; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        contactStiffnessExponent: exponent in the contact law [SI:1], as in ObjectContactSphereSphere; 1 is linear; type: float

        restitutionCoefficient: coefficient of restitution [SI:1], used by the impact models HuntCrossley and GonthierCarvalhoMartins; must be > 0; type: float

        minimumImpactVelocity: lower bound [SI:m/s] of the impact velocity in the impact models; a larger damping at low impact velocities and in permanent contact; type: float

        impactModel: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, the latter much more accurate regarding the coefficient of restitution in the full range (0, 1]; the integers 0, 1, 2 are accepted as well; in all models, the linear contactDamping is added, if not set to zero

        offset: offset [SI:m] of contact; type: float

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectContactCoordinate

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Coordinate``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, contactStiffness, contactDamping, contactStiffnessExponent,
         restitutionCoefficient, minimumImpactVelocity, impactModel, offset, activeConnector, Vshow,
         VdrawSize, Vcolor,) = range(63488, 63502)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), contactStiffness = 0., contactDamping = 0., contactStiffnessExponent = 1., restitutionCoefficient = 1., minimumImpactVelocity = 0., impactModel = exudyn.ContactImpactModel.Linear, offset = 0., activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.contactStiffnessExponent = contactStiffnessExponent
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.impactModel = impactModel
        self.offset = offset
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectContactCoordinate)

    def __iter__(self):
        yield 'objectType', 'ContactCoordinate'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'contactStiffnessExponent', self.contactStiffnessExponent
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'impactModel', self.impactModel
        yield 'offset', self.offset
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectContactCircleCable2D:
    """Visualization data for ObjectContactCircleCable2D.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        showContactCircle: if True and show=True, the underlying contact circle is shown; uses circleTiling*4 for tiling (from VisualizationSettings.general); type: bool

        drawSize: drawing size = diameter of spring; size == -1.f means that default connector size is used; type: float

        color: RGBA color of the circle, the contact points and the segments; if R==-1, connectors.defaultColor is used for the circle and the points and contact.color.curves for the segments; type: [float,float,float,float]

    """
    def __init__(self, show = True, showContactCircle = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.showContactCircle = showContactCircle
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'showContactCircle', self.showContactCircle
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactCircleCable2D:
    """A very specialized penalty-based contact condition between a 2D circle (=marker0, any Position-marker) on a body and an ANCFCable2DShape (=marker1, Marker: BodyCable2DShape), in xy-plane.
    
    A node NodeGenericData is required with the number of cordinates according to the number of contact segments; the contact gap :math:`g` is integrated (piecewise linear) along the cable and circle; the contact force :math:`f_c` is zero for :math:`gap>0` and otherwise computed from :math:`f_c = g*contactStiffness`, without damping; during Newton iterations, the contact force is actived only, if :math:`dataCoordinate[0] <= 0`; dataCoordinate is set equal to gap in nonlinear iterations, but not modified in Newton iterations.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: markers define contact gap; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData for nSegments dataCoordinates (used for active set strategy ==> hold the gap of the last discontinuous iteration and the friction state); type: NodeIndex

        numberOfContactSegments: number of linear contact segments to determine contact; each segment is a line and is associated to a data (history) variable; must be same as in according marker; type: int

        contactStiffness: contact (penalty) stiffness [SI:N/m/(contact segment)]; the stiffness is per contact segment; specific contact forces (per length) :math:`f_N` act in contact normal direction only upon penetration; type: float

        circleRadius: radius [SI:m] of contact circle; type: float

        offset: offset [SI:m] of contact, e.g. to include thickness of cable element; type: float

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectContactCircleCable2D

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``_None``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, numberOfContactSegments, contactStiffness, circleRadius, offset,
         activeConnector, Vshow, VshowContactCircle, VdrawSize, Vcolor,) = range(64512, 64524)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), numberOfContactSegments = 3, contactStiffness = 0., circleRadius = 0., offset = 0., activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.numberOfContactSegments = numberOfContactSegments
        self.contactStiffness = contactStiffness
        self.circleRadius = circleRadius
        self.offset = offset
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectContactCircleCable2D)

    def __iter__(self):
        yield 'objectType', 'ContactCircleCable2D'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'numberOfContactSegments', self.numberOfContactSegments
        yield 'contactStiffness', self.contactStiffness
        yield 'circleRadius', self.circleRadius
        yield 'offset', self.offset
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VshowContactCircle', dict(self.visualization)["showContactCircle"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectContactFrictionCircleCable2D:
    r"""Visualization data for ObjectContactFrictionCircleCable2D.
    
    Args:
        show: set True, if item is shown in visualization and false if it is not shown; note that only normal contact forces can be  drawn, which are approximated by :math:`k_c \cdot g` (neglecting damping term); type: bool

        showContactCircle: if True and show=True, the underlying contact circle is shown; uses circleTiling*4 for tiling (from VisualizationSettings.general); type: bool

        drawSize: drawing size = diameter of spring; size == -1.f means that default connector size is used; type: float

        color: RGBA color of the circle, the contact points, the force values and the segments; if R==-1, connectors.defaultColor is used for the circle, the points and the values and contact.color.curves for the segments; type: [float,float,float,float]

    """
    def __init__(self, show = True, showContactCircle = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.showContactCircle = showContactCircle
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'showContactCircle', self.showContactCircle
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactFrictionCircleCable2D:
    r"""A very specialized penalty-based contact/friction condition between a 2D circle in the local x/y plane (=marker0, a RigidBody Marker, from node or object) on a body and an ANCFCable2DShape (=marker1, Marker: BodyCable2DShape), in xy-plane.
    
    A node NodeGenericData is required with 3:math:`\times`(number of contact segments) -- containing per segment: [contact gap, stick/slip (stick=0, slip=+-1, undefined=-2), last friction position]. The connector works with Cable2D and ALECable2D, HOWEVER, due to conceptual differences the (tangential) frictionStiffness cannot be used with ALECable2D; if using, it gives wrong tangential stresses, even though it may work in general.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: a marker :math:`m0` with position and orientation and a marker :math:`m1` of type BodyCable2DShape; together defining the contact geometry; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with 3 :math:`\times n_{cs}`  dataCoordinates (used for active set strategy → hold the gap of the last discontinuous iteration, friction state (+-1=slip, 0=stick, -2=undefined) and the last sticking position; initialize coordinates with list [0.1]*:math:`n_{cs}`+[-2]*:math:`n_{cs}`+[0.]*:math:`n_{cs}`, meaning that there is no initial contact with undefined slip/stick; type: NodeIndex

        numberOfContactSegments: number of linear contact segments to determine contact; each segment is a line and is associated to a data (history) variable; must be same as in according marker; type: int

        contactStiffness: contact (penalty) stiffness [SI:N/m/(contact segment)]; the stiffness is per contact segment; specific contact forces (per length) :math:`f_n` act in contact normal direction only upon penetration; type: float

        contactDamping: contact damping [SI:N/(m s)/(contact segment)]; the damping is per contact segment; acts in contact normal direction only upon penetration; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        frictionVelocityPenalty: tangential velocity dependent penalty coefficient for friction [SI:N/(m s)/(contact segment)]; the coefficient causes tangential (contact) forces against relative tangential velocities in the contact area; type: float

        frictionStiffness: tangential displacement dependent penalty/stiffness coefficient for friction [SI:N/m/(contact segment)]; the coefficient causes tangential (contact) forces against relative tangential displacements in the contact area; type: float

        frictionCoefficient: friction coefficient [SI: 1]; tangential specific friction forces (per length) :math:`f_t` must fulfill the condition :math:`f_t \le \mu f_n`; type: float

        circleRadius: radius [SI:m] of contact circle; type: float

        useSegmentNormals: True: use normal and tangent according to linear segment; this is appropriate for very long (compared to circle) segments; False: use normals at segment points according to vector to circle center; this is more consistent for short segments, as forces are only applied in beam tangent and normal direction; type: bool

        offset: offset [SI:m] of the contact, added to the circle radius in the gap, e.g. the half thickness of the cable; the friction acts at the circle radius; type: float

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectContactFrictionCircleCable2D

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``_None``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, numberOfContactSegments, contactStiffness, contactDamping,
         frictionVelocityPenalty, frictionStiffness, frictionCoefficient, circleRadius, useSegmentNormals,
         offset, activeConnector, Vshow, VshowContactCircle, VdrawSize, Vcolor,) = range(65536, 65553)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), numberOfContactSegments = 3, contactStiffness = 0., contactDamping = 0., frictionVelocityPenalty = 0., frictionStiffness = 0., frictionCoefficient = 0., circleRadius = 0., useSegmentNormals = True, offset = 0., activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.numberOfContactSegments = numberOfContactSegments
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.frictionVelocityPenalty = frictionVelocityPenalty
        self.frictionStiffness = frictionStiffness
        self.frictionCoefficient = frictionCoefficient
        self.circleRadius = circleRadius
        self.useSegmentNormals = useSegmentNormals
        self.offset = offset
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectContactFrictionCircleCable2D)

    def __iter__(self):
        yield 'objectType', 'ContactFrictionCircleCable2D'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'numberOfContactSegments', self.numberOfContactSegments
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'frictionVelocityPenalty', self.frictionVelocityPenalty
        yield 'frictionStiffness', self.frictionStiffness
        yield 'frictionCoefficient', self.frictionCoefficient
        yield 'circleRadius', self.circleRadius
        yield 'useSegmentNormals', self.useSegmentNormals
        yield 'offset', self.offset
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VshowContactCircle', dict(self.visualization)["showContactCircle"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectContactSphereSphere:
    """Visualization data for ObjectContactSphereSphere.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; draws spheres by given radii; type: bool

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = False, color = [0.7,0.7,0.7,1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactSphereSphere:
    r"""A simple contact connector between two spheres, using various contact models and the option for contact of sphere inside hollow sphere (marker1).
    
    The connector implements at least the same functionality as in GeneralContact and is intended for simple setups and for testing, while GeneralContact is much more efficient due to parallelization approaches and efficient contact search.
    
    Args:
        name: constraints's unique name

        markerNumbers: list of markers representing centers of spheres, used in connector; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with numberOfDataCoordinates = 4 dataCoordinates, needed for discontinuous iteration (friction and contact); data variables contain values from last PostNewton iteration: data[0] is the  gap, data[1] is the norm of the tangential velocity (and thus contains information if it is stick or slip); data[2] is the impact velocity; data[3] is the plastic overlap of the Edinburgh Adhesive Elasto-Plastic Model, initialized usually with 0 and set back to 0 in case that spheres have been separated.; type: NodeIndex

        spheresRadii: list containing radius of sphere 0 and radius of sphere 1 [SI:m].; type: [float,float]

        isHollowSphere1: flag, which determines, if sphere attached to marker 1 (radius 1) is a hollow sphere.; type: bool

        dynamicFriction: dynamic friction coefficient for friction model, see StribeckFunction in exudyn.physics, sec-module-physics; type: float

        frictionProportionalZone: limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), sec-module-physics; type: float

        contactStiffness: normal contact stiffness [SI:N/m] (units in case that :math:`n_\mathrm{exp}=1`); type: float

        contactDamping: linear normal contact damping [SI:N/(m s)]; this damping should be used (!=0) if the restitution coefficient is < 1, as it changes its behavior; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        contactStiffnessExponent: exponent in normal contact model [SI:1]; type: float

        constantPullOffForce: constant adhesion force [SI:N]; Edinburgh Adhesive Elasto-Plastic Model; type: float

        contactPlasticityRatio: ratio of contact stiffness for first loading and unloading/reloading [SI:1]; Edinburgh Adhesive Elasto-Plastic Model; :math:`\lambda_\mathrm{P}=1-k_c/K2`, which gives the contact stiffness for unloading/reloading :math:`K2 = k_c/(1-\lambda_\mathrm{P})`; set to 0 in order to fully deactivate Edinburgh Adhesive Elasto-Plastic Model model; type: float

        adhesionCoefficient: coefficient for adhesion [SI:N/m] (units in case that :math:`n_\mathrm{adh}=1`); Edinburgh Adhesive Elasto-Plastic Model; set to 0 to deactivate adhesion model; type: float

        adhesionExponent: exponent for adhesion coefficient [SI:1]; Edinburgh Adhesive Elasto-Plastic Model; type: float

        restitutionCoefficient: coefficient of restitution [SI:1]; used in particular for impact mechanics; different models available within parameter impactModel; the coefficient must be > 0, but can become arbitrarily small to emulate plastic impact (however very small values may lead to numerical problems); type: float

        minimumImpactVelocity: minimal impact velocity for coefficient of restitution [SI:1]; this value adds a lower bound for impact velocities for calculation of viscous impact force; it can be used to apply a larger damping behavior for low impact velocities (or permanent contact); type: float

        impactModel: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, the latter much more accurate regarding the coefficient of restitution in the full range (0, 1]; the integers 0, 1, 2 are accepted as well; in all models, the linear contactDamping is added, if not set to zero

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectContactSphereSphere

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position`` + ``Orientation``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, spheresRadii, isHollowSphere1, dynamicFriction,
         frictionProportionalZone, contactStiffness, contactDamping, contactStiffnessExponent,
         constantPullOffForce, contactPlasticityRatio, adhesionCoefficient, adhesionExponent,
         restitutionCoefficient, minimumImpactVelocity, impactModel, activeConnector, Vshow, Vcolor,) = range(66560, 66580)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), spheresRadii = [-1.,-1.], isHollowSphere1 = False, dynamicFriction = 0., frictionProportionalZone = 0.001, contactStiffness = 0., contactDamping = 0., contactStiffnessExponent = 1., constantPullOffForce = 0., contactPlasticityRatio = 0., adhesionCoefficient = 0., adhesionExponent = 1., restitutionCoefficient = 1., minimumImpactVelocity = 0., impactModel = exudyn.ContactImpactModel.Linear, activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.spheresRadii = np.array(spheresRadii)
        self.isHollowSphere1 = isHollowSphere1
        self.dynamicFriction = dynamicFriction
        self.frictionProportionalZone = frictionProportionalZone
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.contactStiffnessExponent = contactStiffnessExponent
        self.constantPullOffForce = constantPullOffForce
        self.contactPlasticityRatio = contactPlasticityRatio
        self.adhesionCoefficient = adhesionCoefficient
        self.adhesionExponent = adhesionExponent
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.impactModel = impactModel
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectContactSphereSphere)

    def __iter__(self):
        yield 'objectType', 'ContactSphereSphere'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'spheresRadii', self.spheresRadii
        yield 'isHollowSphere1', self.isHollowSphere1
        yield 'dynamicFriction', self.dynamicFriction
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'contactStiffnessExponent', self.contactStiffnessExponent
        yield 'constantPullOffForce', self.constantPullOffForce
        yield 'contactPlasticityRatio', self.contactPlasticityRatio
        yield 'adhesionCoefficient', self.adhesionCoefficient
        yield 'adhesionExponent', self.adhesionExponent
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'impactModel', self.impactModel
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectContactSphereTorus:
    """Visualization data for ObjectContactSphereTorus.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; draws spheres by given radii; type: bool

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = False, color = [0.7,0.7,0.7,1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactSphereTorus:
    r"""A simple contact connector between a sphere (marker0) and a torus (marker1).
    
    The sphere is assumed to be placed inside of the torus (outer contact of sphere with torus currently not implemented!).
    
    Args:
        name: constraints's unique name

        markerNumbers: list of markers representing centers of sphere (marker 0) and center of torus (marker 1); type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with numberOfDataCoordinates = 4, or 8 with frictionStiffness (the bristle), needed for discontinuous iteration (friction and contact); data variables contain values from last PostNewton iteration: data[0] is the  gap, data[1] is the norm of the tangential velocity (and thus contains information if it is stick or slip); data[2] is the impact velocity; data[3] is unused; data[4..7] the bristle and its slip flag, see the table of the data coordinates.; type: NodeIndex

        sphereRadius: radius of sphere [SI:m]; type: float

        torusMajorRadius: major radius of torus [SI:m], representing center of rotated circle; type: float

        torusMinorRadius: minor radius of torus [SI:m], representing radius of circle of ring; type: float

        torusAxis: Vector containing rotation axis of torus; must be a unit vector.; type: [float,float,float]

        dynamicFriction: dynamic friction coefficient for friction model, see StribeckFunction in exudyn.physics, sec-module-physics; type: float

        frictionProportionalZone: limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), sec-module-physics; type: float

        rollingFriction: dry rolling resistance coefficient [SI:1]; the lever arm of the rolling resistance is :math:`\mu_\rho r_S`; type: float

        rollingViscousFriction: viscous rolling resistance [SI:s/m], the torque :math:`\mu_{\rho v} r_S^2 f_n \tomega_\rho`; type: float

        drillingFriction: dry drilling resistance coefficient [SI:1], the torque :math:`\mu_{dr} a f_n` about the normal; needs drillingRadius; type: float

        drillingRadius: the effective radius of the contact patch for the drilling torque [SI:m]; for a Hertzian contact about :math:`\sqrt{r_S \delta}` with the penetration :math:`\delta`; type: float

        drillingViscousFriction: viscous drilling resistance [SI:s/m], the torque :math:`\mu_{dv} a^2 f_n \omega_d`; needs drillingRadius; type: float

        frictionStiffness: the bristle stiffness of the sliding friction [SI:N/m]: stick on an elastic bristle up to the Coulomb limit instead of the regularized friction; needs dynamicFriction and 4 more data coordinates; type: float

        frictionDamping: the damping of the bristle in stick [SI:N s/m]; type: float

        contactStiffness: normal contact stiffness [SI:N/m] (units in case that :math:`n_\mathrm{exp}=1`); type: float

        contactDamping: linear normal contact damping [SI:N/(m s)]; this damping should be used (!=0) if the restitution coefficient is < 1, as it changes its behavior; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        contactStiffnessExponent: exponent in normal contact model [SI:1]; type: float

        restitutionCoefficient: coefficient of restitution [SI:1]; used in particular for impact mechanics; different models available within parameter impactModel; the coefficient must be > 0, but can become arbitrarily small to emulate plastic impact (however very small values may lead to numerical problems); type: float

        minimumImpactVelocity: minimal impact velocity for coefficient of restitution [SI:1]; this value adds a lower bound for impact velocities for calculation of viscous impact force; it can be used to apply a larger damping behavior for low impact velocities (or permanent contact); type: float

        impactModel: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, the latter much more accurate regarding the coefficient of restitution in the full range (0, 1]; the integers 0, 1, 2 are accepted as well; in all models, the linear contactDamping is added, if not set to zero

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        radiusSphere: DEPRECATED (since 1.12.258, removed in 2031): use sphereRadius

        visualization: visualization data, see VObjectContactSphereTorus

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position`` + ``Orientation``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, sphereRadius, torusMajorRadius, torusMinorRadius, torusAxis,
         dynamicFriction, frictionProportionalZone, rollingFriction, rollingViscousFriction, drillingFriction,
         drillingRadius, drillingViscousFriction, frictionStiffness, frictionDamping, contactStiffness,
         contactDamping, contactStiffnessExponent, restitutionCoefficient, minimumImpactVelocity, impactModel,
         activeConnector, Vshow, Vcolor,) = range(67584, 67609)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), sphereRadius = 0., torusMajorRadius = 0., torusMinorRadius = 0., torusAxis = [0,0,0], dynamicFriction = 0., frictionProportionalZone = 0.001, rollingFriction = 0., rollingViscousFriction = 0., drillingFriction = 0., drillingRadius = 0., drillingViscousFriction = 0., frictionStiffness = 0., frictionDamping = 0., contactStiffness = 0., contactDamping = 0., contactStiffnessExponent = 1., restitutionCoefficient = 1., minimumImpactVelocity = 0., impactModel = exudyn.ContactImpactModel.Linear, activeConnector = True, radiusSphere = None, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.sphereRadius = sphereRadius
        self.torusMajorRadius = torusMajorRadius
        self.torusMinorRadius = torusMinorRadius
        self.torusAxis = np.array(torusAxis)
        self.dynamicFriction = dynamicFriction
        self.frictionProportionalZone = frictionProportionalZone
        self.rollingFriction = rollingFriction
        self.rollingViscousFriction = rollingViscousFriction
        self.drillingFriction = drillingFriction
        self.drillingRadius = drillingRadius
        self.drillingViscousFriction = drillingViscousFriction
        self.frictionStiffness = frictionStiffness
        self.frictionDamping = frictionDamping
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.contactStiffnessExponent = contactStiffnessExponent
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.impactModel = impactModel
        self.activeConnector = activeConnector
        self.radiusSphere = radiusSphere
        self.visualization = _ItemVisualization(visualization, VObjectContactSphereTorus)

    def __iter__(self):
        yield 'objectType', 'ContactSphereTorus'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'sphereRadius', self.sphereRadius
        yield 'torusMajorRadius', self.torusMajorRadius
        yield 'torusMinorRadius', self.torusMinorRadius
        yield 'torusAxis', self.torusAxis
        yield 'dynamicFriction', self.dynamicFriction
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'rollingFriction', self.rollingFriction
        yield 'rollingViscousFriction', self.rollingViscousFriction
        yield 'drillingFriction', self.drillingFriction
        yield 'drillingRadius', self.drillingRadius
        yield 'drillingViscousFriction', self.drillingViscousFriction
        yield 'frictionStiffness', self.frictionStiffness
        yield 'frictionDamping', self.frictionDamping
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'contactStiffnessExponent', self.contactStiffnessExponent
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'impactModel', self.impactModel
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]
        if self.radiusSphere is not None:
            yield 'radiusSphere', self.radiusSphere

    def __repr__(self):
        return str(dict(self))

class VObjectContactSphereTriangle:
    """Visualization data for ObjectContactSphereTriangle.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; draws spheres by given radii; type: bool

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = False, color = [0.7,0.7,0.7,1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactSphereTriangle:
    r"""A simple contact connector between a sphere (marker0) and a triangle (marker1).
    
    Penalty-based contact is computed from penetration of the sphere with the triangle, including contact with edges if desired.
    
    Args:
        name: constraints's unique name

        markerNumbers: list of markers representing the center of the sphere (marker 0) and the reference point of the triangle (marker 1), where triangle nodal positions are defined in the local coordinates of marker 1.; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with numberOfDataCoordinates = 4, or 8 with frictionStiffness (the bristle), needed for discontinuous iteration (friction and contact); data variables contain values from last PostNewton iteration: data[0] is the  gap, data[1] is the norm of the tangential velocity (and thus contains information if it is stick or slip); data[2] is the impact velocity; data[3] is unused; data[4..7] the bristle and its slip flag, see the table of the data coordinates.; type: NodeIndex

        sphereRadius: radius of sphere [SI:m]; type: float

        trianglePoints: triangle points, defined in marker 1 local coordinates; type: Vector3DList

        includeEdges: Binary flag, where 1 defines contact with edges 0, 2 with edge 1 and 4 with edge 2; 7 means that contact with all edges is included; edge 0 is the edge between node 0 and node 1; type: int

        infinitePlane: if True, the contact is with the infinite plane of the triangle instead of the triangle: one-sided along the normal of the triangle by the order of its points, of any depth, without edges; includeEdges is then ignored; type: bool

        dynamicFriction: dynamic friction coefficient for friction model, see StribeckFunction in exudyn.physics, sec-module-physics; type: float

        frictionProportionalZone: limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), sec-module-physics; type: float

        rollingFriction: dry rolling resistance coefficient [SI:1]; the lever arm of the rolling resistance is :math:`\mu_\rho r_S`; type: float

        rollingViscousFriction: viscous rolling resistance [SI:s/m], the torque :math:`\mu_{\rho v} r_S^2 f_n \tomega_\rho`; type: float

        drillingFriction: dry drilling resistance coefficient [SI:1], the torque :math:`\mu_{dr} a f_n` about the normal; needs drillingRadius; type: float

        drillingRadius: the effective radius of the contact patch for the drilling torque [SI:m]; for a Hertzian contact about :math:`\sqrt{r_S \delta}` with the penetration :math:`\delta`; type: float

        drillingViscousFriction: viscous drilling resistance [SI:s/m], the torque :math:`\mu_{dv} a^2 f_n \omega_d`; needs drillingRadius; type: float

        frictionStiffness: the bristle stiffness of the sliding friction [SI:N/m]: stick on an elastic bristle up to the Coulomb limit instead of the regularized friction; needs dynamicFriction and 4 more data coordinates; type: float

        frictionDamping: the damping of the bristle in stick [SI:N s/m]; type: float

        contactStiffness: normal contact stiffness [SI:N/m] (units in case that :math:`n_\mathrm{exp}=1`); type: float

        contactDamping: linear normal contact damping [SI:N/(m s)]; this damping should be used (!=0) if the restitution coefficient is < 1, as it changes its behavior; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        contactStiffnessExponent: exponent in normal contact model [SI:1]; type: float

        restitutionCoefficient: coefficient of restitution [SI:1]; used in particular for impact mechanics; different models available within parameter impactModel; the coefficient must be > 0, but can become arbitrarily small to emulate plastic impact (however very small values may lead to numerical problems); type: float

        minimumImpactVelocity: minimal impact velocity for coefficient of restitution [SI:1]; this value adds a lower bound for impact velocities for calculation of viscous impact force; it can be used to apply a larger damping behavior for low impact velocities (or permanent contact); type: float

        impactModel: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, the latter much more accurate regarding the coefficient of restitution in the full range (0, 1]; the integers 0, 1, 2 are accepted as well; in all models, the linear contactDamping is added, if not set to zero

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        contactForceUserFunction: A Python function which replaces the contact law and returns the contact force on marker 0, while the item computes the geometry and the contact state; the contact parameters of the item are then not used, except dynamicFriction > 0 for the rotation of marker 0; see description below; type: ObjectContactSphereTriangleContactForceUserFunction

        radiusSphere: DEPRECATED (since 1.12.258, removed in 2031): use sphereRadius

        visualization: visualization data, see VObjectContactSphereTriangle

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position`` + ``Orientation``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, sphereRadius, trianglePoints, includeEdges, infinitePlane,
         dynamicFriction, frictionProportionalZone, rollingFriction, rollingViscousFriction, drillingFriction,
         drillingRadius, drillingViscousFriction, frictionStiffness, frictionDamping, contactStiffness,
         contactDamping, contactStiffnessExponent, restitutionCoefficient, minimumImpactVelocity, impactModel,
         activeConnector, contactForceUserFunction, Vshow, Vcolor,) = range(68608, 68634)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), sphereRadius = 0., trianglePoints = None, includeEdges = 7, infinitePlane = False, dynamicFriction = 0., frictionProportionalZone = 0.001, rollingFriction = 0., rollingViscousFriction = 0., drillingFriction = 0., drillingRadius = 0., drillingViscousFriction = 0., frictionStiffness = 0., frictionDamping = 0., contactStiffness = 0., contactDamping = 0., contactStiffnessExponent = 1., restitutionCoefficient = 1., minimumImpactVelocity = 0., impactModel = exudyn.ContactImpactModel.Linear, activeConnector = True, contactForceUserFunction: Union[ObjectContactSphereTriangleContactForceUserFunction, int] = 0, radiusSphere = None, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.sphereRadius = sphereRadius
        self.trianglePoints = trianglePoints
        self.includeEdges = includeEdges
        self.infinitePlane = infinitePlane
        self.dynamicFriction = dynamicFriction
        self.frictionProportionalZone = frictionProportionalZone
        self.rollingFriction = rollingFriction
        self.rollingViscousFriction = rollingViscousFriction
        self.drillingFriction = drillingFriction
        self.drillingRadius = drillingRadius
        self.drillingViscousFriction = drillingViscousFriction
        self.frictionStiffness = frictionStiffness
        self.frictionDamping = frictionDamping
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.contactStiffnessExponent = contactStiffnessExponent
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.impactModel = impactModel
        self.activeConnector = activeConnector
        self.contactForceUserFunction = contactForceUserFunction
        self.radiusSphere = radiusSphere
        self.visualization = _ItemVisualization(visualization, VObjectContactSphereTriangle)

    def __iter__(self):
        yield 'objectType', 'ContactSphereTriangle'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'sphereRadius', self.sphereRadius
        yield 'trianglePoints', self.trianglePoints
        yield 'includeEdges', self.includeEdges
        yield 'infinitePlane', self.infinitePlane
        yield 'dynamicFriction', self.dynamicFriction
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'rollingFriction', self.rollingFriction
        yield 'rollingViscousFriction', self.rollingViscousFriction
        yield 'drillingFriction', self.drillingFriction
        yield 'drillingRadius', self.drillingRadius
        yield 'drillingViscousFriction', self.drillingViscousFriction
        yield 'frictionStiffness', self.frictionStiffness
        yield 'frictionDamping', self.frictionDamping
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'contactStiffnessExponent', self.contactStiffnessExponent
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'impactModel', self.impactModel
        yield 'activeConnector', self.activeConnector
        yield 'contactForceUserFunction', self.contactForceUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]
        if self.radiusSphere is not None:
            yield 'radiusSphere', self.radiusSphere

    def __repr__(self):
        return str(dict(self))

class VObjectContactSphereCylinder:
    """Visualization data for ObjectContactSphereCylinder.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; draws the sphere and the cylinder with the contact settings; type: bool

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = False, color = [0.7,0.7,0.7,1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactSphereCylinder:
    r"""A penalty contact between a sphere (marker 0) and a finite cylinder (marker 1), with its side, its caps and its rims; the cylinder is centered at marker 1 along its local z axis.
    
    Contact law and friction as for ObjectContactSphereTriangle.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers: the center of the sphere (marker 0) and the center of the cylinder (marker 1), whose local z axis is the axis of the cylinder; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with numberOfDataCoordinates = 3, needed for the discontinuous iteration (friction and contact); the data variables hold the values of the last PostNewton iteration: data[0] the gap, data[1] the norm of the tangential velocity (stick or slip), data[2] the impact velocity; type: NodeIndex

        sphereRadius: radius of the sphere [SI:m]; type: float

        cylinderRadius: radius of the cylinder [SI:m]; type: float

        cylinderLength: length of the cylinder along the local z axis of marker 1, from :math:`-L/2` to :math:`L/2` [SI:m]; type: float

        dynamicFriction: dynamic friction coefficient for friction model, see StribeckFunction in exudyn.physics, sec-module-physics; type: float

        frictionProportionalZone: limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), sec-module-physics; type: float

        contactStiffness: normal contact stiffness [SI:N/m] (units in case that :math:`n_\mathrm{exp}=1`); type: float

        contactDamping: linear normal contact damping [SI:N/(m s)]; this damping should be used (!=0) if the restitution coefficient is < 1, as it changes its behavior; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        contactStiffnessExponent: exponent in normal contact model [SI:1]; type: float

        restitutionCoefficient: coefficient of restitution [SI:1]; used in particular for impact mechanics; different models available within parameter impactModel; the coefficient must be > 0, but can become arbitrarily small to emulate plastic impact (however very small values may lead to numerical problems); type: float

        minimumImpactVelocity: minimal impact velocity for coefficient of restitution [SI:1]; this value adds a lower bound for impact velocities for calculation of viscous impact force; it can be used to apply a larger damping behavior for low impact velocities (or permanent contact); type: float

        impactModel: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, the latter much more accurate regarding the coefficient of restitution in the full range (0, 1]; the integers 0, 1, 2 are accepted as well; in all models, the linear contactDamping is added, if not set to zero

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        contactForceUserFunction: A Python function which replaces the contact law and returns the contact force on marker 0, while the item computes the geometry and the contact state; the contact parameters of the item are then not used, except dynamicFriction > 0 for the rotation of marker 0; see description below; type: ObjectContactSphereCylinderContactForceUserFunction

        visualization: visualization data, see VObjectContactSphereCylinder

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position`` + ``Orientation``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, sphereRadius, cylinderRadius, cylinderLength, dynamicFriction,
         frictionProportionalZone, contactStiffness, contactDamping, contactStiffnessExponent,
         restitutionCoefficient, minimumImpactVelocity, impactModel, activeConnector,
         contactForceUserFunction, Vshow, Vcolor,) = range(69632, 69650)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), sphereRadius = 0., cylinderRadius = 0., cylinderLength = 0., dynamicFriction = 0., frictionProportionalZone = 0.001, contactStiffness = 0., contactDamping = 0., contactStiffnessExponent = 1., restitutionCoefficient = 1., minimumImpactVelocity = 0., impactModel = exudyn.ContactImpactModel.Linear, activeConnector = True, contactForceUserFunction: Union[ObjectContactSphereCylinderContactForceUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.sphereRadius = sphereRadius
        self.cylinderRadius = cylinderRadius
        self.cylinderLength = cylinderLength
        self.dynamicFriction = dynamicFriction
        self.frictionProportionalZone = frictionProportionalZone
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.contactStiffnessExponent = contactStiffnessExponent
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.impactModel = impactModel
        self.activeConnector = activeConnector
        self.contactForceUserFunction = contactForceUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectContactSphereCylinder)

    def __iter__(self):
        yield 'objectType', 'ContactSphereCylinder'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'sphereRadius', self.sphereRadius
        yield 'cylinderRadius', self.cylinderRadius
        yield 'cylinderLength', self.cylinderLength
        yield 'dynamicFriction', self.dynamicFriction
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'contactStiffnessExponent', self.contactStiffnessExponent
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'impactModel', self.impactModel
        yield 'activeConnector', self.activeConnector
        yield 'contactForceUserFunction', self.contactForceUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectContactSphereCurve:
    """Visualization data for ObjectContactSphereCurve.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        pointsPerSegment: the number of cylinders per segment of the drawn tube; type: int

        color: RGBA color of the sphere, the tube and the curve; if R==-1, the colors of contact.color are used; type: [float,float,float,float]

    """
    def __init__(self, show = True, pointsPerSegment = 8, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.pointsPerSegment = pointsPerSegment
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'pointsPerSegment', self.pointsPerSegment
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactSphereCurve:
    r"""A penalty contact between a sphere (marker 0) and a tube, a curve marker (marker 1) with a radius: the sphere touches the tube at the point of the curve closest to its center, found by a local Newton iteration; rigid and deformable curves.
    
    Contact law and friction as for ObjectContactSphereCylinder. With the markers of planar bodies - ObjectRigidBody2D, MarkerBeamCurve on ObjectANCFCable2D or ObjectBeamGeometricallyExact2D - it is the contact of a disc in the plane z = 0, with a signed gap.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers: the center of the sphere (marker 0), a rigid marker if dynamicFriction > 0, and a curve marker (marker 1), the axis of the tube; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with numberOfDataCoordinates = 5: data[0] the active segment of the curve (-1: the segment that contains data[1]), data[1] the curve parameter of the closest point, initially near the sphere, data[2] the gap, data[3] the norm of the tangential velocity, data[4] the impact velocity of the last post Newton step; type: NodeIndex

        sphereRadius: radius of the sphere [SI:m]; type: float

        curveRadius: radius of the tube about the curve [SI:m]; 0: the curve itself, a wire; type: float

        segmentHysteresis: the distance in :math:`s` beyond the end of the active segment, from which on the segment is switched after a step; type: float

        dynamicFriction: dynamic friction coefficient for friction model, see StribeckFunction in exudyn.physics, sec-module-physics; type: float

        frictionProportionalZone: limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), sec-module-physics; type: float

        contactStiffness: normal contact stiffness [SI:N/m] (units in case that :math:`n_\mathrm{exp}=1`); type: float

        contactDamping: linear normal contact damping [SI:N/(m s)]; this damping should be used (!=0) if the restitution coefficient is < 1, as it changes its behavior; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        contactStiffnessExponent: exponent in normal contact model [SI:1]; type: float

        restitutionCoefficient: coefficient of restitution [SI:1]; used in particular for impact mechanics; different models available within parameter impactModel; the coefficient must be > 0, but can become arbitrarily small to emulate plastic impact (however very small values may lead to numerical problems); type: float

        minimumImpactVelocity: minimal impact velocity for coefficient of restitution [SI:1]; this value adds a lower bound for impact velocities for calculation of viscous impact force; it can be used to apply a larger damping behavior for low impact velocities (or permanent contact); type: float

        impactModel: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, the latter much more accurate regarding the coefficient of restitution in the full range (0, 1]; the integers 0, 1, 2 are accepted as well; in all models, the linear contactDamping is added, if not set to zero

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        contactForceUserFunction: A Python function which replaces the contact law and returns the contact force on marker 0, the sphere, while the item computes the geometry and the contact state; the contact parameters of the item are then not used, except dynamicFriction > 0 for the rotation of marker 0; as the user function of ObjectContactSphereTriangle; type: ObjectContactSphereCurveContactForceUserFunction

        visualization: visualization data, see VObjectContactSphereCurve

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``_None``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, sphereRadius, curveRadius, segmentHysteresis, dynamicFriction,
         frictionProportionalZone, contactStiffness, contactDamping, contactStiffnessExponent,
         restitutionCoefficient, minimumImpactVelocity, impactModel, activeConnector,
         contactForceUserFunction, Vshow, VpointsPerSegment, Vcolor,) = range(70656, 70675)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), sphereRadius = 0., curveRadius = 0., segmentHysteresis = 0, dynamicFriction = 0., frictionProportionalZone = 0.001, contactStiffness = 0., contactDamping = 0., contactStiffnessExponent = 1., restitutionCoefficient = 1., minimumImpactVelocity = 0., impactModel = exudyn.ContactImpactModel.Linear, activeConnector = True, contactForceUserFunction: Union[ObjectContactSphereCurveContactForceUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.sphereRadius = sphereRadius
        self.curveRadius = curveRadius
        self.segmentHysteresis = segmentHysteresis
        self.dynamicFriction = dynamicFriction
        self.frictionProportionalZone = frictionProportionalZone
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.contactStiffnessExponent = contactStiffnessExponent
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.impactModel = impactModel
        self.activeConnector = activeConnector
        self.contactForceUserFunction = contactForceUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectContactSphereCurve)

    def __iter__(self):
        yield 'objectType', 'ContactSphereCurve'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'sphereRadius', self.sphereRadius
        yield 'curveRadius', self.curveRadius
        yield 'segmentHysteresis', self.segmentHysteresis
        yield 'dynamicFriction', self.dynamicFriction
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'contactStiffnessExponent', self.contactStiffnessExponent
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'impactModel', self.impactModel
        yield 'activeConnector', self.activeConnector
        yield 'contactForceUserFunction', self.contactForceUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VpointsPerSegment', dict(self.visualization)["pointsPerSegment"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectContactSphereSurface:
    """Visualization data for ObjectContactSphereSurface.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        color: RGBA color of the sphere; if R==-1, the color of contact.color.spheres is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactSphereSurface:
    r"""A penalty contact between a sphere (marker 0) and a surface marker (marker 1): the sphere touches the surface at the point closest to its center, found by a Newton iteration on the active patch and continued across its edges onto the neighbouring patches; on the side of the normal of the surface, or of a two-sided surface on the side of the sphere.
    
    Contact law, friction and user function as for ObjectContactSphereCurve.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers: the center of the sphere (marker 0), a rigid marker if dynamicFriction > 0, and a surface marker (marker 1); type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with numberOfDataCoordinates = 6: data[0] the active patch of the surface (-1: the patch of the closest point over all patches), data[1], data[2] the parameters (u, v) of the closest point, initially near the sphere, data[3] the gap, data[4] the norm of the tangential velocity, data[5] the impact velocity of the last post Newton step; type: NodeIndex

        sphereRadius: radius of the sphere [SI:m]; type: float

        dynamicFriction: dynamic friction coefficient for friction model, see StribeckFunction in exudyn.physics, sec-module-physics; type: float

        frictionProportionalZone: limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), sec-module-physics; type: float

        contactStiffness: normal contact stiffness [SI:N/m] (units in case that :math:`n_\mathrm{exp}=1`); type: float

        contactDamping: linear normal contact damping [SI:N/(m s)]; this damping should be used (!=0) if the restitution coefficient is < 1, as it changes its behavior; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        contactStiffnessExponent: exponent in normal contact model [SI:1]; type: float

        restitutionCoefficient: coefficient of restitution [SI:1]; used in particular for impact mechanics; different models available within parameter impactModel; the coefficient must be > 0, but can become arbitrarily small to emulate plastic impact (however very small values may lead to numerical problems); type: float

        minimumImpactVelocity: minimal impact velocity for coefficient of restitution [SI:1]; this value adds a lower bound for impact velocities for calculation of viscous impact force; it can be used to apply a larger damping behavior for low impact velocities (or permanent contact); type: float

        impactModel: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, the latter much more accurate regarding the coefficient of restitution in the full range (0, 1]; the integers 0, 1, 2 are accepted as well; in all models, the linear contactDamping is added, if not set to zero

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        contactForceUserFunction: A Python function which replaces the contact law and returns the contact force on marker 0, the sphere, while the item computes the geometry and the contact state; the contact parameters of the item are then not used, except dynamicFriction > 0 for the rotation of marker 0; as the user function of ObjectContactSphereTriangle; type: ObjectContactSphereSurfaceContactForceUserFunction

        visualization: visualization data, see VObjectContactSphereSurface

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``_None``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, sphereRadius, dynamicFriction, frictionProportionalZone,
         contactStiffness, contactDamping, contactStiffnessExponent, restitutionCoefficient,
         minimumImpactVelocity, impactModel, activeConnector, contactForceUserFunction, Vshow, Vcolor,) = range(71680, 71696)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), sphereRadius = 0., dynamicFriction = 0., frictionProportionalZone = 0.001, contactStiffness = 0., contactDamping = 0., contactStiffnessExponent = 1., restitutionCoefficient = 1., minimumImpactVelocity = 0., impactModel = exudyn.ContactImpactModel.Linear, activeConnector = True, contactForceUserFunction: Union[ObjectContactSphereSurfaceContactForceUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.sphereRadius = sphereRadius
        self.dynamicFriction = dynamicFriction
        self.frictionProportionalZone = frictionProportionalZone
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.contactStiffnessExponent = contactStiffnessExponent
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.impactModel = impactModel
        self.activeConnector = activeConnector
        self.contactForceUserFunction = contactForceUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectContactSphereSurface)

    def __iter__(self):
        yield 'objectType', 'ContactSphereSurface'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'sphereRadius', self.sphereRadius
        yield 'dynamicFriction', self.dynamicFriction
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'contactStiffnessExponent', self.contactStiffnessExponent
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'impactModel', self.impactModel
        yield 'activeConnector', self.activeConnector
        yield 'contactForceUserFunction', self.contactForceUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectContactCircleCurve:
    """Visualization data for ObjectContactCircleCurve.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        pointsPerSegment: the number of cylinders per segment of the drawn tube; type: int

        color: RGBA color of the circle, the tube and the curve; if R==-1, contact.color.cylinders and contact.color.curves are used; type: [float,float,float,float]

    """
    def __init__(self, show = True, pointsPerSegment = 8, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.pointsPerSegment = pointsPerSegment
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'pointsPerSegment', self.pointsPerSegment
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactCircleCurve:
    r"""A penalty contact between a circle of a rigid marker (marker 0) - a wheel, a roller, a pulley, with a sharp or a round rim - and a tube, a curve marker (marker 1) with a radius: the point of the curve closest to the circle, found by a local Newton iteration, and the point of the circle closest to it; rigid and deformable curves.
    
    Contact law, friction and user function as for ObjectContactSphereCurve. With both markers on planar bodies (ObjectRigidBody2D, MarkerBeamCurve on ObjectANCFCable2D or ObjectBeamGeometricallyExact2D) the circle lies in their plane, circleAxis along z; a disc with a sharp rim on a curve in the plane is ObjectContactSphereCurve, as the distance from the rim is unsigned.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers: a rigid marker (marker 0), the center and frame of the circle, and a curve marker (marker 1), the axis of the tube; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with numberOfDataCoordinates = 5: data[0] the active segment of the curve (-1: the segment that contains data[1]), data[1] the curve parameter of the closest point, initially near the circle, data[2] the gap, data[3] the norm of the tangential velocity, data[4] the impact velocity of the last post Newton step; type: NodeIndex

        circleRadius: radius of the circle [SI:m]; type: float

        circleAxis: the axis of the circle in the frame of marker 0, normalized [SI:1]; type: [float,float,float]

        rimRadius: radius of the round rim about the circle, the tube radius of a torus [SI:m]; 0: a sharp rim; type: float

        curveRadius: radius of the tube about the curve [SI:m]; 0: the curve itself, a wire; type: float

        segmentHysteresis: the distance in :math:`s` beyond the end of the active segment, from which on the segment is switched after a step; type: float

        dynamicFriction: dynamic friction coefficient for friction model, see StribeckFunction in exudyn.physics, sec-module-physics; type: float

        frictionProportionalZone: limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), sec-module-physics; type: float

        contactStiffness: normal contact stiffness [SI:N/m] (units in case that :math:`n_\mathrm{exp}=1`); type: float

        contactDamping: linear normal contact damping [SI:N/(m s)]; this damping should be used (!=0) if the restitution coefficient is < 1, as it changes its behavior; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        contactStiffnessExponent: exponent in normal contact model [SI:1]; type: float

        restitutionCoefficient: coefficient of restitution [SI:1]; used in particular for impact mechanics; different models available within parameter impactModel; the coefficient must be > 0, but can become arbitrarily small to emulate plastic impact (however very small values may lead to numerical problems); type: float

        minimumImpactVelocity: minimal impact velocity for coefficient of restitution [SI:1]; this value adds a lower bound for impact velocities for calculation of viscous impact force; it can be used to apply a larger damping behavior for low impact velocities (or permanent contact); type: float

        impactModel: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, the latter much more accurate regarding the coefficient of restitution in the full range (0, 1]; the integers 0, 1, 2 are accepted as well; in all models, the linear contactDamping is added, if not set to zero

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        contactForceUserFunction: A Python function which replaces the contact law and returns the contact force on marker 0, the circle, while the item computes the geometry and the contact state; the contact parameters of the item are then not used; as the user function of ObjectContactSphereTriangle; type: ObjectContactCircleCurveContactForceUserFunction

        visualization: visualization data, see VObjectContactCircleCurve

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``_None``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, circleRadius, circleAxis, rimRadius, curveRadius, segmentHysteresis,
         dynamicFriction, frictionProportionalZone, contactStiffness, contactDamping,
         contactStiffnessExponent, restitutionCoefficient, minimumImpactVelocity, impactModel,
         activeConnector, contactForceUserFunction, Vshow, VpointsPerSegment, Vcolor,) = range(72704, 72725)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), circleRadius = 0., circleAxis = [0.,0.,1.], rimRadius = 0., curveRadius = 0., segmentHysteresis = 0, dynamicFriction = 0., frictionProportionalZone = 0.001, contactStiffness = 0., contactDamping = 0., contactStiffnessExponent = 1., restitutionCoefficient = 1., minimumImpactVelocity = 0., impactModel = exudyn.ContactImpactModel.Linear, activeConnector = True, contactForceUserFunction: Union[ObjectContactCircleCurveContactForceUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.circleRadius = circleRadius
        self.circleAxis = np.array(circleAxis)
        self.rimRadius = rimRadius
        self.curveRadius = curveRadius
        self.segmentHysteresis = segmentHysteresis
        self.dynamicFriction = dynamicFriction
        self.frictionProportionalZone = frictionProportionalZone
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.contactStiffnessExponent = contactStiffnessExponent
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.impactModel = impactModel
        self.activeConnector = activeConnector
        self.contactForceUserFunction = contactForceUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectContactCircleCurve)

    def __iter__(self):
        yield 'objectType', 'ContactCircleCurve'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'circleRadius', self.circleRadius
        yield 'circleAxis', self.circleAxis
        yield 'rimRadius', self.rimRadius
        yield 'curveRadius', self.curveRadius
        yield 'segmentHysteresis', self.segmentHysteresis
        yield 'dynamicFriction', self.dynamicFriction
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'contactStiffnessExponent', self.contactStiffnessExponent
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'impactModel', self.impactModel
        yield 'activeConnector', self.activeConnector
        yield 'contactForceUserFunction', self.contactForceUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VpointsPerSegment', dict(self.visualization)["pointsPerSegment"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectContactCurveTriangle:
    """Visualization data for ObjectContactCurveTriangle.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        pointsPerSegment: the number of cylinders per segment of the drawn tube; type: int

        color: RGBA color of the face, the tube and the curve; if R==-1, the colors of contact.color are used; type: [float,float,float,float]

    """
    def __init__(self, show = True, pointsPerSegment = 8, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.pointsPerSegment = pointsPerSegment
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'pointsPerSegment', self.pointsPerSegment
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactCurveTriangle:
    r"""A penalty contact between a tube, a curve marker (marker 0) with a radius, and a triangle or a planar quad in the frame of a rigid marker (marker 1): a floor on which flexible beams come to rest.
    
    The tube touches the face along its length, so the contact is a line load, integrated by 4 Gauss points per segment of the curve; contact law and friction per point as for ObjectContactSphereTriangle.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers: a curve marker (marker 0), the axis of the tube, and the rigid marker of the face (marker 1); type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with 3 data coordinates per Gauss point, 12 per segment of the curve (a MarkerBeamCurve has a segment between two neighbouring nodes of its open chain): the gap, the norm of the tangential velocity and the impact velocity of each point; initialize the gaps with a positive value, no contact; type: NodeIndex

        curveRadius: radius of the tube about the curve [SI:m]; type: float

        trianglePoints: the 3 points of the triangle or the 4 points of a planar quad, in marker 1 local coordinates; their order gives the normal of the face, the side the tube touches; type: Vector3DList

        dynamicFriction: dynamic friction coefficient, see StribeckFunction in exudyn.physics, sec-module-physics; type: float

        frictionProportionalZone: limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), sec-module-physics; type: float

        contactStiffness: normal contact stiffness per length of the curve [SI:N/m^2] (units in case that :math:`n_\mathrm{exp}=1`); type: float

        contactDamping: linear normal contact damping per length of the curve [SI:N/(m^2 s)]; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        contactStiffnessExponent: exponent in normal contact model [SI:1]; type: float

        restitutionCoefficient: coefficient of restitution [SI:1] of the impact models of impactModel; the coefficient must be > 0; type: float

        minimumImpactVelocity: minimal impact velocity for coefficient of restitution [SI:1]; a lower bound of the impact velocity of the viscous impact force; type: float

        impactModel: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, per Gauss point with its impact velocity; the integers 0, 1, 2 are accepted as well

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectContactCurveTriangle

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``_None``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, curveRadius, trianglePoints, dynamicFriction,
         frictionProportionalZone, contactStiffness, contactDamping, contactStiffnessExponent,
         restitutionCoefficient, minimumImpactVelocity, impactModel, activeConnector, Vshow,
         VpointsPerSegment, Vcolor,) = range(73728, 73745)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), curveRadius = 0., trianglePoints = None, dynamicFriction = 0., frictionProportionalZone = 0.001, contactStiffness = 0., contactDamping = 0., contactStiffnessExponent = 1., restitutionCoefficient = 1., minimumImpactVelocity = 0., impactModel = exudyn.ContactImpactModel.Linear, activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.curveRadius = curveRadius
        self.trianglePoints = trianglePoints
        self.dynamicFriction = dynamicFriction
        self.frictionProportionalZone = frictionProportionalZone
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.contactStiffnessExponent = contactStiffnessExponent
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.impactModel = impactModel
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectContactCurveTriangle)

    def __iter__(self):
        yield 'objectType', 'ContactCurveTriangle'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'curveRadius', self.curveRadius
        yield 'trianglePoints', self.trianglePoints
        yield 'dynamicFriction', self.dynamicFriction
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'contactStiffnessExponent', self.contactStiffnessExponent
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'impactModel', self.impactModel
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VpointsPerSegment', dict(self.visualization)["pointsPerSegment"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectContactCurveSurface:
    """Visualization data for ObjectContactCurveSurface.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        pointsPerSegment: the number of cylinders per segment of the drawn tube; type: int

        color: RGBA color of the tube and the curve; if R==-1, the colors of contact.color are used; type: [float,float,float,float]

    """
    def __init__(self, show = True, pointsPerSegment = 8, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.pointsPerSegment = pointsPerSegment
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'pointsPerSegment', self.pointsPerSegment
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactCurveSurface:
    r"""A penalty contact between a tube, a curve marker (marker 0) with a radius, and a surface marker (marker 1): a rope over a sheave, a cable on a drum, a shaft in a bore.
    
    The tube touches the surface along its length, so the contact is a line load, integrated by 4 Gauss points per segment of the curve, each against the closest point of the surface with its own active patch; contact law and friction per point as for ObjectContactCurveTriangle.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers: a curve marker (marker 0), the axis of the tube, and a surface marker (marker 1); type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with 6 data coordinates per Gauss point, 24 per segment of the curve (a MarkerBeamCurve has a segment between two neighbouring nodes of its open chain): the active patch (-1: the patch of the closest point over all patches, found at Assemble), the parameters (u, v) of the closest point, initially 0.5, the gap, initially positive, the norm of the tangential velocity and the impact velocity of each point; type: NodeIndex

        curveRadius: radius of the tube about the curve [SI:m]; type: float

        dynamicFriction: dynamic friction coefficient, see StribeckFunction in exudyn.physics, sec-module-physics; type: float

        frictionProportionalZone: limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), sec-module-physics; type: float

        contactStiffness: normal contact stiffness per length of the curve [SI:N/m^2] (units in case that :math:`n_\mathrm{exp}=1`); type: float

        contactDamping: linear normal contact damping per length of the curve [SI:N/(m^2 s)]; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        contactStiffnessExponent: exponent in normal contact model [SI:1]; type: float

        restitutionCoefficient: coefficient of restitution [SI:1] of the impact models of impactModel; the coefficient must be > 0; type: float

        minimumImpactVelocity: minimal impact velocity for coefficient of restitution [SI:1]; a lower bound of the impact velocity of the viscous impact force; type: float

        impactModel: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, per Gauss point with its impact velocity; the integers 0, 1, 2 are accepted as well

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectContactCurveSurface

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``_None``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, curveRadius, dynamicFriction, frictionProportionalZone,
         contactStiffness, contactDamping, contactStiffnessExponent, restitutionCoefficient,
         minimumImpactVelocity, impactModel, activeConnector, Vshow, VpointsPerSegment, Vcolor,) = range(74752, 74768)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), curveRadius = 0., dynamicFriction = 0., frictionProportionalZone = 0.001, contactStiffness = 0., contactDamping = 0., contactStiffnessExponent = 1., restitutionCoefficient = 1., minimumImpactVelocity = 0., impactModel = exudyn.ContactImpactModel.Linear, activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.curveRadius = curveRadius
        self.dynamicFriction = dynamicFriction
        self.frictionProportionalZone = frictionProportionalZone
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.contactStiffnessExponent = contactStiffnessExponent
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.impactModel = impactModel
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectContactCurveSurface)

    def __iter__(self):
        yield 'objectType', 'ContactCurveSurface'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'curveRadius', self.curveRadius
        yield 'dynamicFriction', self.dynamicFriction
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'contactStiffnessExponent', self.contactStiffnessExponent
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'impactModel', self.impactModel
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VpointsPerSegment', dict(self.visualization)["pointsPerSegment"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectContactSurfaceSurface:
    """Visualization data for ObjectContactSurfaceSurface.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        color: RGBA color of the item number; if R==-1, connectors.defaultColor is used; the surfaces are drawn in contact.color.surfaces; type: [float,float,float,float]

    """
    def __init__(self, show = True, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactSurfaceSurface:
    r"""A penalty contact between two surface markers: the Gauss points of the patches of surface 0 (marker 0; all patches or a list) each against the closest point of surface 1 (marker 1), with its own active patch, node to surface in one direction; the contact pressure integrated over surface 0.
    
    A body resting, rolling or sliding on a surface; a symmetric contact is a second item with the markers swapped. Contact law and friction per point as for ObjectContactSphereSurface.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers: two surface markers, surface 0 (marker 0) carries the contact points, surface 1 (marker 1) the closest points; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with 6 data coordinates per point, pointsPerPatch:math:`^2` points per patch of surface 0 that carries points: the active patch of surface 1 (-1: the patch of the closest point over all patches, found at Assemble), the parameters (u, v) of the closest point, initially 0.5, the gap, initially positive, the norm of the tangential velocity and the impact velocity of each point; type: NodeIndex

        patches0: the patches of surface 0 that carry points, those that can touch surface 1; empty: all patches; type: array_like

        pointsPerPatch: the number of Gauss points of a patch of surface 0 along u and along v, 1 to 5; :math:`n_p^2` points per patch

        dynamicFriction: dynamic friction coefficient, see StribeckFunction in exudyn.physics, sec-module-physics; type: float

        frictionProportionalZone: limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), sec-module-physics; type: float

        contactStiffness: normal contact stiffness per area of surface 0 [SI:N/m^3] (units in case that :math:`n_\mathrm{exp}=1`); type: float

        contactDamping: linear normal contact damping per area of surface 0 [SI:N/(m^3 s)]; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        contactStiffnessExponent: exponent in normal contact model [SI:1]; type: float

        restitutionCoefficient: coefficient of restitution [SI:1] of the impact models of impactModel; the coefficient must be > 0; type: float

        minimumImpactVelocity: minimal impact velocity for coefficient of restitution [SI:1]; a lower bound of the impact velocity of the viscous impact force; type: float

        impactModel: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, per point with its impact velocity; the integers 0, 1, 2 are accepted as well

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectContactSurfaceSurface

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``_None``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, patches0, pointsPerPatch, dynamicFriction, frictionProportionalZone,
         contactStiffness, contactDamping, contactStiffnessExponent, restitutionCoefficient,
         minimumImpactVelocity, impactModel, activeConnector, Vshow, Vcolor,) = range(75776, 75792)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), patches0 = [], pointsPerPatch = 3, dynamicFriction = 0., frictionProportionalZone = 0.001, contactStiffness = 0., contactDamping = 0., contactStiffnessExponent = 1., restitutionCoefficient = 1., minimumImpactVelocity = 0., impactModel = exudyn.ContactImpactModel.Linear, activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.patches0 = copy.copy(patches0)
        self.pointsPerPatch = pointsPerPatch
        self.dynamicFriction = dynamicFriction
        self.frictionProportionalZone = frictionProportionalZone
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.contactStiffnessExponent = contactStiffnessExponent
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.impactModel = impactModel
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectContactSurfaceSurface)

    def __iter__(self):
        yield 'objectType', 'ContactSurfaceSurface'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'patches0', self.patches0
        yield 'pointsPerPatch', self.pointsPerPatch
        yield 'dynamicFriction', self.dynamicFriction
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'contactStiffnessExponent', self.contactStiffnessExponent
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'impactModel', self.impactModel
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectContactCurveCurve:
    """Visualization data for ObjectContactCurveCurve.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        pointsPerSegment: the number of cylinders per segment of the drawn tubes; type: int

        color: RGBA color of the tubes and the curves; if R==-1, contact.color.cylinders and contact.color.curves are used; type: [float,float,float,float]

    """
    def __init__(self, show = True, pointsPerSegment = 8, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.pointsPerSegment = pointsPerSegment
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'pointsPerSegment', self.pointsPerSegment
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactCurveCurve:
    """A penalty contact between two tubes, two curve markers with a radius each: point contact at the closest points of the two curves where they cross at a large angle, line contact along a part of curve 0 where they are nearly parallel, blended in between; the closest points found by a local Newton iteration in both curve parameters; rigid and deformable curves.
    
    Contact law, impact models and friction as for ObjectContactSphereCurve, or a contact force user function.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: the two curve markers, the axes of the tubes; the line contact integrates along curve 0; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with numberOfDataCoordinates = 5: data[0] the active segment of curve 0 (-1: the segment that contains data[1]), data[1] the curve parameter of the closest point on curve 0, data[2] and data[3] the same for curve 1, initially near the closest points, data[4] the gap; type: NodeIndex

        curveRadius0: radius of the tube about curve 0 [SI:m]; type: float

        curveRadius1: radius of the tube about curve 1 [SI:m]; type: float

        contactStiffness: stiffness of the point contact [SI:N/m]; type: float

        contactDamping: damping of the point contact [SI:N/(m/s)]; type: float

        lineContactStiffness: stiffness of the line contact per unit length of curve 0 [SI:N/m^2]; type: float

        lineContactDamping: damping of the line contact per unit length of curve 0 [SI:N/(m^2/s)]; type: float

        lineContactLength: the length of the window along curve 0, about its closest point, over which the line contact is integrated [SI:m]; 0: point contact only; type: float

        numberOfIntegrationPoints: the number of points of the line contact, the midpoints of equal parts of the window, at most 32

        lineContactAngle: the crossing angle below which the contact is a line contact only [SI:rad]; type: float

        pointContactAngle: the crossing angle above which the contact is a point contact only [SI:rad]; between the two the forces are blended linearly; type: float

        segmentHysteresis: the distance in a curve parameter beyond the end of its active segment, from which on the segment is switched after a step; type: float

        dynamicFriction: dynamic friction coefficient of the regularized dry friction, of the point and the line contact; type: float

        frictionProportionalZone: limit velocity [m/s] up to which the friction is proportional to the tangential velocity (regularization), see StribeckFunction in exudyn.physics (named regVel there!), sec-module-physics; type: float

        contactStiffnessExponent: exponent of the penetration in the normal contact law, of the point and the line contact [SI:1]; type: float

        restitutionCoefficient: coefficient of restitution [SI:1] of the impact models (impactModel); must be > 0; type: float

        minimumImpactVelocity: lower bound of the impact velocity in the impact models [SI:m/s]; type: float

        impactModel: the impact model, see ContactImpactModel: Linear (only the linear damping), HuntCrossley or GonthierCarvalhoMartins; the integers 0, 1, 2 are accepted as well; the linear damping is added in all models

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        contactForceUserFunction: A Python function which replaces the contact law and returns the contact force on curve 0 at a contact point, per unit length at the points of the line contact; the contact parameters of the item are then not used; see description below; type: ObjectContactCurveCurveContactForceUserFunction

        visualization: visualization data, see VObjectContactCurveCurve

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``_None``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, curveRadius0, curveRadius1, contactStiffness, contactDamping,
         lineContactStiffness, lineContactDamping, lineContactLength, numberOfIntegrationPoints,
         lineContactAngle, pointContactAngle, segmentHysteresis, dynamicFriction, frictionProportionalZone,
         contactStiffnessExponent, restitutionCoefficient, minimumImpactVelocity, impactModel,
         activeConnector, contactForceUserFunction, Vshow, VpointsPerSegment, Vcolor,) = range(76800, 76825)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), curveRadius0 = 0., curveRadius1 = 0., contactStiffness = 0., contactDamping = 0., lineContactStiffness = 0., lineContactDamping = 0., lineContactLength = 0., numberOfIntegrationPoints = 8, lineContactAngle = 0.1, pointContactAngle = 0.2, segmentHysteresis = 0, dynamicFriction = 0., frictionProportionalZone = 0.001, contactStiffnessExponent = 1., restitutionCoefficient = 1., minimumImpactVelocity = 0., impactModel = exudyn.ContactImpactModel.Linear, activeConnector = True, contactForceUserFunction: Union[ObjectContactCurveCurveContactForceUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.curveRadius0 = curveRadius0
        self.curveRadius1 = curveRadius1
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.lineContactStiffness = lineContactStiffness
        self.lineContactDamping = lineContactDamping
        self.lineContactLength = lineContactLength
        self.numberOfIntegrationPoints = numberOfIntegrationPoints
        self.lineContactAngle = lineContactAngle
        self.pointContactAngle = pointContactAngle
        self.segmentHysteresis = segmentHysteresis
        self.dynamicFriction = dynamicFriction
        self.frictionProportionalZone = frictionProportionalZone
        self.contactStiffnessExponent = contactStiffnessExponent
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.impactModel = impactModel
        self.activeConnector = activeConnector
        self.contactForceUserFunction = contactForceUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectContactCurveCurve)

    def __iter__(self):
        yield 'objectType', 'ContactCurveCurve'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'curveRadius0', self.curveRadius0
        yield 'curveRadius1', self.curveRadius1
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'lineContactStiffness', self.lineContactStiffness
        yield 'lineContactDamping', self.lineContactDamping
        yield 'lineContactLength', self.lineContactLength
        yield 'numberOfIntegrationPoints', self.numberOfIntegrationPoints
        yield 'lineContactAngle', self.lineContactAngle
        yield 'pointContactAngle', self.pointContactAngle
        yield 'segmentHysteresis', self.segmentHysteresis
        yield 'dynamicFriction', self.dynamicFriction
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'contactStiffnessExponent', self.contactStiffnessExponent
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'impactModel', self.impactModel
        yield 'activeConnector', self.activeConnector
        yield 'contactForceUserFunction', self.contactForceUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VpointsPerSegment', dict(self.visualization)["pointsPerSegment"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectContactCylinderCylinder:
    """Visualization data for ObjectContactCylinderCylinder.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; draws the cylinders with the contact settings; type: bool

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = False, color = [0.7,0.7,0.7,1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactCylinderCylinder:
    r"""A penalty contact between two finite cylinders, each centered at its marker along the local z axis of the marker, with their sides, caps and rims, or capsules by the options isCapsule0 and isCapsule1; up to 4 contact points carry a line or a face of contact.
    
    Contact law and friction as for ObjectContactSphereTriangle.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers: the centers of cylinder 0 and cylinder 1, the local z axis of each marker the axis of its cylinder; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with numberOfDataCoordinates = 12 (24 with isHollowCylinder1), needed for the discontinuous iteration (friction and contact): a block of 3 for each of the up to 4 (8) contact points :math:`i` holds the values of the last PostNewton iteration: data[3i] the gap, data[3i+1] the norm of the tangential velocity (stick or slip), data[3i+2] the impact velocity; with contactPlasticityRatio > 0 a block of 4, the fourth the plastic overlap; with frictionStiffness 4 more per block, the bristle; see the table of the data coordinates; type: NodeIndex

        cylindersRadii: the radii of cylinder 0 and cylinder 1, both > 0 [SI:m]; type: [float,float]

        cylindersLengths: the lengths of cylinder 0 and cylinder 1 along the local z axes of their markers, from :math:`-L_i/2` to :math:`L_i/2`, both > 0 [SI:m]; type: [float,float]

        isHollowCylinder1: if True, cylinder 1 is hollow, a bore or a seat with its radii and its length, open at both ends, and cylinder 0 is inside it: the contact is with the inner wall of cylinder 1; then the data node needs 24 coordinates; checked at Assemble: the radius of cylinder 0 not larger than that of cylinder 1; type: bool

        isCapsule0: if True, shape 0 is a capsule: cylindersLengths[0] is the length between the centers of its half spheres, so that its total length is cylindersLengths[0] + 2 cylindersRadii[0]; not together with isHollowCylinder1; type: bool

        isCapsule1: if True, shape 1 is a capsule, as isCapsule0; not together with isHollowCylinder1; type: bool

        dynamicFriction: dynamic friction coefficient for friction model, see StribeckFunction in exudyn.physics, sec-module-physics; type: float

        frictionProportionalZone: limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), sec-module-physics; type: float

        rollingFriction: dry rolling resistance coefficient [SI:1] about the axes of the cylinders; the lever arm of the rolling resistance is :math:`\mu_\rho r^*` with the effective radius :math:`r^*`; type: float

        rollingViscousFriction: viscous rolling resistance [SI:s/m], the torque :math:`\mu_{\rho v} {r^*}^2 f_n \tomega_\rho`; type: float

        frictionStiffness: the bristle stiffness of the sliding friction of each contact point [SI:N/m]: stick on an elastic bristle up to the Coulomb limit instead of the regularized friction; needs dynamicFriction and 4 more data coordinates per contact point; type: float

        frictionDamping: the damping of the bristle in stick [SI:N s/m]; type: float

        contactStiffness: normal contact stiffness [SI:N/m] (units in case that :math:`n_\mathrm{exp}=1`); type: float

        contactDamping: linear normal contact damping [SI:N/(m s)]; this damping should be used (!=0) if the restitution coefficient is < 1, as it changes its behavior; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        contactStiffnessExponent: exponent in normal contact model [SI:1]; type: float

        contactPlasticityRatio: ratio of contact stiffness for first loading and unloading/reloading [SI:1] of the Edinburgh adhesive elasto-plastic model, as in ObjectContactSphereSphere, with impactModel Linear: unloading and reloading with :math:`K_2 = k_c/(1-\lambda_\mathrm{P})` from the plastic overlap :math:`\lambda_\mathrm{P}\,\delta_{max}` of the contact; 0: the elastic law; not 0: each contact point has a block of 4 data coordinates, the fourth the plastic overlap; type: float

        adhesionCoefficient: coefficient for adhesion [SI:N/m] (units in case that :math:`n_\mathrm{adh}=1`) of the Edinburgh adhesive elasto-plastic model; used with contactPlasticityRatio > 0; type: float

        adhesionExponent: exponent for adhesion coefficient [SI:1] of the Edinburgh adhesive elasto-plastic model; type: float

        constantPullOffForce: constant adhesion force [SI:N] of each contact point in contact, of the Edinburgh adhesive elasto-plastic model; used with contactPlasticityRatio > 0; type: float

        restitutionCoefficient: coefficient of restitution [SI:1]; used in particular for impact mechanics; different models available within parameter impactModel; the coefficient must be > 0, but can become arbitrarily small to emulate plastic impact (however very small values may lead to numerical problems); type: float

        minimumImpactVelocity: minimal impact velocity for coefficient of restitution [SI:1]; this value adds a lower bound for impact velocities for calculation of viscous impact force; it can be used to apply a larger damping behavior for low impact velocities (or permanent contact); type: float

        impactModel: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, the latter much more accurate regarding the coefficient of restitution in the full range (0, 1]; the integers 0, 1, 2 are accepted as well; in all models, the linear contactDamping is added, if not set to zero

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        contactForceUserFunction: A Python function which replaces the contact law and returns the contact force on marker 0, while the item computes the geometry and the contact state; the contact parameters of the item are then not used; see description below; type: ObjectContactCylinderCylinderContactForceUserFunction

        visualization: visualization data, see VObjectContactCylinderCylinder

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position`` + ``Orientation``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, cylindersRadii, cylindersLengths, isHollowCylinder1, isCapsule0,
         isCapsule1, dynamicFriction, frictionProportionalZone, rollingFriction, rollingViscousFriction,
         frictionStiffness, frictionDamping, contactStiffness, contactDamping, contactStiffnessExponent,
         contactPlasticityRatio, adhesionCoefficient, adhesionExponent, constantPullOffForce,
         restitutionCoefficient, minimumImpactVelocity, impactModel, activeConnector,
         contactForceUserFunction, Vshow, Vcolor,) = range(77824, 77852)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), cylindersRadii = [0.,0.], cylindersLengths = [0.,0.], isHollowCylinder1 = False, isCapsule0 = False, isCapsule1 = False, dynamicFriction = 0., frictionProportionalZone = 0.001, rollingFriction = 0., rollingViscousFriction = 0., frictionStiffness = 0., frictionDamping = 0., contactStiffness = 0., contactDamping = 0., contactStiffnessExponent = 1., contactPlasticityRatio = 0., adhesionCoefficient = 0., adhesionExponent = 1., constantPullOffForce = 0., restitutionCoefficient = 1., minimumImpactVelocity = 0., impactModel = exudyn.ContactImpactModel.Linear, activeConnector = True, contactForceUserFunction: Union[ObjectContactCylinderCylinderContactForceUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.cylindersRadii = np.array(cylindersRadii)
        self.cylindersLengths = np.array(cylindersLengths)
        self.isHollowCylinder1 = isHollowCylinder1
        self.isCapsule0 = isCapsule0
        self.isCapsule1 = isCapsule1
        self.dynamicFriction = dynamicFriction
        self.frictionProportionalZone = frictionProportionalZone
        self.rollingFriction = rollingFriction
        self.rollingViscousFriction = rollingViscousFriction
        self.frictionStiffness = frictionStiffness
        self.frictionDamping = frictionDamping
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.contactStiffnessExponent = contactStiffnessExponent
        self.contactPlasticityRatio = contactPlasticityRatio
        self.adhesionCoefficient = adhesionCoefficient
        self.adhesionExponent = adhesionExponent
        self.constantPullOffForce = constantPullOffForce
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.impactModel = impactModel
        self.activeConnector = activeConnector
        self.contactForceUserFunction = contactForceUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectContactCylinderCylinder)

    def __iter__(self):
        yield 'objectType', 'ContactCylinderCylinder'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'cylindersRadii', self.cylindersRadii
        yield 'cylindersLengths', self.cylindersLengths
        yield 'isHollowCylinder1', self.isHollowCylinder1
        yield 'isCapsule0', self.isCapsule0
        yield 'isCapsule1', self.isCapsule1
        yield 'dynamicFriction', self.dynamicFriction
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'rollingFriction', self.rollingFriction
        yield 'rollingViscousFriction', self.rollingViscousFriction
        yield 'frictionStiffness', self.frictionStiffness
        yield 'frictionDamping', self.frictionDamping
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'contactStiffnessExponent', self.contactStiffnessExponent
        yield 'contactPlasticityRatio', self.contactPlasticityRatio
        yield 'adhesionCoefficient', self.adhesionCoefficient
        yield 'adhesionExponent', self.adhesionExponent
        yield 'constantPullOffForce', self.constantPullOffForce
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'impactModel', self.impactModel
        yield 'activeConnector', self.activeConnector
        yield 'contactForceUserFunction', self.contactForceUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectContactConeCone:
    """Visualization data for ObjectContactConeCone.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; draws the cones with the contact settings; type: bool

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = False, color = [0.7,0.7,0.7,1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactConeCone:
    r"""A penalty contact between two truncated cones, each centered at its marker along the local z axis of the marker, with their sides, caps and rims (a radius 0 gives a pointed cone, equal radii a cylinder); up to 4 contact points carry a line or a face of contact.
    
    Contact law and friction as for ObjectContactSphereTriangle.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers: the centers of cone 0 and cone 1, the local z axis of each marker the axis of its cone; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with numberOfDataCoordinates = 12 (24 with isHollowCone1), needed for the discontinuous iteration (friction and contact): a block of 3 for each of the up to 4 (8) contact points :math:`i` holds the values of the last PostNewton iteration: data[3i] the gap, data[3i+1] the norm of the tangential velocity (stick or slip), data[3i+2] the impact velocity; with contactPlasticityRatio > 0 a block of 4, the fourth the plastic overlap; type: NodeIndex

        conesRadii0: the radii of cone 0 at :math:`z=-L_0/2` and at :math:`z=L_0/2` along the local z axis of marker 0, >= 0 and not both 0 [SI:m]; type: [float,float]

        conesRadii1: the radii of cone 1 at :math:`z=-L_1/2` and at :math:`z=L_1/2` along the local z axis of marker 1, >= 0 and not both 0 [SI:m]; type: [float,float]

        conesLengths: the lengths of cone 0 and cone 1 along the local z axes of their markers, both > 0 [SI:m]; type: [float,float]

        isHollowCone1: if True, cone 1 is hollow, a bore or a seat with its radii and its length, open at both ends, and cone 0 is inside it: the contact is with the inner wall of cone 1; then the data node needs 24 coordinates; checked at Assemble: the radius of cone 0 not larger than that of cone 1; type: bool

        dynamicFriction: dynamic friction coefficient for friction model, see StribeckFunction in exudyn.physics, sec-module-physics; type: float

        frictionProportionalZone: limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), sec-module-physics; type: float

        contactStiffness: normal contact stiffness [SI:N/m] (units in case that :math:`n_\mathrm{exp}=1`); type: float

        contactDamping: linear normal contact damping [SI:N/(m s)]; this damping should be used (!=0) if the restitution coefficient is < 1, as it changes its behavior; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        contactStiffnessExponent: exponent in normal contact model [SI:1]; type: float

        contactPlasticityRatio: ratio of contact stiffness for first loading and unloading/reloading [SI:1] of the Edinburgh adhesive elasto-plastic model, as in ObjectContactSphereSphere, with impactModel Linear: unloading and reloading with :math:`K_2 = k_c/(1-\lambda_\mathrm{P})` from the plastic overlap :math:`\lambda_\mathrm{P}\,\delta_{max}` of the contact; 0: the elastic law; not 0: each contact point has a block of 4 data coordinates, the fourth the plastic overlap; type: float

        adhesionCoefficient: coefficient for adhesion [SI:N/m] (units in case that :math:`n_\mathrm{adh}=1`) of the Edinburgh adhesive elasto-plastic model; used with contactPlasticityRatio > 0; type: float

        adhesionExponent: exponent for adhesion coefficient [SI:1] of the Edinburgh adhesive elasto-plastic model; type: float

        constantPullOffForce: constant adhesion force [SI:N] of each contact point in contact, of the Edinburgh adhesive elasto-plastic model; used with contactPlasticityRatio > 0; type: float

        restitutionCoefficient: coefficient of restitution [SI:1]; used in particular for impact mechanics; different models available within parameter impactModel; the coefficient must be > 0, but can become arbitrarily small to emulate plastic impact (however very small values may lead to numerical problems); type: float

        minimumImpactVelocity: minimal impact velocity for coefficient of restitution [SI:1]; this value adds a lower bound for impact velocities for calculation of viscous impact force; it can be used to apply a larger damping behavior for low impact velocities (or permanent contact); type: float

        impactModel: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, the latter much more accurate regarding the coefficient of restitution in the full range (0, 1]; the integers 0, 1, 2 are accepted as well; in all models, the linear contactDamping is added, if not set to zero

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        contactForceUserFunction: A Python function which replaces the contact law and returns the contact force on marker 0, while the item computes the geometry and the contact state; the contact parameters of the item are then not used; see description below; type: ObjectContactConeConeContactForceUserFunction

        visualization: visualization data, see VObjectContactConeCone

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position`` + ``Orientation``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, conesRadii0, conesRadii1, conesLengths, isHollowCone1,
         dynamicFriction, frictionProportionalZone, contactStiffness, contactDamping,
         contactStiffnessExponent, contactPlasticityRatio, adhesionCoefficient, adhesionExponent,
         constantPullOffForce, restitutionCoefficient, minimumImpactVelocity, impactModel, activeConnector,
         contactForceUserFunction, Vshow, Vcolor,) = range(78848, 78871)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), conesRadii0 = [0.,0.], conesRadii1 = [0.,0.], conesLengths = [0.,0.], isHollowCone1 = False, dynamicFriction = 0., frictionProportionalZone = 0.001, contactStiffness = 0., contactDamping = 0., contactStiffnessExponent = 1., contactPlasticityRatio = 0., adhesionCoefficient = 0., adhesionExponent = 1., constantPullOffForce = 0., restitutionCoefficient = 1., minimumImpactVelocity = 0., impactModel = exudyn.ContactImpactModel.Linear, activeConnector = True, contactForceUserFunction: Union[ObjectContactConeConeContactForceUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.conesRadii0 = np.array(conesRadii0)
        self.conesRadii1 = np.array(conesRadii1)
        self.conesLengths = np.array(conesLengths)
        self.isHollowCone1 = isHollowCone1
        self.dynamicFriction = dynamicFriction
        self.frictionProportionalZone = frictionProportionalZone
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.contactStiffnessExponent = contactStiffnessExponent
        self.contactPlasticityRatio = contactPlasticityRatio
        self.adhesionCoefficient = adhesionCoefficient
        self.adhesionExponent = adhesionExponent
        self.constantPullOffForce = constantPullOffForce
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.impactModel = impactModel
        self.activeConnector = activeConnector
        self.contactForceUserFunction = contactForceUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectContactConeCone)

    def __iter__(self):
        yield 'objectType', 'ContactConeCone'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'conesRadii0', self.conesRadii0
        yield 'conesRadii1', self.conesRadii1
        yield 'conesLengths', self.conesLengths
        yield 'isHollowCone1', self.isHollowCone1
        yield 'dynamicFriction', self.dynamicFriction
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'contactStiffnessExponent', self.contactStiffnessExponent
        yield 'contactPlasticityRatio', self.contactPlasticityRatio
        yield 'adhesionCoefficient', self.adhesionCoefficient
        yield 'adhesionExponent', self.adhesionExponent
        yield 'constantPullOffForce', self.constantPullOffForce
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'impactModel', self.impactModel
        yield 'activeConnector', self.activeConnector
        yield 'contactForceUserFunction', self.contactForceUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectContactConeTriangle:
    """Visualization data for ObjectContactConeTriangle.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; draws the cone and the triangle with the contact settings; type: bool

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = False, color = [0.7,0.7,0.7,1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactConeTriangle:
    r"""A penalty contact between a truncated cone (marker 0), centered at its marker along the local z axis, and a triangle (marker 1), or the infinite plane of the triangle; up to 4 contact points carry a line or a face of contact.
    
    Contact law and friction as for ObjectContactSphereTriangle.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers: the center of the cone (marker 0), whose local z axis is the axis of the cone, and the frame of the triangle points (marker 1); type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with numberOfDataCoordinates = 12, needed for the discontinuous iteration (friction and contact): a block of 3 for each of the up to 4 contact points :math:`i` holds the values of the last PostNewton iteration: data[3i] the gap, data[3i+1] the norm of the tangential velocity (stick or slip), data[3i+2] the impact velocity; with contactPlasticityRatio > 0 a block of 4, the fourth the plastic overlap; type: NodeIndex

        coneRadii: the radii of the cone at :math:`z=-L/2` and at :math:`z=L/2` along the local z axis of marker 0, >= 0 and not both 0 [SI:m]; type: [float,float]

        coneLength: length of the cone along the local z axis of marker 0, from :math:`-L/2` to :math:`L/2` [SI:m]; type: float

        trianglePoints: the 3 triangle points, defined in marker 1 local coordinates; their order gives the normal of the triangle; type: Vector3DList

        infinitePlane: if True, the contact is with the infinite plane of the triangle instead of the triangle: one-sided along the normal of the triangle by the order of its points, of any depth, without edges; type: bool

        dynamicFriction: dynamic friction coefficient for friction model, see StribeckFunction in exudyn.physics, sec-module-physics; type: float

        frictionProportionalZone: limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), sec-module-physics; type: float

        contactStiffness: normal contact stiffness [SI:N/m] (units in case that :math:`n_\mathrm{exp}=1`); type: float

        contactDamping: linear normal contact damping [SI:N/(m s)]; this damping should be used (!=0) if the restitution coefficient is < 1, as it changes its behavior; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        contactStiffnessExponent: exponent in normal contact model [SI:1]; type: float

        contactPlasticityRatio: ratio of contact stiffness for first loading and unloading/reloading [SI:1] of the Edinburgh adhesive elasto-plastic model, as in ObjectContactSphereSphere, with impactModel Linear: unloading and reloading with :math:`K_2 = k_c/(1-\lambda_\mathrm{P})` from the plastic overlap :math:`\lambda_\mathrm{P}\,\delta_{max}` of the contact; 0: the elastic law; not 0: each contact point has a block of 4 data coordinates, the fourth the plastic overlap; type: float

        adhesionCoefficient: coefficient for adhesion [SI:N/m] (units in case that :math:`n_\mathrm{adh}=1`) of the Edinburgh adhesive elasto-plastic model; used with contactPlasticityRatio > 0; type: float

        adhesionExponent: exponent for adhesion coefficient [SI:1] of the Edinburgh adhesive elasto-plastic model; type: float

        constantPullOffForce: constant adhesion force [SI:N] of each contact point in contact, of the Edinburgh adhesive elasto-plastic model; used with contactPlasticityRatio > 0; type: float

        restitutionCoefficient: coefficient of restitution [SI:1]; used in particular for impact mechanics; different models available within parameter impactModel; the coefficient must be > 0, but can become arbitrarily small to emulate plastic impact (however very small values may lead to numerical problems); type: float

        minimumImpactVelocity: minimal impact velocity for coefficient of restitution [SI:1]; this value adds a lower bound for impact velocities for calculation of viscous impact force; it can be used to apply a larger damping behavior for low impact velocities (or permanent contact); type: float

        impactModel: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, the latter much more accurate regarding the coefficient of restitution in the full range (0, 1]; the integers 0, 1, 2 are accepted as well; in all models, the linear contactDamping is added, if not set to zero

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        contactForceUserFunction: A Python function which replaces the contact law and returns the contact force on marker 0, while the item computes the geometry and the contact state; the contact parameters of the item are then not used; see description below; type: ObjectContactConeTriangleContactForceUserFunction

        visualization: visualization data, see VObjectContactConeTriangle

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position`` + ``Orientation``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, coneRadii, coneLength, trianglePoints, infinitePlane,
         dynamicFriction, frictionProportionalZone, contactStiffness, contactDamping,
         contactStiffnessExponent, contactPlasticityRatio, adhesionCoefficient, adhesionExponent,
         constantPullOffForce, restitutionCoefficient, minimumImpactVelocity, impactModel, activeConnector,
         contactForceUserFunction, Vshow, Vcolor,) = range(79872, 79895)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), coneRadii = [0.,0.], coneLength = 0., trianglePoints = None, infinitePlane = False, dynamicFriction = 0., frictionProportionalZone = 0.001, contactStiffness = 0., contactDamping = 0., contactStiffnessExponent = 1., contactPlasticityRatio = 0., adhesionCoefficient = 0., adhesionExponent = 1., constantPullOffForce = 0., restitutionCoefficient = 1., minimumImpactVelocity = 0., impactModel = exudyn.ContactImpactModel.Linear, activeConnector = True, contactForceUserFunction: Union[ObjectContactConeTriangleContactForceUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.coneRadii = np.array(coneRadii)
        self.coneLength = coneLength
        self.trianglePoints = trianglePoints
        self.infinitePlane = infinitePlane
        self.dynamicFriction = dynamicFriction
        self.frictionProportionalZone = frictionProportionalZone
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.contactStiffnessExponent = contactStiffnessExponent
        self.contactPlasticityRatio = contactPlasticityRatio
        self.adhesionCoefficient = adhesionCoefficient
        self.adhesionExponent = adhesionExponent
        self.constantPullOffForce = constantPullOffForce
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.impactModel = impactModel
        self.activeConnector = activeConnector
        self.contactForceUserFunction = contactForceUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectContactConeTriangle)

    def __iter__(self):
        yield 'objectType', 'ContactConeTriangle'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'coneRadii', self.coneRadii
        yield 'coneLength', self.coneLength
        yield 'trianglePoints', self.trianglePoints
        yield 'infinitePlane', self.infinitePlane
        yield 'dynamicFriction', self.dynamicFriction
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'contactStiffnessExponent', self.contactStiffnessExponent
        yield 'contactPlasticityRatio', self.contactPlasticityRatio
        yield 'adhesionCoefficient', self.adhesionCoefficient
        yield 'adhesionExponent', self.adhesionExponent
        yield 'constantPullOffForce', self.constantPullOffForce
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'impactModel', self.impactModel
        yield 'activeConnector', self.activeConnector
        yield 'contactForceUserFunction', self.contactForceUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectContactConvexConvex:
    """Visualization data for ObjectContactConvexConvex.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; draws the triangles of both shapes with the contact settings; type: bool

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = False, color = [0.7,0.7,0.7,1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactConvexConvex:
    r"""A penalty contact between two convex polytopes, each given by its points and the triangles of its surface in the frame of its marker; up to 8 contact points carry an edge or a face of contact.
    
    Contact law and friction as for ObjectContactSphereTriangle.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers: the frames of shape 0 and shape 1, in which their points are given; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with numberOfDataCoordinates = 24, needed for the discontinuous iteration (friction and contact): a block of 3 for each of the up to 8 contact points :math:`i` holds the values of the last PostNewton iteration: data[3i] the gap, data[3i+1] the norm of the tangential velocity (stick or slip), data[3i+2] the impact velocity; with contactPlasticityRatio > 0 a block of 4, the fourth the plastic overlap; with frictionStiffness 4 more per block, the bristle; see the table of the data coordinates; type: NodeIndex

        points0: the points of shape 0 in the frame of marker 0, rows of 3 coordinates; shape 0 is their convex hull; type: array_like

        triangles0: the triangles of the surface of shape 0, rows of 3 indices into points0, ordered so that the normal points out of the shape; checked at Assemble; type: array_like

        points1: the points of shape 1 in the frame of marker 1, rows of 3 coordinates; shape 1 is their convex hull; type: array_like

        triangles1: the triangles of the surface of shape 1, rows of 3 indices into points1, ordered so that the normal points out of the shape; checked at Assemble; type: array_like

        dynamicFriction: dynamic friction coefficient for friction model, see StribeckFunction in exudyn.physics, sec-module-physics; type: float

        frictionProportionalZone: limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), sec-module-physics; type: float

        frictionStiffness: the bristle stiffness of the sliding friction of each contact point [SI:N/m]: stick on an elastic bristle up to the Coulomb limit instead of the regularized friction; needs dynamicFriction and 4 more data coordinates per contact point; type: float

        frictionDamping: the damping of the bristle in stick [SI:N s/m]; type: float

        contactStiffness: normal contact stiffness [SI:N/m] (units in case that :math:`n_\mathrm{exp}=1`); type: float

        contactDamping: linear normal contact damping [SI:N/(m s)]; this damping should be used (!=0) if the restitution coefficient is < 1, as it changes its behavior; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        contactStiffnessExponent: exponent in normal contact model [SI:1]; type: float

        contactPlasticityRatio: ratio of contact stiffness for first loading and unloading/reloading [SI:1] of the Edinburgh adhesive elasto-plastic model, as in ObjectContactSphereSphere, with impactModel Linear: unloading and reloading with :math:`K_2 = k_c/(1-\lambda_\mathrm{P})` from the plastic overlap :math:`\lambda_\mathrm{P}\,\delta_{max}` of the contact; 0: the elastic law; not 0: each contact point has a block of 4 data coordinates, the fourth the plastic overlap; type: float

        adhesionCoefficient: coefficient for adhesion [SI:N/m] (units in case that :math:`n_\mathrm{adh}=1`) of the Edinburgh adhesive elasto-plastic model; used with contactPlasticityRatio > 0; type: float

        adhesionExponent: exponent for adhesion coefficient [SI:1] of the Edinburgh adhesive elasto-plastic model; type: float

        constantPullOffForce: constant adhesion force [SI:N] of each contact point in contact, of the Edinburgh adhesive elasto-plastic model; used with contactPlasticityRatio > 0; type: float

        restitutionCoefficient: coefficient of restitution [SI:1]; used in particular for impact mechanics; different models available within parameter impactModel; the coefficient must be > 0, but can become arbitrarily small to emulate plastic impact (however very small values may lead to numerical problems); type: float

        minimumImpactVelocity: minimal impact velocity for coefficient of restitution [SI:1]; this value adds a lower bound for impact velocities for calculation of viscous impact force; it can be used to apply a larger damping behavior for low impact velocities (or permanent contact); type: float

        impactModel: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, the latter much more accurate regarding the coefficient of restitution in the full range (0, 1]; the integers 0, 1, 2 are accepted as well; in all models, the linear contactDamping is added, if not set to zero

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        contactForceUserFunction: A Python function which replaces the contact law and returns the contact force on marker 0, while the item computes the geometry and the contact state; the contact parameters of the item are then not used; see description below; type: ObjectContactConvexConvexContactForceUserFunction

        visualization: visualization data, see VObjectContactConvexConvex

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position`` + ``Orientation``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, points0, triangles0, points1, triangles1, dynamicFriction,
         frictionProportionalZone, frictionStiffness, frictionDamping, contactStiffness, contactDamping,
         contactStiffnessExponent, contactPlasticityRatio, adhesionCoefficient, adhesionExponent,
         constantPullOffForce, restitutionCoefficient, minimumImpactVelocity, impactModel, activeConnector,
         contactForceUserFunction, Vshow, Vcolor,) = range(80896, 80921)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), points0 = [], triangles0 = [], points1 = [], triangles1 = [], dynamicFriction = 0., frictionProportionalZone = 0.001, frictionStiffness = 0., frictionDamping = 0., contactStiffness = 0., contactDamping = 0., contactStiffnessExponent = 1., contactPlasticityRatio = 0., adhesionCoefficient = 0., adhesionExponent = 1., constantPullOffForce = 0., restitutionCoefficient = 1., minimumImpactVelocity = 0., impactModel = exudyn.ContactImpactModel.Linear, activeConnector = True, contactForceUserFunction: Union[ObjectContactConvexConvexContactForceUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.points0 = CheckForValidNumpyArray(points0)
        self.triangles0 = np.array(triangles0)
        self.points1 = CheckForValidNumpyArray(points1)
        self.triangles1 = np.array(triangles1)
        self.dynamicFriction = dynamicFriction
        self.frictionProportionalZone = frictionProportionalZone
        self.frictionStiffness = frictionStiffness
        self.frictionDamping = frictionDamping
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.contactStiffnessExponent = contactStiffnessExponent
        self.contactPlasticityRatio = contactPlasticityRatio
        self.adhesionCoefficient = adhesionCoefficient
        self.adhesionExponent = adhesionExponent
        self.constantPullOffForce = constantPullOffForce
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.impactModel = impactModel
        self.activeConnector = activeConnector
        self.contactForceUserFunction = contactForceUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectContactConvexConvex)

    def __iter__(self):
        yield 'objectType', 'ContactConvexConvex'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'points0', self.points0
        yield 'triangles0', self.triangles0
        yield 'points1', self.points1
        yield 'triangles1', self.triangles1
        yield 'dynamicFriction', self.dynamicFriction
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'frictionStiffness', self.frictionStiffness
        yield 'frictionDamping', self.frictionDamping
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'contactStiffnessExponent', self.contactStiffnessExponent
        yield 'contactPlasticityRatio', self.contactPlasticityRatio
        yield 'adhesionCoefficient', self.adhesionCoefficient
        yield 'adhesionExponent', self.adhesionExponent
        yield 'constantPullOffForce', self.constantPullOffForce
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'impactModel', self.impactModel
        yield 'activeConnector', self.activeConnector
        yield 'contactForceUserFunction', self.contactForceUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectContactPrimitiveConvex:
    """Visualization data for ObjectContactPrimitiveConvex.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; draws the triangles of both shapes with the contact settings; type: bool

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = False, color = [0.7,0.7,0.7,1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactPrimitiveConvex:
    r"""A penalty contact between a primitive - a sphere, capsule, cylinder or truncated cone at marker 0 - and a convex polytope, given by its points and the triangles of its surface in the frame of marker 1; up to 4 contact points carry a line or a face of contact.
    
    Contact law and friction as for ObjectContactSphereSphere.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers: the frame of the primitive, its axis the local z axis, and the frame of the polytope; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with numberOfDataCoordinates = 12, needed for the discontinuous iteration (friction and contact): a block of 3 for each of the up to 4 contact points :math:`i` holds the values of the last PostNewton iteration: data[3i] the gap, data[3i+1] the norm of the tangential velocity (stick or slip), data[3i+2] the impact velocity; with contactPlasticityRatio > 0 a block of 4, the fourth the plastic overlap; type: NodeIndex

        primitiveType: the shape at marker 0, see ContactPrimitiveType: Sphere, Capsule, Cylinder or Cone; the integers 0 to 3 are accepted as well

        radius: the radius of the primitive; for the cone the radius at :math:`z=-L/2` [SI:m]; type: float

        radius1: the radius of the cone at :math:`z=L/2` [SI:m]; only used for Cone; type: float

        length: the length of the cylinder or the cone, along the local z axis of marker 0, or that of a capsule between the centers of its half spheres [SI:m]; not used for Sphere; type: float

        points1: the points of shape 1 in the frame of marker 1, rows of 3 coordinates; shape 1 is their convex hull; type: array_like

        triangles1: the triangles of the surface of shape 1, rows of 3 indices into points1, ordered so that the normal points out of the shape; checked at Assemble; type: array_like

        dynamicFriction: dynamic friction coefficient for friction model, see StribeckFunction in exudyn.physics, sec-module-physics; type: float

        frictionProportionalZone: limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), sec-module-physics; type: float

        contactStiffness: normal contact stiffness [SI:N/m] (units in case that :math:`n_\mathrm{exp}=1`); type: float

        contactDamping: linear normal contact damping [SI:N/(m s)]; this damping should be used (!=0) if the restitution coefficient is < 1, as it changes its behavior; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        contactStiffnessExponent: exponent in normal contact model [SI:1]; type: float

        contactPlasticityRatio: ratio of contact stiffness for first loading and unloading/reloading [SI:1] of the Edinburgh adhesive elasto-plastic model, as in ObjectContactSphereSphere, with impactModel Linear: unloading and reloading with :math:`K_2 = k_c/(1-\lambda_\mathrm{P})` from the plastic overlap :math:`\lambda_\mathrm{P}\,\delta_{max}` of the contact; 0: the elastic law; not 0: each contact point has a block of 4 data coordinates, the fourth the plastic overlap; type: float

        adhesionCoefficient: coefficient for adhesion [SI:N/m] (units in case that :math:`n_\mathrm{adh}=1`) of the Edinburgh adhesive elasto-plastic model; used with contactPlasticityRatio > 0; type: float

        adhesionExponent: exponent for adhesion coefficient [SI:1] of the Edinburgh adhesive elasto-plastic model; type: float

        constantPullOffForce: constant adhesion force [SI:N] of each contact point in contact, of the Edinburgh adhesive elasto-plastic model; used with contactPlasticityRatio > 0; type: float

        restitutionCoefficient: coefficient of restitution [SI:1]; used in particular for impact mechanics; different models available within parameter impactModel; the coefficient must be > 0, but can become arbitrarily small to emulate plastic impact (however very small values may lead to numerical problems); type: float

        minimumImpactVelocity: minimal impact velocity for coefficient of restitution [SI:1]; this value adds a lower bound for impact velocities for calculation of viscous impact force; it can be used to apply a larger damping behavior for low impact velocities (or permanent contact); type: float

        impactModel: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, the latter much more accurate regarding the coefficient of restitution in the full range (0, 1]; the integers 0, 1, 2 are accepted as well; in all models, the linear contactDamping is added, if not set to zero

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        contactForceUserFunction: A Python function which replaces the contact law and returns the contact force on marker 0, while the item computes the geometry and the contact state; the contact parameters of the item are then not used; see description below; type: ObjectContactPrimitiveConvexContactForceUserFunction

        visualization: visualization data, see VObjectContactPrimitiveConvex

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position`` + ``Orientation``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, primitiveType, radius, radius1, length, points1, triangles1,
         dynamicFriction, frictionProportionalZone, contactStiffness, contactDamping,
         contactStiffnessExponent, contactPlasticityRatio, adhesionCoefficient, adhesionExponent,
         constantPullOffForce, restitutionCoefficient, minimumImpactVelocity, impactModel, activeConnector,
         contactForceUserFunction, Vshow, Vcolor,) = range(81920, 81945)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), primitiveType = exudyn.ContactPrimitiveType.Sphere, radius = 0., radius1 = 0., length = 0., points1 = [], triangles1 = [], dynamicFriction = 0., frictionProportionalZone = 0.001, contactStiffness = 0., contactDamping = 0., contactStiffnessExponent = 1., contactPlasticityRatio = 0., adhesionCoefficient = 0., adhesionExponent = 1., constantPullOffForce = 0., restitutionCoefficient = 1., minimumImpactVelocity = 0., impactModel = exudyn.ContactImpactModel.Linear, activeConnector = True, contactForceUserFunction: Union[ObjectContactPrimitiveConvexContactForceUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.primitiveType = primitiveType
        self.radius = radius
        self.radius1 = radius1
        self.length = length
        self.points1 = CheckForValidNumpyArray(points1)
        self.triangles1 = np.array(triangles1)
        self.dynamicFriction = dynamicFriction
        self.frictionProportionalZone = frictionProportionalZone
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.contactStiffnessExponent = contactStiffnessExponent
        self.contactPlasticityRatio = contactPlasticityRatio
        self.adhesionCoefficient = adhesionCoefficient
        self.adhesionExponent = adhesionExponent
        self.constantPullOffForce = constantPullOffForce
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.impactModel = impactModel
        self.activeConnector = activeConnector
        self.contactForceUserFunction = contactForceUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectContactPrimitiveConvex)

    def __iter__(self):
        yield 'objectType', 'ContactPrimitiveConvex'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'primitiveType', self.primitiveType
        yield 'radius', self.radius
        yield 'radius1', self.radius1
        yield 'length', self.length
        yield 'points1', self.points1
        yield 'triangles1', self.triangles1
        yield 'dynamicFriction', self.dynamicFriction
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'contactStiffnessExponent', self.contactStiffnessExponent
        yield 'contactPlasticityRatio', self.contactPlasticityRatio
        yield 'adhesionCoefficient', self.adhesionCoefficient
        yield 'adhesionExponent', self.adhesionExponent
        yield 'constantPullOffForce', self.constantPullOffForce
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'impactModel', self.impactModel
        yield 'activeConnector', self.activeConnector
        yield 'contactForceUserFunction', self.contactForceUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectContactCylinderTriangle:
    """Visualization data for ObjectContactCylinderTriangle.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; draws the cylinder and the triangle with the contact settings; type: bool

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = False, color = [0.7,0.7,0.7,1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactCylinderTriangle:
    r"""A penalty contact between a finite cylinder (marker 0), centered at its marker along the local z axis, and a triangle (marker 1), or the infinite plane of the triangle; up to 4 contact points carry a line or a face of contact.
    
    Contact law and friction as for ObjectContactSphereTriangle.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers: the center of the cylinder (marker 0), whose local z axis is the axis of the cylinder, and the frame of the triangle points (marker 1); type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with numberOfDataCoordinates = 12, needed for the discontinuous iteration (friction and contact): a block of 3 for each of the up to 4 contact points :math:`i` holds the values of the last PostNewton iteration: data[3i] the gap, data[3i+1] the norm of the tangential velocity (stick or slip), data[3i+2] the impact velocity; with contactPlasticityRatio > 0 a block of 4, the fourth the plastic overlap; with frictionStiffness 4 more per block, the bristle; see the table of the data coordinates; type: NodeIndex

        cylinderRadius: radius of the cylinder [SI:m]; type: float

        cylinderLength: length of the cylinder along the local z axis of marker 0, from :math:`-L/2` to :math:`L/2` [SI:m]; type: float

        trianglePoints: the 3 triangle points, defined in marker 1 local coordinates; their order gives the normal of the triangle; type: Vector3DList

        infinitePlane: if True, the contact is with the infinite plane of the triangle instead of the triangle: one-sided along the normal of the triangle by the order of its points, of any depth, without edges; type: bool

        dynamicFriction: dynamic friction coefficient for friction model, see StribeckFunction in exudyn.physics, sec-module-physics; type: float

        frictionProportionalZone: limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), sec-module-physics; type: float

        rollingFriction: dry rolling resistance coefficient [SI:1] about the axis of the cylinder; the lever arm of the rolling resistance is :math:`\mu_\rho r`; type: float

        rollingViscousFriction: viscous rolling resistance [SI:s/m], the torque :math:`\mu_{\rho v} r^2 f_n \tomega_\rho`; type: float

        frictionStiffness: the bristle stiffness of the sliding friction of each contact point [SI:N/m]: stick on an elastic bristle up to the Coulomb limit instead of the regularized friction; needs dynamicFriction and 4 more data coordinates per contact point; type: float

        frictionDamping: the damping of the bristle in stick [SI:N s/m]; type: float

        contactStiffness: normal contact stiffness [SI:N/m] (units in case that :math:`n_\mathrm{exp}=1`); type: float

        contactDamping: linear normal contact damping [SI:N/(m s)]; this damping should be used (!=0) if the restitution coefficient is < 1, as it changes its behavior; see sec-contact-damping for the negative contact force it gives at the end of a contact; type: float

        contactStiffnessExponent: exponent in normal contact model [SI:1]; type: float

        contactPlasticityRatio: ratio of contact stiffness for first loading and unloading/reloading [SI:1] of the Edinburgh adhesive elasto-plastic model, as in ObjectContactSphereSphere, with impactModel Linear: unloading and reloading with :math:`K_2 = k_c/(1-\lambda_\mathrm{P})` from the plastic overlap :math:`\lambda_\mathrm{P}\,\delta_{max}` of the contact; 0: the elastic law; not 0: each contact point has a block of 4 data coordinates, the fourth the plastic overlap; type: float

        adhesionCoefficient: coefficient for adhesion [SI:N/m] (units in case that :math:`n_\mathrm{adh}=1`) of the Edinburgh adhesive elasto-plastic model; used with contactPlasticityRatio > 0; type: float

        adhesionExponent: exponent for adhesion coefficient [SI:1] of the Edinburgh adhesive elasto-plastic model; type: float

        constantPullOffForce: constant adhesion force [SI:N] of each contact point in contact, of the Edinburgh adhesive elasto-plastic model; used with contactPlasticityRatio > 0; type: float

        restitutionCoefficient: coefficient of restitution [SI:1]; used in particular for impact mechanics; different models available within parameter impactModel; the coefficient must be > 0, but can become arbitrarily small to emulate plastic impact (however very small values may lead to numerical problems); type: float

        minimumImpactVelocity: minimal impact velocity for coefficient of restitution [SI:1]; this value adds a lower bound for impact velocities for calculation of viscous impact force; it can be used to apply a larger damping behavior for low impact velocities (or permanent contact); type: float

        impactModel: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, the latter much more accurate regarding the coefficient of restitution in the full range (0, 1]; the integers 0, 1, 2 are accepted as well; in all models, the linear contactDamping is added, if not set to zero

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        contactForceUserFunction: A Python function which replaces the contact law and returns the contact force on marker 0, while the item computes the geometry and the contact state; the contact parameters of the item are then not used; see description below; type: ObjectContactCylinderTriangleContactForceUserFunction

        visualization: visualization data, see VObjectContactCylinderTriangle

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position`` + ``Orientation``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, cylinderRadius, cylinderLength, trianglePoints, infinitePlane,
         dynamicFriction, frictionProportionalZone, rollingFriction, rollingViscousFriction,
         frictionStiffness, frictionDamping, contactStiffness, contactDamping, contactStiffnessExponent,
         contactPlasticityRatio, adhesionCoefficient, adhesionExponent, constantPullOffForce,
         restitutionCoefficient, minimumImpactVelocity, impactModel, activeConnector,
         contactForceUserFunction, Vshow, Vcolor,) = range(82944, 82971)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), cylinderRadius = 0., cylinderLength = 0., trianglePoints = None, infinitePlane = False, dynamicFriction = 0., frictionProportionalZone = 0.001, rollingFriction = 0., rollingViscousFriction = 0., frictionStiffness = 0., frictionDamping = 0., contactStiffness = 0., contactDamping = 0., contactStiffnessExponent = 1., contactPlasticityRatio = 0., adhesionCoefficient = 0., adhesionExponent = 1., constantPullOffForce = 0., restitutionCoefficient = 1., minimumImpactVelocity = 0., impactModel = exudyn.ContactImpactModel.Linear, activeConnector = True, contactForceUserFunction: Union[ObjectContactCylinderTriangleContactForceUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.cylinderRadius = cylinderRadius
        self.cylinderLength = cylinderLength
        self.trianglePoints = trianglePoints
        self.infinitePlane = infinitePlane
        self.dynamicFriction = dynamicFriction
        self.frictionProportionalZone = frictionProportionalZone
        self.rollingFriction = rollingFriction
        self.rollingViscousFriction = rollingViscousFriction
        self.frictionStiffness = frictionStiffness
        self.frictionDamping = frictionDamping
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.contactStiffnessExponent = contactStiffnessExponent
        self.contactPlasticityRatio = contactPlasticityRatio
        self.adhesionCoefficient = adhesionCoefficient
        self.adhesionExponent = adhesionExponent
        self.constantPullOffForce = constantPullOffForce
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.impactModel = impactModel
        self.activeConnector = activeConnector
        self.contactForceUserFunction = contactForceUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectContactCylinderTriangle)

    def __iter__(self):
        yield 'objectType', 'ContactCylinderTriangle'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'cylinderRadius', self.cylinderRadius
        yield 'cylinderLength', self.cylinderLength
        yield 'trianglePoints', self.trianglePoints
        yield 'infinitePlane', self.infinitePlane
        yield 'dynamicFriction', self.dynamicFriction
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'rollingFriction', self.rollingFriction
        yield 'rollingViscousFriction', self.rollingViscousFriction
        yield 'frictionStiffness', self.frictionStiffness
        yield 'frictionDamping', self.frictionDamping
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'contactStiffnessExponent', self.contactStiffnessExponent
        yield 'contactPlasticityRatio', self.contactPlasticityRatio
        yield 'adhesionCoefficient', self.adhesionCoefficient
        yield 'adhesionExponent', self.adhesionExponent
        yield 'constantPullOffForce', self.constantPullOffForce
        yield 'restitutionCoefficient', self.restitutionCoefficient
        yield 'minimumImpactVelocity', self.minimumImpactVelocity
        yield 'impactModel', self.impactModel
        yield 'activeConnector', self.activeConnector
        yield 'contactForceUserFunction', self.contactForceUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectJournalBearing:
    """Visualization data for ObjectJournalBearing.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; draws the bearing and the journal with the contact settings, the film and the pressure with connectors.journalBearings; type: bool

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = False, color = [0.7,0.7,0.7,1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectJournalBearing:
    r"""A lubricated journal bearing between a journal (marker 0) and a bearing (marker 1), whose axis is the local z axis of marker 1: a connector without constraints, which gives only the force normal to the axis and the torque about it - the hydrodynamic force and the friction torque of the oil film by the model of the infinitely short or the infinitely long bearing, and the contact of the asperities with friction where the film becomes thinner than the transition gap (mixed friction); the viscosity of a temperature and an optional lumped thermal model; a user function for further models, which returns a force and a torque.
    
    The axial motion and the tilting of the journal are free; other joints or connectors must supply them; a planar journal, a 2D rigid body with MarkerBodyRigid, has none. The output Info gives the eccentricity ratio, the attitude angle, the Sommerfeld number and the power loss, the output Pressure the largest pressure of the film and Flow its side flow.
    
    Args:
        name: connector's unique name; type: str

        markerNumbers: list of markers: the center of the journal (marker 0) and the center of the bearing (marker 1), whose local z axis is the axis of the bearing; type: ArrayMarkerIndex

        journalRadius: radius of the journal [SI:m]; type: float

        bearingRadius: radius of the bearing, larger than journalRadius; the clearance is :math:`c = R_B - R_J` [SI:m]; type: float

        bearingLength: length of the bearing along its axis [SI:m]; type: float

        viscosity: dynamic viscosity of the lubricant, used if the first value of viscosityTemperature is 0 [SI:Pa s]; type: float

        viscosityTemperature: the viscosity of a temperature, :math:`\mu(T) = A \exp(B/(T - C))` of Vogel, with :math:`A` in Pa s and :math:`B`, :math:`C` in K; ``exudyn.machines.VogelParameters`` gives them from the kinematic viscosities at 40 °C and 100 °C; :math:`A = 0`: the constant viscosity; type: [float,float,float]

        temperature: the temperature of the film [SI:K], for viscosityTemperature, without a temperatureNode; type: float

        bearingModel: the model of the film, see JournalBearingModel: Short (Ocvirk) or Long (Sommerfeld); the integers 0, 1 are accepted as well

        filmBoundary: the region of the film over which the pressure is integrated, see JournalBearingFilm: ZeroPressure, the positive pressure between the two angles where it vanishes, or FixedPiFilm, the half of the circumference from the largest gap; the integers 0, 1 are accepted as well

        cavitatedShear: the share of the Couette shear in the cavitated region of the film in the friction torque, between 0 and 1: 1 the full shear of the circumference (Petroff), 0 the shear of the region of positive pressure only [SI:1]; type: float

        maximumEccentricityRatio: the largest eccentricity ratio :math:`e/c` the film force is evaluated at, below 1, where it is singular [SI:1]; type: float

        contactStiffness: stiffness of the asperity contact, which acts where the smallest film thickness is below transitionGap [SI:N/m] (units in case that :math:`n_\mathrm{exp}=1`); type: float

        contactDamping: linear damping of the asperity contact [SI:N/(m s)]; type: float

        contactStiffnessExponent: exponent in the law of the asperity contact, as in the contact primitives [SI:1]; 1 is linear; type: float

        transitionGap: the smallest film thickness below which the asperities of journal and bearing touch, about the sum of their roughness depths :math:`R_{z,J} + R_{z,B}` [SI:m]; 0: the contact acts where the eccentricity exceeds the clearance; type: float

        dynamicFriction: the friction coefficient of the asperity contact, the regularized Coulomb friction of the contact primitives [SI:1]; type: float

        frictionProportionalZone: limit of the sliding velocity up to which the friction of the asperity contact is proportional to it [SI:m/s], as in the contact primitives; type: float

        temperatureNode: optional: a NodeGenericODE1 of one coordinate with the reference value 0, whose coordinate is the temperature :math:`T` [K] of the film and the bearing, the state of the lumped thermal model (see Temperature); its initial value the initial temperature; type: NodeIndex

        heatCapacity: heat capacity of the bearing shell and the oil in it, for the temperatureNode, > 0 [SI:J/K]; type: float

        heatTransfer: heat transfer coefficient times area from the bearing to the ambient, for the temperatureNode [SI:W/K]; type: float

        ambientTemperature: ambient temperature, for the temperatureNode [SI:K]; type: float

        oilInletTemperature: temperature of the oil supplied, which replaces the side flow, for the temperatureNode [SI:K]; type: float

        oilDensity: density of the oil, for the heat carried away by the side flow [SI:kg/m^3]; type: float

        oilHeatCapacity: specific heat capacity of the oil, for the heat carried away by the side flow [SI:J/(kg K)]; type: float

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        forceUserFunction: A Python function which replaces the force of the bearing model and of the contact and returns the force and the torque of the film on marker 0, the journal; see description below; type: ObjectJournalBearingForceUserFunction

        visualization: visualization data, see VObjectJournalBearing

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position`` + ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, journalRadius, bearingRadius, bearingLength, viscosity, viscosityTemperature,
         temperature, bearingModel, filmBoundary, cavitatedShear, maximumEccentricityRatio, contactStiffness,
         contactDamping, contactStiffnessExponent, transitionGap, dynamicFriction, frictionProportionalZone,
         temperatureNode, heatCapacity, heatTransfer, ambientTemperature, oilInletTemperature, oilDensity,
         oilHeatCapacity, activeConnector, forceUserFunction, Vshow, Vcolor,) = range(83968, 83997)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], journalRadius = 0., bearingRadius = 0., bearingLength = 0., viscosity = 0., viscosityTemperature = [0.,0.,0.], temperature = 313.15, bearingModel = exudyn.JournalBearingModel.Short, filmBoundary = exudyn.JournalBearingFilm.ZeroPressure, cavitatedShear = 1., maximumEccentricityRatio = 0.99, contactStiffness = 0., contactDamping = 0., contactStiffnessExponent = 1., transitionGap = 0., dynamicFriction = 0., frictionProportionalZone = 0.001, temperatureNode = exudyn.InvalidIndex(), heatCapacity = 0., heatTransfer = 0., ambientTemperature = 293.15, oilInletTemperature = 313.15, oilDensity = 0., oilHeatCapacity = 0., activeConnector = True, forceUserFunction: Union[ObjectJournalBearingForceUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.journalRadius = journalRadius
        self.bearingRadius = bearingRadius
        self.bearingLength = bearingLength
        self.viscosity = viscosity
        self.viscosityTemperature = np.array(viscosityTemperature)
        self.temperature = temperature
        self.bearingModel = bearingModel
        self.filmBoundary = filmBoundary
        self.cavitatedShear = cavitatedShear
        self.maximumEccentricityRatio = maximumEccentricityRatio
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.contactStiffnessExponent = contactStiffnessExponent
        self.transitionGap = transitionGap
        self.dynamicFriction = dynamicFriction
        self.frictionProportionalZone = frictionProportionalZone
        self.temperatureNode = temperatureNode
        self.heatCapacity = heatCapacity
        self.heatTransfer = heatTransfer
        self.ambientTemperature = ambientTemperature
        self.oilInletTemperature = oilInletTemperature
        self.oilDensity = oilDensity
        self.oilHeatCapacity = oilHeatCapacity
        self.activeConnector = activeConnector
        self.forceUserFunction = forceUserFunction
        self.visualization = _ItemVisualization(visualization, VObjectJournalBearing)

    def __iter__(self):
        yield 'objectType', 'JournalBearing'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'journalRadius', self.journalRadius
        yield 'bearingRadius', self.bearingRadius
        yield 'bearingLength', self.bearingLength
        yield 'viscosity', self.viscosity
        yield 'viscosityTemperature', self.viscosityTemperature
        yield 'temperature', self.temperature
        yield 'bearingModel', self.bearingModel
        yield 'filmBoundary', self.filmBoundary
        yield 'cavitatedShear', self.cavitatedShear
        yield 'maximumEccentricityRatio', self.maximumEccentricityRatio
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'contactStiffnessExponent', self.contactStiffnessExponent
        yield 'transitionGap', self.transitionGap
        yield 'dynamicFriction', self.dynamicFriction
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'temperatureNode', self.temperatureNode
        yield 'heatCapacity', self.heatCapacity
        yield 'heatTransfer', self.heatTransfer
        yield 'ambientTemperature', self.ambientTemperature
        yield 'oilInletTemperature', self.oilInletTemperature
        yield 'oilDensity', self.oilDensity
        yield 'oilHeatCapacity', self.oilHeatCapacity
        yield 'activeConnector', self.activeConnector
        yield 'forceUserFunction', self.forceUserFunction
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VObjectContactCurveCircles:
    """Visualization data for ObjectContactCurveCircles.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; draws curve and circles with given radii; uses visualizationSettings circleTiling for circles and contact.tilingCurves for the curved segments; type: bool

        color: RGBA color of the curve, the points and the circles; if R==-1, contact.color.curves is used for the curve and connectors.defaultColor for the rest; type: [float,float,float,float]

    """
    def __init__(self, show = True, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectContactCurveCircles:
    r"""A contact between a planar curve of straight or polynomial segments and a set of circles: the penetration, radial to each circle, is integrated along the curve, or taken at the deepest point of each contact region.
    
    The curve moves with marker 0 and defines the plane of action of the circles.
    
    Args:
        name: constraints's unique name

        markerNumbers: list of :math:`n_c+1` markers; marker :math:`m0` represents the marker carrying the curve; all other markers represent centers of :math:`n_c` circles, used in connector; type: ArrayMarkerIndex

        nodeNumber: node number of a NodeGenericData with :math:`2 \cdot` maximumContactRegions data coordinates per circle, initialized with -1, for the discontinuous iteration: the contact regions :math:`[u_a, u_b]` of each circle in the curve parameter, :math:`u_a = -1` for none, from the last post Newton step; type: NodeIndex

        circlesRadii: Vector containing radii of :math:`n_c` circles [SI:m]; number according to size of markerNumbers-1; type: array_like

        segmentsData: matrix containing a set of two planar point coordinates in each row, representing segments attached to marker :math:`m0` and undergoing contact with the circles; for segment :math:`s0` row 0 reads :math:`[p_{0x,s0},\,p_{0y,s0},\,p_{1x,s0},\,p_{1y,s0}]`; note that the segments must be ordered such that going from :math:`\mathbf{p}_0` to :math:`\mathbf{p}_1`, the exterior lies on the right (positive) side. MatrixContainer has to be provided in dense mode!; type: PyMatrixContainer

        polynomialData: the normal deflection of the segments, one row per segment: :math:`n_p = 0`, straight segments; :math:`n_p = 2`, the slopes :math:`[\alpha_0, \alpha_1]` at the start and the end of the segment, a cubic deflection; :math:`n_p = 4`, the slopes and the second derivatives :math:`[\alpha_0, \alpha_1, \beta_0, \beta_1]`, a quintic deflection; slopes and second derivatives are along the chord, x from the start point to the end point and the deflection towards the exterior (the right of the chord); MatrixContainer has to be provided in dense mode; type: PyMatrixContainer

        dynamicFriction: dynamic friction coefficient: the friction force is :math:`\mu_d |f_N|`, regularized below frictionProportionalZone, see the equation; 0: no friction; type: float

        frictionProportionalZone: limit velocity [SI:m/s] up to which the friction force is proportional to the tangential velocity (regularization, against numerical oscillations); 0: no regularization; type: float

        contactStiffness: normal contact stiffness: per length of the curve [SI:N/(m*m)] for the integral model, of the point [SI:N/m] for the point model; type: float

        contactDamping: linear normal contact damping, per length of the curve [SI:N s/(m*m)] or of the point [SI:N s/m] as contactStiffness; this damping is a simplification of real contact dissipation and should be used with care; it does not pull, see sec-contact-damping; type: float

        contactModel: the contact model: 1, the integral model, the penetration integrated along the curve, :math:`\int (k_c \delta + d_c \dot\delta) \ev\, \mathrm{d}s`; 2, the point model, :math:`(k_c \delta + d_c \dot\delta) \ev` at the deepest point of each contact region; 0 is computed as 1; the value 0: DEPRECATED (since 1.13.815, removed in 2031): contactModel = 1, the integral model, as which 0 is computed, or 2, the point model

        numberOfIntegrationPoints: the Gauss points of the integral model per contact region and segment, 1 to 5

        maximumContactRegions: the contact regions kept per circle in the data coordinates; a roller in a seat has one, a roller touching both flanks of a tooth gap two; if a circle has more, the deepest are kept, with a warning; type: int

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectContactCurveCircles

    Notes:
        Object has/provides the following types: ``Connector``

        Requested Marker type: ``Position`` + ``Orientation``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, circlesRadii, segmentsData, polynomialData, dynamicFriction,
         frictionProportionalZone, contactStiffness, contactDamping, contactModel, numberOfIntegrationPoints,
         maximumContactRegions, activeConnector, circlesForceLocal, circlesTorqueLocal, Vshow, Vcolor,) = range(84992, 85010)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), circlesRadii = [], segmentsData = None, polynomialData = None, dynamicFriction = 0., frictionProportionalZone = 0.001, contactStiffness = 0., contactDamping = 0., contactModel = 1, numberOfIntegrationPoints = 4, maximumContactRegions = 2, activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.circlesRadii = CheckForValidNumpyArray(circlesRadii)
        self.segmentsData = segmentsData
        self.polynomialData = polynomialData
        self.dynamicFriction = dynamicFriction
        self.frictionProportionalZone = frictionProportionalZone
        self.contactStiffness = contactStiffness
        self.contactDamping = contactDamping
        self.contactModel = contactModel
        self.numberOfIntegrationPoints = numberOfIntegrationPoints
        self.maximumContactRegions = maximumContactRegions
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectContactCurveCircles)

    def __iter__(self):
        yield 'objectType', 'ContactCurveCircles'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'circlesRadii', self.circlesRadii
        yield 'segmentsData', self.segmentsData
        yield 'polynomialData', self.polynomialData
        yield 'dynamicFriction', self.dynamicFriction
        yield 'frictionProportionalZone', self.frictionProportionalZone
        yield 'contactStiffness', self.contactStiffness
        yield 'contactDamping', self.contactDamping
        yield 'contactModel', self.contactModel
        yield 'numberOfIntegrationPoints', self.numberOfIntegrationPoints
        yield 'maximumContactRegions', self.maximumContactRegions
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
CamFollowerContactPlanar = ObjectContactCurveCircles
VCamFollowerContactPlanar = VObjectContactCurveCircles

class VObjectJointGeneric:
    """Visualization data for ObjectJointGeneric.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        axesRadius: radius of joint axes to draw; type: float

        axesLength: length of joint axes to draw; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, axesRadius = 0.1, axesLength = 0.4, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.axesRadius = axesRadius
        self.axesLength = axesLength
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'axesRadius', self.axesRadius
        yield 'axesLength', self.axesLength
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectJointGeneric:
    r"""A generic joint in 3D; constrains components of the absolute position and rotations of two points given by PointMarkers or RigidMarkers.
    
    The three rotation axes and sliding axes are those of the markers' frames; a rotation of these frames is given to the markers as their localHT.
    
    Args:
        name: constraints's unique name

        markerNumbers: list of markers used in connector; type: ArrayMarkerIndex

        constrainedAxes: flag, which determines which translation (0,1,2) and rotation (3,4,5) axes are constrained; for :math:`j_i`, two values are possible: 0=free axis, 1=constrained axis; type: array_like

        rotationMarker0: DEPRECATED (since 1.12.244, removed in 2031): give the rotation to marker 0 as its localHT, e.g. MarkerBodyRigid(bodyNumber=b, localHT=exu.HT(rotation=A, translation=p)). local rotation matrix for marker :math:`m0`; translation and rotation axes for marker :math:`m0` are defined in the local body coordinate system and additionally transformed by rotationMarker0; type: array_like

        rotationMarker1: DEPRECATED (since 1.12.244, removed in 2031): give the rotation to marker 1 as its localHT, e.g. MarkerBodyRigid(bodyNumber=b, localHT=exu.HT(rotation=A, translation=p)). local rotation matrix for marker :math:`m1`; translation and rotation axes for marker :math:`m1` are defined in the local body coordinate system and additionally transformed by rotationMarker1; type: array_like

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        offsetUserFunctionParameters: vector of 6 parameters for joint's offsetUserFunction; type: array_like

        offsetUserFunction: A Python function which defines the time-dependent (fixed) offset of translation (indices 0,1,2) and rotation (indices 3,4,5) joint coordinates with parameters (mbs, t, offsetUserFunctionParameters); type: ObjectJointGenericOffsetUserFunction

        offsetUserFunction_t: time derivative of offsetUserFunction using the same parameters; needed at velocity level (index 2); type: ObjectJointGenericOffsetUserFunction_t

        alternativeConstraints: DEPRECATED (since 1.13.755, removed in 2031): leave it out; True is refused. the alternative equations of three locked rotations, :math:`{}^{0}{\mathbf{t}}_{x0}\tp ({}^{0}{\mathbf{t}}_{y1} \times {}^{0}{\mathbf{t}}_{z0}) - 1` and alike, are quadratic at aligned frames, so that their Jacobian is singular at the solution and the reaction forces are meaningless; type: bool

        visualization: visualization data, see VObjectJointGeneric

    Notes:
        Object has/provides the following types: ``Connector``, ``Constraint``

        Requested Marker type: ``Position`` + ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, constrainedAxes, rotationMarker0, rotationMarker1, activeConnector,
         offsetUserFunctionParameters, offsetUserFunction, offsetUserFunction_t, alternativeConstraints,
         Vshow, VaxesRadius, VaxesLength, Vcolor,) = range(86016, 86030)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], constrainedAxes = [1,1,1,1,1,1], rotationMarker0 = IIDiagMatrix(rowsColumns=3,value=1), rotationMarker1 = IIDiagMatrix(rowsColumns=3,value=1), activeConnector = True, offsetUserFunctionParameters = [0.,0.,0.,0.,0.,0.], offsetUserFunction: Union[ObjectJointGenericOffsetUserFunction, int] = 0, offsetUserFunction_t: Union[ObjectJointGenericOffsetUserFunction_t, int] = 0, alternativeConstraints = False, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.constrainedAxes = copy.copy(constrainedAxes)
        self.rotationMarker0 = np.array(rotationMarker0)
        self.rotationMarker1 = np.array(rotationMarker1)
        self.activeConnector = activeConnector
        self.offsetUserFunctionParameters = np.array(offsetUserFunctionParameters)
        self.offsetUserFunction = offsetUserFunction
        self.offsetUserFunction_t = offsetUserFunction_t
        self.alternativeConstraints = alternativeConstraints
        self.visualization = _ItemVisualization(visualization, VObjectJointGeneric)

    def __iter__(self):
        yield 'objectType', 'JointGeneric'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'constrainedAxes', self.constrainedAxes
        yield 'rotationMarker0', self.rotationMarker0
        yield 'rotationMarker1', self.rotationMarker1
        yield 'activeConnector', self.activeConnector
        yield 'offsetUserFunctionParameters', self.offsetUserFunctionParameters
        yield 'offsetUserFunction', self.offsetUserFunction
        yield 'offsetUserFunction_t', self.offsetUserFunction_t
        yield 'alternativeConstraints', self.alternativeConstraints
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VaxesRadius', dict(self.visualization)["axesRadius"]
        yield 'VaxesLength', dict(self.visualization)["axesLength"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
GenericJoint = ObjectJointGeneric
VGenericJoint = VObjectJointGeneric

class VObjectJointRevoluteZ:
    """Visualization data for ObjectJointRevoluteZ.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        axisRadius: radius of joint axis to draw; type: float

        axisLength: length of joint axis to draw; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, axisRadius = 0.1, axisLength = 0.4, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.axisRadius = axisRadius
        self.axisLength = axisLength
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'axisRadius', self.axisRadius
        yield 'axisLength', self.axisLength
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectJointRevoluteZ:
    """A revolute joint in 3D; constrains the position of two rigid body markers and the rotation about two axes, while the joint :math:`z`-rotation axis (defined in local coordinates of marker 0 / joint J0 coordinates) can freely rotate.
    
    The joint coordinate system is the frame of the markers; a rotation of it is given to the markers as their localHT. For easier definition of the joint, use ``mbs.CreateRevoluteJoint(...)`` for two rigid bodies (or ground). The joint is designed for 3D bodies; between planar bodies its out-of-plane constraints are redundant - use ObjectJointRevolute2D or ObjectJointGeneric with constrainedAxes.
    
    Args:
        name: constraints's unique name

        markerNumbers: list of markers used in connector; type: ArrayMarkerIndex

        rotationMarker0: DEPRECATED (since 1.12.244, removed in 2031): give the rotation to marker 0 as its localHT, e.g. MarkerBodyRigid(bodyNumber=b, localHT=exu.HT(rotation=A, translation=p)). local rotation matrix for marker :math:`m0`; translation and rotation axes for marker :math:`m0` are defined in the local body coordinate system and additionally transformed by rotationMarker0; type: array_like

        rotationMarker1: DEPRECATED (since 1.12.244, removed in 2031): give the rotation to marker 1 as its localHT, e.g. MarkerBodyRigid(bodyNumber=b, localHT=exu.HT(rotation=A, translation=p)). local rotation matrix for marker :math:`m1`; translation and rotation axes for marker :math:`m1` are defined in the local body coordinate system and additionally transformed by rotationMarker1; type: array_like

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectJointRevoluteZ

    Notes:
        Object has/provides the following types: ``Connector``, ``Constraint``

        Requested Marker type: ``Position`` + ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, rotationMarker0, rotationMarker1, activeConnector, Vshow, VaxisRadius,
         VaxisLength, Vcolor,) = range(87040, 87049)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], rotationMarker0 = IIDiagMatrix(rowsColumns=3,value=1), rotationMarker1 = IIDiagMatrix(rowsColumns=3,value=1), activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.rotationMarker0 = np.array(rotationMarker0)
        self.rotationMarker1 = np.array(rotationMarker1)
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectJointRevoluteZ)

    def __iter__(self):
        yield 'objectType', 'JointRevoluteZ'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'rotationMarker0', self.rotationMarker0
        yield 'rotationMarker1', self.rotationMarker1
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VaxisRadius', dict(self.visualization)["axisRadius"]
        yield 'VaxisLength', dict(self.visualization)["axisLength"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
RevoluteJointZ = ObjectJointRevoluteZ
VRevoluteJointZ = VObjectJointRevoluteZ

class VObjectJointPrismaticX:
    """Visualization data for ObjectJointPrismaticX.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        axisRadius: radius of joint axis to draw; type: float

        axisLength: length of joint axis to draw; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, axisRadius = 0.1, axisLength = 0.4, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.axisRadius = axisRadius
        self.axisLength = axisLength
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'axisRadius', self.axisRadius
        yield 'axisLength', self.axisLength
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectJointPrismaticX:
    """A prismatic joint in 3D; constrains the relative rotation of two rigid body markers and relative motion w.r.t. the joint :math:`y` and :math:`z` axes, allowing a relative motion along the joint :math:`x` axis (defined in local coordinates of marker 0 / joint J0 coordinates).
    
    The joint coordinate system is the frame of the markers; a rotation of it is given to the markers as their localHT. For easier definition of the joint, use ``mbs.CreatePrismaticJoint(...)`` for two rigid bodies (or ground). The joint is designed for 3D bodies; between planar bodies its out-of-plane constraints are redundant - use ObjectJointPrismatic2D or ObjectJointGeneric with constrainedAxes.
    
    Args:
        name: constraints's unique name

        markerNumbers: list of markers used in connector; type: ArrayMarkerIndex

        rotationMarker0: DEPRECATED (since 1.12.244, removed in 2031): give the rotation to marker 0 as its localHT, e.g. MarkerBodyRigid(bodyNumber=b, localHT=exu.HT(rotation=A, translation=p)). local rotation matrix for marker :math:`m0`; translation and rotation axes for marker :math:`m0` are defined in the local body coordinate system and additionally transformed by rotationMarker0; type: array_like

        rotationMarker1: DEPRECATED (since 1.12.244, removed in 2031): give the rotation to marker 1 as its localHT, e.g. MarkerBodyRigid(bodyNumber=b, localHT=exu.HT(rotation=A, translation=p)). local rotation matrix for marker :math:`m1`; translation and rotation axes for marker :math:`m1` are defined in the local body coordinate system and additionally transformed by rotationMarker1; type: array_like

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectJointPrismaticX

    Notes:
        Object has/provides the following types: ``Connector``, ``Constraint``

        Requested Marker type: ``Position`` + ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, rotationMarker0, rotationMarker1, activeConnector, Vshow, VaxisRadius,
         VaxisLength, Vcolor,) = range(88064, 88073)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], rotationMarker0 = IIDiagMatrix(rowsColumns=3,value=1), rotationMarker1 = IIDiagMatrix(rowsColumns=3,value=1), activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.rotationMarker0 = np.array(rotationMarker0)
        self.rotationMarker1 = np.array(rotationMarker1)
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectJointPrismaticX)

    def __iter__(self):
        yield 'objectType', 'JointPrismaticX'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'rotationMarker0', self.rotationMarker0
        yield 'rotationMarker1', self.rotationMarker1
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VaxisRadius', dict(self.visualization)["axisRadius"]
        yield 'VaxisLength', dict(self.visualization)["axisLength"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
PrismaticJointX = ObjectJointPrismaticX
VPrismaticJointX = VObjectJointPrismaticX

class VObjectJointHelicalZ:
    """Visualization data for ObjectJointHelicalZ.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        axisRadius: radius of joint axis to draw; type: float

        axisLength: length of joint axis to draw; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, axisRadius = 0.1, axisLength = 0.4, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.axisRadius = axisRadius
        self.axisLength = axisLength
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'axisRadius', self.axisRadius
        yield 'axisLength', self.axisLength
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectJointHelicalZ:
    r"""A helical (screw) joint in 3D: the frame of marker 1 moves on a screw motion about the :math:`z`-axis of marker 0, a rotation by the angle :math:`\varphi` together with the translation :math:`h\varphi` along the axis, with the pitch :math:`h` per radian.
    
    The joint coordinate system is the frame of the markers; a rotation of it is given to the markers as their localHT. Each of the five constraints can be switched off by ``constrainedAxes``; with the pitch zero it is the revolute joint. For easier definition of the joint, use ``mbs.CreateHelicalJoint(...)`` for two rigid bodies (or ground).
    
    Args:
        name: constraints's unique name

        markerNumbers: list of markers used in connector; type: ArrayMarkerIndex

        pitch: the axial translation per radian of rotation (the lead of the thread is :math:`2\pi h`); positive for a right-handed thread, negative for a left-handed one, zero for the revolute joint; type: float

        constrainedAxes: flags, which determine which equations are active: the translations along :math:`x` and :math:`y` of J0 (0, 1), the coupling of the axial translation and the rotation (2), the rotations about :math:`x` and :math:`y` (3, 4); 0=free, 1=constrained; type: array_like

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectJointHelicalZ

    Notes:
        Object has/provides the following types: ``Connector``, ``Constraint``

        Requested Marker type: ``Position`` + ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, pitch, constrainedAxes, activeConnector, Vshow, VaxisRadius, VaxisLength,
         Vcolor,) = range(89088, 89097)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], pitch = 0., constrainedAxes = [1,1,1,1,1], activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.pitch = pitch
        self.constrainedAxes = copy.copy(constrainedAxes)
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectJointHelicalZ)

    def __iter__(self):
        yield 'objectType', 'JointHelicalZ'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'pitch', self.pitch
        yield 'constrainedAxes', self.constrainedAxes
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VaxisRadius', dict(self.visualization)["axisRadius"]
        yield 'VaxisLength', dict(self.visualization)["axisLength"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
HelicalJointZ = ObjectJointHelicalZ
VHelicalJointZ = VObjectJointHelicalZ

class VObjectJointSpherical:
    """Visualization data for ObjectJointSpherical.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        jointRadius: radius of joint to draw; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, jointRadius = 0.1, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.jointRadius = jointRadius
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'jointRadius', self.jointRadius
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectJointSpherical:
    """A spherical joint, which constrains the relative translation between two position based markers.
    
    Args:
        name: constraints's unique name

        markerNumbers: list of markers used in connector; type: ArrayMarkerIndex

        constrainedAxes: flag, which determines which of the three translation axes (0,1,2) are constrained; for :math:`j_i`, two values are possible: 0=free axis, 1=constrained axis; type: array_like

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectJointSpherical

    Notes:
        Object has/provides the following types: ``Connector``, ``Constraint``

        Requested Marker type: ``Position``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, constrainedAxes, activeConnector, Vshow, VjointRadius, Vcolor,) = range(90112, 90119)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], constrainedAxes = [1,1,1], activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.constrainedAxes = copy.copy(constrainedAxes)
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectJointSpherical)

    def __iter__(self):
        yield 'objectType', 'JointSpherical'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'constrainedAxes', self.constrainedAxes
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VjointRadius', dict(self.visualization)["jointRadius"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
SphericalJoint = ObjectJointSpherical
VSphericalJoint = VObjectJointSpherical

class VObjectJointRollingDisc:
    """Visualization data for ObjectJointRollingDisc.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        discWidth: width of disc for drawing; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, discWidth = 0.1, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.discWidth = discWidth
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'discWidth', self.discWidth
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectJointRollingDisc:
    """A joint representing a rolling rigid disc (marker 1) on a flat surface (marker 0, ground body) in global :math:`x`-:math:`y` plane.
    
    The contraint is based on an idealized rolling formulation with no slip. The contraints works for discs as long as the disc axis and the plane normal vector are not parallel. It must be assured that the disc has contact to ground in the initial configuration (adjust z-position of body accordingly). The ground body can be a rigid body which is moving. In this case, the flat surface is assumed to be in the :math:`x`-:math:`y`-plane at :math:`z=0`. Note that the rolling body must have the reference point at the center of the disc. NOTE: the cases of normal other than :math:`z`-direction, wheel axis other than :math:`x`-axis and moving ground body needs to be tested further, check your results!
    
    Args:
        name: constraints's unique name

        markerNumbers: list of markers used in connector; :math:`m0` represents the ground and :math:`m1` represents the rolling body, which has its reference point (=local position [0,0,0]) at the disc center point; type: ArrayMarkerIndex

        constrainedAxes: flags, which determine which constraints are active, in which :math:`j_0` represents lateral motion, :math:`j_1` longitudinal (forward/backward) motion and :math:`j_2` represents the normal (contact) direction; type: array_like

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        discRadius: defines the disc radius; type: float

        discAxis: axis of disc defined in marker :math:`m1` frame; type: [float,float,float]

        planeNormal: normal to the contact / rolling plane defined in marker :math:`m0` coordinates; type: [float,float,float]

        visualization: visualization data, see VObjectJointRollingDisc

    Notes:
        Object has/provides the following types: ``Connector``, ``Constraint``

        Requested Marker type: ``Position`` + ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, constrainedAxes, activeConnector, discRadius, discAxis, planeNormal, Vshow,
         VdiscWidth, Vcolor,) = range(91136, 91146)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], constrainedAxes = [1,1,1], activeConnector = True, discRadius = 0, discAxis = [1,0,0], planeNormal = [0,0,1], visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.constrainedAxes = copy.copy(constrainedAxes)
        self.activeConnector = activeConnector
        self.discRadius = discRadius
        self.discAxis = np.array(discAxis)
        self.planeNormal = np.array(planeNormal)
        self.visualization = _ItemVisualization(visualization, VObjectJointRollingDisc)

    def __iter__(self):
        yield 'objectType', 'JointRollingDisc'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'constrainedAxes', self.constrainedAxes
        yield 'activeConnector', self.activeConnector
        yield 'discRadius', self.discRadius
        yield 'discAxis', self.discAxis
        yield 'planeNormal', self.planeNormal
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdiscWidth', dict(self.visualization)["discWidth"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
RollingDiscJoint = ObjectJointRollingDisc
VRollingDiscJoint = VObjectJointRollingDisc

class VObjectJointRevolute2D:
    """Visualization data for ObjectJointRevolute2D.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size = radius of revolute joint; size == -1.f means that default connector size is used; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectJointRevolute2D:
    """A revolute joint in 2D; constrains the absolute 2D position of two points given by PointMarkers or RigidMarkers.
    
    Args:
        name: constraints's unique name

        markerNumbers: list of markers used in connector; type: ArrayMarkerIndex

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectJointRevolute2D

    Notes:
        Object has/provides the following types: ``Connector``, ``Constraint``

        Requested Marker type: ``Position``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, activeConnector, Vshow, VdrawSize, Vcolor,) = range(92160, 92166)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectJointRevolute2D)

    def __iter__(self):
        yield 'objectType', 'JointRevolute2D'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
RevoluteJoint2D = ObjectJointRevolute2D
VRevoluteJoint2D = VObjectJointRevolute2D

class VObjectJointPrismatic2D:
    """Visualization data for ObjectJointPrismatic2D.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size = radius of revolute joint; size == -1.f means that default connector size is used; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectJointPrismatic2D:
    """A prismatic joint in 2D; allows the relative motion of two bodies, using two RigidMarkers.
    
    Args:
        name: constraints's unique name

        markerNumbers: list of markers used in connector; type: ArrayMarkerIndex

        axisMarker0: direction of prismatic axis, given as a 3D vector in Marker0 frame; type: [float,float,float]

        normalMarker1: direction of normal to prismatic axis, given as a 3D vector in Marker1 frame; type: [float,float,float]

        constrainRotation: flag, which determines, if the connector also constrains the relative rotation of the two objects; if set to false, the constraint will keep an algebraic equation set equal zero; type: bool

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectJointPrismatic2D

    Notes:
        Object has/provides the following types: ``Connector``, ``Constraint``

        Requested Marker type: ``Position`` + ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, axisMarker0, normalMarker1, constrainRotation, activeConnector, Vshow,
         VdrawSize, Vcolor,) = range(93184, 93193)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], axisMarker0 = [1.,0.,0.], normalMarker1 = [0.,1.,0.], constrainRotation = True, activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.axisMarker0 = np.array(axisMarker0)
        self.normalMarker1 = np.array(normalMarker1)
        self.constrainRotation = constrainRotation
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectJointPrismatic2D)

    def __iter__(self):
        yield 'objectType', 'JointPrismatic2D'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'axisMarker0', self.axisMarker0
        yield 'normalMarker1', self.normalMarker1
        yield 'constrainRotation', self.constrainRotation
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
PrismaticJoint2D = ObjectJointPrismatic2D
VPrismaticJoint2D = VObjectJointPrismatic2D

class VObjectJointCurve:
    """Visualization data for ObjectJointCurve.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size = diameter of the sphere at marker m0; size == -1.f means that default connector size is used; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectJointCurve:
    r"""A joint that keeps the point of a position or rigid marker m0 on the curve of a curve marker m1 (MarkerRigidCurve, MarkerBeamCurve, MarkerSuperElementCurve), at the curve parameter :math:`s`, a coordinate of the joint; the rotations of marker m0 about the tangent, the normal and the binormal of the curve can be locked.
    
    The data node holds the active segment of the curve and :math:`s` at the start of the step.
    
    Args:
        name: constraints's unique name

        markerNumbers: marker m0: position or rigid marker of the guided point; marker m1: the curve marker; type: ArrayMarkerIndex

        nodeNumber: a NodeGenericData with 2 data coordinates: the active segment of the curve (initially -1 for the segment that contains :math:`s`) and the curve parameter :math:`s`, given initially and stored after each step; type: NodeIndex

        constrainRotations: flags for the locked rotations of marker m0 about the tangent, the normal and the binormal of the curve: flag=1 locks the rotation; a lock needs a rigid marker m0; type: array_like

        axialForce: a force on marker m0 along the tangent of the curve, which drives it along the curve; the curve gets the negative; not used with curveCoordinateUserFunction; type: float

        twist: the rotation of the locked axes about the tangent per unit of :math:`s`, in rad: the axes of the curve frame are turned about the tangent by the angle :math:`\tau s` before they are locked, a screw along the curve; 0 for none; type: float

        curveCoordinateUserFunction: a Python function, which prescribes the curve parameter :math:`s` as a function of time; 0 for a free :math:`s`; type: ObjectJointCurveCurveCoordinateUserFunction

        segmentHysteresis: the distance in :math:`s` beyond the end of the active segment, from which on the segment is switched after a step; type: float

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectJointCurve

    Notes:
        Object has/provides the following types: ``Connector``, ``Constraint``

        Requested Marker type: ``_None``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, constrainRotations, axialForce, twist, curveCoordinateUserFunction,
         segmentHysteresis, activeConnector, Vshow, VdrawSize, Vcolor,) = range(94208, 94220)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), constrainRotations = [0,0,0], axialForce = 0, twist = 0, curveCoordinateUserFunction: Union[ObjectJointCurveCurveCoordinateUserFunction, int] = 0, segmentHysteresis = 0, activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.constrainRotations = copy.copy(constrainRotations)
        self.axialForce = axialForce
        self.twist = twist
        self.curveCoordinateUserFunction = curveCoordinateUserFunction
        self.segmentHysteresis = segmentHysteresis
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectJointCurve)

    def __iter__(self):
        yield 'objectType', 'JointCurve'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'constrainRotations', self.constrainRotations
        yield 'axialForce', self.axialForce
        yield 'twist', self.twist
        yield 'curveCoordinateUserFunction', self.curveCoordinateUserFunction
        yield 'segmentHysteresis', self.segmentHysteresis
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
CurveJoint = ObjectJointCurve
VCurveJoint = VObjectJointCurve

class VObjectJointCurve2D:
    """Visualization data for ObjectJointCurve2D.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size = diameter of the sphere at marker m0; size == -1.f means that default connector size is used; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectJointCurve2D:
    """A joint in the plane :math:`z = 0` that keeps the point of a position or rigid marker m0 on the curve of a curve marker m1 (MarkerBeamCurve on ObjectANCFCable2D or ObjectBeamGeometricallyExact2D, MarkerRigidCurve of a planar curve), at the curve parameter :math:`s`, a coordinate of the joint, with 2 position equations; the rotation of marker m0 about the :math:`z`-axis can be locked to the tangent.
    
    The data node holds the active segment of the curve and :math:`s` at the start of the step, as in ObjectJointCurve.
    
    Args:
        name: constraints's unique name

        markerNumbers: marker m0: position or rigid marker of the guided point; marker m1: the curve marker, a curve in the plane :math:`z = 0`; type: ArrayMarkerIndex

        nodeNumber: a NodeGenericData with 2 data coordinates: the active segment of the curve (initially -1 for the segment that contains :math:`s`) and the curve parameter :math:`s`, given initially and stored after each step; type: NodeIndex

        constrainRotation: true: the rotation of marker m0 about the :math:`z`-axis is locked, its :math:`x`-axis follows the tangent of the curve; needs a rigid marker m0; type: bool

        axialForce: a force on marker m0 along the tangent of the curve, which drives it along the curve; the curve gets the negative; not used with curveCoordinateUserFunction; type: float

        curveCoordinateUserFunction: a Python function, which prescribes the curve parameter :math:`s` as a function of time; 0 for a free :math:`s`; type: ObjectJointCurve2DCurveCoordinateUserFunction

        segmentHysteresis: the distance in :math:`s` beyond the end of the active segment, from which on the segment is switched after a step; type: float

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectJointCurve2D

    Notes:
        Object has/provides the following types: ``Connector``, ``Constraint``

        Requested Marker type: ``_None``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, constrainRotation, axialForce, curveCoordinateUserFunction,
         segmentHysteresis, activeConnector, Vshow, VdrawSize, Vcolor,) = range(95232, 95243)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), constrainRotation = False, axialForce = 0, curveCoordinateUserFunction: Union[ObjectJointCurve2DCurveCoordinateUserFunction, int] = 0, segmentHysteresis = 0, activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.constrainRotation = constrainRotation
        self.axialForce = axialForce
        self.curveCoordinateUserFunction = curveCoordinateUserFunction
        self.segmentHysteresis = segmentHysteresis
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectJointCurve2D)

    def __iter__(self):
        yield 'objectType', 'JointCurve2D'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'constrainRotation', self.constrainRotation
        yield 'axialForce', self.axialForce
        yield 'curveCoordinateUserFunction', self.curveCoordinateUserFunction
        yield 'segmentHysteresis', self.segmentHysteresis
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
CurveJoint2D = ObjectJointCurve2D
VCurveJoint2D = VObjectJointCurve2D

class VObjectJointSliding2D:
    """Visualization data for ObjectJointSliding2D.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size = radius of revolute joint; size == -1.f means that default connector size is used; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectJointSliding2D:
    """A specialized sliding joint (without rotation) in 2D between a Cable2D (marker1) and a position-based marker (marker0); the data coordinate x[0] provides the current index in slidingMarkerNumbers, and x[1] the local position in the cable element at the beginning of the timestep.
    
    Args:
        name: constraints's unique name

        markerNumbers: marker m0: position or rigid body marker of mass point or rigid body; marker m1: updated marker to Cable2D element, where the sliding joint currently is attached to; must be initialized with an appropriate (global) marker number according to the starting position of the sliding object; this marker changes with time (PostNewtonStep); type: ArrayMarkerIndex

        slidingMarkerNumbers: these markers are used to update marker m1, if the sliding position exceeds the current cable's range; the markers must be sorted such that marker :math:`m_{si}` at x=cable(i).length is equal to marker(i+1) at x=0 of cable(i+1); type: ArrayMarkerIndex

        slidingMarkerOffsets: this list contains the offsets of every sliding object (given by slidingMarkerNumbers) w.r.t. to the initial position (0): marker m0: offset=0, marker m1: offset=Length(cable0), marker m2: offset=Length(cable0)+Length(cable1), ...; type: array_like

        nodeNumber: node number of a NodeGenericData for 1 dataCoordinate showing the according marker number which is currently active and the start-of-step (global) sliding position; type: NodeIndex

        useClassicalFormulation: True: uses a formulation with 3 (+1) equations, including the force in sliding direction to be zero; forces in global coordinates, only index 3; False: use local formulation, which only needs 2 (+1) equations and can be used with index 2 formulation; type: bool

        constrainRotation: True: add constraint on rotation of marker m0 relative to slope (if True, marker m0 must be a rigid body marker); False: marker m0 body can rotate freely; type: bool

        axialForce: ONLY APPLIES if useClassicalFormulation==True; axialForce represents an additional sliding force acting between beam and marker m0 body in axial (beam) direction; this force can be used to drive a body on a beam, but can only be changed with user functions.; type: float

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        classicalFormulation: DEPRECATED (since 1.12.258, removed in 2031): use useClassicalFormulation

        visualization: visualization data, see VObjectJointSliding2D

    Notes:
        Object has/provides the following types: ``Connector``, ``Constraint``

        Requested Marker type: ``_None``

        Requested Node type: ``GenericData``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, slidingMarkerNumbers, slidingMarkerOffsets, nodeNumber, useClassicalFormulation,
         constrainRotation, axialForce, activeConnector, Vshow, VdrawSize, Vcolor,) = range(96256, 96268)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], slidingMarkerNumbers = [], slidingMarkerOffsets = [], nodeNumber = exudyn.InvalidIndex(), useClassicalFormulation = True, constrainRotation = False, axialForce = 0, activeConnector = True, classicalFormulation = None, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.slidingMarkerNumbers = copy.copy(slidingMarkerNumbers)
        self.slidingMarkerOffsets = np.array(slidingMarkerOffsets)
        self.nodeNumber = nodeNumber
        self.useClassicalFormulation = useClassicalFormulation
        self.constrainRotation = constrainRotation
        self.axialForce = axialForce
        self.activeConnector = activeConnector
        self.classicalFormulation = classicalFormulation
        self.visualization = _ItemVisualization(visualization, VObjectJointSliding2D)

    def __iter__(self):
        yield 'objectType', 'JointSliding2D'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'slidingMarkerNumbers', self.slidingMarkerNumbers
        yield 'slidingMarkerOffsets', self.slidingMarkerOffsets
        yield 'nodeNumber', self.nodeNumber
        yield 'useClassicalFormulation', self.useClassicalFormulation
        yield 'constrainRotation', self.constrainRotation
        yield 'axialForce', self.axialForce
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]
        if self.classicalFormulation is not None:
            yield 'classicalFormulation', self.classicalFormulation

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
SlidingJoint2D = ObjectJointSliding2D
VSlidingJoint2D = VObjectJointSliding2D

class VObjectJointALEMoving2D:
    """Visualization data for ObjectJointALEMoving2D.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        drawSize: drawing size = radius of revolute joint; size == -1.f means that default connector size is used; type: float

        color: RGBA connector color; if R==-1, use default color; type: [float,float,float,float]

    """
    def __init__(self, show = True, drawSize = -1., color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.drawSize = drawSize
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'drawSize', self.drawSize
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class ObjectJointALEMoving2D:
    """A specialized axially moving joint (without rotation) in 2D between a ALE Cable2D (marker1) and a position-based marker (marker0); ALE=Arbitrary Lagrangian Eulerian; the data coordinate x[0] provides the current index in slidingMarkerNumbers, and the ODE2 coordinate q[0] provides the (given) moving coordinate in the cable element.
    
    Args:
        name: constraints's unique name

        markerNumbers: marker m0: position-marker of mass point or rigid body; marker m1: updated marker to ANCF Cable2D element, where the sliding joint currently is attached to; must be initialized with an appropriate (global) marker number according to the starting position of the sliding object; this marker changes with time (PostNewtonStep); type: ArrayMarkerIndex

        slidingMarkerNumbers: a list of sn (global) marker numbers which are are used to update marker1; type: ArrayMarkerIndex

        slidingMarkerOffsets: this list contains the offsets of every sliding object (given by slidingMarkerNumbers) w.r.t. to the initial position (0): marker0: offset=0, marker1: offset=Length(cable0), marker2: offset=Length(cable0)+Length(cable1), ...; type: array_like

        slidingOffset: sliding offset [SI:m]: a scalar offset, which represents the (reference arc) length of all previous sliding cable elements; type: float

        nodeNumbers: node number of NodeGenericData (GD) with one data coordinate and of NodeGenericODE2 (ALE) with one ODE2 coordinate; type: ArrayNodeIndex

        usePenaltyFormulation: flag, which determines, if the connector is formulated with penalty, but still using algebraic equations (IsPenaltyConnector() still false); type: bool

        penaltyStiffness: penalty stiffness [SI:N/m] used if usePenaltyFormulation=True; type: float

        activeConnector: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint; type: bool

        visualization: visualization data, see VObjectJointALEMoving2D

    Notes:
        Object has/provides the following types: ``Connector``, ``Constraint``

        Requested Marker type: ``_None``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, slidingMarkerNumbers, slidingMarkerOffsets, slidingOffset, nodeNumbers,
         usePenaltyFormulation, penaltyStiffness, activeConnector, Vshow, VdrawSize, Vcolor,) = range(97280, 97292)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], slidingMarkerNumbers = [], slidingMarkerOffsets = [], slidingOffset = 0., nodeNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], usePenaltyFormulation = False, penaltyStiffness = 0., activeConnector = True, visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.slidingMarkerNumbers = copy.copy(slidingMarkerNumbers)
        self.slidingMarkerOffsets = np.array(slidingMarkerOffsets)
        self.slidingOffset = slidingOffset
        self.nodeNumbers = copy.copy(nodeNumbers)
        self.usePenaltyFormulation = usePenaltyFormulation
        self.penaltyStiffness = penaltyStiffness
        self.activeConnector = activeConnector
        self.visualization = _ItemVisualization(visualization, VObjectJointALEMoving2D)

    def __iter__(self):
        yield 'objectType', 'JointALEMoving2D'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'slidingMarkerNumbers', self.slidingMarkerNumbers
        yield 'slidingMarkerOffsets', self.slidingMarkerOffsets
        yield 'slidingOffset', self.slidingOffset
        yield 'nodeNumbers', self.nodeNumbers
        yield 'usePenaltyFormulation', self.usePenaltyFormulation
        yield 'penaltyStiffness', self.penaltyStiffness
        yield 'activeConnector', self.activeConnector
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VdrawSize', dict(self.visualization)["drawSize"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
ALEMovingJoint2D = ObjectJointALEMoving2D
VALEMovingJoint2D = VObjectJointALEMoving2D

#+++++++++++++++++++++++++++++++
#MARKER
class VMarkerBodyMass:
    """Visualization data for MarkerBodyMass.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class MarkerBodyMass:
    """A marker attached to the body mass; use this marker to apply a body-load (e.g. gravitational force).
    
    Args:
        name: marker's unique name; type: str

        bodyNumber: body number to which marker is attached to; type: ObjectIndex

        visualization: visualization data, see VMarkerBodyMass

    Notes:
        Marker has/provides the following types: ``Object``, ``Body``, ``BodyMass``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, bodyNumber, Vshow,) = range(98304, 98307)

    def __init__(self, name = '', bodyNumber = exudyn.InvalidIndex(), visualization = None):
        self.name = name
        self.bodyNumber = bodyNumber
        self.visualization = _ItemVisualization(visualization, VMarkerBodyMass)

    def __iter__(self):
        yield 'markerType', 'BodyMass'
        yield 'name', self.name
        yield 'bodyNumber', self.bodyNumber
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VMarkerBodyPosition:
    """Visualization data for MarkerBodyPosition.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class MarkerBodyPosition:
    r"""A position body-marker attached to a local (body-fixed) position :math:`{}^{b}{\mathbf{b}} = [b_0,\; b_1,\; b_2]` (:math:`x`, :math:`y`, and :math:`z` coordinates) of the body.
    
    It provides position information as well as the according derivatives (=velocity and derivative of position w.r.t. body coordinates). It can be used for connectors, joints or loads where position is required. If connectors also require orientation information, use a MarkerBodyRigid.
    
    Args:
        name: marker's unique name; type: str

        bodyNumber: body number to which marker is attached to; type: ObjectIndex

        localPosition: local body position of marker; e.g. local (body-fixed) position where force is applied to; type: [float,float,float]

        visualization: visualization data, see VMarkerBodyPosition

    Notes:
        Marker has/provides the following types: ``Object``, ``Body``, ``Position``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, bodyNumber, localPosition, Vshow,) = range(99328, 99332)

    def __init__(self, name = '', bodyNumber = exudyn.InvalidIndex(), localPosition = [0.,0.,0.], visualization = None):
        self.name = name
        self.bodyNumber = bodyNumber
        self.localPosition = np.array(localPosition)
        self.visualization = _ItemVisualization(visualization, VMarkerBodyPosition)

    def __iter__(self):
        yield 'markerType', 'BodyPosition'
        yield 'name', self.name
        yield 'bodyNumber', self.bodyNumber
        yield 'localPosition', self.localPosition
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VMarkerBodyRigid:
    """Visualization data for MarkerBodyRigid.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class MarkerBodyRigid:
    r"""A rigid-body (position+orientation) body-marker attached to a local (body-fixed) position :math:`{}^{b}{\mathbf{b}} = [b_0,\; b_1,\; b_2]` (:math:`x`, :math:`y`, and :math:`z` coordinates) of the body.
    
    It provides position and orientation (rotation), as well as the according derivatives. It can be used for most connectors, joints or loads where either position, position and orientation, or orientation are required.
    
    Args:
        name: marker's unique name; type: str

        bodyNumber: body number to which marker is attached to; type: ObjectIndex

        localPosition: DEPRECATED (since 1.13.326, removed in 2031): use localHT, e.g. localHT=exu.HT(translation=localPosition), which gives the position and the rotation of the marker frame. local body position of marker; e.g. local (body-fixed) position where force is applied to; the translation of localHT; type: [float,float,float]

        localHT: the frame of the marker in the body frame, as homogeneous transformation: its translation is localPosition, its rotation :math:`{}^{bm}{\Rot}` turns the marker frame against the body; a 4x4 matrix, its 16 values row by row or an exu.HT; None: not given; given together with localPosition, both must agree; type: array_like (4x4) or exudyn.HT

        visualization: visualization data, see VMarkerBodyRigid

    Notes:
        Marker has/provides the following types: ``Object``, ``Body``, ``Position``, ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, bodyNumber, localPosition, localHT, Vshow,) = range(100352, 100357)

    def __init__(self, name = '', bodyNumber = exudyn.InvalidIndex(), localPosition = None, localHT = None, visualization = None):
        self.name = name
        self.bodyNumber = bodyNumber
        self.localPosition = None if localPosition is None else np.array(localPosition)
        self.localHT = localHT
        self.visualization = _ItemVisualization(visualization, VMarkerBodyRigid)

    def __iter__(self):
        yield 'markerType', 'BodyRigid'
        yield 'name', self.name
        yield 'bodyNumber', self.bodyNumber
        yield 'localPosition', self.localPosition
        yield 'localHT', self.localHT
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VMarkerNodePosition:
    """Visualization data for MarkerNodePosition.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class MarkerNodePosition:
    """A node-Marker attached to a position-based node.
    
    It can be used for connectors, joints or loads where position is required. If connectors also require orientation information, use a MarkerNodeRigid.
    
    Args:
        name: marker's unique name; type: str

        nodeNumber: node number to which marker is attached to; type: NodeIndex

        visualization: visualization data, see VMarkerNodePosition

    Notes:
        Marker has/provides the following types: ``Node``, ``Position``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumber, Vshow,) = range(101376, 101379)

    def __init__(self, name = '', nodeNumber = exudyn.InvalidIndex(), visualization = None):
        self.name = name
        self.nodeNumber = nodeNumber
        self.visualization = _ItemVisualization(visualization, VMarkerNodePosition)

    def __iter__(self):
        yield 'markerType', 'NodePosition'
        yield 'name', self.name
        yield 'nodeNumber', self.nodeNumber
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VMarkerNodeRigid:
    """Visualization data for MarkerNodeRigid.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class MarkerNodeRigid:
    """A rigid-body (position+orientation) node-marker attached to a rigid-body node.
    
    It provides position and orientation (rotation), as well as the according derivatives. It can be used for most connectors, joints or loads where either position, position and orientation, or orientation are required.
    
    Args:
        name: marker's unique name; type: str

        nodeNumber: node number to which marker is attached to; type: NodeIndex

        localHT: the frame of the marker in the node frame, as homogeneous transformation: its rotation turns the marker frame against the node; its translation must be zero for now; a 4x4 matrix, its 16 values row by row or an exu.HT; None: the node frame; type: array_like (4x4) or exudyn.HT

        visualization: visualization data, see VMarkerNodeRigid

    Notes:
        Marker has/provides the following types: ``Node``, ``Position``, ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumber, localHT, Vshow,) = range(102400, 102404)

    def __init__(self, name = '', nodeNumber = exudyn.InvalidIndex(), localHT = None, visualization = None):
        self.name = name
        self.nodeNumber = nodeNumber
        self.localHT = localHT
        self.visualization = _ItemVisualization(visualization, VMarkerNodeRigid)

    def __iter__(self):
        yield 'markerType', 'NodeRigid'
        yield 'name', self.name
        yield 'nodeNumber', self.nodeNumber
        yield 'localHT', self.localHT
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VMarkerNodeCoordinate:
    """Visualization data for MarkerNodeCoordinate."""
    def __init__(self):
        pass

    def __iter__(self):
        yield from ()

    def __repr__(self):
        return str(dict(self))

class MarkerNodeCoordinate:
    """A node-Marker attached to a ODE2 coordinate of a node; this marker allows to connect a coordinate-based constraint or connector to a nodal coordinate (also NodeGround); for ODE1 coordinates use ``MarkerNodeODE1Coordinate``.
    
    Args:
        name: marker's unique name; type: str

        nodeNumber: node number to which marker is attached to; type: NodeIndex

        coordinate: coordinate of node to which marker is attached to; type: int

        includeReferenceCoordinate: if True, the value of the marker is the coordinate plus its reference value, e.g. the absolute position of a NodePoint coordinate, as for the coordinate of a NodePointGround; if False, the coordinate alone, as the displacement of a NodePoint; the velocity and the Jacobian are the same in both cases; type: bool

        visualization: visualization data, see VMarkerNodeCoordinate

    Notes:
        Marker has/provides the following types: ``Node``, ``Coordinate``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumber, coordinate, includeReferenceCoordinate,) = range(103424, 103428)

    def __init__(self, name = '', nodeNumber = exudyn.InvalidIndex(), coordinate = exudyn.InvalidIndex(), includeReferenceCoordinate = False, visualization = None):
        self.name = name
        self.nodeNumber = nodeNumber
        self.coordinate = coordinate
        self.includeReferenceCoordinate = includeReferenceCoordinate
        self.visualization = _ItemVisualization(visualization, VMarkerNodeCoordinate)

    def __iter__(self):
        yield 'markerType', 'NodeCoordinate'
        yield 'name', self.name
        yield 'nodeNumber', self.nodeNumber
        yield 'coordinate', self.coordinate
        yield 'includeReferenceCoordinate', self.includeReferenceCoordinate

    def __repr__(self):
        return str(dict(self))

class VMarkerNodeCoordinates:
    """Visualization data for MarkerNodeCoordinates."""
    def __init__(self):
        pass

    def __iter__(self):
        yield from ()

    def __repr__(self):
        return str(dict(self))

class MarkerNodeCoordinates:
    """A node-Marker attached to all ODE2 coordinates of a node.
    
    IN CONTRAST to MarkerNodeCoordinate, the marker coordinates INCLUDE the reference values by default (``includeReferenceCoordinates``)! For ODE1 coordinates use ``MarkerNodeODE1Coordinates``.
    
    Args:
        name: marker's unique name; type: str

        nodeNumber: node number to which marker is attached to; type: NodeIndex

        includeReferenceCoordinates: if True (default), the values of the marker are the coordinates plus their reference values, e.g. the absolute position of a NodePoint; if False, the coordinates alone, as the displacement of a NodePoint, as for MarkerNodeCoordinate; the velocities and the Jacobian are the same in both cases; type: bool

        visualization: visualization data, see VMarkerNodeCoordinates

    Notes:
        Marker has/provides the following types: ``Node``, ``Coordinate``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumber, includeReferenceCoordinates,) = range(104448, 104451)

    def __init__(self, name = '', nodeNumber = exudyn.InvalidIndex(), includeReferenceCoordinates = True, visualization = None):
        self.name = name
        self.nodeNumber = nodeNumber
        self.includeReferenceCoordinates = includeReferenceCoordinates
        self.visualization = _ItemVisualization(visualization, VMarkerNodeCoordinates)

    def __iter__(self):
        yield 'markerType', 'NodeCoordinates'
        yield 'name', self.name
        yield 'nodeNumber', self.nodeNumber
        yield 'includeReferenceCoordinates', self.includeReferenceCoordinates

    def __repr__(self):
        return str(dict(self))

class VMarkerNodeODE1Coordinate:
    """Visualization data for MarkerNodeODE1Coordinate."""
    def __init__(self):
        pass

    def __iter__(self):
        yield from ()

    def __repr__(self):
        return str(dict(self))

class MarkerNodeODE1Coordinate:
    """A node-Marker attached to a ODE1 coordinate of a node.
    
    Args:
        name: marker's unique name; type: str

        nodeNumber: node number to which marker is attached to; type: NodeIndex

        coordinate: coordinate of node to which marker is attached to; type: int

        includeReferenceCoordinate: if True, the value of the marker is the coordinate plus its reference value, e.g. the absolute position of a NodePoint coordinate, as for the coordinate of a NodePointGround; if False, the coordinate alone, as the displacement of a NodePoint; the velocity and the Jacobian are the same in both cases; type: bool

        visualization: visualization data, see VMarkerNodeODE1Coordinate

    Notes:
        Marker has/provides the following types: ``Node``, ``Coordinate``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumber, coordinate, includeReferenceCoordinate,) = range(105472, 105476)

    def __init__(self, name = '', nodeNumber = exudyn.InvalidIndex(), coordinate = exudyn.InvalidIndex(), includeReferenceCoordinate = False, visualization = None):
        self.name = name
        self.nodeNumber = nodeNumber
        self.coordinate = coordinate
        self.includeReferenceCoordinate = includeReferenceCoordinate
        self.visualization = _ItemVisualization(visualization, VMarkerNodeODE1Coordinate)

    def __iter__(self):
        yield 'markerType', 'NodeODE1Coordinate'
        yield 'name', self.name
        yield 'nodeNumber', self.nodeNumber
        yield 'coordinate', self.coordinate
        yield 'includeReferenceCoordinate', self.includeReferenceCoordinate

    def __repr__(self):
        return str(dict(self))

class VMarkerNodeRotationCoordinate:
    """Visualization data for MarkerNodeRotationCoordinate."""
    def __init__(self):
        pass

    def __iter__(self):
        yield from ()

    def __repr__(self):
        return str(dict(self))

class MarkerNodeRotationCoordinate:
    """A node-Marker attached to a a node containing rotation; the Marker measures a rotation coordinate (Tait-Bryan angles) or angular velocities on the velocity level.
    
    Args:
        name: marker's unique name; type: str

        nodeNumber: node number to which marker is attached to; type: NodeIndex

        rotationCoordinate: rotation coordinate: 0=x, 1=y, 2=z; type: int

        visualization: visualization data, see VMarkerNodeRotationCoordinate

    Notes:
        Marker has/provides the following types: ``Node``, ``Coordinate``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumber, rotationCoordinate,) = range(106496, 106499)

    def __init__(self, name = '', nodeNumber = exudyn.InvalidIndex(), rotationCoordinate = exudyn.InvalidIndex(), visualization = None):
        self.name = name
        self.nodeNumber = nodeNumber
        self.rotationCoordinate = rotationCoordinate
        self.visualization = _ItemVisualization(visualization, VMarkerNodeRotationCoordinate)

    def __iter__(self):
        yield 'markerType', 'NodeRotationCoordinate'
        yield 'name', self.name
        yield 'nodeNumber', self.nodeNumber
        yield 'rotationCoordinate', self.rotationCoordinate

    def __repr__(self):
        return str(dict(self))

class VMarkerBodiesRelativeTranslationCoordinate:
    """Visualization data for MarkerBodiesRelativeTranslationCoordinate.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class MarkerBodiesRelativeTranslationCoordinate:
    """A coordinate-based Marker attached to two rigid bodies or beams which computes the relative translation between the bodies according to the given axis.
    
    This marker can be used together with coordinate-based constraints and connectors (e.g., CoordinateSpringDamper and CoordinateConstraint). NOTE: it is assumed that the two bodies can only move along the given axis (e.g., constrained by a prismatic joint) -- otherwise results may be unexpected. NOTE: this approach is not compatible with FFRF-based flexible bodies and currently requires and intermediate rigid body.
    
    Args:
        name: marker's unique name; type: str

        bodyNumbers: list of body numbers for which relative coordinate is computed; type: ArrayObjectIndex

        localPosition0: local position on body 0; i.e. local (body-fixed) position where position is measured and force is applied to; type: [float,float,float]

        localPosition1: local position on body 1; i.e. local (body-fixed) position where position is measured and force is applied to; type: [float,float,float]

        axis0: axis defined in body 0, along which the relative translation is measured; type: [float,float,float]

        offset: translation offset [SI:m] subtracted from the translation; can be used to change the zero position; type: float

        visualization: visualization data, see VMarkerBodiesRelativeTranslationCoordinate

    Notes:
        Marker has/provides the following types: ``Object``, ``Body``, ``Coordinate``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, bodyNumbers, localPosition0, localPosition1, axis0, offset, Vshow,) = range(107520, 107527)

    def __init__(self, name = '', bodyNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], localPosition0 = [0.,0.,0.], localPosition1 = [0.,0.,0.], axis0 = [1.,0.,0.], offset = 0., visualization = None):
        self.name = name
        self.bodyNumbers = copy.copy(bodyNumbers)
        self.localPosition0 = np.array(localPosition0)
        self.localPosition1 = np.array(localPosition1)
        self.axis0 = np.array(axis0)
        self.offset = offset
        self.visualization = _ItemVisualization(visualization, VMarkerBodiesRelativeTranslationCoordinate)

    def __iter__(self):
        yield 'markerType', 'BodiesRelativeTranslationCoordinate'
        yield 'name', self.name
        yield 'bodyNumbers', self.bodyNumbers
        yield 'localPosition0', self.localPosition0
        yield 'localPosition1', self.localPosition1
        yield 'axis0', self.axis0
        yield 'offset', self.offset
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VMarkerBodiesRelativeRotationCoordinate:
    """Visualization data for MarkerBodiesRelativeRotationCoordinate.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class MarkerBodiesRelativeRotationCoordinate:
    r"""A coordinate-based Marker attached to two rigid bodies or beams which computes the relative rotation between the bodies according to the given axis; this marker can be used together with coordinate-based constraints and connectors (e.g., CoordinateSpringDamper and CoordinateConstraint).
    
    NOTE: it is assumed that the two bodies can only rotate about the given axis (e.g., constrained by a revolute joint) -- otherwise results may be unexpected. NOTE: this approach is not compatible with FFRF-based flexible bodies and currently requires and intermediate rigid body.
    
    Args:
        name: marker's unique name; type: str

        bodyNumbers: list of body numbers for which relative coordinate is computed; type: ArrayObjectIndex

        nodeNumber: node number of NodeGenericData with 1 coordinate which contains previous angle for continuation of angles (initialize accordingly if needed); if node is not supplied, angles will have jump outside :math:`\pm \pi`; type: NodeIndex

        localPosition0: local position on body 0; i.e. local (body-fixed) position where position is measured and force is applied to; type: [float,float,float]

        localPosition1: local position on body 1; i.e. local (body-fixed) position where position is measured and force is applied to; type: [float,float,float]

        axis0: axis defined in the frame of marker 0 (body 0 turned by localRotation0), along which the relative rotation is measured; type: [float,float,float]

        localRotation0: rotation of the frame of marker 0 relative to body 0; the relative rotation is measured between the two marker frames, e.g. the frames of a robot joint whose links have other frames; type: array_like

        localRotation1: rotation of the frame of marker 1 relative to body 1; type: array_like

        offset: rotation offset [SI:1] subtracted from the measured rotation; can be used to change the zero rotation; type: float

        visualization: visualization data, see VMarkerBodiesRelativeRotationCoordinate

    Notes:
        Marker has/provides the following types: ``Node``, ``Object``, ``Body``, ``Coordinate``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, bodyNumbers, nodeNumber, localPosition0, localPosition1, axis0, localRotation0, localRotation1,
         offset, Vshow,) = range(108544, 108554)

    def __init__(self, name = '', bodyNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), localPosition0 = [0.,0.,0.], localPosition1 = [0.,0.,0.], axis0 = [1.,0.,0.], localRotation0 = IIDiagMatrix(rowsColumns=3,value=1), localRotation1 = IIDiagMatrix(rowsColumns=3,value=1), offset = 0., visualization = None):
        self.name = name
        self.bodyNumbers = copy.copy(bodyNumbers)
        self.nodeNumber = nodeNumber
        self.localPosition0 = np.array(localPosition0)
        self.localPosition1 = np.array(localPosition1)
        self.axis0 = np.array(axis0)
        self.localRotation0 = np.array(localRotation0)
        self.localRotation1 = np.array(localRotation1)
        self.offset = offset
        self.visualization = _ItemVisualization(visualization, VMarkerBodiesRelativeRotationCoordinate)

    def __iter__(self):
        yield 'markerType', 'BodiesRelativeRotationCoordinate'
        yield 'name', self.name
        yield 'bodyNumbers', self.bodyNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'localPosition0', self.localPosition0
        yield 'localPosition1', self.localPosition1
        yield 'axis0', self.axis0
        yield 'localRotation0', self.localRotation0
        yield 'localRotation1', self.localRotation1
        yield 'offset', self.offset
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VMarkerRelativeTranslationCoordinate:
    """Visualization data for MarkerRelativeTranslationCoordinate.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class MarkerRelativeTranslationCoordinate:
    """A coordinate marker of two rigid markers which gives the translation of marker 1 relative to marker 0 along an axis of the frame of marker 0, for coordinate connectors and constraints, e.g. as the joint coordinate of a prismatic joint between markers of a rigid body, a node or a superelement.
    
    It assumes that the markers move relative to each other only along this axis, e.g. held by a prismatic joint.
    
    Args:
        name: marker's unique name; type: str

        markerNumbers: the two rigid markers between which the relative translation is measured; type: ArrayMarkerIndex

        axis0: unit axis in the frame of marker 0, along which the relative translation is measured; type: [float,float,float]

        offset: translation offset [SI:m] subtracted from the translation; can be used to change the zero position; type: float

        visualization: visualization data, see VMarkerRelativeTranslationCoordinate

    Notes:
        Marker has/provides the following types: ``Coordinate``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, axis0, offset, Vshow,) = range(109568, 109573)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], axis0 = [1.,0.,0.], offset = 0., visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.axis0 = np.array(axis0)
        self.offset = offset
        self.visualization = _ItemVisualization(visualization, VMarkerRelativeTranslationCoordinate)

    def __iter__(self):
        yield 'markerType', 'RelativeTranslationCoordinate'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'axis0', self.axis0
        yield 'offset', self.offset
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VMarkerRelativeRotationCoordinate:
    """Visualization data for MarkerRelativeRotationCoordinate.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class MarkerRelativeRotationCoordinate:
    r"""A coordinate marker of two rigid markers which gives the rotation of the frame of marker 1 relative to the frame of marker 0 about an axis, for coordinate connectors and constraints, e.g. as the joint coordinate of a revolute joint between markers of a rigid body, a node or a superelement.
    
    It assumes that the frames rotate relative to each other only about this axis, e.g. held by a revolute joint.
    
    Args:
        name: marker's unique name; type: str

        markerNumbers: the two rigid markers between which the relative rotation is measured; type: ArrayMarkerIndex

        nodeNumber: node number of NodeGenericData with 1 coordinate which contains the previous angle for the continuation of the angle (initialize it if needed); without a node, the angle jumps outside :math:`\pm \pi`; type: NodeIndex

        axis0: unit axis in frame :math:`f_0` (marker 0 turned by localRotation0), about which the relative rotation is measured; type: [float,float,float]

        localRotation0: rotation of frame :math:`f_0` relative to marker 0; e.g. the joint frame where the frame of the marker is another; type: array_like

        localRotation1: rotation of frame :math:`f_1` relative to marker 1; type: array_like

        offset: rotation offset [SI:1] subtracted from the measured rotation; can be used to change the zero rotation; type: float

        visualization: visualization data, see VMarkerRelativeRotationCoordinate

    Notes:
        Marker has/provides the following types: ``Node``, ``Coordinate``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumbers, nodeNumber, axis0, localRotation0, localRotation1, offset, Vshow,) = range(110592, 110600)

    def __init__(self, name = '', markerNumbers = [ exudyn.InvalidIndex(), exudyn.InvalidIndex() ], nodeNumber = exudyn.InvalidIndex(), axis0 = [1.,0.,0.], localRotation0 = IIDiagMatrix(rowsColumns=3,value=1), localRotation1 = IIDiagMatrix(rowsColumns=3,value=1), offset = 0., visualization = None):
        self.name = name
        self.markerNumbers = copy.copy(markerNumbers)
        self.nodeNumber = nodeNumber
        self.axis0 = np.array(axis0)
        self.localRotation0 = np.array(localRotation0)
        self.localRotation1 = np.array(localRotation1)
        self.offset = offset
        self.visualization = _ItemVisualization(visualization, VMarkerRelativeRotationCoordinate)

    def __iter__(self):
        yield 'markerType', 'RelativeRotationCoordinate'
        yield 'name', self.name
        yield 'markerNumbers', self.markerNumbers
        yield 'nodeNumber', self.nodeNumber
        yield 'axis0', self.axis0
        yield 'localRotation0', self.localRotation0
        yield 'localRotation1', self.localRotation1
        yield 'offset', self.offset
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VMarkerSuperElementPosition:
    """Visualization data for MarkerSuperElementPosition.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        showMarkerNodes: set true, if all nodes are shown (similar to marker, but with less intensity); type: bool

    """
    def __init__(self, show = True, showMarkerNodes = True):
        self.show = show
        self.showMarkerNodes = showMarkerNodes

    def __iter__(self):
        yield 'show', self.show
        yield 'showMarkerNodes', self.showMarkerNodes

    def __repr__(self):
        return str(dict(self))

class MarkerSuperElementPosition:
    """A position marker attached to a SuperElement, such as ObjectFFRF, ObjectGenericODE2 and ObjectFFRFreducedOrder.
    
    The marker acts on the mesh (interface) nodes, not on the underlying nodes of the object. On a superelement whose mesh nodes are nodes of the object (ObjectSolidFEM, ObjectGenericODE2, ObjectFFRF), the marker depends on the coordinates of its mesh nodes and of the reference frame only: a connector or load on it is differentiated by these coordinates, and its Jacobians (mbs.ComputeItem) have these columns, those of the reference frame first, then those of the mesh nodes in the order of meshNodeNumbers. On ObjectFFRFreducedOrder, the weighted sum over the mesh nodes is computed once at Assemble as a weighted sum of the modes (``precomputeMarkerModes``), so that the cost per evaluation does not grow with the number of mesh nodes.
    
    Args:
        name: marker's unique name; type: str

        bodyNumber: body number to which marker is attached to; type: ObjectIndex

        meshNodeNumbers: a list of :math:`n_m` mesh node numbers of superelement (=interface nodes) which are used to compute the body-fixed marker position; the related nodes must provide 3D position information, such as NodePoint, NodePoint2D, NodeRigidBody[..]; in order to retrieve the global node number, the generic body needs to convert local into global node numbers; type: array_like

        weightingFactors: a list of :math:`n_m` weighting factors per node to compute the final local position; the sum of these weights shall be 1, such that a summation of all nodal positions times weights gives the average position of the marker; type: array_like

        visualization: visualization data, see VMarkerSuperElementPosition

    Notes:
        Marker has/provides the following types: ``Object``, ``Body``, ``Position``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, bodyNumber, meshNodeNumbers, weightingFactors, Vshow, VshowMarkerNodes,) = range(111616, 111622)

    def __init__(self, name = '', bodyNumber = exudyn.InvalidIndex(), meshNodeNumbers = [], weightingFactors = [], visualization = None):
        self.name = name
        self.bodyNumber = bodyNumber
        self.meshNodeNumbers = copy.copy(meshNodeNumbers)
        self.weightingFactors = np.array(weightingFactors)
        self.visualization = _ItemVisualization(visualization, VMarkerSuperElementPosition)

    def __iter__(self):
        yield 'markerType', 'SuperElementPosition'
        yield 'name', self.name
        yield 'bodyNumber', self.bodyNumber
        yield 'meshNodeNumbers', self.meshNodeNumbers
        yield 'weightingFactors', self.weightingFactors
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VshowMarkerNodes', dict(self.visualization)["showMarkerNodes"]

    def __repr__(self):
        return str(dict(self))

class VMarkerSuperElementRigid:
    """Visualization data for MarkerSuperElementRigid.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        showMarkerNodes: set true, if all nodes are shown (similar to marker, but with less intensity); type: bool

    """
    def __init__(self, show = True, showMarkerNodes = True):
        self.show = show
        self.showMarkerNodes = showMarkerNodes

    def __iter__(self):
        yield 'show', self.show
        yield 'showMarkerNodes', self.showMarkerNodes

    def __repr__(self):
        return str(dict(self))

class MarkerSuperElementRigid:
    """A position and orientation (rigid-body) marker attached to a SuperElement, such as ObjectFFRF, ObjectGenericODE2 and ObjectFFRFreducedOrder.
    
    The marker acts on the mesh nodes, not on the underlying nodes of the object. On a superelement whose mesh nodes are nodes of the object (ObjectSolidFEM, ObjectGenericODE2, ObjectFFRF), the marker depends on the coordinates of its mesh nodes and of the reference frame only: a connector or load on it is differentiated by these coordinates, and its Jacobians (mbs.ComputeItem) have these columns, those of the reference frame first, then those of the mesh nodes in the order of meshNodeNumbers. On ObjectFFRFreducedOrder, the weighted sums over the mesh nodes are computed once at Assemble as weighted sums of the modes (``precomputeMarkerModes``), so that the cost per evaluation does not grow with the number of mesh nodes. Note that in contrast to the MarkerSuperElementPosition, this marker needs a set of interface nodes which are not aligned at one line, such that these node points can represent a rigid body motion. Note that definitions of marker positions are slightly different from MarkerSuperElementPosition.
    
    Args:
        name: marker's unique name; type: str

        bodyNumber: body number to which marker is attached to; type: ObjectIndex

        offset: DEPRECATED (since 1.13.802, removed in 2031): use localHT, e.g. localHT=HTtranslate(offset): the translation of localHT, which offset sets, turns with the interface. the translation of localHT: the position of the marker against the weighted position of the mesh nodes, in the frame of the interface; type: [float,float,float]

        localHT: the frame of the marker against the frame of the interface, which the marker computes from the mesh nodes (the weighted position and the rotation of rotationMode), as homogeneous transformation: its translation is a point fixed to the interface and turns with it, its rotation turns the marker frame; a 4x4 matrix, its 16 values row by row or an exu.HT; None: not given; type: array_like (4x4) or exudyn.HT

        meshNodeNumbers: a list of :math:`n_m` mesh node numbers of superelement (=interface nodes) which are used to compute the body-fixed marker position and orientation; the related nodes must provide 3D position information, such as NodePoint, NodePoint2D, NodeRigidBody[..]; in order to retrieve the global node number, the generic body needs to convert local into global node numbers; type: array_like

        weightingFactors: a list of :math:`n_m` weighting factors per node to compute the final local position and orientation; these factors could be based on surface integrals of the constrained mesh faces; type: array_like

        rotationMode: how the rotation of the marker follows from its mesh nodes, see MarkerRotationMode: Alternative (the default), for bodies with a reference frame such as ObjectFFRFreducedOrder; BestFit, for large rotations of the interface on superelements without a reference frame such as ObjectSolidFEM; the integers 0 (Standard), 1 (Alternative) and 2 (BestFit) are accepted as well; the value 0: DEPRECATED (since 1.13.796, removed in 2029): rotationMode = Alternative, or BestFit for large rotations of the interface

        rotationsExponentialMap: DEPRECATED (since 1.13.796, removed in 2031): leave it out: the rotation is the exponential map and its angular velocity the rate of it. 2, the default, is the exponential map for the rotation and its rate for the angular velocity and the rotation Jacobian (3 is the same); 0 linearized rotations and angular velocities, 1 the exponential map with linearized angular velocities, 4 to 6 other variants of the tangent map, none of them consistent; type: int

        useAlternativeApproach: DEPRECATED (since 1.13.796, removed in 2031): use rotationMode

        visualization: visualization data, see VMarkerSuperElementRigid

    Notes:
        Marker has/provides the following types: ``Object``, ``Body``, ``Position``, ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, bodyNumber, offset, localHT, meshNodeNumbers, weightingFactors, rotationMode,
         rotationsExponentialMap, Vshow, VshowMarkerNodes,) = range(112640, 112650)

    def __init__(self, name = '', bodyNumber = exudyn.InvalidIndex(), offset = None, localHT = None, meshNodeNumbers = [], weightingFactors = [], rotationMode = exudyn.MarkerRotationMode.Alternative, rotationsExponentialMap = 2, useAlternativeApproach = None, visualization = None):
        self.name = name
        self.bodyNumber = bodyNumber
        self.offset = None if offset is None else np.array(offset)
        self.localHT = localHT
        self.meshNodeNumbers = copy.copy(meshNodeNumbers)
        self.weightingFactors = np.array(weightingFactors)
        self.rotationMode = rotationMode
        self.rotationsExponentialMap = rotationsExponentialMap
        self.useAlternativeApproach = useAlternativeApproach
        self.visualization = _ItemVisualization(visualization, VMarkerSuperElementRigid)

    def __iter__(self):
        yield 'markerType', 'SuperElementRigid'
        yield 'name', self.name
        yield 'bodyNumber', self.bodyNumber
        yield 'offset', self.offset
        yield 'localHT', self.localHT
        yield 'meshNodeNumbers', self.meshNodeNumbers
        yield 'weightingFactors', self.weightingFactors
        yield 'rotationMode', self.rotationMode
        yield 'rotationsExponentialMap', self.rotationsExponentialMap
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VshowMarkerNodes', dict(self.visualization)["showMarkerNodes"]
        if self.useAlternativeApproach is not None:
            yield 'useAlternativeApproach', self.useAlternativeApproach

    def __repr__(self):
        return str(dict(self))

class VMarkerSuperElementInterface:
    """Visualization data for MarkerSuperElementInterface.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class MarkerSuperElementInterface:
    r"""An interface of a mesh on ObjectFFRFreducedOrder, ObjectSolidFEM or ObjectGenericODE2: the pose of a MarkerSuperElementRigid on its mesh nodes plus the amplitudes of polynomial fields of the interface - its in-plane stretch and shear, its warping, the bending of its cross-section -, for ObjectConnectorInterfaceSpringDamper, which joins two interfaces with their deformation.
    
    The fields come from FEMmodel.GetInterface, which also computes the modes of the interface elements FlexibleIE and PolynomialIE of ComputeHurtyCraigBamptonModes.
    
    Args:
        name: marker's unique name; type: str

        bodyNumber: the ObjectFFRFreducedOrder, ObjectSolidFEM or ObjectGenericODE2 to which the marker is attached; type: ObjectIndex

        meshNodeNumbers: the :math:`n_m` mesh nodes of the interface, e.g. interface['nodes'] of FEMmodel.GetInterface; type: array_like

        weightingFactors: the weights of the mesh nodes, with the sum 1, e.g. interface['weights']; type: array_like

        interfaceFields: the :math:`k` fields of the interface as columns, :math:`3 n_m` rows - x, y, z of each mesh node in the body frame -, e.g. interface['fields']; no columns: the marker gives no amplitudes; type: array_like

        interfaceFieldCoefficients: the fields as polynomials in the coordinates :math:`(u, v)` of the interface, :math:`3k` rows - row :math:`3j + c` the component :math:`c` of field :math:`j` in the body frame - and a column per monomial :math:`u^a v^{e-a}`, :math:`e = 0, \ldots, d`, :math:`a = e, \ldots, 0`, e.g. interface['coefficients']; for ObjectConnectorInterfaceSpringDamper, which evaluates the fields between the nodes; type: array_like

        interfaceAxes: the in-plane axes and the normal of the interface as columns, in the body frame, e.g. interface['axes']; type: array_like

        interfaceLength: the length of the interface, the unit of :math:`u` and :math:`v`, e.g. interface['length']; 0: no coordinates :math:`(u, v)`, the marker cannot be evaluated between its nodes; type: float

        localHT: the frame of the marker against the frame of the interface, as in MarkerSuperElementRigid; type: array_like (4x4) or exudyn.HT

        rotationMode: how the rotation of the marker follows from its mesh nodes, as in MarkerSuperElementRigid; Alternative, the default, for ObjectFFRFreducedOrder, BestFit for ObjectSolidFEM and ObjectGenericODE2; type: MarkerRotationMode; the value 0: DEPRECATED (since 1.13.796, removed in 2029): rotationMode = Alternative, or BestFit for large rotations of the interface

        visualization: visualization data, see VMarkerSuperElementInterface

    Notes:
        Marker has/provides the following types: ``Object``, ``Body``, ``Position``, ``Orientation``, ``Coordinate``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, bodyNumber, meshNodeNumbers, weightingFactors, interfaceFields, interfaceFieldCoefficients,
         interfaceAxes, interfaceLength, localHT, rotationMode, Vshow,) = range(113664, 113675)

    def __init__(self, name = '', bodyNumber = exudyn.InvalidIndex(), meshNodeNumbers = [], weightingFactors = [], interfaceFields = [], interfaceFieldCoefficients = [], interfaceAxes = IIDiagMatrix(rowsColumns=3,value=1), interfaceLength = 0., localHT = None, rotationMode = exudyn.MarkerRotationMode.Alternative, visualization = None):
        self.name = name
        self.bodyNumber = bodyNumber
        self.meshNodeNumbers = copy.copy(meshNodeNumbers)
        self.weightingFactors = np.array(weightingFactors)
        self.interfaceFields = CheckForValidNumpyArray(interfaceFields)
        self.interfaceFieldCoefficients = CheckForValidNumpyArray(interfaceFieldCoefficients)
        self.interfaceAxes = np.array(interfaceAxes)
        self.interfaceLength = interfaceLength
        self.localHT = localHT
        self.rotationMode = rotationMode
        self.visualization = _ItemVisualization(visualization, VMarkerSuperElementInterface)

    def __iter__(self):
        yield 'markerType', 'SuperElementInterface'
        yield 'name', self.name
        yield 'bodyNumber', self.bodyNumber
        yield 'meshNodeNumbers', self.meshNodeNumbers
        yield 'weightingFactors', self.weightingFactors
        yield 'interfaceFields', self.interfaceFields
        yield 'interfaceFieldCoefficients', self.interfaceFieldCoefficients
        yield 'interfaceAxes', self.interfaceAxes
        yield 'interfaceLength', self.interfaceLength
        yield 'localHT', self.localHT
        yield 'rotationMode', self.rotationMode
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VMarkerKinematicTreeRigid:
    """Visualization data for MarkerKinematicTreeRigid.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class MarkerKinematicTreeRigid:
    """A position and orientation (rigid-body) marker attached to a kinematic tree.
    
    The marker is attached to the ObjectKinematicTree object and additionally needs a link number as well as a local position, similar to the SensorKinematicTree. The marker allows to attach loads (LoadForceVector and LoadTorqueVector) at arbitrary links or position. It also allows to attach connectors (e.g., spring dampers or actuators) to the kinematic tree. Finally, joint constraints can be attached, which allows for realization of closed loop structures. NOTE, however, that it is less efficient to attach many markers to a kinematic tree, therefor for forces or joint control use the structures available in kinematic tree whenever possible.
    
    Args:
        name: marker's unique name; type: str

        objectNumber: body number to which marker is attached to; type: ObjectIndex

        linkNumber: number of link in KinematicTree to which marker is attached to; type: int

        localPosition: DEPRECATED (since 1.13.326, removed in 2031): use localHT, e.g. localHT=exu.HT(translation=localPosition), which gives the position and the rotation of the marker frame. local (link-fixed) position of marker at link :math:`n_l`, using the link (:math:`n_l`) coordinate system; the translation of localHT; type: [float,float,float]

        localHT: the frame of the marker in the link frame, as homogeneous transformation: its translation is localPosition, its rotation turns the marker frame against the link; a 4x4 matrix, its 16 values row by row or an exu.HT; None: not given; given together with localPosition, both must agree; type: array_like (4x4) or exudyn.HT

        visualization: visualization data, see VMarkerKinematicTreeRigid

    Notes:
        Marker has/provides the following types: ``Object``, ``Body``, ``Position``, ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, objectNumber, linkNumber, localPosition, localHT, Vshow,) = range(114688, 114694)

    def __init__(self, name = '', objectNumber = exudyn.InvalidIndex(), linkNumber = exudyn.InvalidIndex(), localPosition = None, localHT = None, visualization = None):
        self.name = name
        self.objectNumber = objectNumber
        self.linkNumber = linkNumber
        self.localPosition = None if localPosition is None else np.array(localPosition)
        self.localHT = localHT
        self.visualization = _ItemVisualization(visualization, VMarkerKinematicTreeRigid)

    def __iter__(self):
        yield 'markerType', 'KinematicTreeRigid'
        yield 'name', self.name
        yield 'objectNumber', self.objectNumber
        yield 'linkNumber', self.linkNumber
        yield 'localPosition', self.localPosition
        yield 'localHT', self.localHT
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VMarkerObjectODE2Coordinates:
    """Visualization data for MarkerObjectODE2Coordinates."""
    def __init__(self):
        pass

    def __iter__(self):
        yield from ()

    def __repr__(self):
        return str(dict(self))

class MarkerObjectODE2Coordinates:
    """A Marker attached to all coordinates of an object (currently only body is possible), e.g. to apply special constraints or loads on all coordinates.
    
    The measured coordinates INCLUDE reference + current coordinates.
    
    Args:
        name: marker's unique name; type: str

        objectNumber: body number to which marker is attached to; type: ObjectIndex

        visualization: visualization data, see VMarkerObjectODE2Coordinates

    Notes:
        Marker has/provides the following types: ``Object``, ``Body``, ``Coordinate``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, objectNumber,) = range(115712, 115714)

    def __init__(self, name = '', objectNumber = exudyn.InvalidIndex(), visualization = None):
        self.name = name
        self.objectNumber = objectNumber
        self.visualization = _ItemVisualization(visualization, VMarkerObjectODE2Coordinates)

    def __iter__(self):
        yield 'markerType', 'ObjectODE2Coordinates'
        yield 'name', self.name
        yield 'objectNumber', self.objectNumber

    def __repr__(self):
        return str(dict(self))

class VMarkerBodyCable2DShape:
    """Visualization data for MarkerBodyCable2DShape.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class MarkerBodyCable2DShape:
    """A special Marker attached to a 2D ANCF beam finite element with cubic interpolation and 8 coordinates.
    
    Args:
        name: marker's unique name; type: str

        bodyNumber: body number to which marker is attached to; type: ObjectIndex

        numberOfSegments: number of number of segments; each segment is a line and is associated to a data (history) variable; must be same as in according contact element; type: int

        verticalOffset: vertical offset from beam axis in positive (local) Y-direction; this offset accounts for consistent computation of positions and velocities at the surface of the beam; type: float

        visualization: visualization data, see VMarkerBodyCable2DShape

    Notes:
        Marker has/provides the following types: ``Object``, ``Body``, ``Coordinate``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, bodyNumber, numberOfSegments, verticalOffset, Vshow,) = range(116736, 116741)

    def __init__(self, name = '', bodyNumber = exudyn.InvalidIndex(), numberOfSegments = 3, verticalOffset = 0., visualization = None):
        self.name = name
        self.bodyNumber = bodyNumber
        self.numberOfSegments = numberOfSegments
        self.verticalOffset = verticalOffset
        self.visualization = _ItemVisualization(visualization, VMarkerBodyCable2DShape)

    def __iter__(self):
        yield 'markerType', 'BodyCable2DShape'
        yield 'name', self.name
        yield 'bodyNumber', self.bodyNumber
        yield 'numberOfSegments', self.numberOfSegments
        yield 'verticalOffset', self.verticalOffset
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VMarkerBodyCable2DCoordinates:
    """Visualization data for MarkerBodyCable2DCoordinates.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class MarkerBodyCable2DCoordinates:
    """A special Marker attached to the coordinates of a 2D ANCF beam finite element with cubic interpolation.
    
    Args:
        name: marker's unique name; type: str

        bodyNumber: body number to which marker is attached to; type: ObjectIndex

        visualization: visualization data, see VMarkerBodyCable2DCoordinates

    Notes:
        Marker has/provides the following types: ``Object``, ``Body``, ``Coordinate``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, bodyNumber, Vshow,) = range(117760, 117763)

    def __init__(self, name = '', bodyNumber = exudyn.InvalidIndex(), visualization = None):
        self.name = name
        self.bodyNumber = bodyNumber
        self.visualization = _ItemVisualization(visualization, VMarkerBodyCable2DCoordinates)

    def __iter__(self):
        yield 'markerType', 'BodyCable2DCoordinates'
        yield 'name', self.name
        yield 'bodyNumber', self.bodyNumber
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VMarkerBodyUser:
    """Visualization data for MarkerBodyUser.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class MarkerBodyUser:
    """A marker on any number of bodies whose position, and with providedMarkerType Position | Orientation its rotation, are computed by Python user functions from the coordinates of the nodes of these bodies, e.g. a point between several bodies or nodes, or a point of a mesh.
    
    Loads, connectors, joints and sensors use it as a position or rigid marker; a connector or joint on it needs its Jacobian functions.
    
    Args:
        name: marker's unique name; type: str

        bodyNumbers: the bodies whose coordinates the user functions get, at least one; type: ArrayObjectIndex

        providedMarkerType: what the marker provides besides Body and Object: exu.MarkerType.Position, or exu.MarkerType.Position | exu.MarkerType.Orientation with the rotationMatrixUserFunction

        parameters: the parameters of the marker, of any length, passed to the user functions; see exudyn.advancedUtilities.ParameterLayout; type: array_like

        positionUserFunction: A Python user function which computes the global position of the marker; it must be given; type: MarkerBodyUserPositionUserFunction

        positionJacobianUserFunction: A Python user function which computes the position Jacobian; required if a connector or joint is on the marker, else when it is needed; type: MarkerBodyUserPositionJacobianUserFunction

        rotationMatrixUserFunction: A Python user function which computes the rotation matrix of the marker; given exactly for providedMarkerType Position | Orientation; type: MarkerBodyUserRotationMatrixUserFunction

        rotationJacobianUserFunction: A Python user function which computes the rotation Jacobian (of the global angular velocity); required if a connector or joint on the marker requests the orientation, else when it is needed; type: MarkerBodyUserRotationJacobianUserFunction

        visualization: visualization data, see VMarkerBodyUser

    Notes:
        Marker has/provides the following types: ``Object``, ``Body``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, bodyNumbers, providedMarkerType, parameters, positionUserFunction,
         positionJacobianUserFunction, rotationMatrixUserFunction, rotationJacobianUserFunction, Vshow,) = range(118784, 118793)

    def __init__(self, name = '', bodyNumbers = [], providedMarkerType = exudyn.MarkerType.Position, parameters = [], positionUserFunction: Union[MarkerBodyUserPositionUserFunction, int] = 0, positionJacobianUserFunction: Union[MarkerBodyUserPositionJacobianUserFunction, int] = 0, rotationMatrixUserFunction: Union[MarkerBodyUserRotationMatrixUserFunction, int] = 0, rotationJacobianUserFunction: Union[MarkerBodyUserRotationJacobianUserFunction, int] = 0, visualization = None):
        self.name = name
        self.bodyNumbers = copy.copy(bodyNumbers)
        self.providedMarkerType = providedMarkerType
        self.parameters = CheckForValidNumpyArray(parameters)
        self.positionUserFunction = positionUserFunction
        self.positionJacobianUserFunction = positionJacobianUserFunction
        self.rotationMatrixUserFunction = rotationMatrixUserFunction
        self.rotationJacobianUserFunction = rotationJacobianUserFunction
        self.visualization = _ItemVisualization(visualization, VMarkerBodyUser)

    def __iter__(self):
        yield 'markerType', 'BodyUser'
        yield 'name', self.name
        yield 'bodyNumbers', self.bodyNumbers
        yield 'providedMarkerType', self.providedMarkerType
        yield 'parameters', self.parameters
        yield 'positionUserFunction', self.positionUserFunction
        yield 'positionJacobianUserFunction', self.positionJacobianUserFunction
        yield 'rotationMatrixUserFunction', self.rotationMatrixUserFunction
        yield 'rotationJacobianUserFunction', self.rotationJacobianUserFunction
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VMarkerNodeUser:
    """Visualization data for MarkerNodeUser.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; the marker has no position and draws nothing; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class MarkerNodeUser:
    """A coordinate marker on any number of nodes whose value is computed by a Python user function from the coordinates of these nodes, e.g. the distance of two points, the sum of two coordinates or an angle; CoordinateConstraint, CoordinateSpringDamper and LoadCoordinate use it as they use MarkerNodeCoordinate.
    
    Args:
        name: marker's unique name; type: str

        nodeNumbers: the nodes whose coordinates the user functions get, at least one; type: ArrayNodeIndex

        parameters: the parameters of the marker, of any length, passed to the user functions; see exudyn.advancedUtilities.ParameterLayout; type: array_like

        coordinateUserFunction: A Python user function which computes the coordinate of the marker; it must be given; type: MarkerNodeUserCoordinateUserFunction

        coordinateJacobianUserFunction: A Python user function which computes the Jacobian of the coordinate; required if a connector or load is on the marker; type: MarkerNodeUserCoordinateJacobianUserFunction

        visualization: visualization data, see VMarkerNodeUser

    Notes:
        Marker has/provides the following types: ``Node``, ``Coordinate``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumbers, parameters, coordinateUserFunction, coordinateJacobianUserFunction, Vshow,) = range(119808, 119814)

    def __init__(self, name = '', nodeNumbers = [], parameters = [], coordinateUserFunction: Union[MarkerNodeUserCoordinateUserFunction, int] = 0, coordinateJacobianUserFunction: Union[MarkerNodeUserCoordinateJacobianUserFunction, int] = 0, visualization = None):
        self.name = name
        self.nodeNumbers = copy.copy(nodeNumbers)
        self.parameters = CheckForValidNumpyArray(parameters)
        self.coordinateUserFunction = coordinateUserFunction
        self.coordinateJacobianUserFunction = coordinateJacobianUserFunction
        self.visualization = _ItemVisualization(visualization, VMarkerNodeUser)

    def __iter__(self):
        yield 'markerType', 'NodeUser'
        yield 'name', self.name
        yield 'nodeNumbers', self.nodeNumbers
        yield 'parameters', self.parameters
        yield 'coordinateUserFunction', self.coordinateUserFunction
        yield 'coordinateJacobianUserFunction', self.coordinateJacobianUserFunction
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VMarkerRigidCurve:
    """Visualization data for MarkerRigidCurve.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        pointsPerSegment: the number of points per segment of the drawn curve

        color: RGBA color of the curve; R=-1.f means, that the default color of the markers is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, pointsPerSegment = 16, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.pointsPerSegment = pointsPerSegment
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'pointsPerSegment', self.pointsPerSegment
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class MarkerRigidCurve:
    """A curve in 3D on a rigid marker: the curve, of polynomial and screw segments as exudyn.cUtilities.Curve and the functions of exudyn.curves give it, is fixed in the frame of the marker markerNumber - a rigid body, a rigid node, a link of an ObjectKinematicTree, the frame of a superelement - and moves with it; on a planar body (ObjectRigidBody2D, NodeRigidBody2D) the curve lies in the plane z = 0 of the marker.
    
    The marker is evaluated at a curve parameter s and a segment, which its user gives: the position, the frame of the tangent and the director, their derivatives by s, the velocities and the Jacobians, all from the marker underneath. It has no position of its own for connectors and loads of a point; its users are the joints and contacts on curves. From Python, mbs.GetMarkerCurveOutput evaluates it.
    
    Args:
        name: marker's unique name; type: str

        markerNumber: the rigid marker (position and orientation) whose frame carries the curve; type: MarkerIndex

        segments: the segments of the curve in the frame of the marker markerNumber, one row per segment, as exudyn.cUtilities.Curve takes them and the functions of exudyn.curves write them; type: array_like

        visualization: visualization data, see VMarkerRigidCurve

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumber, segments, Vshow, VpointsPerSegment, Vcolor,) = range(120832, 120838)

    def __init__(self, name = '', markerNumber = exudyn.InvalidIndex(), segments = [], visualization = None):
        self.name = name
        self.markerNumber = markerNumber
        self.segments = CheckForValidNumpyArray(segments)
        self.visualization = _ItemVisualization(visualization, VMarkerRigidCurve)

    def __iter__(self):
        yield 'markerType', 'RigidCurve'
        yield 'name', self.name
        yield 'markerNumber', self.markerNumber
        yield 'segments', self.segments
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VpointsPerSegment', dict(self.visualization)["pointsPerSegment"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VMarkerRigidSurface:
    """Visualization data for MarkerRigidSurface.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        color: RGBA color of the drawn point of the marker underneath; R=-1.f means, that the default color of the markers is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class MarkerRigidSurface:
    """A surface in 3D on a rigid marker: the surface, of patches - planes, parts of cylinders, spheres and ellipsoids, Bezier patches, the smooth triangles of a mesh - as exudyn.cUtilities.Surface and the functions of exudyn.surfaces give it, is fixed in the frame of the marker markerNumber - a rigid body, a rigid node, a link of an ObjectKinematicTree, the frame of a superelement - and moves with it.
    
    The marker is evaluated at the parameters (u, v) of a patch, which its user gives: the position, its derivatives, the unit normal and its derivatives, the velocities and the Jacobians, all from the marker underneath. It has no position of its own for connectors and loads of a point; its users are the contacts on surfaces. From Python, mbs.GetMarkerSurfaceOutput evaluates it.
    
    Args:
        name: marker's unique name; type: str

        markerNumber: the rigid marker (position and orientation) whose frame carries the surface; type: MarkerIndex

        patches: the patches of the surface in the frame of the marker markerNumber, one row per patch, as exudyn.cUtilities.Surface takes them and the functions of exudyn.surfaces write them; type: array_like

        twoSided: False: the surface is the boundary of a body on the side against its normal, a point behind it penetrates and is pushed to the side of the normal; True: the surface is the mid-surface of a layer of the thickness, a contact acts on the side where the point is, as for a thin plate, shell or sheet; type: bool

        thickness: the thickness of the layer of a two-sided surface, whose mid-surface the patches are; must be > 0 with twoSided = True [SI:m]; type: float

        visualization: visualization data, see VMarkerRigidSurface

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumber, patches, twoSided, thickness, Vshow, Vcolor,) = range(121856, 121863)

    def __init__(self, name = '', markerNumber = exudyn.InvalidIndex(), patches = [], twoSided = False, thickness = 0., visualization = None):
        self.name = name
        self.markerNumber = markerNumber
        self.patches = CheckForValidNumpyArray(patches)
        self.twoSided = twoSided
        self.thickness = thickness
        self.visualization = _ItemVisualization(visualization, VMarkerRigidSurface)

    def __iter__(self):
        yield 'markerType', 'RigidSurface'
        yield 'name', self.name
        yield 'markerNumber', self.markerNumber
        yield 'patches', self.patches
        yield 'twoSided', self.twoSided
        yield 'thickness', self.thickness
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VMarkerShellSurface:
    """Visualization data for MarkerShellSurface.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        color: RGBA color of the drawn nodes of the plate elements; R=-1.f means, that the default color of the markers is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class MarkerShellSurface:
    """A surface on elements of ObjectANCFThinPlate, a plate or shell: each element is a patch, its midsurface - the shape of the element, cubic and continuous with the tangent across the elements - or a surface parallel to it at a distance along the normal; two-sided by default, so that a contact acts on both faces of the plate, at half its thickness.
    
    The marker is evaluated at the parameters (u, v) of a patch, which its user gives: the position, its derivatives, the unit normal and its derivatives, the velocities and the Jacobians, which act on the coordinates of the element of the patch. It has no position of its own for connectors and loads of a point; its users are the contacts on surfaces, which take the coordinates of their patch. From Python, mbs.GetMarkerSurfaceOutput evaluates it.
    
    Args:
        name: marker's unique name; type: str

        bodyNumbers: the elements of ObjectANCFThinPlate, one patch each, e.g. the elementNumbers of exudyn.shells.ShellMesh; type: ArrayObjectIndex

        offset: the distance of the surface from the midsurface along its normal; 0 for a two-sided surface, whose faces follow from the thickness; for a one-sided surface half the thickness for the face on the side of the normal, its negative for the other face [SI:m]; type: float

        twoSided: False: the surface is the boundary of a body on the side against its normal, a point behind it penetrates and is pushed to the side of the normal; True: the surface is the mid-surface of a layer of the thickness, a contact acts on the side where the point is, as for a thin plate, shell or sheet; type: bool

        thickness: the thickness of the layer of the two-sided surface; 0: the thickness of the elements at the point, ObjectANCFThinPlate thickness [SI:m]; type: float

        visualization: visualization data, see VMarkerShellSurface

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, bodyNumbers, offset, twoSided, thickness, Vshow, Vcolor,) = range(122880, 122887)

    def __init__(self, name = '', bodyNumbers = [], offset = 0., twoSided = True, thickness = 0., visualization = None):
        self.name = name
        self.bodyNumbers = copy.copy(bodyNumbers)
        self.offset = offset
        self.twoSided = twoSided
        self.thickness = thickness
        self.visualization = _ItemVisualization(visualization, VMarkerShellSurface)

    def __iter__(self):
        yield 'markerType', 'ShellSurface'
        yield 'name', self.name
        yield 'bodyNumbers', self.bodyNumbers
        yield 'offset', self.offset
        yield 'twoSided', self.twoSided
        yield 'thickness', self.thickness
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VMarkerSuperElementSurface:
    """Visualization data for MarkerSuperElementSurface.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        color: RGBA color of the drawn mesh nodes; R=-1.f means, that the default color of the markers is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class MarkerSuperElementSurface:
    """A surface of triangles on the mesh nodes of a superelement (ObjectSolidFEM, ObjectFFRFreducedOrder, ObjectFFRF, ObjectGenericODE2): each triangle is a patch, flat between 3 mesh nodes or curved between 6 - the faces of the tetrahedra (Tet4, Tet10), continuous across their edges -, or with patchType = 1 a smooth triangle over its corners, tangent plane continuous across the edges, which deforms with the body; faces of 4 or 8 mesh nodes, the quadrilaterals of the hexahedra, wedges and pyramids, give the faces of LoadSurfacePressure only, no patches for the contacts.
    
    The marker is evaluated at the parameters (u, v) of a patch, which its user gives: the position, its derivatives, the unit normal and its derivatives, the velocities and the Jacobians, on the coordinates of the mesh nodes the triangle depends on where the mesh nodes are nodes (ObjectSolidFEM, ObjectGenericODE2), else on all coordinates of the superelement. It has no position of its own for connectors and loads of a point; its users are the contacts on surfaces and LoadSurfacePressure, a pressure on its faces. From Python, mbs.GetMarkerSurfaceOutput evaluates it.
    
    Args:
        name: marker's unique name; type: str

        bodyNumber: the superelement: ObjectSolidFEM, ObjectFFRFreducedOrder, ObjectFFRF or ObjectGenericODE2; type: ObjectIndex

        faces: one face per row, the mesh node numbers: 3 columns for flat triangles, or 6 for curved ones - the corners counterclockwise seen from outside, then the mid nodes of the edges 0-1, 1-2 and 2-0, as FEMmodel.GetSurfaceTriangles() and GetSurfaceTriangles6() give them; for LoadSurfacePressure only also 4 or 8 columns for quadrilaterals, the corners counterclockwise seen from outside, then the mid nodes of the edges 0-1, 1-2, 2-3 and 3-0, as FEMmodel.GetSolidElementFaceNodes gives them; type: array_like

        patchType: 0: the triangles of the mesh nodes, flat or curved; 1: smooth triangles over the corners, tangent plane continuous across the edges, with the angle-weighted normals of the faces at a mesh node (see below); type: int

        twoSided: False: the surface is the boundary of a body on the side against its normal, a point behind it penetrates and is pushed to the side of the normal; True: the surface is the mid-surface of a layer of the thickness, a contact acts on the side where the point is, as for a thin plate, shell or sheet; type: bool

        thickness: the thickness of the layer of a two-sided surface, a sheet of triangles in a mesh, whose mid-surface the triangles are; must be > 0 with twoSided = True [SI:m]; type: float

        visualization: visualization data, see VMarkerSuperElementSurface

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, bodyNumber, faces, patchType, twoSided, thickness, Vshow, Vcolor,) = range(123904, 123912)

    def __init__(self, name = '', bodyNumber = exudyn.InvalidIndex(), faces = [], patchType = 0, twoSided = False, thickness = 0., visualization = None):
        self.name = name
        self.bodyNumber = bodyNumber
        self.faces = np.array(faces)
        self.patchType = patchType
        self.twoSided = twoSided
        self.thickness = thickness
        self.visualization = _ItemVisualization(visualization, VMarkerSuperElementSurface)

    def __iter__(self):
        yield 'markerType', 'SuperElementSurface'
        yield 'name', self.name
        yield 'bodyNumber', self.bodyNumber
        yield 'faces', self.faces
        yield 'patchType', self.patchType
        yield 'twoSided', self.twoSided
        yield 'thickness', self.thickness
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VMarkerBeamCurve:
    """Visualization data for MarkerBeamCurve.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        pointsPerSegment: the number of points per segment of the drawn curve

        color: RGBA color of the curve; R=-1.f means, that the default color of the markers is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, pointsPerSegment = 8, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.pointsPerSegment = pointsPerSegment
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'pointsPerSegment', self.pointsPerSegment
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class MarkerBeamCurve:
    r"""A curve along a chain of beam elements - ANCF cables (ObjectANCFCable, ObjectANCFCable2D), ObjectANCFBeam with 2 or 3 nodes, ObjectBeamGeometricallyExact, ObjectBeamGeometricallyExact2D -, curvature continuous across the elements: the cubic B-spline of the positions of the nodes of the chain, which deforms with the beam, or a reference curve plus the B-spline of the displacements of the nodes; on the 3D beams the curve passes a point of the cross section and its frame follows the twist of the cross sections.
    
    The marker is evaluated at a curve parameter s and a segment, one segment between two neighboring nodes, as MarkerRigidCurve: the position, the frame of the tangent and the director, their derivatives by s, the velocities and the Jacobians; a segment depends on the coordinates of the 6 nodes nearest to it, which are the coordinates of a joint on it. Its users are ObjectJointCurve and the tube contacts; mbs.GetMarkerCurveOutput evaluates it.
    
    Args:
        name: marker's unique name; type: str

        bodyNumbers: the elements of the chain, in their order along it, all of one type: ObjectANCFCable, ObjectANCFCable2D, ObjectANCFBeam (2 or 3 nodes), ObjectBeamGeometricallyExact or ObjectBeamGeometricallyExact2D (2 or 3 nodes); type: ArrayObjectIndex

        closed: true for a closed chain (a belt), whose last element ends at the first node; type: bool

        elementShape: false: the curvature continuous B-spline of the nodes; true: the curve of each segment is the shape of its element - on the cables their cubic Hermite polynomial, continuous with the tangent at the nodes, on the other beams the polynomial through the points of the nodes of the element -, so that a load on the curve acts on the nodes of its element only; type: bool

        director: on the cables and on ObjectBeamGeometricallyExact2D, a global vector whose part normal to the tangent is the normal of the frame; for a curve in a plane its normal, along z on ObjectANCFCable2D and ObjectBeamGeometricallyExact2D; not used on the 3D beams, whose frame follows the cross sections; type: [float,float,float]

        sectionOffset: on ObjectANCFBeam and ObjectBeamGeometricallyExact, the point :math:`[y,\, z]` of the cross section the curve passes, in the local coordinates of the section; zero for the axis, and on the cables and on ObjectBeamGeometricallyExact2D; type: [float,float]

        referenceSegments: the segments of a reference curve, as exudyn.curves writes them, through the reference positions of the nodes at their curve parameters (the cumulated reference lengths of the elements); the curve is then this reference curve plus the B-spline of the nodal displacements; empty for the B-spline of the nodal positions; type: array_like

        visualization: visualization data, see VMarkerBeamCurve

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, bodyNumbers, closed, elementShape, director, sectionOffset, referenceSegments, Vshow,
         VpointsPerSegment, Vcolor,) = range(124928, 124938)

    def __init__(self, name = '', bodyNumbers = [], closed = False, elementShape = False, director = [0.,0.,1.], sectionOffset = [0.,0.], referenceSegments = [], visualization = None):
        self.name = name
        self.bodyNumbers = copy.copy(bodyNumbers)
        self.closed = closed
        self.elementShape = elementShape
        self.director = np.array(director)
        self.sectionOffset = np.array(sectionOffset)
        self.referenceSegments = CheckForValidNumpyArray(referenceSegments)
        self.visualization = _ItemVisualization(visualization, VMarkerBeamCurve)

    def __iter__(self):
        yield 'markerType', 'BeamCurve'
        yield 'name', self.name
        yield 'bodyNumbers', self.bodyNumbers
        yield 'closed', self.closed
        yield 'elementShape', self.elementShape
        yield 'director', self.director
        yield 'sectionOffset', self.sectionOffset
        yield 'referenceSegments', self.referenceSegments
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VpointsPerSegment', dict(self.visualization)["pointsPerSegment"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VMarkerSuperElementCurve:
    """Visualization data for MarkerSuperElementCurve.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        pointsPerSegment: the number of points per segment of the drawn curve

        color: RGBA color of the curve; R=-1.f means, that the default color of the markers is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, pointsPerSegment = 8, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.pointsPerSegment = pointsPerSegment
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'pointsPerSegment', self.pointsPerSegment
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class MarkerSuperElementCurve:
    """A curve through sample points embedded in a superelement (ObjectFFRFreducedOrder, ObjectFFRF, ObjectSolidFEM, ObjectGenericODE2), curvature continuous: the cubic B-spline of the positions of the samples, each a weighted mean of mesh nodes as in MarkerSuperElementPosition, which deforms with the body, or a reference curve in the body frame plus the B-spline of the displacements of the samples.
    
    The marker is evaluated at a curve parameter s and a segment, one segment between two samples, as MarkerBeamCurve: the position, the frame of the tangent and the director, their derivatives by s, the velocities and the Jacobians, on the coordinates of the samples of the segment where the mesh nodes are nodes. Its user is ObjectJointCurve; mbs.GetMarkerCurveOutput evaluates it; FEMmodel.CurveSamples computes the samples of a curve.
    
    Args:
        name: marker's unique name; type: str

        bodyNumber: the superelement: ObjectFFRFreducedOrder, ObjectFFRF, ObjectSolidFEM or ObjectGenericODE2; type: ObjectIndex

        sampleParameters: the curve parameters of the samples, increasing; at least 2 samples, 3 for a closed curve; type: array_like

        meshNodeNumbers: the mesh nodes of all samples, sample after sample; type: array_like

        numberOfMeshNodes: the number of mesh nodes of each sample; empty: 1 for each sample; type: array_like

        weightingFactors: the weights of the mesh nodes of all samples, as meshNodeNumbers, the weights of a sample summing up to 1; empty: equal weights; type: array_like

        closed: true for a closed curve, which needs referenceSegments; type: bool

        director: a vector in the body frame whose part normal to the tangent is the normal of the frame; type: [float,float,float]

        referenceSegments: the segments of a reference curve in the body frame, as exudyn.curves writes them, through the reference positions of the samples at their parameters; the curve is then this reference curve plus the B-spline of the displacements of the samples; empty for the B-spline of the sample positions; type: array_like

        visualization: visualization data, see VMarkerSuperElementCurve

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, bodyNumber, sampleParameters, meshNodeNumbers, numberOfMeshNodes, weightingFactors, closed,
         director, referenceSegments, Vshow, VpointsPerSegment, Vcolor,) = range(125952, 125964)

    def __init__(self, name = '', bodyNumber = exudyn.InvalidIndex(), sampleParameters = [], meshNodeNumbers = [], numberOfMeshNodes = [], weightingFactors = [], closed = False, director = [0.,0.,1.], referenceSegments = [], visualization = None):
        self.name = name
        self.bodyNumber = bodyNumber
        self.sampleParameters = np.array(sampleParameters)
        self.meshNodeNumbers = copy.copy(meshNodeNumbers)
        self.numberOfMeshNodes = copy.copy(numberOfMeshNodes)
        self.weightingFactors = np.array(weightingFactors)
        self.closed = closed
        self.director = np.array(director)
        self.referenceSegments = CheckForValidNumpyArray(referenceSegments)
        self.visualization = _ItemVisualization(visualization, VMarkerSuperElementCurve)

    def __iter__(self):
        yield 'markerType', 'SuperElementCurve'
        yield 'name', self.name
        yield 'bodyNumber', self.bodyNumber
        yield 'sampleParameters', self.sampleParameters
        yield 'meshNodeNumbers', self.meshNodeNumbers
        yield 'numberOfMeshNodes', self.numberOfMeshNodes
        yield 'weightingFactors', self.weightingFactors
        yield 'closed', self.closed
        yield 'director', self.director
        yield 'referenceSegments', self.referenceSegments
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'VpointsPerSegment', dict(self.visualization)["pointsPerSegment"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

class VMarkerNodesSurface:
    """Visualization data for MarkerNodesSurface.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

        color: RGBA color of the drawn nodes; R=-1.f means, that the default color of the markers is used; type: [float,float,float,float]

    """
    def __init__(self, show = True, color = [-1.,-1.,-1.,-1.]):
        self.show = show
        self.color = np.array(color)

    def __iter__(self):
        yield 'show', self.show
        yield 'color', self.color

    def __repr__(self):
        return str(dict(self))

class MarkerNodesSurface:
    """The faces of 3, 4, 6 or 8 point nodes (NodePoint), for LoadSurfacePressure, a pressure on them: the nodes of single solid elements (ObjectSolidTetrahedron, ObjectSolidElement) or any other point nodes.
    
    Each face is a triangle, flat between 3 nodes or curved between 6, or a quadrilateral, between 4 nodes (bilinear) or 8 (serendipity), as the faces of the hexahedra, wedges and pyramids; all faces of a marker have the same number of nodes. The marker has no position of its own and no surface for the contacts, which take MarkerSuperElementSurface.
    
    Args:
        name: marker's unique name; type: str

        nodeNumbers: the nodes of the faces, NodePoint or another node of 3 position coordinates; the faces refer to them by their index in this list; type: ArrayNodeIndex

        faces: one face per row, indices into nodeNumbers: 3 columns for flat triangles, 6 for curved ones, 4 or 8 for quadrilaterals - the corners counterclockwise seen from outside, then the mid nodes of the edges 0-1, 1-2, ..., as FEMmodel.GetSolidElementFaceNodes gives them; type: array_like

        visualization: visualization data, see VMarkerNodesSurface

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumbers, faces, Vshow, Vcolor,) = range(126976, 126981)

    def __init__(self, name = '', nodeNumbers = [], faces = [], visualization = None):
        self.name = name
        self.nodeNumbers = copy.copy(nodeNumbers)
        self.faces = np.array(faces)
        self.visualization = _ItemVisualization(visualization, VMarkerNodesSurface)

    def __iter__(self):
        yield 'markerType', 'NodesSurface'
        yield 'name', self.name
        yield 'nodeNumbers', self.nodeNumbers
        yield 'faces', self.faces
        yield 'Vshow', dict(self.visualization)["show"]
        yield 'Vcolor', dict(self.visualization)["color"]

    def __repr__(self):
        return str(dict(self))

#+++++++++++++++++++++++++++++++
#LOAD
class VLoadForceVector:
    """Visualization data for LoadForceVector.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class LoadForceVector:
    """Load with (3D) force vector; attached to position-based marker.
    
    Args:
        name: load's unique name; type: str

        markerNumber: marker's number to which load is applied; type: MarkerIndex

        loadVector: vector-valued load [SI:N]; in case of a user function, this vector is ignored; type: [float,float,float]

        bodyFixed: if bodyFixed is true, the load is defined in body-fixed (local) coordinates, leading to a follower force; if false: global coordinates are used; type: bool

        loadVectorUserFunction: A Python function which defines the time-dependent load and replaces loadVector; see description below; NOTE that in static computations, the loadFactor is always 1 for forces computed by user functions (this means for the static computation, that a user function returning [t*5,t*1,0] corresponds to loadVector=[5,1,0] without a user function); the render window draws the load with the value of the user function if visualizationSettings.loads.drawWithUserFunction is True and the user function is symbolic, or a Python function with visualizationSettings.general.useMultiThreadedRendering = False - the render thread cannot call Python -, otherwise with loadVector; a sensor (SensorLoad) returns the force of the user function in any case; type: LoadForceVectorLoadVectorUserFunction

        visualization: visualization data, see VLoadForceVector

    Notes:
        Requested Marker type: ``Position``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumber, loadVector, bodyFixed, loadVectorUserFunction, Vshow,) = range(128000, 128006)

    def __init__(self, name = '', markerNumber = exudyn.InvalidIndex(), loadVector = [0.,0.,0.], bodyFixed = False, loadVectorUserFunction: Union[LoadForceVectorLoadVectorUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumber = markerNumber
        self.loadVector = np.array(loadVector)
        self.bodyFixed = bodyFixed
        self.loadVectorUserFunction = loadVectorUserFunction
        self.visualization = _ItemVisualization(visualization, VLoadForceVector)

    def __iter__(self):
        yield 'loadType', 'ForceVector'
        yield 'name', self.name
        yield 'markerNumber', self.markerNumber
        yield 'loadVector', self.loadVector
        yield 'bodyFixed', self.bodyFixed
        yield 'loadVectorUserFunction', self.loadVectorUserFunction
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
Force = LoadForceVector
VForce = VLoadForceVector

class VLoadTorqueVector:
    """Visualization data for LoadTorqueVector.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class LoadTorqueVector:
    """Load with (3D) torque vector; attached to rigidbody-based marker.
    
    Args:
        name: load's unique name; type: str

        markerNumber: marker's number to which load is applied; type: MarkerIndex

        loadVector: vector-valued load [SI:N]; in case of a user function, this vector is ignored; type: [float,float,float]

        bodyFixed: if bodyFixed is true, the load is defined in body-fixed (local) coordinates, leading to a follower torque; if false: global coordinates are used; type: bool

        loadVectorUserFunction: A Python function which defines the time-dependent load and replaces loadVector; see description below; see also notes on loadFactor and drawing in LoadForceVector! Example for Python function: def f(mbs, t, loadVector): return [loadVector[0]*np.sin(t*10*2*3.1415),0,0]; type: LoadTorqueVectorLoadVectorUserFunction

        visualization: visualization data, see VLoadTorqueVector

    Notes:
        Requested Marker type: ``Orientation``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumber, loadVector, bodyFixed, loadVectorUserFunction, Vshow,) = range(129024, 129030)

    def __init__(self, name = '', markerNumber = exudyn.InvalidIndex(), loadVector = [0.,0.,0.], bodyFixed = False, loadVectorUserFunction: Union[LoadTorqueVectorLoadVectorUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumber = markerNumber
        self.loadVector = np.array(loadVector)
        self.bodyFixed = bodyFixed
        self.loadVectorUserFunction = loadVectorUserFunction
        self.visualization = _ItemVisualization(visualization, VLoadTorqueVector)

    def __iter__(self):
        yield 'loadType', 'TorqueVector'
        yield 'name', self.name
        yield 'markerNumber', self.markerNumber
        yield 'loadVector', self.loadVector
        yield 'bodyFixed', self.bodyFixed
        yield 'loadVectorUserFunction', self.loadVectorUserFunction
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
Torque = LoadTorqueVector
VTorque = VLoadTorqueVector

class VLoadMassProportional:
    """Visualization data for LoadMassProportional.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class LoadMassProportional:
    """Load attached to MarkerBodyMass marker, applying a 3D vector load (e.g. the vector [0,-g,0] is used to apply gravitational loading of size g in negative y-direction).
    
    Args:
        name: load's unique name; type: str

        markerNumber: marker's number to which load is applied; type: MarkerIndex

        loadVector: vector-valued load [SI:N/kg = m/s:math:`^2`]; typically, this will be the gravity vector in global coordinates; in case of a user function, this v is ignored; type: [float,float,float]

        loadVectorUserFunction: A Python function which defines the time-dependent load; see description below; see also notes on loadFactor and drawing in LoadForceVector!; type: LoadMassProportionalLoadVectorUserFunction

        visualization: visualization data, see VLoadMassProportional

    Notes:
        Requested Marker type: ``Body`` + ``BodyMass``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumber, loadVector, loadVectorUserFunction, Vshow,) = range(130048, 130053)

    def __init__(self, name = '', markerNumber = exudyn.InvalidIndex(), loadVector = [0.,0.,0.], loadVectorUserFunction: Union[LoadMassProportionalLoadVectorUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumber = markerNumber
        self.loadVector = np.array(loadVector)
        self.loadVectorUserFunction = loadVectorUserFunction
        self.visualization = _ItemVisualization(visualization, VLoadMassProportional)

    def __iter__(self):
        yield 'loadType', 'MassProportional'
        yield 'name', self.name
        yield 'markerNumber', self.markerNumber
        yield 'loadVector', self.loadVector
        yield 'loadVectorUserFunction', self.loadVectorUserFunction
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

#add typedef for short usage:
Gravity = LoadMassProportional
VGravity = VLoadMassProportional

class VLoadCoordinate:
    """Visualization data for LoadCoordinate."""
    def __init__(self):
        pass

    def __iter__(self):
        yield from ()

    def __repr__(self):
        return str(dict(self))

class LoadCoordinate:
    """Load with scalar value, which is attached to a coordinate-based marker; the load can be used e.g. to apply a force to a single axis of a body, a nodal coordinate of a finite element  or a torque to the rotatory DOF of a rigid body.
    
    Args:
        name: load's unique name; type: str

        markerNumber: marker's number to which load is applied; type: MarkerIndex

        load: scalar load [SI:N]; in case of a user function, this value is ignored; type: float

        loadUserFunction: A Python function which defines the time-dependent load and replaces the load; see description below; see also notes on loadFactor and drawing in LoadForceVector!; type: LoadCoordinateLoadUserFunction

        visualization: visualization data, see VLoadCoordinate

    Notes:
        Requested Marker type: ``Coordinate``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumber, load, loadUserFunction,) = range(131072, 131076)

    def __init__(self, name = '', markerNumber = exudyn.InvalidIndex(), load = 0., loadUserFunction: Union[LoadCoordinateLoadUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumber = markerNumber
        self.load = load
        self.loadUserFunction = loadUserFunction
        self.visualization = _ItemVisualization(visualization, VLoadCoordinate)

    def __iter__(self):
        yield 'loadType', 'Coordinate'
        yield 'name', self.name
        yield 'markerNumber', self.markerNumber
        yield 'load', self.load
        yield 'loadUserFunction', self.loadUserFunction

    def __repr__(self):
        return str(dict(self))

class VLoadDistributed:
    """Visualization data for LoadDistributed.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class LoadDistributed:
    r"""Load of a field of force density that depends on the position, the velocity and the density of a point - a centrifugal field, the inertia forces of a moving frame, a field in space given by a user function -, integrated by a body over its volume (MarkerBodyMass) or applied at the point of a position marker.
    
    Args:
        name: load's unique name; type: str

        markerNumber: marker's number to which load is applied: a MarkerBodyMass of a body that integrates the field, or a marker with a position; type: MarkerIndex

        distributedLoadType: the field, see DistributedLoadType: Acceleration, Centrifugal, UserFunction or FrameMotion; the integers 0 to 3 are accepted as well

        parameters: the constants of the field: 3 for Acceleration, 6 for Centrifugal, 12 for FrameMotion, any number for UserFunction, passed to loadUserFunction; type: array_like

        pointWeight: [SI:kg] the weight :math:`\rho` of the point of a position marker, usually the mass lumped there; not used on MarkerBodyMass, where the density of the material is used; type: float

        densityWeighted: True: loadUserFunction returns an acceleration, which is multiplied by the density (or pointWeight); False: it returns the force per reference volume (or the force at the point); type: bool

        loadUserFunction: A Python function which defines the field for distributedLoadType = UserFunction; see description below; type: LoadDistributedLoadUserFunction

        visualization: visualization data, see VLoadDistributed

    Notes:
        Requested Marker type: ``_None``

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumber, distributedLoadType, parameters, pointWeight, densityWeighted, loadUserFunction,
         Vshow,) = range(132096, 132104)

    def __init__(self, name = '', markerNumber = exudyn.InvalidIndex(), distributedLoadType = exudyn.DistributedLoadType.Acceleration, parameters = [], pointWeight = 1., densityWeighted = False, loadUserFunction: Union[LoadDistributedLoadUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumber = markerNumber
        self.distributedLoadType = distributedLoadType
        self.parameters = CheckForValidNumpyArray(parameters)
        self.pointWeight = pointWeight
        self.densityWeighted = densityWeighted
        self.loadUserFunction = loadUserFunction
        self.visualization = _ItemVisualization(visualization, VLoadDistributed)

    def __iter__(self):
        yield 'loadType', 'Distributed'
        yield 'name', self.name
        yield 'markerNumber', self.markerNumber
        yield 'distributedLoadType', self.distributedLoadType
        yield 'parameters', self.parameters
        yield 'pointWeight', self.pointWeight
        yield 'densityWeighted', self.densityWeighted
        yield 'loadUserFunction', self.loadUserFunction
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VLoadSurfacePressure:
    """Visualization data for LoadSurfacePressure.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class LoadSurfacePressure:
    """Load of a pressure on the faces of a surface marker, MarkerSuperElementSurface on ObjectSolidFEM or ObjectGenericODE2, or MarkerNodesSurface on point nodes such as those of ObjectSolidTetrahedron and ObjectSolidElement: on the faces of the reference configuration, a constant load, or on the current faces, a follower load with its stiffness.
    
    Args:
        name: load's unique name; type: str

        markerNumber: marker's number to which load is applied: a surface marker that gives the forces of a pressure, MarkerSuperElementSurface or MarkerNodesSurface; type: MarkerIndex

        pressure: the pressure, positive pushing into the body against the outward normals of the faces [SI:Pa]; in case of a user function, this value is passed to it; type: float

        pressureMode: the faces on which the pressure acts, see PressureMode: Reference (the faces of the reference configuration), Follower (the current faces) or BodyFixed (the reference faces turning with the floating frame); the integers 0 to 2 are accepted as well

        loadUserFunction: A Python function which defines the time-dependent pressure and replaces pressure; see description below; type: LoadSurfacePressureLoadUserFunction

        visualization: visualization data, see VLoadSurfacePressure

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumber, pressure, pressureMode, loadUserFunction, Vshow,) = range(133120, 133126)

    def __init__(self, name = '', markerNumber = exudyn.InvalidIndex(), pressure = 0., pressureMode = exudyn.PressureMode.Reference, loadUserFunction: Union[LoadSurfacePressureLoadUserFunction, int] = 0, visualization = None):
        self.name = name
        self.markerNumber = markerNumber
        self.pressure = pressure
        self.pressureMode = pressureMode
        self.loadUserFunction = loadUserFunction
        self.visualization = _ItemVisualization(visualization, VLoadSurfacePressure)

    def __iter__(self):
        yield 'loadType', 'SurfacePressure'
        yield 'name', self.name
        yield 'markerNumber', self.markerNumber
        yield 'pressure', self.pressure
        yield 'pressureMode', self.pressureMode
        yield 'loadUserFunction', self.loadUserFunction
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

#+++++++++++++++++++++++++++++++
#SENSOR
class VSensorNode:
    """Visualization data for SensorNode.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class SensorNode:
    """A sensor attached to a node, which measures one of the output variables of the node.
    
    Args:
        name: sensor's unique name; type: str

        nodeNumber: node number to which sensor is attached to; type: NodeIndex

        writeToFile: True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''; type: bool

        fileName: directory and file name for sensor file output; empty: no file is written; a relative name is placed in ``exudyn.config.outputDirectory`` if that is set; the directory is created if it does not exist; type: str

        outputVariableType: OutputVariableType for sensor

        storeInternal: true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available; type: bool

        componentNames: names of the sensor values, one per value, as the legends of the scopes and ``PlotSensor`` show them, e.g. ``['mu','h0','eps']``; empty: the names follow from the output variable, as X, Y, Z or [0], [1], ...; a number of names different from the number of values is an error at the start of a simulation; type: list of str

        visualization: visualization data, see VSensorNode

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, nodeNumber, writeToFile, fileName, outputVariableType, storeInternal, componentNames, Vshow,) = range(134144, 134152)

    def __init__(self, name = '', nodeNumber = exudyn.InvalidIndex(), writeToFile = True, fileName = '', outputVariableType = 0, storeInternal = False, componentNames = [], visualization = None):
        self.name = name
        self.nodeNumber = nodeNumber
        self.writeToFile = writeToFile
        self.fileName = fileName
        self.outputVariableType = outputVariableType
        self.storeInternal = storeInternal
        self.componentNames = copy.copy(componentNames)
        self.visualization = _ItemVisualization(visualization, VSensorNode)

    def __iter__(self):
        yield 'sensorType', 'Node'
        yield 'name', self.name
        yield 'nodeNumber', self.nodeNumber
        yield 'writeToFile', self.writeToFile
        yield 'fileName', self.fileName
        yield 'outputVariableType', self.outputVariableType
        yield 'storeInternal', self.storeInternal
        yield 'componentNames', self.componentNames
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VSensorObject:
    """Visualization data for SensorObject.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; sensors can be shown at the position assiciated with the object - note that in some cases, there might be no such position (e.g. data object)!; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class SensorObject:
    """A sensor attached to an object other than a body - a connector, a constraint, a joint - which measures one of the output variables of the object; a body is measured at a point, with SensorBody.
    
    Args:
        name: sensor's unique name; type: str

        objectNumber: object (e.g. connector) number to which sensor is attached to; type: ObjectIndex

        writeToFile: True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''; type: bool

        fileName: directory and file name for sensor file output; empty: no file is written; a relative name is placed in ``exudyn.config.outputDirectory`` if that is set; the directory is created if it does not exist; type: str

        outputVariableType: OutputVariableType for sensor

        storeInternal: true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available; type: bool

        componentNames: names of the sensor values, one per value, as the legends of the scopes and ``PlotSensor`` show them, e.g. ``['mu','h0','eps']``; empty: the names follow from the output variable, as X, Y, Z or [0], [1], ...; a number of names different from the number of values is an error at the start of a simulation; type: list of str

        visualization: visualization data, see VSensorObject

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, objectNumber, writeToFile, fileName, outputVariableType, storeInternal, componentNames, Vshow,) = range(135168, 135176)

    def __init__(self, name = '', objectNumber = exudyn.InvalidIndex(), writeToFile = True, fileName = '', outputVariableType = 0, storeInternal = False, componentNames = [], visualization = None):
        self.name = name
        self.objectNumber = objectNumber
        self.writeToFile = writeToFile
        self.fileName = fileName
        self.outputVariableType = outputVariableType
        self.storeInternal = storeInternal
        self.componentNames = copy.copy(componentNames)
        self.visualization = _ItemVisualization(visualization, VSensorObject)

    def __iter__(self):
        yield 'sensorType', 'Object'
        yield 'name', self.name
        yield 'objectNumber', self.objectNumber
        yield 'writeToFile', self.writeToFile
        yield 'fileName', self.fileName
        yield 'outputVariableType', self.outputVariableType
        yield 'storeInternal', self.storeInternal
        yield 'componentNames', self.componentNames
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VSensorBody:
    """Visualization data for SensorBody.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class SensorBody:
    r"""A sensor attached to a body at a local position :math:`{}^{b}{\mathbf{b}}`, which measures one of the output variables of the body at that point.
    
    Args:
        name: sensor's unique name; type: str

        bodyNumber: body (=object) number to which sensor is attached to; type: ObjectIndex

        localPosition: local (body-fixed) body position of sensor; type: [float,float,float]

        writeToFile: True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''; type: bool

        fileName: directory and file name for sensor file output; empty: no file is written; a relative name is placed in ``exudyn.config.outputDirectory`` if that is set; the directory is created if it does not exist; type: str

        outputVariableType: OutputVariableType for sensor

        storeInternal: true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available; type: bool

        componentNames: names of the sensor values, one per value, as the legends of the scopes and ``PlotSensor`` show them, e.g. ``['mu','h0','eps']``; empty: the names follow from the output variable, as X, Y, Z or [0], [1], ...; a number of names different from the number of values is an error at the start of a simulation; type: list of str

        forceSources: the items whose forces the outputs Force, ForceLocal, Torque, TorqueLocal and ForceCoordinates sum, as the sum of 1: connectors, 2: constraints, 4: loads, 8: GeneralContact; 15: all of them

        visualization: visualization data, see VSensorBody

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, bodyNumber, localPosition, writeToFile, fileName, outputVariableType, storeInternal,
         componentNames, forceSources, Vshow,) = range(136192, 136202)

    def __init__(self, name = '', bodyNumber = exudyn.InvalidIndex(), localPosition = [0.,0.,0.], writeToFile = True, fileName = '', outputVariableType = 0, storeInternal = False, componentNames = [], forceSources = 15, visualization = None):
        self.name = name
        self.bodyNumber = bodyNumber
        self.localPosition = np.array(localPosition)
        self.writeToFile = writeToFile
        self.fileName = fileName
        self.outputVariableType = outputVariableType
        self.storeInternal = storeInternal
        self.componentNames = copy.copy(componentNames)
        self.forceSources = forceSources
        self.visualization = _ItemVisualization(visualization, VSensorBody)

    def __iter__(self):
        yield 'sensorType', 'Body'
        yield 'name', self.name
        yield 'bodyNumber', self.bodyNumber
        yield 'localPosition', self.localPosition
        yield 'writeToFile', self.writeToFile
        yield 'fileName', self.fileName
        yield 'outputVariableType', self.outputVariableType
        yield 'storeInternal', self.storeInternal
        yield 'componentNames', self.componentNames
        yield 'forceSources', self.forceSources
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VSensorSuperElement:
    """Visualization data for SensorSuperElement.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class SensorSuperElement:
    """A sensor attached to a mesh node of a superelement, which measures one of the output variables of the superelement at that mesh node.
    
    Args:
        name: sensor's unique name; type: str

        bodyNumber: body (=object) number to which sensor is attached to; type: ObjectIndex

        meshNodeNumber: mesh node number, which is a local node number with in the object (starting with 0); the node number may represent a real Node in mbs, or may be virtual and reconstructed from the object coordinates such as in ObjectFFRFreducedOrder; type: int

        writeToFile: True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''; type: bool

        fileName: directory and file name for sensor file output; empty: no file is written; a relative name is placed in ``exudyn.config.outputDirectory`` if that is set; the directory is created if it does not exist; type: str

        outputVariableType: OutputVariableType for sensor, based on the output variables available for the mesh nodes (see special section for super element output variables, e.g, in ObjectFFRFreducedOrder, sec-objectffrfreducedorder-superelementoutput)

        storeInternal: true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available; type: bool

        componentNames: names of the sensor values, one per value, as the legends of the scopes and ``PlotSensor`` show them, e.g. ``['mu','h0','eps']``; empty: the names follow from the output variable, as X, Y, Z or [0], [1], ...; a number of names different from the number of values is an error at the start of a simulation; type: list of str

        visualization: visualization data, see VSensorSuperElement

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, bodyNumber, meshNodeNumber, writeToFile, fileName, outputVariableType, storeInternal,
         componentNames, Vshow,) = range(137216, 137225)

    def __init__(self, name = '', bodyNumber = exudyn.InvalidIndex(), meshNodeNumber = exudyn.InvalidIndex(), writeToFile = True, fileName = '', outputVariableType = 0, storeInternal = False, componentNames = [], visualization = None):
        self.name = name
        self.bodyNumber = bodyNumber
        self.meshNodeNumber = meshNodeNumber
        self.writeToFile = writeToFile
        self.fileName = fileName
        self.outputVariableType = outputVariableType
        self.storeInternal = storeInternal
        self.componentNames = copy.copy(componentNames)
        self.visualization = _ItemVisualization(visualization, VSensorSuperElement)

    def __iter__(self):
        yield 'sensorType', 'SuperElement'
        yield 'name', self.name
        yield 'bodyNumber', self.bodyNumber
        yield 'meshNodeNumber', self.meshNodeNumber
        yield 'writeToFile', self.writeToFile
        yield 'fileName', self.fileName
        yield 'outputVariableType', self.outputVariableType
        yield 'storeInternal', self.storeInternal
        yield 'componentNames', self.componentNames
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VSensorKinematicTree:
    """Visualization data for SensorKinematicTree.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class SensorKinematicTree:
    r"""A sensor attached to a link :math:`n_l` of an ObjectKinematicTree at a local position :math:`{}^{b}{\mathbf{b}}` in the frame of the link, which measures one of the output variables of the kinematic tree at that point.
    
    Args:
        name: sensor's unique name; type: str

        objectNumber: object number of KinematicTree to which sensor is attached to; type: ObjectIndex

        linkNumber: number of link in KinematicTree to measure quantities; type: int

        localPosition: local (link-fixed) position of sensor, defined in link (:math:`n_l`) coordinate system; type: [float,float,float]

        writeToFile: True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''; type: bool

        fileName: directory and file name for sensor file output; empty: no file is written; a relative name is placed in ``exudyn.config.outputDirectory`` if that is set; the directory is created if it does not exist; type: str

        outputVariableType: OutputVariableType for sensor

        storeInternal: true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available; type: bool

        componentNames: names of the sensor values, one per value, as the legends of the scopes and ``PlotSensor`` show them, e.g. ``['mu','h0','eps']``; empty: the names follow from the output variable, as X, Y, Z or [0], [1], ...; a number of names different from the number of values is an error at the start of a simulation; type: list of str

        jointReaction: for Force, Torque, ForceLocal and TorqueLocal: True: the force and torque the parent link, or the ground, transmits to the link through its joint; False: the external force and torque on the link, of the loads, connectors and constraints on its markers, its linkForces and linkTorques and gravity; type: bool

        visualization: visualization data, see VSensorKinematicTree

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, objectNumber, linkNumber, localPosition, writeToFile, fileName, outputVariableType,
         storeInternal, componentNames, jointReaction, Vshow,) = range(138240, 138251)

    def __init__(self, name = '', objectNumber = exudyn.InvalidIndex(), linkNumber = exudyn.InvalidIndex(), localPosition = [0.,0.,0.], writeToFile = True, fileName = '', outputVariableType = 0, storeInternal = False, componentNames = [], jointReaction = True, visualization = None):
        self.name = name
        self.objectNumber = objectNumber
        self.linkNumber = linkNumber
        self.localPosition = np.array(localPosition)
        self.writeToFile = writeToFile
        self.fileName = fileName
        self.outputVariableType = outputVariableType
        self.storeInternal = storeInternal
        self.componentNames = copy.copy(componentNames)
        self.jointReaction = jointReaction
        self.visualization = _ItemVisualization(visualization, VSensorKinematicTree)

    def __iter__(self):
        yield 'sensorType', 'KinematicTree'
        yield 'name', self.name
        yield 'objectNumber', self.objectNumber
        yield 'linkNumber', self.linkNumber
        yield 'localPosition', self.localPosition
        yield 'writeToFile', self.writeToFile
        yield 'fileName', self.fileName
        yield 'outputVariableType', self.outputVariableType
        yield 'storeInternal', self.storeInternal
        yield 'componentNames', self.componentNames
        yield 'jointReaction', self.jointReaction
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VSensorMarker:
    """Visualization data for SensorMarker.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class SensorMarker:
    """A sensor attached to a marker, which measures what the marker provides, in the current configuration.
    
    Args:
        name: sensor's unique name; type: str

        markerNumber: marker number to which sensor is attached to; type: MarkerIndex

        writeToFile: True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''; type: bool

        fileName: directory and file name for sensor file output; empty: no file is written; a relative name is placed in ``exudyn.config.outputDirectory`` if that is set; the directory is created if it does not exist; type: str

        outputVariableType: OutputVariableType for sensor; output variables are only possible according to markertype, see general description of SensorMarker

        storeInternal: true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available; type: bool

        componentNames: names of the sensor values, one per value, as the legends of the scopes and ``PlotSensor`` show them, e.g. ``['mu','h0','eps']``; empty: the names follow from the output variable, as X, Y, Z or [0], [1], ...; a number of names different from the number of values is an error at the start of a simulation; type: list of str

        visualization: visualization data, see VSensorMarker

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, markerNumber, writeToFile, fileName, outputVariableType, storeInternal, componentNames, Vshow,) = range(139264, 139272)

    def __init__(self, name = '', markerNumber = exudyn.InvalidIndex(), writeToFile = True, fileName = '', outputVariableType = 0, storeInternal = False, componentNames = [], visualization = None):
        self.name = name
        self.markerNumber = markerNumber
        self.writeToFile = writeToFile
        self.fileName = fileName
        self.outputVariableType = outputVariableType
        self.storeInternal = storeInternal
        self.componentNames = copy.copy(componentNames)
        self.visualization = _ItemVisualization(visualization, VSensorMarker)

    def __iter__(self):
        yield 'sensorType', 'Marker'
        yield 'name', self.name
        yield 'markerNumber', self.markerNumber
        yield 'writeToFile', self.writeToFile
        yield 'fileName', self.fileName
        yield 'outputVariableType', self.outputVariableType
        yield 'storeInternal', self.storeInternal
        yield 'componentNames', self.componentNames
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VSensorLoad:
    """Visualization data for SensorLoad.
    
    Args:
        show: set true, if item is shown in visualization and false if it is not shown; the sensor is drawn at the position of the marker of its load, if the marker has a position; type: bool

    """
    def __init__(self, show = True):
        self.show = show

    def __iter__(self):
        yield 'show', self.show

    def __repr__(self):
        return str(dict(self))

class SensorLoad:
    """A sensor attached to a load, which measures the value of the load.
    
    Args:
        name: sensor's unique name; type: str

        loadNumber: load number to which sensor is attached to; type: LoadIndex

        writeToFile: True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''; type: bool

        fileName: directory and file name for sensor file output; empty: no file is written; a relative name is placed in ``exudyn.config.outputDirectory`` if that is set; the directory is created if it does not exist; type: str

        storeInternal: true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available; type: bool

        componentNames: names of the sensor values, one per value, as the legends of the scopes and ``PlotSensor`` show them, e.g. ``['mu','h0','eps']``; empty: the names follow from the output variable, as X, Y, Z or [0], [1], ...; a number of names different from the number of values is an error at the start of a simulation; type: list of str

        visualization: visualization data, see VSensorLoad

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, loadNumber, writeToFile, fileName, storeInternal, componentNames, Vshow,) = range(140288, 140295)

    def __init__(self, name = '', loadNumber = exudyn.InvalidIndex(), writeToFile = True, fileName = '', storeInternal = False, componentNames = [], visualization = None):
        self.name = name
        self.loadNumber = loadNumber
        self.writeToFile = writeToFile
        self.fileName = fileName
        self.storeInternal = storeInternal
        self.componentNames = copy.copy(componentNames)
        self.visualization = _ItemVisualization(visualization, VSensorLoad)

    def __iter__(self):
        yield 'sensorType', 'Load'
        yield 'name', self.name
        yield 'loadNumber', self.loadNumber
        yield 'writeToFile', self.writeToFile
        yield 'fileName', self.fileName
        yield 'storeInternal', self.storeInternal
        yield 'componentNames', self.componentNames
        yield 'Vshow', dict(self.visualization)["show"]

    def __repr__(self):
        return str(dict(self))

class VSensorUserFunction:
    """Visualization data for SensorUserFunction."""
    def __init__(self):
        pass

    def __iter__(self):
        yield from ()

    def __repr__(self):
        return str(dict(self))

class SensorUserFunction:
    """A sensor defined by a user function.
    
    The sensor is intended to collect sensor values of a list of given sensors, or values of a list of items, and recombine them into a new value for output or control purposes. It is also possible to use this sensor without any dependence on other sensors in order to generate output for, e.g., any quantities in mbs or solvers.
    
    Args:
        name: sensor's unique name; type: str

        sensorNumbers: optional list of :math:`n` sensor numbers for use in user function; type: ArraySensorIndex

        itemNumbers: optional list of :math:`n` item numbers (objects, nodes, markers, loads) for use in the user function, which gets them instead of sensorNumbers; sensorNumbers must then be empty; type: array_like

        factors: optional list of :math:`m` factors which can be used, e.g., for weighting sensor values; type: array_like

        writeToFile: True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''; type: bool

        fileName: directory and file name for sensor file output; empty: no file is written; a relative name is placed in ``exudyn.config.outputDirectory`` if that is set; the directory is created if it does not exist; type: str

        sensorUserFunction: A Python function which defines the time-dependent user function, which usually evaluates one or several sensors and computes a new sensor value, see example; type: SensorUserFunctionSensorUserFunction

        storeInternal: true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available; type: bool

        componentNames: names of the sensor values, one per value, as the legends of the scopes and ``PlotSensor`` show them, e.g. ``['mu','h0','eps']``; empty: the names follow from the output variable, as X, Y, Z or [0], [1], ...; a number of names different from the number of values is an error at the start of a simulation; type: list of str

        visualization: visualization data, see VSensorUserFunction

    """
    class parameterIDs: #the IDs of the parameters, for Get/Set...Parameter; the visualization parameters with prefix V
        (name, sensorNumbers, itemNumbers, factors, writeToFile, fileName, sensorUserFunction, storeInternal,
         componentNames,) = range(141312, 141321)

    def __init__(self, name = '', sensorNumbers = [], itemNumbers = [], factors = [], writeToFile = True, fileName = '', sensorUserFunction: Union[SensorUserFunctionSensorUserFunction, int] = 0, storeInternal = False, componentNames = [], visualization = None):
        self.name = name
        self.sensorNumbers = copy.copy(sensorNumbers)
        self.itemNumbers = copy.copy(itemNumbers)
        self.factors = np.array(factors)
        self.writeToFile = writeToFile
        self.fileName = fileName
        self.sensorUserFunction = sensorUserFunction
        self.storeInternal = storeInternal
        self.componentNames = copy.copy(componentNames)
        self.visualization = _ItemVisualization(visualization, VSensorUserFunction)

    def __iter__(self):
        yield 'sensorType', 'UserFunction'
        yield 'name', self.name
        yield 'sensorNumbers', self.sensorNumbers
        yield 'itemNumbers', self.itemNumbers
        yield 'factors', self.factors
        yield 'writeToFile', self.writeToFile
        yield 'fileName', self.fileName
        yield 'sensorUserFunction', self.sensorUserFunction
        yield 'storeInternal', self.storeInternal
        yield 'componentNames', self.componentNames

    def __repr__(self):
        return str(dict(self))

#+++++++++++++++++++++++++++++++
#MATERIAL (#3522)
class LawDampingRayleigh:
    """Rayleigh damping of the group damping: a part proportional to the mass and a part proportional to the stiffness.
    
    Args:
        alpha: [SI:1/s] mass-proportional damping coefficient

        beta: [SI:s] stiffness-proportional damping coefficient

    Notes:
        The law is active if alpha or beta is not zero.

    """
    def __init__(self, alpha = 0., beta = 0.):
        self.alpha = alpha
        self.beta = beta

    def __iter__(self):
        yield 'lawType', 'DampingRayleigh'
        yield 'alpha', self.alpha
        yield 'beta', self.beta

    def __repr__(self):
        return str(dict(self))

class LawThermalExpansion:
    """Isotropic thermal expansion of the group thermalExpansion: the stretch of a free material point by a temperature different from the reference temperature.
    
    Args:
        coefficient: [SI:1/K] linear coefficient of thermal expansion

        referenceTemperature: [SI:K] the temperature at which the material has no thermal strain

    Notes:
        The law is active if coefficient is not zero.

    """
    def __init__(self, coefficient = 0., referenceTemperature = 0.):
        self.coefficient = coefficient
        self.referenceTemperature = referenceTemperature

    def __iter__(self):
        yield 'lawType', 'ThermalExpansion'
        yield 'coefficient', self.coefficient
        yield 'referenceTemperature', self.referenceTemperature

    def __repr__(self):
        return str(dict(self))

class LawPlasticityJ2:
    """J2 (von Mises) plasticity with linear isotropic hardening of the group plasticity, for MaterialSolidBasic.
    
    Args:
        yieldStress: [SI:N/m^2] initial yield stress; 0: no plasticity

        hardeningModulus: [SI:N/m^2] linear isotropic hardening modulus, the slope of the yield stress over the equivalent plastic strain

    Notes:
        The law is active if yieldStress is not zero.

    """
    def __init__(self, yieldStress = 0., hardeningModulus = 0.):
        self.yieldStress = yieldStress
        self.hardeningModulus = hardeningModulus

    def __iter__(self):
        yield 'lawType', 'PlasticityJ2'
        yield 'yieldStress', self.yieldStress
        yield 'hardeningModulus', self.hardeningModulus

    def __repr__(self):
        return str(dict(self))

class LawViscoelasticMaxwell:
    """Generalized Maxwell viscoelasticity of the group viscoelasticity: Maxwell branches of shear moduli and relaxation times parallel to the solid law.
    
    Args:
        shearModuli: [SI:N/m^2] the shear moduli of the Maxwell branches, at most 8; empty: no viscoelasticity

        relaxationTimes: [SI:s] the relaxation times of the branches, positive, one per shear modulus

    Notes:
        The law is active if shearModuli is not zero.

    """
    def __init__(self, shearModuli = [], relaxationTimes = []):
        self.shearModuli = shearModuli
        self.relaxationTimes = relaxationTimes

    def __iter__(self):
        yield 'lawType', 'ViscoelasticMaxwell'
        yield 'shearModuli', self.shearModuli
        yield 'relaxationTimes', self.relaxationTimes

    def __repr__(self):
        return str(dict(self))

class LawThermalConduction:
    """Isotropic heat conduction of the group thermalConduction (Fourier's law), for the heat equation of the solid elements.
    
    Args:
        conductivity: [SI:W/(m K)] thermal conductivity

    Notes:
        The law is active if conductivity is not zero.

    """
    def __init__(self, conductivity = 0.):
        self.conductivity = conductivity

    def __iter__(self):
        yield 'lawType', 'ThermalConduction'
        yield 'conductivity', self.conductivity

    def __repr__(self):
        return str(dict(self))

class LawThermalCapacity:
    """A constant specific heat of the group thermalCapacity, for the heat equation of the solid elements.
    
    Args:
        specificHeat: [SI:J/(kg K)] specific heat capacity

    Notes:
        The law is active if specificHeat is not zero.

    """
    def __init__(self, specificHeat = 0.):
        self.specificHeat = specificHeat

    def __iter__(self):
        yield 'lawType', 'ThermalCapacity'
        yield 'specificHeat', self.specificHeat

    def __repr__(self):
        return str(dict(self))

class MaterialSolidBasic:
    r"""An isotropic elastic solid given by Young's modulus and Poisson's ratio: the Saint Venant-Kirchhoff law in a geometrically nonlinear element, Hooke's law in a linear one.
    
    Args:
        name: the material's unique name; empty gives 'material' followed by its number

        density: [SI:kg/m^3] mass density in the reference configuration

        youngsModulus: [SI:N/m^2] Young's modulus

        poissonsRatio: Poisson's ratio, :math:`-1 < \nu < 0.5`

        damping: the law of the damping group; with its defaults the material has no damping; a law of the group damping, default LawDampingRayleigh()

        thermalExpansion: the law of the group thermalExpansion; with its defaults the material has no thermal strain; a law of the group thermalExpansion, default LawThermalExpansion()

        plasticity: the law of the group plasticity; with its defaults the material is elastic; a law of the group plasticity, default LawPlasticityJ2()

        viscoelasticity: the law of the group viscoelasticity; with its defaults the material is elastic; a law of the group viscoelasticity, default LawViscoelasticMaxwell()

        thermalConduction: the law of the group thermalConduction; with its defaults the material conducts no heat; a law of the group thermalConduction, default LawThermalConduction()

        thermalCapacity: the law of the group thermalCapacity; with its defaults the material has no heat capacity; a law of the group thermalCapacity, default LawThermalCapacity()

    Notes:
        The solid law is active if youngsModulus is not zero.

    """
    class parameterIDs: #the IDs of the parameters, for Get/SetMaterialParameter; a class per group with the ID of the whole group, group, and those of its parameters
        (name, density, youngsModulus, poissonsRatio,) = range(142336, 142340)
        class damping:
            (group, alpha, beta,) = range(142340, 142343)
        class thermalExpansion:
            (group, coefficient, referenceTemperature,) = range(142343, 142346)
        class plasticity:
            (group, yieldStress, hardeningModulus,) = range(142346, 142349)
        class viscoelasticity:
            (group, shearModuli, relaxationTimes,) = range(142349, 142352)
        class thermalConduction:
            (group, conductivity,) = range(142352, 142354)
        class thermalCapacity:
            (group, specificHeat,) = range(142354, 142356)

    def __init__(self, name = '', density = 0., youngsModulus = 0., poissonsRatio = 0., damping = None, thermalExpansion = None, plasticity = None, viscoelasticity = None, thermalConduction = None, thermalCapacity = None):
        self.name = name
        self.density = density
        self.youngsModulus = youngsModulus
        self.poissonsRatio = poissonsRatio
        self.damping = LawDampingRayleigh() if damping is None else damping
        self.thermalExpansion = LawThermalExpansion() if thermalExpansion is None else thermalExpansion
        self.plasticity = LawPlasticityJ2() if plasticity is None else plasticity
        self.viscoelasticity = LawViscoelasticMaxwell() if viscoelasticity is None else viscoelasticity
        self.thermalConduction = LawThermalConduction() if thermalConduction is None else thermalConduction
        self.thermalCapacity = LawThermalCapacity() if thermalCapacity is None else thermalCapacity

    def __iter__(self):
        yield 'materialType', 'SolidBasic'
        yield 'name', self.name
        yield 'density', self.density
        yield 'youngsModulus', self.youngsModulus
        yield 'poissonsRatio', self.poissonsRatio
        yield 'damping', dict(self.damping)
        yield 'thermalExpansion', dict(self.thermalExpansion)
        yield 'plasticity', dict(self.plasticity)
        yield 'viscoelasticity', dict(self.viscoelasticity)
        yield 'thermalConduction', dict(self.thermalConduction)
        yield 'thermalCapacity', dict(self.thermalCapacity)

    def __repr__(self):
        return str(dict(self))

class MaterialSolidNeoHooke:
    r"""A compressible Neo-Hookean hyperelastic solid, given by Young's modulus and Poisson's ratio of its small-strain limit.
    
    Args:
        name: the material's unique name; empty gives 'material' followed by its number

        density: [SI:kg/m^3] mass density in the reference configuration

        youngsModulus: [SI:N/m^2] Young's modulus of the small-strain limit

        poissonsRatio: Poisson's ratio of the small-strain limit, :math:`-1 < \nu < 0.5`

        damping: the law of the damping group; with its defaults the material has no damping; a law of the group damping, default LawDampingRayleigh()

        thermalExpansion: the law of the group thermalExpansion; with its defaults the material has no thermal strain; a law of the group thermalExpansion, default LawThermalExpansion()

        plasticity: the law of the group plasticity; with its defaults the material is elastic; a law of the group plasticity, default LawPlasticityJ2()

        viscoelasticity: the law of the group viscoelasticity; with its defaults the material is elastic; a law of the group viscoelasticity, default LawViscoelasticMaxwell()

        thermalConduction: the law of the group thermalConduction; with its defaults the material conducts no heat; a law of the group thermalConduction, default LawThermalConduction()

        thermalCapacity: the law of the group thermalCapacity; with its defaults the material has no heat capacity; a law of the group thermalCapacity, default LawThermalCapacity()

    Notes:
        The solid law is active if youngsModulus is not zero.

    """
    class parameterIDs: #the IDs of the parameters, for Get/SetMaterialParameter; a class per group with the ID of the whole group, group, and those of its parameters
        (name, density, youngsModulus, poissonsRatio,) = range(143360, 143364)
        class damping:
            (group, alpha, beta,) = range(143364, 143367)
        class thermalExpansion:
            (group, coefficient, referenceTemperature,) = range(143367, 143370)
        class plasticity:
            (group, yieldStress, hardeningModulus,) = range(143370, 143373)
        class viscoelasticity:
            (group, shearModuli, relaxationTimes,) = range(143373, 143376)
        class thermalConduction:
            (group, conductivity,) = range(143376, 143378)
        class thermalCapacity:
            (group, specificHeat,) = range(143378, 143380)

    def __init__(self, name = '', density = 0., youngsModulus = 0., poissonsRatio = 0., damping = None, thermalExpansion = None, plasticity = None, viscoelasticity = None, thermalConduction = None, thermalCapacity = None):
        self.name = name
        self.density = density
        self.youngsModulus = youngsModulus
        self.poissonsRatio = poissonsRatio
        self.damping = LawDampingRayleigh() if damping is None else damping
        self.thermalExpansion = LawThermalExpansion() if thermalExpansion is None else thermalExpansion
        self.plasticity = LawPlasticityJ2() if plasticity is None else plasticity
        self.viscoelasticity = LawViscoelasticMaxwell() if viscoelasticity is None else viscoelasticity
        self.thermalConduction = LawThermalConduction() if thermalConduction is None else thermalConduction
        self.thermalCapacity = LawThermalCapacity() if thermalCapacity is None else thermalCapacity

    def __iter__(self):
        yield 'materialType', 'SolidNeoHooke'
        yield 'name', self.name
        yield 'density', self.density
        yield 'youngsModulus', self.youngsModulus
        yield 'poissonsRatio', self.poissonsRatio
        yield 'damping', dict(self.damping)
        yield 'thermalExpansion', dict(self.thermalExpansion)
        yield 'plasticity', dict(self.plasticity)
        yield 'viscoelasticity', dict(self.viscoelasticity)
        yield 'thermalConduction', dict(self.thermalConduction)
        yield 'thermalCapacity', dict(self.thermalCapacity)

    def __repr__(self):
        return str(dict(self))

class MaterialSolidMooneyRivlin:
    """A compressible Mooney-Rivlin hyperelastic solid, given by its two constants and the bulk modulus.
    
    Args:
        name: the material's unique name; empty gives 'material' followed by its number

        density: [SI:kg/m^3] mass density in the reference configuration

        c10: [SI:N/m^2] first Mooney-Rivlin constant

        c01: [SI:N/m^2] second Mooney-Rivlin constant

        bulkModulus: [SI:N/m^2] bulk modulus of the volumetric part

        damping: the law of the damping group; with its defaults the material has no damping; a law of the group damping, default LawDampingRayleigh()

        thermalExpansion: the law of the group thermalExpansion; with its defaults the material has no thermal strain; a law of the group thermalExpansion, default LawThermalExpansion()

        plasticity: the law of the group plasticity; with its defaults the material is elastic; a law of the group plasticity, default LawPlasticityJ2()

        viscoelasticity: the law of the group viscoelasticity; with its defaults the material is elastic; a law of the group viscoelasticity, default LawViscoelasticMaxwell()

        thermalConduction: the law of the group thermalConduction; with its defaults the material conducts no heat; a law of the group thermalConduction, default LawThermalConduction()

        thermalCapacity: the law of the group thermalCapacity; with its defaults the material has no heat capacity; a law of the group thermalCapacity, default LawThermalCapacity()

    Notes:
        The solid law is active if c10 or c01 is not zero.

    """
    class parameterIDs: #the IDs of the parameters, for Get/SetMaterialParameter; a class per group with the ID of the whole group, group, and those of its parameters
        (name, density, c10, c01, bulkModulus,) = range(144384, 144389)
        class damping:
            (group, alpha, beta,) = range(144389, 144392)
        class thermalExpansion:
            (group, coefficient, referenceTemperature,) = range(144392, 144395)
        class plasticity:
            (group, yieldStress, hardeningModulus,) = range(144395, 144398)
        class viscoelasticity:
            (group, shearModuli, relaxationTimes,) = range(144398, 144401)
        class thermalConduction:
            (group, conductivity,) = range(144401, 144403)
        class thermalCapacity:
            (group, specificHeat,) = range(144403, 144405)

    def __init__(self, name = '', density = 0., c10 = 0., c01 = 0., bulkModulus = 0., damping = None, thermalExpansion = None, plasticity = None, viscoelasticity = None, thermalConduction = None, thermalCapacity = None):
        self.name = name
        self.density = density
        self.c10 = c10
        self.c01 = c01
        self.bulkModulus = bulkModulus
        self.damping = LawDampingRayleigh() if damping is None else damping
        self.thermalExpansion = LawThermalExpansion() if thermalExpansion is None else thermalExpansion
        self.plasticity = LawPlasticityJ2() if plasticity is None else plasticity
        self.viscoelasticity = LawViscoelasticMaxwell() if viscoelasticity is None else viscoelasticity
        self.thermalConduction = LawThermalConduction() if thermalConduction is None else thermalConduction
        self.thermalCapacity = LawThermalCapacity() if thermalCapacity is None else thermalCapacity

    def __iter__(self):
        yield 'materialType', 'SolidMooneyRivlin'
        yield 'name', self.name
        yield 'density', self.density
        yield 'c10', self.c10
        yield 'c01', self.c01
        yield 'bulkModulus', self.bulkModulus
        yield 'damping', dict(self.damping)
        yield 'thermalExpansion', dict(self.thermalExpansion)
        yield 'plasticity', dict(self.plasticity)
        yield 'viscoelasticity', dict(self.viscoelasticity)
        yield 'thermalConduction', dict(self.thermalConduction)
        yield 'thermalCapacity', dict(self.thermalCapacity)

    def __repr__(self):
        return str(dict(self))

class MaterialSolidUser:
    """A solid whose second Piola-Kirchhoff stress is a user function of the strain and the strain rate, evaluated at each integration point; symbolic, or a Python function.
    
    Args:
        name: the material's unique name; empty gives 'material' followed by its number

        density: [SI:kg/m^3] mass density in the reference configuration

        stressUserFunction: the user function of the stress, a Python function or an exudyn.symbolic.UserFunction; 0: none

        postNewtonUserFunction: the user function of the switches of the history after a converged Newton solve, a Python function or an exudyn.symbolic.UserFunction; 0: none; needs numberOfHistoryVariables > 0

        userParameters: the parameters of the law, the argument parameters of the stressUserFunction

        numberOfHistoryVariables: the number of history variables per integration point, at most 48; the stressUserFunction returns their update after the stress, the elements keep them in their data nodes

        damping: the law of the damping group; with its defaults the material has no damping; a law of the group damping, default LawDampingRayleigh()

        thermalExpansion: the law of the group thermalExpansion; with its defaults the material has no thermal strain; a law of the group thermalExpansion, default LawThermalExpansion()

        plasticity: the law of the group plasticity; with its defaults the material is elastic; a law of the group plasticity, default LawPlasticityJ2()

        viscoelasticity: the law of the group viscoelasticity; with its defaults the material is elastic; a law of the group viscoelasticity, default LawViscoelasticMaxwell()

        thermalConduction: the law of the group thermalConduction; with its defaults the material conducts no heat; a law of the group thermalConduction, default LawThermalConduction()

        thermalCapacity: the law of the group thermalCapacity; with its defaults the material has no heat capacity; a law of the group thermalCapacity, default LawThermalCapacity()

    Notes:
        The solid law is active if stressUserFunction is not zero.

    """
    class parameterIDs: #the IDs of the parameters, for Get/SetMaterialParameter; a class per group with the ID of the whole group, group, and those of its parameters
        (name, density, stressUserFunction, postNewtonUserFunction, userParameters, numberOfHistoryVariables,) = range(145408, 145414)
        class damping:
            (group, alpha, beta,) = range(145414, 145417)
        class thermalExpansion:
            (group, coefficient, referenceTemperature,) = range(145417, 145420)
        class plasticity:
            (group, yieldStress, hardeningModulus,) = range(145420, 145423)
        class viscoelasticity:
            (group, shearModuli, relaxationTimes,) = range(145423, 145426)
        class thermalConduction:
            (group, conductivity,) = range(145426, 145428)
        class thermalCapacity:
            (group, specificHeat,) = range(145428, 145430)

    def __init__(self, name = '', density = 0., stressUserFunction = 0, postNewtonUserFunction = 0, userParameters = [], numberOfHistoryVariables = 0, damping = None, thermalExpansion = None, plasticity = None, viscoelasticity = None, thermalConduction = None, thermalCapacity = None):
        self.name = name
        self.density = density
        self.stressUserFunction = stressUserFunction
        self.postNewtonUserFunction = postNewtonUserFunction
        self.userParameters = userParameters
        self.numberOfHistoryVariables = numberOfHistoryVariables
        self.damping = LawDampingRayleigh() if damping is None else damping
        self.thermalExpansion = LawThermalExpansion() if thermalExpansion is None else thermalExpansion
        self.plasticity = LawPlasticityJ2() if plasticity is None else plasticity
        self.viscoelasticity = LawViscoelasticMaxwell() if viscoelasticity is None else viscoelasticity
        self.thermalConduction = LawThermalConduction() if thermalConduction is None else thermalConduction
        self.thermalCapacity = LawThermalCapacity() if thermalCapacity is None else thermalCapacity

    def __iter__(self):
        yield 'materialType', 'SolidUser'
        yield 'name', self.name
        yield 'density', self.density
        yield 'stressUserFunction', self.stressUserFunction
        yield 'postNewtonUserFunction', self.postNewtonUserFunction
        yield 'userParameters', self.userParameters
        yield 'numberOfHistoryVariables', self.numberOfHistoryVariables
        yield 'damping', dict(self.damping)
        yield 'thermalExpansion', dict(self.thermalExpansion)
        yield 'plasticity', dict(self.plasticity)
        yield 'viscoelasticity', dict(self.viscoelasticity)
        yield 'thermalConduction', dict(self.thermalConduction)
        yield 'thermalCapacity', dict(self.thermalCapacity)

    def __repr__(self):
        return str(dict(self))

