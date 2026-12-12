//AUTO: do not modify; written by tools/generators/itemHeaderEmitter.py
//the class name of each type number t of the parameter IDs (ID = 1024*t + number); 0 is no type
#ifndef ITEMPARAMETERTYPES__H
#define ITEMPARAMETERTYPES__H

static const char* const itemParameterTypeNames[] = {"",
    "NodePoint", "NodePoint2D", "NodeRigidBodyEP", "NodeRigidBodyRxyz", "NodeRigidBodyRotVecLG", "NodeRigidBody2D",
    "Node1D", "NodePoint2DSlope1", "NodePointSlope1", "NodePointSlope12", "NodePointSlope23", "NodeGenericODE2",
    "NodeGenericODE1", "NodeGenericAE", "NodeGenericData", "NodePointGround", "NodeUser", "ObjectGround",
    "ObjectMassPoint", "ObjectMassPoint2D", "ObjectMass1D", "ObjectRotationalMass1D", "ObjectRigidBody", "ObjectRigidBody2D",
    "ObjectGenericODE2", "ObjectGenericODE1", "ObjectGenericDAE", "ObjectUserBody", "ObjectKinematicTree", "ObjectFFRF",
    "ObjectFFRFreducedOrder", "ObjectANCFCable", "ObjectANCFCable2D", "ObjectALEANCFCable2D", "ObjectANCFBeam", "ObjectBeamGeometricallyExact2D",
    "ObjectBeamGeometricallyExact", "ObjectANCFThinPlate", "ObjectSolidTetrahedron", "ObjectSolidElement", "ObjectSolidFEM", "ObjectReducedSolidForces",
    "ObjectConnectorSpringDamper", "ObjectConnectorCartesianSpringDamper", "ObjectConnectorRigidBodySpringDamper", "ObjectConnectorInterfaceSpringDamper", "ObjectJointInterface", "ObjectConnectorLinearSpringDamper",
    "ObjectConnectorTorsionalSpringDamper", "ObjectConnectorCoordinateSpringDamper", "ObjectConnectorCoordinateSpringDamperExt", "ObjectConnectorGravity", "ObjectConnectorHydraulicActuatorSimple", "ObjectConnectorUser",
    "ObjectJointUser", "ObjectConnectorReevingSystemSprings", "ObjectConnectorDistance", "ObjectConnectorCoordinate", "ObjectConnectorCoordinateVector", "ObjectConnectorRollingDiscPenalty",
    "ObjectContactConvexRoll", "ObjectContactCoordinate", "ObjectContactCircleCable2D", "ObjectContactFrictionCircleCable2D", "ObjectContactSphereSphere", "ObjectContactSphereTorus",
    "ObjectContactSphereTriangle", "ObjectContactSphereCylinder", "ObjectContactSphereCurve", "ObjectContactSphereSurface", "ObjectContactCircleCurve", "ObjectContactCurveTriangle",
    "ObjectContactCurveSurface", "ObjectContactSurfaceSurface", "ObjectContactCurveCurve", "ObjectContactCylinderCylinder", "ObjectContactConeCone", "ObjectContactConeTriangle",
    "ObjectContactConvexConvex", "ObjectContactPrimitiveConvex", "ObjectContactCylinderTriangle", "ObjectJournalBearing", "ObjectContactCurveCircles", "ObjectJointGeneric",
    "ObjectJointRevoluteZ", "ObjectJointPrismaticX", "ObjectJointHelicalZ", "ObjectJointSpherical", "ObjectJointRollingDisc", "ObjectJointRevolute2D",
    "ObjectJointPrismatic2D", "ObjectJointCurve", "ObjectJointCurve2D", "ObjectJointSliding2D", "ObjectJointALEMoving2D", "MarkerBodyMass",
    "MarkerBodyPosition", "MarkerBodyRigid", "MarkerNodePosition", "MarkerNodeRigid", "MarkerNodeCoordinate", "MarkerNodeCoordinates",
    "MarkerNodeODE1Coordinate", "MarkerNodeRotationCoordinate", "MarkerBodiesRelativeTranslationCoordinate", "MarkerBodiesRelativeRotationCoordinate", "MarkerRelativeTranslationCoordinate", "MarkerRelativeRotationCoordinate",
    "MarkerSuperElementPosition", "MarkerSuperElementRigid", "MarkerSuperElementInterface", "MarkerKinematicTreeRigid", "MarkerObjectODE2Coordinates", "MarkerBodyCable2DShape",
    "MarkerBodyCable2DCoordinates", "MarkerBodyUser", "MarkerNodeUser", "MarkerRigidCurve", "MarkerRigidSurface", "MarkerShellSurface",
    "MarkerSuperElementSurface", "MarkerBeamCurve", "MarkerSuperElementCurve", "MarkerNodesSurface", "LoadForceVector", "LoadTorqueVector",
    "LoadMassProportional", "LoadCoordinate", "LoadDistributed", "LoadSurfacePressure", "SensorNode", "SensorObject",
    "SensorBody", "SensorSuperElement", "SensorKinematicTree", "SensorMarker", "SensorLoad", "SensorUserFunction",
    "MaterialSolidBasic", "MaterialSolidNeoHooke", "MaterialSolidMooneyRivlin", "MaterialSolidUser",
};
static const Index numberOfItemParameterTypes = 143;

#endif //ITEMPARAMETERTYPES__H
