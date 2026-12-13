#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  JointAxisFeatures, the argument axisFeatures of CreateRevoluteJoint, CreatePrismaticJoint and
#           CreateGenericJoint: the spring-damper, the PD servo with its set value in the offset, the limits with an
#           impact model, the backlash, the friction and the servo constraint of a joint axis. Each model is built
#           twice, with axisFeatures and by hand with the joint coordinate marker, a ground coordinate and the
#           connectors, and the two give the same motion bit for bit; the added items are found by their names and
#           in createInfo. A limit on one side; the two angles of a universal joint against the rotation of the joint;
#           AddJointAxisFeatures on a joint built without them. The invalid combinations and fields are refused with
#           an error naming the argument. The result is the sum of the final joint coordinates plus the number of
#           refusals, with the differences amplified.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-04
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn import cMath
from exudyn.utilities import * #includes itemInterface, rigidBodyUtilities and JointAxisFeatures
import exudyn.graphics as graphics
from exudyn.misc.mainSystemExtensions import AddJointAxisFeatures
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

errors = 0
def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('createJointAxisFeaturesTest failed:', text)

def UFangle(mbs, t, itemNumber, offset): #the set value of a servo constraint
    return 0.4*(1 - cMath.cos(2*np.pi*t))
def UFangle_t(mbs, t, itemNumber, offset):
    return 0.8*np.pi*cMath.sin(2*np.pi*t)

#the PD servo: its set value is the offset of the connector, set in a PreStepUserFunction
def PreStepPD(mbs, t, connector):
    mbs.SetObjectParameter(connector, 'offset', 0.3*cMath.sin(3*t))
    mbs.SetObjectParameter(connector, 'velocityOffset', 0.9*cMath.cos(3*t))
    return True

#the joint types: (Create function, its arguments, the axis of the joint frame, the free rotation)
joints = {'revolute': ('CreateRevoluteJoint', {'axis': [0, 1, 1]}, 5),
          'prismatic': ('CreatePrismaticJoint', {'axis': [1, -1, 0]}, 0),
          'genericRotation': ('CreateGenericJoint', {'constrainedAxes': [1,1,1, 1,0,1], 'rotationMatrixAxes': RotationMatrixX(0.3)}, 4),
          'genericTranslation': ('CreateGenericJoint', {'constrainedAxes': [1,0,1, 1,1,1], 'rotationMatrixAxes': RotationMatrixZ(0.2)}, 1),
          }

#the features of the cases: (joint, features, PD servo by the offset)
cases = [('revolute', dict(stiffness=20, damping=0.5, limitsLower=-0.3, limitsUpper=0.25, limitsStiffness=1e4,
                           impactModel=exu.ContactImpactModel.GonthierCarvalhoMartins, restitutionCoefficient=0.6), False),
         ('revolute', dict(stiffness=200, damping=5, backlash=0.05, backlashStiffness=2e3, backlashDamping=2,
                           dynamicFriction=0.5, staticFriction=0.2, stickingStiffness=1e4, stickingDamping=10), True),
         ('revolute', dict(servoOffsetUserFunction=UFangle, servoOffsetUserFunction_t=UFangle_t, viscousFriction=0.3,
                           dynamicFriction=0.2, frictionProportionalZone=0.01), False),
         ('prismatic', dict(stiffness=50, damping=2, limitsLower=-0.05, limitsUpper=0.02, limitsStiffness=1e5, limitsDamping=20,
                            dynamicFriction=1, stickingStiffness=1e5), False),
         ('genericRotation', dict(damping=0.2, backlash=0.1, backlashStiffness=1e3,
                                  impactModel=exu.ContactImpactModel.HuntCrossley, restitutionCoefficient=0.9), True),
         ('genericTranslation', dict(stiffness=100, damping=1, limitsLower=-0.02, limitsUpper=0.03, limitsStiffness=1e5), False),
         ('revolute', dict(stiffness=20, damping=0.5, limitsUpper=0.1, limitsStiffness=1e4, limitsDamping=10), False), #a limit on one side
         ]

#the data node size of the connector of the hand-built model, as the item description says
def DataSize(f):
    stops = 'limitsLower' in f or 'limitsUpper' in f or f.get('backlash', 0) != 0
    if stops and int(f.get('impactModel', 0)) != 0: return 6
    if f.get('backlash', 0) != 0: return 4
    bristle = f.get('frictionProportionalZone', 0) == 0 and (f.get('dynamicFriction', 0) != 0 or f.get('staticFriction', 0) != 0)
    return 3 if (stops or bristle) else 0

def BuildAndSolve(jointName, features, usePD, useAxisFeatures):
    (createName, jointArgs, axisIndex) = joints[jointName]
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround()
    pBody = [0.4, -0.2, 0.1]
    oBody = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.4, 0.1, 0.1]), referencePosition=pBody,
                                referenceRotationMatrix=RotationMatrixY(0.4), gravity=[0, -9.81, 0],
                                graphicsDataList=[graphics.Brick(size=[0.4, 0.1, 0.1], color=graphics.color.steelblue)])
    args = dict(name='joint', itemNumbers=[oGround, oBody], position=[0, 0, 0], **jointArgs)
    if useAxisFeatures:
        axis = JointAxisFeatures(**features)
        getattr(mbs, createName)(**args, axisFeatures=(axis if createName != 'CreateGenericJoint' else {axisIndex: axis}))
        suffix = str(axisIndex) if createName == 'CreateGenericJoint' else ''
        mAxis = mbs.GetMarkerNumber('AxisCoordinate' + suffix + ':joint')
        oConnector = mbs.GetObjectNumber('AxisConnector' + suffix + ':joint')
        Check(int(mAxis) >= 0, jointName + ': the joint coordinate is found by its name')
        Check(mbs.GetObjectNumber('joint').createInfo['axisMarkerNumber' + suffix] == mAxis, jointName + ': the joint coordinate in createInfo')
        Check(int(mbs.GetMarkerNumber('JointAxisGroundCoordinate')) >= 0, jointName + ': the ground coordinate is found by its name')
    else: #by hand: the joint, its coordinate from the frames of its markers, the connector and the servo
        getattr(mbs, createName)(**args)
        HT0 = exu.HT(mbs.GetMarker(mbs.GetMarkerNumber('Marker0:joint'))['localHT'])
        HT1 = exu.HT(mbs.GetMarker(mbs.GetMarkerNumber('Marker1:joint'))['localHT'])
        e = [0., 0., 0.]
        e[axisIndex % 3] = 1.
        if axisIndex >= 3:
            nAngle = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=1, initialCoordinates=[0.]))
            mAxis = mbs.AddMarker(MarkerBodiesRelativeRotationCoordinate(bodyNumbers=[oGround, oBody],
                                  localPosition0=list(HT0.translation), localPosition1=list(HT1.translation), axis0=e,
                                  localRotation0=HT0.rotation, localRotation1=HT1.rotation, nodeNumber=nAngle))
        else:
            R0 = HT0.rotation
            mAxis = mbs.AddMarker(MarkerBodiesRelativeTranslationCoordinate(bodyNumbers=[oGround, oBody],
                                  localPosition0=list(HT0.translation), localPosition1=list(HT1.translation),
                                  axis0=[R0[i][0]*e[0] + R0[i][1]*e[1] + R0[i][2]*e[2] for i in range(3)]))
        nGround = mbs.AddNode(NodePointGround(visualization=VNodePointGround(show=False)))
        mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
        f = features
        oConnector = -1
        hasLimits = 'limitsLower' in f or 'limitsUpper' in f
        if any(f.get(name, 0) != 0 for name in ['stiffness', 'damping', 'backlash', 'dynamicFriction', 'staticFriction', 'viscousFriction']) or hasLimits:
            nData = DataSize(f)
            connectorArgs = dict(stiffness=f.get('stiffness', 0), damping=f.get('damping', 0),
                                 dynamicFrictionForce=f.get('dynamicFriction', 0), staticFrictionOffsetForce=f.get('staticFriction', 0),
                                 viscousFrictionFactor=f.get('viscousFriction', 0), frictionProportionalZone=f.get('frictionProportionalZone', 0),
                                 stickingStiffness=f.get('stickingStiffness', 0), stickingDamping=f.get('stickingDamping', 0),
                                 backlash=f.get('backlash', 0), backlashStiffness=f.get('backlashStiffness', 0),
                                 backlashDamping=f.get('backlashDamping', 0), impactModel=f.get('impactModel', 0),
                                 restitutionCoefficient=f.get('restitutionCoefficient', 1))
            if hasLimits: #a missing side is the largest number of Exudyn's Real
                connectorArgs.update(useLimitStops=True, limitStopsLower=f.get('limitsLower', -cMath.maxFloat),
                                     limitStopsUpper=f.get('limitsUpper', cMath.maxFloat),
                                     limitStopsStiffness=f.get('limitsStiffness', 0), limitStopsDamping=f.get('limitsDamping', 0))
            if nData != 0:
                connectorArgs['nodeNumber'] = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=nData, initialCoordinates=[0.]*nData))
            oConnector = mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mGround, mAxis], **connectorArgs,
                                       visualization=VObjectConnectorCoordinateSpringDamperExt(show=False)))
        if 'servoOffsetUserFunction' in f:
            mbs.AddObject(ObjectConnectorCoordinate(markerNumbers=[mGround, mAxis], offsetUserFunction=f['servoOffsetUserFunction'],
                                                    offsetUserFunction_t=f.get('servoOffsetUserFunction_t', 0),
                                                    visualization=VObjectConnectorCoordinate(show=False)))
    if usePD:
        mbs.SetPreStepUserFunction(lambda mbs, t: PreStepPD(mbs, t, oConnector))
    sAxis = mbs.AddSensor(SensorMarker(markerNumber=mAxis, outputVariableType=exu.OutputVariableType.Coordinates, storeInternal=True))
    mbs.Assemble()

    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = 500
    simulationSettings.timeIntegration.endTime = 0.5
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = False
    mbs.SolveDynamic(simulationSettings)
    q = mbs.systemData.GetODE2Coordinates()
    return (np.array(q), mbs.GetSensorStoredData(sAxis), mbs.systemData.NumberOfObjects())

testResult = 0
for (jointName, features, usePD) in cases:
    (qFeatures, axisFeatures, nObjects) = BuildAndSolve(jointName, features, usePD, True)
    (qHand, axisHand, nObjectsHand) = BuildAndSolve(jointName, features, usePD, False)
    difference = np.max(np.abs(qFeatures - qHand)) + np.max(np.abs(axisFeatures - axisHand))
    exu.Print(jointName, 'axis coordinate', axisFeatures[-1, 1], 'range', np.min(axisFeatures[:, 1]), np.max(axisFeatures[:, 1]),
              ', difference to the hand-built model', difference)
    Check(nObjects == nObjectsHand, jointName + ': the same number of objects')
    testResult += axisFeatures[-1, 1] + 1e6*difference

#the limits act: the first revolute case stays within its limits up to the penetration
(q, axisData, n) = BuildAndSolve(*cases[0][0:2], False, True)
Check(np.min(axisData[:, 1]) > -0.32 and np.max(axisData[:, 1]) < 0.26, 'the limits hold the revolute joint')
(q, axisData, n) = BuildAndSolve(*cases[-1][0:2], False, True)
Check(np.max(axisData[:, 1]) < 0.11 and np.min(axisData[:, 1]) < -0.2, 'the limit on one side holds only that side')

#a viscous friction alone acts as the damping
(q, axisViscous, n) = BuildAndSolve('revolute', dict(viscousFriction=2), False, True)
(q, axisDamping, n) = BuildAndSolve('revolute', dict(damping=2), False, True)
Check(np.max(np.abs(axisViscous - axisDamping)) < 1e-12 and abs(axisViscous[-1, 1]) > 0.1, 'viscousFriction alone is a damping')
testResult += axisViscous[-1, 1]

#a universal joint: the first free angle turns with body 0, the second with body 1; both are the rotation of the joint
def UniversalJoint(useAxisFeatures):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround()
    omega = np.array([3*cMath.cos(0.2), 2, -3*cMath.sin(0.2)]) #about the free axes, the x-axis of the joint frame and y
    oBody = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.1, 0.4, 0.1]), referencePosition=[0, -0.2, 0],
                                initialAngularVelocity=omega, initialVelocity=np.cross(omega, [0, -0.2, 0]), gravity=[0, -9.81, 0])
    features = {3: JointAxisFeatures(stiffness=5, damping=0.1), 4: JointAxisFeatures(stiffness=8, limitsUpper=0.03, limitsStiffness=1e3)}
    oJoint = mbs.CreateGenericJoint(name='universal', itemNumbers=[oGround, oBody], position=[0, 0, 0], constrainedAxes=[1,1,1, 0,0,1],
                                    rotationMatrixAxes=RotationMatrixY(0.2), axisFeatures=features if useAxisFeatures else None)
    if not useAxisFeatures: #the same items, added to the joint by the function of exudyn.misc
        HT0 = exu.HT(oJoint.createInfo.markerNumber0.localHT)
        HT1 = exu.HT(oJoint.createInfo.markerNumber1.localHT)
        for (axisIndex, rotationInFrame1) in [(3, False), (4, True)]:
            AddJointAxisFeatures(mbs, 'universal', [oGround, oBody], HT0.translation, HT1.translation, HT0.rotation, HT1.rotation,
                                 axisIndex, features[axisIndex], suffix=str(axisIndex), rotationInFrame1=rotationInFrame1)
    sensors = [mbs.AddSensor(SensorMarker(markerNumber=mbs.GetMarkerNumber('AxisCoordinate' + str(i) + ':universal'), storeInternal=True,
                                          outputVariableType=exu.OutputVariableType.Coordinates)) for i in [3, 4]]
    sRotation = mbs.AddSensor(SensorObject(objectNumber=oJoint, outputVariableType=exu.OutputVariableType.Rotation, storeInternal=True))
    mbs.Assemble()
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = 1000
    simulationSettings.timeIntegration.endTime = 1
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = False
    mbs.SolveDynamic(simulationSettings)
    return (mbs.GetSensorStoredData(sensors[0])[:, 1], mbs.GetSensorStoredData(sensors[1])[:, 1], mbs.GetSensorStoredData(sRotation))

(angle3, angle4, rotation) = UniversalJoint(True)
(angle3b, angle4b, rotationb) = UniversalJoint(False)
angleError = max(np.max(np.abs(angle3 - rotation[:, 1])), np.max(np.abs(angle4 - rotation[:, 2])))
exu.Print('universal joint: angles', angle3[-1], angle4[-1], 'range of the second', np.min(angle4), np.max(angle4),
          ', against the rotation of the joint', angleError)
Check(angleError < 1e-8, 'the angles of the universal joint are its rotations, up to the error of its constraints')
Check(np.max(angle4) < 0.04 and np.min(angle4) < -0.05 and np.max(np.abs(angle3)) > 0.3, 'the universal joint moves, the limit holds')
Check(np.array_equal(angle3, angle3b) and np.array_equal(angle4, angle4b), 'AddJointAxisFeatures gives the items of axisFeatures')
testResult += angle3[-1] + angle4[-1]

#without axisFeatures nothing is added
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
oBody = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.4, 0.1, 0.1]), referencePosition=[0.4, 0, 0])
nItems = (mbs.systemData.NumberOfObjects(), mbs.systemData.NumberOfMarkers(), mbs.systemData.NumberOfNodes())
mbs.CreateRevoluteJoint(itemNumbers=[oGround, oBody], position=[0, 0, 0], axis=[0, 0, 1])
Check((mbs.systemData.NumberOfObjects(), mbs.systemData.NumberOfMarkers(), mbs.systemData.NumberOfNodes())
      == (nItems[0] + 1, nItems[1] + 2, nItems[2]), 'no axis items without axisFeatures')

#the refusals: each raises and names the argument
mMarker = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oBody)) #not rigid
refusals = [('servoOffsetUserFunction', lambda: JointAxisFeatures(servoOffsetUserFunction=UFangle, limitsLower=-1, limitsUpper=1)),
            ('servoOffsetUserFunction', lambda: JointAxisFeatures(servoOffsetUserFunction=UFangle, backlash=0.1)),
            ('servoOffsetUserFunction_t', lambda: JointAxisFeatures(servoOffsetUserFunction_t=UFangle_t)),
            ('limitsLower', lambda: JointAxisFeatures(limitsLower='low')),
            ('limitsLower', lambda: JointAxisFeatures(limitsLower=1, limitsUpper=-1)),
            ('stiffness', lambda: JointAxisFeatures(stiffness='stiff')),
            ('limitsStiffness', lambda: JointAxisFeatures(limitsStiffness=-1)),
            ('restitutionCoefficient', lambda: JointAxisFeatures(restitutionCoefficient=0)),
            ('limitsStiffness', lambda: JointAxisFeatures(limitsUpper=1)),
            ('backlashStiffness', lambda: JointAxisFeatures(backlash=0.1)),
            ('stickingStiffness', lambda: JointAxisFeatures(dynamicFriction=1)),
            ('impactModel', lambda: JointAxisFeatures(impactModel=3)),
            ('axisFeatures', lambda: mbs.CreateRevoluteJoint(itemNumbers=[oGround, oBody], position=[0, 0, 0], axis=[0, 0, 1],
                                                            axisFeatures={5: JointAxisFeatures()})),
            ('features', lambda: AddJointAxisFeatures(mbs, 'refused', [oGround, mMarker], [0,0,0], [0,0,0], np.eye(3), np.eye(3), 5,
                                                      JointAxisFeatures(damping=1))),
            ('axisFeatures', lambda: mbs.CreateGenericJoint(itemNumbers=[oGround, oBody], position=[0, 0, 0],
                                                           constrainedAxes=[1,1,1, 1,1,0], axisFeatures={4: JointAxisFeatures()})),
            ('axisFeatures', lambda: mbs.CreateGenericJoint(itemNumbers=[oGround, oBody], position=[0, 0, 0],
                                                           constrainedAxes=[1,1,1, 0,0,0], axisFeatures={5: JointAxisFeatures()})),
            ('axisFeatures', lambda: mbs.CreateGenericJoint(itemNumbers=[oGround, oBody], position=[0, 0, 0],
                                                           constrainedAxes=[1,1,1, 1,1,0], axisFeatures=JointAxisFeatures())),
            ]
nBefore = mbs.systemData.NumberOfObjects()
numberOfRefusals = 0
for (argument, Call) in refusals:
    try:
        Call()
        Check(False, 'no error for ' + argument)
    except (TypeError, ValueError) as e:
        numberOfRefusals += 1
        Check(argument in str(e), 'the error names ' + argument + ': ' + str(e))
Check(mbs.systemData.NumberOfObjects() == nBefore, 'a refused joint adds no object')

exu.Print('number of refusals', numberOfRefusals, ', failed checks:', errors)
testResult += numberOfRefusals + 1000*errors
exu.Print('solution of createJointAxisFeaturesTest=', testResult)
exu.sys['testResult'] = testResult
