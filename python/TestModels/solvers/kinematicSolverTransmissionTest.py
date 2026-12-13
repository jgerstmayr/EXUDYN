#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The transmission ratios of mbs.SolveKinematic (argument drives): the velocity of an output per unit rate of
#           a drive. A planar slider-crank driven by a CoordinateConstraint on the crank angle: the ratio of the slider
#           velocity (marker output and sensor) to the crank speed against the closed form, NaN for the position; a
#           planar two-link arm with two drives on the absolute link angles: the columns of the Jacobian of the tip
#           and the angular velocity of the second link; a rigid body in 3D driven about z by a GenericJoint
#           (component 5).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-07
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.cMath as cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)
OVT = exu.OutputVariableType

checks = []
def Settings(endTime, numberOfSteps):
    settings = exu.SimulationSettings()
    settings.kinematicSolver.endTime = endTime
    settings.kinematicSolver.numberOfSteps = numberOfSteps
    settings.kinematicSolver.verboseMode = 0
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    return settings

def Link2D(mbs, start, length, angle, color):
    """a link of a planar mechanism from the point start at the angle; the body and its markers at both ends"""
    (c, s) = (cMath.cos(angle), cMath.sin(angle))
    nLink = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[start[0] + 0.5*length*c, start[1] + 0.5*length*s, angle]))
    oLink = mbs.AddObject(ObjectRigidBody2D(nodeNumber=nLink, mass=1, inertia=length**2/12, visualization=VObjectRigidBody2D(
        graphicsData=[graphics.Brick(size=[length, 0.04, 0.04], color=color)])))
    markers = [mbs.AddMarker(MarkerBodyPosition(bodyNumber=oLink, localPosition=[x, 0, 0])) for x in [-0.5*length, 0.5*length]]
    return nLink, oLink, markers

def AngleDrive(mbs, node, Angle, name):
    """a CoordinateConstraint that prescribes the rotation of a planar node relative to its reference"""
    nGround = mbs.AddNode(NodePointGround())
    return mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0)),
                                                             mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=2))],
                                              offsetUserFunction=lambda mbs, t, itemNumber, offset: Angle(t), name=name,
                                              visualization=VCoordinateConstraint(show=False)))

#slider-crank: crank r, rod L, the crank angle omega*t; the slider velocity per crank speed is dx/dphi
(r, L, omega) = (0.2, 0.6, 2.)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsData=[graphics.CheckerBoard(point=[0.4, 0, -0.05], size=1.4, nTiles=7)])))
mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround))
nCrank, oCrank, mCrank = Link2D(mbs, [0, 0], r, 0, graphics.color.red)
nRod, oRod, mRod = Link2D(mbs, [r, 0], L, 0, graphics.color.steelblue)
nSlider = mbs.AddNode(NodePoint2D(referenceCoordinates=[r + L, 0]))
mbs.AddObject(MassPoint2D(nodeNumber=nSlider, mass=0.5, visualization=VMassPoint2D(graphicsData=[
    graphics.Brick(size=[0.1, 0.06, 0.05], color=graphics.color.grey)])))
mSlider = mbs.AddMarker(MarkerNodePosition(nodeNumber=nSlider, name='slider'))
for markers in [[mGround, mCrank[0]], [mCrank[1], mRod[0]], [mRod[1], mSlider]]:
    mbs.AddObject(RevoluteJoint2D(markerNumbers=markers, visualization=VRevoluteJoint2D(drawSize=0.03)))
nGround = mbs.AddNode(NodePointGround())
mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0)),
                                                  mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nSlider, coordinate=1))]))
oDrive = AngleDrive(mbs, nCrank, lambda t: omega*t, 'crankDrive')
sVelocity = mbs.AddSensor(SensorNode(nodeNumber=nSlider, outputVariableType=OVT.Velocity, name='sliderVelocity'))
mbs.Assemble()
result = mbs.SolveKinematic(Settings(np.pi/omega, 36), drives=[oDrive],
                            outputs=[{'marker': mSlider, 'variableType': OVT.Velocity, 'components': [0, 1]},
                                     {'marker': mSlider, 'variableType': OVT.Position, 'components': [0]},
                                     sVelocity])
phi = omega*result['time']
s = cMath.sqrt(L**2 - (r*cMath.sin(phi))**2)
x_phi = -r*cMath.sin(phi) - r**2*cMath.sin(phi)*cMath.cos(phi)/s
ratios = result['transmissionRatios']
errors = [np.max(abs(ratios[:, 0, 0] - x_phi)), np.max(abs(ratios[:, 1, 0])), np.max(abs(ratios[:, 3, 0] - x_phi)),
          np.max(abs(ratios[:, 0, 0]*omega - result['outputs'][:, 0]))]
exu.Print('slider-crank: drives', result['driveNames'], ', shape', ratios.shape, ', errors (ratio, y, sensor, velocity)', errors)
checks += [ratios.shape == (37, 6, 1), result['driveNames'] == ['crankDrive'], bool(np.all(np.isnan(ratios[:, 2, 0]))),
           max(errors) < 1e-8]
if not testIsActive:
    mbs.SolutionViewer()

#two-link arm, both absolute link angles driven: the tip velocity per rate of drive k is the column k of the Jacobian
(l1, l2) = (0.5, 0.4)
Angle1 = lambda t: 0.3 + 0.5*t
Angle2 = lambda t: 1.0 - 0.8*t
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsData=[graphics.CheckerBoard(point=[0, 0.3, -0.05], size=2, nTiles=10)])))
n1, o1, m1 = Link2D(mbs, [0, 0], l1, Angle1(0), graphics.color.red)
n2, o2, m2 = Link2D(mbs, [l1*cMath.cos(Angle1(0)), l1*cMath.sin(Angle1(0))], l2, Angle2(0), graphics.color.steelblue)
mbs.AddObject(RevoluteJoint2D(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround)), m1[0]], visualization=VRevoluteJoint2D(drawSize=0.03)))
mbs.AddObject(RevoluteJoint2D(markerNumbers=[m1[1], m2[0]], visualization=VRevoluteJoint2D(drawSize=0.03)))
drives = [AngleDrive(mbs, n1, lambda t: Angle1(t) - Angle1(0), 'joint1'), AngleDrive(mbs, n2, lambda t: Angle2(t) - Angle2(0), 'joint2')]
mLink2 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=o2, name='link2'))
mbs.Assemble()
result = mbs.SolveKinematic(Settings(1, 10), drives=drives,
                            outputs=[{'marker': m2[1], 'variableType': OVT.Velocity, 'components': [0, 1], 'name': 'tip'},
                                     {'marker': mLink2, 'variableType': OVT.AngularVelocity, 'components': [2]}])
(t, ratios) = (result['time'], result['transmissionRatios'])
jacobian = np.zeros((len(t), 3, 2))
jacobian[:, 0:2, 0] = l1*np.array([-cMath.sin(Angle1(t)), cMath.cos(Angle1(t))]).T
jacobian[:, 0:2, 1] = l2*np.array([-cMath.sin(Angle2(t)), cMath.cos(Angle2(t))]).T
jacobian[:, 2, 1] = 1
armError = np.max(abs(ratios - jacobian))
exu.Print('two-link arm: drives', result['driveNames'], ', channels', result['outputNames'], ', error', armError)
checks += [ratios.shape == (11, 3, 2), result['driveNames'] == ['joint1', 'joint2'], armError < 1e-8]

#a rigid body in 3D on a GenericJoint whose rotation about z is prescribed (component 5 of its algebraic equations)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
body = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.5, 0.05, 0.05]), referencePosition=[0.25, 0, 0],
                           graphicsDataList=[graphics.Brick(size=[0.5, 0.05, 0.05], color=graphics.color.orange)])
oJoint = mbs.AddObject(GenericJoint(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)),
                                                   mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localHT=exu.HT(translation=[-0.25, 0, 0])))],
                                    constrainedAxes=[1, 1, 1, 1, 1, 1], name='spindle',
                                    offsetUserFunction=lambda mbs, t, itemNumber, offset: [0, 0, 0, 0, 0, 1.5*t],
                                    visualization=VGenericJoint(axesRadius=0.01, axesLength=0.05)))
mTip = mbs.AddMarker(MarkerBodyPosition(bodyNumber=body, localPosition=[0.25, 0, 0]))
mbs.Assemble()
result = mbs.SolveKinematic(Settings(1, 10), drives=[{'constraint': oJoint, 'component': 5}],
                            outputs=[{'marker': mTip, 'variableType': OVT.Velocity}])
angle = 1.5*result['time']
expected = np.array([-0.5*cMath.sin(angle), 0.5*cMath.cos(angle), 0*angle]).T
spindleError = np.max(abs(result['transmissionRatios'][:, :, 0] - expected))
exu.Print('GenericJoint drive: drives', result['driveNames'], ', error', spindleError)
checks += [result['driveNames'] == ['spindle.5'], spindleError < 1e-8]
message = ''
try:
    mbs.SolveKinematic(Settings(1, 10), drives=[{'constraint': oJoint, 'component': 6}])
except ValueError as error:
    message = str(error)
checks += ['no algebraic equation 6' in message]

failed = len(checks) - sum(checks)
exu.Print('failed checks:', failed, checks)
testResult = failed
exu.Print('solution of kinematicSolverTransmissionTest=', testResult)
exu.sys['testResult'] = testResult
