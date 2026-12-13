#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The penalty rolling contacts with an inclined axis against a reference of another formulation, each pair
#           with the same body and initial state, side by side:
#           (A) a disc inclined by 20 degrees, spinning about its axis and rolling on a curve, with
#               ObjectConnectorRollingDiscPenalty (stiff contact, dry friction 1) against ObjectJointRollingDisc;
#           (B) ObjectContactConvexRoll with a spherical profile (the Taylor polynomial of sqrt(R^2-x^2) to x^8),
#               inclined by 22.5 degrees, against ObjectContactSphereTriangle on an infinite plane - for a sphere the
#               inclination does not change the contact: (B1) rolling with a spin about the vertical, (B2) sliding
#               until it rolls, compared while it slides and over the whole time; the velocity at the contact point
#               when it rolls is printed. The step of 1e-4 s matters for the convex roll: with 2e-4 s it keeps a slip
#               of about 5e-4 m/s after it starts to roll (the sphere 1e-5 m/s), and its path departs by 10 percent.
#           The result is the number of checks that pass plus the final velocities of the penalty disc and of the
#           rolling convex roll.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-29
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)

#two systems, A and B, each solved with its own steps
SC = exu.SystemContainer()
g = [0, 0, -9.81]
systems = [SC.AddSystem(), SC.AddSystem()]
grounds = [mbsi.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0.5, 0.5, -0.0005], size=3, nTiles=12)]) for mbsi in systems]
(mbs, oGround) = (systems[0], grounds[0])

def Body(position, A, velocity, angularVelocity, inertia, graphicsData):
    return mbs.CreateRigidBody(inertia=inertia, referencePosition=position, referenceRotationMatrix=A,
                               initialVelocity=velocity, initialAngularVelocity=angularVelocity, gravity=g,
                               graphicsDataList=graphicsData)

def Markers(body, groundPosition):
    return (mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=groundPosition))),
            mbs.AddMarker(MarkerBodyRigid(bodyNumber=body)))

#(A) the inclined disc: the contact point at the origin of its ground marker, the disc axis local x
r = 0.1
phi = 20/180*np.pi
Adisc = RotationMatrixY(phi)
omegaDisc = Adisc @ [-20., 0, 0]                    #the spin about the disc axis
inertiaDisc = InertiaCylinder(density=1000, length=0.01, outerRadius=r, axis=0)
discs = []
for (y, kind) in [(0, 'joint'), (0.5, 'penalty')]:
    graphicsDisc = [graphics.Cylinder(pAxis=[-0.005, 0, 0], vAxis=[0.01, 0, 0], radius=r, color=graphics.color.lightred,
                                      alternatingColor=graphics.color.blue, nTiles=32)]
    body = Body([r*cMath.sin(phi), y, r*cMath.cos(phi)], Adisc, Skew(omegaDisc) @ Adisc @ [0, 0, r], omegaDisc, inertiaDisc, graphicsDisc)
    (mGround, mBody) = Markers(body, [0, y, 0])
    if kind == 'joint':
        mbs.AddObject(ObjectJointRollingDisc(markerNumbers=[mGround, mBody], constrainedAxes=[1, 1, 1], discRadius=r,
                                             visualization=VObjectJointRollingDisc(show=False)))
    else:
        k = 1e6
        nData = mbs.AddNode(NodeGenericData(initialCoordinates=[0, 0, 0], numberOfDataCoordinates=3))
        mbs.AddObject(ObjectConnectorRollingDiscPenalty(markerNumbers=[mGround, mBody], nodeNumber=nData, discRadius=r,
                                                        dryFriction=[1, 1], dryFrictionProportionalZone=1e-4, contactStiffness=k,
                                                        contactDamping=2*np.sqrt(k*inertiaDisc.Mass()),
                                                        visualization=VObjectConnectorRollingDiscPenalty(show=False)))
    discs += [body]

#(B) the convex roll with a spherical profile, and the sphere, both with the inertia of a cylinder
(mbs, oGround) = (systems[1], grounds[1])
R = 0.05
L = 0.06
#sqrt(R^2-x^2) = R*(1 - u/2 - u^2/8 - u^3/16 - 5*u^4/128) with u = x^2/R^2, highest power first as np.polyval
coefficientsHull = [-5/128/R**7, 0, -1/16/R**5, 0, -1/8/R**3, 0, -1/2/R, 0, R]
Aroll = RotationMatrixY(22.5/180*np.pi)
inertiaRoll = InertiaCylinder(density=7800, length=L, outerRadius=R, axis=0)
kRoll = 1e7
dRoll = np.sqrt(kRoll*inertiaRoll.Mass())
contour = [[-L/2, 0]] + [[x, np.polyval(coefficientsHull, x)] for x in np.linspace(-L/2, L/2, 21)] + [[L/2, 0]]
rolls = {}
for (case, x0) in [('rolling', 1.), ('sliding', 1.5)]:
    omega0 = Aroll @ [-30., 0, 0] if case == 'rolling' else Aroll @ [-10., 0, 0]
    v0 = Skew(omega0) @ [0, 0, R] if case == 'rolling' else np.array([0.5, 1., 0])
    for (y, kind) in [(0, 'convexRoll'), (0.25, 'sphere')]:
        graphicsRoll = [graphics.SolidOfRevolution([0, 0, 0], [1, 0, 0], contour, graphics.color.lightgreen,
                                                   alternatingColor=graphics.color.blue, nTiles=24)]
        body = Body([x0, y, R], Aroll, v0, omega0, inertiaRoll, graphicsRoll)
        (mGround, mBody) = Markers(body, [x0, y, 0])
        if kind == 'convexRoll':
            nData = mbs.AddNode(NodeGenericData(initialCoordinates=[0, 0, 0], numberOfDataCoordinates=3))
            mbs.AddObject(ObjectContactConvexRoll(markerNumbers=[mGround, mBody], nodeNumber=nData, contactStiffness=kRoll,
                                                  contactDamping=dRoll, dynamicFriction=0.8, staticFrictionOffset=0,
                                                  viscousFriction=0, exponentialDecayStatic=1e-3, frictionProportionalZone=1e-4,
                                                  rollLength=L, coefficientsHull=coefficientsHull,
                                                  visualization=VObjectContactConvexRoll(show=False)))
        else:
            nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=4, initialCoordinates=[0, 0, 0, 0]))
            mbs.AddObject(ObjectContactSphereTriangle(markerNumbers=[mBody, mGround], nodeNumber=nData, sphereRadius=R,
                                                      trianglePoints=exu.Vector3DList([[-1, -1, 0], [1, -1, 0], [-1, 1, 0]]),
                                                      infinitePlane=True, contactStiffness=kRoll, contactDamping=dRoll,
                                                      dynamicFriction=0.8, frictionProportionalZone=1e-4,
                                                      visualization=VObjectContactSphereTriangle(show=False)))
        rolls[(case, kind)] = (body, mbs.AddSensor(SensorBody(bodyNumber=body, storeInternal=True,
                                                              outputVariableType=exu.OutputVariableType.Velocity)),
                               mbs.AddSensor(SensorBody(bodyNumber=body, storeInternal=True,
                                                        outputVariableType=exu.OutputVariableType.AngularVelocity)))

tEnd = 0.5
h = 1e-4
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.newton.useModifiedNewton = False
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.7
simulationSettings.timeIntegration.generalizedAlpha.computeInitialAccelerations = True
simulationSettings.solution.file.write = False
simulationSettings.solution.sensors.writePeriod = 0.01
simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
simulationSettings.timeIntegration.verboseMode = 0 if testIsActive else 1

for mbs in systems:
    mbs.Assemble()
    mbs.SolveDynamic(simulationSettings)

def Output(body, variableType):
    mbsOfBody = systems[0] if body in discs else systems[1]
    return np.array(mbsOfBody.GetObjectOutputBody(body, variableType, [0, 0, 0]))

checks = []
#(A) the penalty disc against the joint, the position relative to its start
differences = [np.max(np.abs(Output(discs[1], t) - Output(discs[0], t) - offset)) for (t, offset) in
               [(exu.OutputVariableType.Position, [0, 0.5, 0]), (exu.OutputVariableType.Velocity, [0, 0, 0]),
                (exu.OutputVariableType.AngularVelocity, [0, 0, 0])]]
exu.Print('(A) disc, penalty against joint: largest difference of position, velocity, angular velocity', differences)
checks += [differences[0] < 1e-5, differences[1] < 1e-4, differences[2] < 1e-3]

#(B1) rolling: the convex roll against the sphere after 0.5 s
(rollBody, sphereBody) = (rolls[('rolling', 'convexRoll')][0], rolls[('rolling', 'sphere')][0])
differences = [np.max(np.abs(Output(rollBody, t) - Output(sphereBody, t) - offset)) for (t, offset) in
               [(exu.OutputVariableType.Position, [0, -0.25, 0]), (exu.OutputVariableType.Velocity, [0, 0, 0]),
                (exu.OutputVariableType.AngularVelocity, [0, 0, 0])]]
exu.Print('(B1) convex roll rolling, against the sphere: largest difference of position, velocity, angular velocity', differences)
checks += [differences[0] < 2e-4, differences[1] < 5e-4, differences[2] < 1e-2]

#(B2) sliding: the velocities while it slides (t = 0.02 s), and the velocity at the contact point at the end
(rollVelocity, sphereVelocity) = (systems[1].GetSensorStoredData(rolls[('sliding', 'convexRoll')][1]),
                                  systems[1].GetSensorStoredData(rolls[('sliding', 'sphere')][1]))
(rollOmega, sphereOmega) = (systems[1].GetSensorStoredData(rolls[('sliding', 'convexRoll')][2]),
                            systems[1].GetSensorStoredData(rolls[('sliding', 'sphere')][2]))
differences = [np.max(np.abs(rollVelocity[2, 1:4] - sphereVelocity[2, 1:4])), np.max(np.abs(rollOmega[2, 1:4] - sphereOmega[2, 1:4]))]
exu.Print('(B2) convex roll sliding, against the sphere at t =', rollVelocity[2, 0], ': velocity, angular velocity', differences)
checks += [differences[0] < 1e-4, differences[1] < 2e-3]
difference = np.max(np.abs(rollVelocity[:, 1:4] - sphereVelocity[:, 1:4]))
exu.Print('(B2) convex roll sliding, then rolling, against the sphere: largest difference of the velocity over 0.5 s', difference)
checks += [difference < 2e-3]
for (name, V, W) in [('convex roll', rollVelocity, rollOmega), ('sphere', sphereVelocity, sphereOmega)]:
    slip = V[-1, 1:3] + np.cross(W[-1, 1:4], [0, 0, -R])[0:2]
    exu.Print('(B2)', name, 'rolling at the end: velocity at the contact point', slip)

u = sum(checks) + np.sum(Output(discs[1], exu.OutputVariableType.Velocity)) + np.sum(Output(rollBody, exu.OutputVariableType.Velocity))
exu.Print('checks:', checks)
exu.Print('solution of rollingContactComparisonTest=', u)
exu.sys['testResult'] = u

if not testIsActive:
    SC.visualizationSettings.openGL.light0.shadow = 0.3
    SC.visualizationSettings.general.autoFitScene = False
    systems[1].SolutionViewer()
