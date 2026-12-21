#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The kinematics of a four-wheeled mecanum platform, exudyn.robotics.mobile.MobileKinematics, in the
#           o-configuration and the x-configuration: the wheel angular velocities against a closed form derived from
#           the rollers - the velocity of the wheel center along the axis of its roller in contact equals the one the
#           wheel drives, w*R along the platform x-axis -, the forward kinematics (pseudo-inverse) against its closed
#           form, the round trip from [vx, vy, omega] to the wheel velocities and back, the sign of a pure rotation
#           (counterclockwise viewed from top) and the arrays of velocities. A platform of MobileRobot2MBS
#           (ObjectConnectorRollingDiscPenalty with the friction angle of the rollers), whose wheels are driven by
#           velocity-controlled motors with the wheel velocities of MobileKinematics, moves with the commanded
#           velocity forward, sideways, in a pure rotation and combined. The result is the number of checks that
#           pass plus the simulated velocities of the combined motion.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-30
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.robotics.mobile import MobileKinematics, MobileRobot2MBS
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)

#platform setup, viewed from top; wheel i is W(i+1); the wheel axes are the platform y-axis:
# ^Y
# |    W3 +---------+ W1
# |       |    +    |      lx = wheelTrack/2 (in y), ly = wheelBase/2 (in x)
# |    W4 +---------+ W2
# +-------->X
R = 0.0762
(wheelBase, wheelTrack) = (0.4, 0.3)
(lx, ly) = (0.5*wheelTrack, 0.5*wheelBase)
wheelPositions = [[ly, lx], [ly, -lx], [-ly, lx], [-ly, -lx]]
#the axis of the roller in contact with the ground, as angle to the platform x-axis
rollerAngles = {0: [-0.25*np.pi, 0.25*np.pi, 0.25*np.pi, -0.25*np.pi], #o-configuration: the axes tangential to a circle
                1: [0.25*np.pi, -0.25*np.pi, -0.25*np.pi, 0.25*np.pi]} #x-configuration: the axes radial

velocities = [[0.3, 0, 0], [0, 0.2, 0], [0, 0, 0.8], [0.2, -0.1, 0.5], [-0.1, 0.4, -1.2]]

def WheelVelocitiesOfRollers(v, wheelType):
    """the wheel velocities w_i = ((v + omega x p_i) . a_i)/(R a_i,x) of the roller axes a_i"""
    w = []
    for (p, angle) in zip(wheelPositions, rollerAngles[wheelType]):
        vWheel = [v[0] - v[2]*p[1], v[1] + v[2]*p[0]]   #the velocity of the wheel center
        a = [cMath.cos(angle), cMath.sin(angle)]
        w += [(vWheel[0]*a[0] + vWheel[1]*a[1])/(R*a[0])]
    return np.array(w)

checks = []
for wheelType in [0, 1]:
    kinematics = MobileKinematics(R, lx, ly, wheeltype=wheelType)
    c = 1 if wheelType == 0 else -1
    errorRollers = max(np.max(np.abs(kinematics.GetWheelVelocities(np.array(v)) - WheelVelocitiesOfRollers(v, wheelType))) for v in velocities)
    errorRoundTrip = max(np.max(np.abs(kinematics.GetCartesianVelocities(kinematics.GetWheelVelocities(np.array(v))) - v)) for v in velocities)
    forward = R/4*np.array([[1, 1, 1, 1], [-c, c, c, -c], np.array([-1, 1, -1, 1])/(lx + c*ly)])
    errorForward = np.max(np.abs(kinematics.JacobianPInv - forward))
    exu.Print('wheel type', wheelType, ': error to the rollers', errorRollers, ', round trip', errorRoundTrip, ', forward', errorForward)
    checks += [errorRollers < 1e-13, errorRoundTrip < 1e-13, errorForward < 1e-13]

    #omega > 0 turns counterclockwise: in the o-configuration, the wheels at y < 0 roll forward, those at y > 0
    #backward; in the x-configuration, the rotation turns the wheels with (ly - lx)*omega/R only
    w = kinematics.GetWheelVelocities(np.array([0, 0, 1.]))
    if wheelType == 0:
        checks += [w[1] > 0 and w[3] > 0 and w[0] < 0 and w[2] < 0]
    else:
        checks += [np.max(np.abs(w - (ly - lx)/R*np.array([1, -1, 1, -1]))) < 1e-14]

    #the velocities of several steps as the rows of an array give rows, as its columns (3 rows) give columns
    vArray = np.array(velocities)
    wArray = kinematics.GetWheelVelocities(vArray)
    checks += [np.max(np.abs(wArray - np.array([kinematics.GetWheelVelocities(np.array(v)) for v in velocities]))) == 0,
               np.max(np.abs(kinematics.GetWheelVelocities(vArray.T) - wArray.T)) < 1e-14,
               np.max(np.abs(kinematics.GetCartesianVelocities(wArray) - vArray)) < 1e-13]

#forward: all wheels turn with vx/R; pure lateral motion in the o-configuration: W1 and W4 backward, W2 and W3 forward
kinematics = MobileKinematics(R, lx, ly)
checks += [np.max(np.abs(kinematics.GetWheelVelocities(np.array([0.3, 0, 0])) - 0.3/R)) < 1e-14,
           np.max(np.abs(kinematics.GetWheelVelocities(np.array([0, 0.3, 0])) - 0.3/R*np.array([-1, 1, 1, -1]))) < 1e-14]

#%%+++ the platform of MobileRobot2MBS, driven by the wheel velocities of MobileKinematics
def SimulatePlatform(SC, wheelType, vCommand, tEnd):
    """the platform with motors at its wheels, which turn with the wheel velocities of vCommand; returns the velocity
    [vx, vy, omega] in the platform frame at tEnd"""
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.0005], size=4, nTiles=16)])
    markerGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
    mobileRobot = {'gravity': [0, 0, -9.81], 'platformDimensions': [0.4, 0.5, 0.1], 'platformMass': 40,
        'platformInitialPose': exu.HT(translation=[0, 0, R]), 'platformInitialOmega': [0, 0, 0], 'platformInitialVelocity': [0, 0, 0],
        'platformCOM': [0, 0, 0], 'comShiftPlatform': [0, 0, 0], 'platformInertia': None, 'platformRepresentation': 'box',
        'friction': [1, 0, 0], 'viscousFrictionWheel': [0, 0], 'frictionAngle': 0.25*np.pi, 'wheelType': wheelType,
        'wheelBase': wheelBase, 'wheelTrack': wheelTrack, 'wheelRadius': R, 'wheelWidth': 0.05, 'wheelMass': 1.,
        'wheelInertia': None, 'wheelNumbers': 4, 'wheelContactStiffness': 1e5, 'wheelContactDamping': 1e3,
        'serialRobotMountpoint': exu.HT(), 'proportionalZone': 1e-3, 'debugOffset': 0}
    robot = MobileRobot2MBS(mbs, mobileRobot, markerGround, flagGraphicsRollers=not testIsActive)
    w = MobileKinematics(R, lx, ly, wheeltype=wheelType).GetWheelVelocities(np.array(vCommand))
    for i in range(4): #a motor: a damper about the axis of the wheel, whose velocityOffset is the wheel velocity
        mbs.AddObject(TorsionalSpringDamper(markerNumbers=mbs.GetObject(robot['oAxlesList'][i])['markerNumbers'],
                                            stiffness=0, damping=50, velocityOffset=w[i]))
    mbs.Assemble()

    stepSize = 1e-3
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = int(tEnd/stepSize)
    simulationSettings.timeIntegration.endTime = tEnd
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.timeIntegration.newton.useModifiedNewton = True
    simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.5
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
    simulationSettings.solution.file.writePeriod = 0.02
    mbs.SolveDynamic(simulationSettings)

    nPlatform = robot['nPlatformList'][0]
    A = mbs.GetNodeOutput(nPlatform, exu.OutputVariableType.RotationMatrix).reshape(3, 3)
    v = A.T @ mbs.GetNodeOutput(nPlatform, exu.OutputVariableType.Velocity)
    omega = A.T @ mbs.GetNodeOutput(nPlatform, exu.OutputVariableType.AngularVelocity)
    return (mbs, np.array([v[0], v[1], omega[2]]))

SC = exu.SystemContainer()
tEnd = 1. if testIsActive else 4.
#the pure motions within 1e-4 of the commanded velocity; the combined motion, a circle, within 3 percent: the
#centripetal force needs slip in the regularized friction of the rollers; the discontinuous iteration of the friction
#stops at its maxIterations = 5 in most steps, so the error depends on the Newton iterates (0.9 to 2.2 percent), and
#is 2.25 percent with the discontinuous iteration converged
for (wheelType, vCommand, tolerance) in [(0, [0.2, 0, 0], 1e-4), (0, [0, 0.2, 0], 1e-4), (0, [0, 0, 0.5], 1e-4),
                                         (1, [0, 0.2, 0], 1e-4), (0, [0.2, 0.1, 0.5], 0.03)]:
    (mbs, vPlatform) = SimulatePlatform(SC, wheelType, vCommand, tEnd)
    error = np.max(np.abs(vPlatform - vCommand))/max(np.abs(vCommand))
    exu.Print('wheel type', wheelType, ', commanded', vCommand, ': simulated', vPlatform.round(5), ', relative error {:.3g}'.format(error))
    checks += [error < tolerance]

u = sum(checks) + sum(vPlatform)
exu.Print('checks:', [bool(check) for check in checks])
exu.Print('solution of roboticsMobileKinematicsTest=', u)
exu.sys['testResult'] = u

if not testIsActive: #the combined motion
    SC.visualizationSettings.openGL.light0.shadow = 0.3
    SC.visualizationSettings.connectors.show = False
    mbs.SolutionViewer()
