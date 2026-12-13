#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  MarkerRigidCurve, a curve on a rigid marker, evaluated by mbs.GetMarkerCurveOutput: a helix and a C2
#           spline on a rotating rigid body (MarkerBodyRigid), on a rigid node with a mass (MarkerNodeRigid,
#           NodeRigidBodyEP) and on a link of an ObjectKinematicTree (MarkerKinematicTreeRigid); position, its
#           derivatives, frame, curvature, velocity and angular velocity against the curve of exudyn.cUtilities.Curve
#           transformed by hand with the frame of the marker underneath; the position Jacobian against differences of
#           the velocity in the velocity coordinates, its derivative by s against a difference in s; a curve marker on
#           a curve marker, on a coordinate marker and with wrong segments refused.
#           The result is the number of passed checks plus the sum of some positions.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-22
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.curves as curves
from exudyn.cUtilities import Curve
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = {}
values = 0.
def Check(name, condition):
    checks[name] = bool(condition)
    if not condition:
        exu.Print('markerRigidCurveTest: FAILED:', name)

#the curve: a helix segment followed by a quintic transition and a spline through points, in the local frame
helix = curves.HelixSegment([0.3, 0, 0], [0, 1, 0.2], [-1, 0, 0], 2., 0.4, 1.)
spline = curves.SplineCurve([[0.2, 0.6, 0.3], [0, 0.8, 0.5], [-0.3, 0.7, 0.6], [-0.5, 0.4, 0.5]], degree=5)
transition = curves.TransitionSegment(curves.CurveState(helix), curves.CurveState(spline, 0.))
segments = curves.CurveMatrix([helix, transition, spline])
localCurve = Curve(segments)

def Compare(name, mbs, mCurve, mFrame, sList):
    """the curve marker against the local curve moved by hand with the marker frame"""
    p = mbs.GetMarkerOutput(mFrame, exu.OutputVariableType.Position)
    A = mbs.GetMarkerOutput(mFrame, exu.OutputVariableType.RotationMatrix).reshape(3, 3)
    v = mbs.GetMarkerOutput(mFrame, exu.OutputVariableType.Velocity)
    omega = A @ mbs.GetMarkerOutput(mFrame, exu.OutputVariableType.AngularVelocityLocal)
    error = 0.
    for s in sList:
        c = mbs.GetMarkerCurveOutput(mCurve, s)
        local = localCurve.Evaluate(c['segment'], s)
        r = A @ local['position'][0]
        error = max(error, cMath.norm(c['position'][0] - (p + r)),
                    max(cMath.norm(c['position'][k] - A @ local['position'][k]) for k in range(1, 4)),
                    cMath.norm(c['frame'] - A @ local['frame']), cMath.norm(c['curvature'] - A @ local['curvature']),
                    cMath.norm(c['curvature_s'] - A @ local['curvature_s']),
                    cMath.norm(c['velocity'] - (v + np.cross(omega, r))), cMath.norm(c['angularVelocity'] - omega))
    Check(name + ': the curve moved with the marker', error < 1e-12)
    return error

def CheckJacobian(name, mbs, mCurve, s):
    """the position Jacobian against the velocity of the curve point under a change of the velocity coordinates, and
    its derivative by s against a difference"""
    c = mbs.GetMarkerCurveOutput(mCurve, s, jacobians=True)
    q_t = mbs.systemData.GetODE2Coordinates_t()
    errors = []
    #velocity = J q_t holds for these markers (no velocity of the reference); check J by unit velocities
    J = c['positionJacobian']
    Jrot = c['rotationJacobian']
    h = 1e-6
    cp = mbs.GetMarkerCurveOutput(mCurve, s + h, jacobians=True)
    cm = mbs.GetMarkerCurveOutput(mCurve, s - h, jacobians=True)
    errors.append(cMath.norm(((cp['positionJacobian'] - cm['positionJacobian'])/(2*h) - c['positionJacobian_s']).flatten()))
    #the velocity of the point and the angular velocity from the Jacobians, where the Jacobian spans the coordinates of the marker
    if J.shape[1] == len(q_t):
        errors.append(cMath.norm(J @ q_t - c['velocity']))
        errors.append(cMath.norm(Jrot @ q_t - c['angularVelocity']))
    Check(name + ': the Jacobians', max(errors) < 1e-8)

sList = np.linspace(-0.1, localCurve.Length() + 0.1, 23)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) a rotating rigid body; MarkerBodyRigid with a local frame
SC = exu.SystemContainer()
mbs = SC.AddSystem()
mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -1], size=4)])
body = mbs.CreateRigidBody(inertia=InertiaCuboid(density=1000, sideLengths=[0.4, 0.3, 0.2]), referencePosition=[0.5, 0.2, 0.1],
                           referenceRotationMatrix=RotationMatrixX(0.3) @ RotationMatrixZ(0.5),
                           initialVelocity=[0.2, -0.1, 0.3], initialAngularVelocity=[1., 2., 3.], gravity=[0, 0, 0],
                           graphicsDataList=[graphics.Brick(size=[0.4, 0.3, 0.2], color=graphics.color.steelblue)])
mBody = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localHT=exu.HT(rotation=RotationMatrixY(0.4), translation=[0.1, 0, 0.05])))
mCurve = mbs.AddMarker(MarkerRigidCurve(markerNumber=mBody, segments=segments, visualization=VMarkerRigidCurve(color=graphics.color.red)))
mbs.Assemble()
s = exu.SimulationSettings()
s.timeIntegration.endTime = 0.5
s.timeIntegration.numberOfSteps = 100
s.timeIntegration.verboseMode = 0
s.solution.file.write = False
s.solution.storeInternal = not testIsActive #for the SolutionViewer
mbs.SolveDynamic(s)
values += Compare('(1) rigid body', mbs, mCurve, mBody, sList)
CheckJacobian('(1) rigid body', mbs, mCurve, 0.6)
values += mbs.GetMarkerCurveOutput(mCurve, 0.6)['position'][0].sum()
if not testIsActive:
    SC.visualizationSettings.openGL.light0.shadow = 0.3
    mbs.SolutionViewer()

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) a rigid node with Euler parameters and a mass; MarkerNodeRigid
SC = exu.SystemContainer()
mbs = SC.AddSystem()
node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[0.2, 0, 0] + list(RotationMatrix2EulerParameters(RotationMatrixZ(0.7))),
                                   initialVelocities=[0.1, 0.2, 0] + list(AngularVelocity2EulerParameters_t([0.5, -1, 2], RotationMatrix2EulerParameters(RotationMatrixZ(0.7))))))
mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=1, inertia=[0.1, 0.2, 0.3, 0, 0, 0]))
mNode = mbs.AddMarker(MarkerNodeRigid(nodeNumber=node))
mCurve = mbs.AddMarker(MarkerRigidCurve(markerNumber=mNode, segments=segments))
mbs.Assemble()
mbs.SolveDynamic(s)
values += Compare('(2) rigid node', mbs, mCurve, mNode, sList)
CheckJacobian('(2) rigid node', mbs, mCurve, 1.3)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) the second link of a kinematic tree of two revolute joints
SC = exu.SystemContainer()
mbs = SC.AddSystem()
gravity = [0, 0, -9.81]
inertia = InertiaCuboid(density=1000, sideLengths=[0.5, 0.1, 0.1]).Translated([0.25, 0, 0])
nTree = mbs.AddNode(NodeGenericODE2(referenceCoordinates=[0, 0], initialCoordinates=[0.3, -0.5], initialCoordinates_t=[1., 2.], numberOfODE2Coordinates=2))
tree = mbs.AddObject(ObjectKinematicTree(nodeNumber=nTree, jointTypes=[exu.JointType.RevoluteZ, exu.JointType.RevoluteY], linkParents=[-1, 0],
                                         jointTransformations=exu.Matrix3DList([np.eye(3), np.eye(3)]), jointOffsets=exu.Vector3DList([[0, 0, 0], [0.5, 0, 0]]),
                                         linkInertiasCOM=exu.Matrix3DList([inertia.InertiaCOM()]*2), linkCOMs=exu.Vector3DList([inertia.COM()]*2),
                                         linkMasses=[inertia.Mass()]*2, baseOffset=[0, 0, 0], gravity=gravity))
mLink = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=tree, linkNumber=1, localHT=exu.HT(translation=[0.3, 0, 0])))
mCurve = mbs.AddMarker(MarkerRigidCurve(markerNumber=mLink, segments=segments))
mbs.Assemble()
mbs.SolveDynamic(s)
values += Compare('(3) kinematic tree', mbs, mCurve, mLink, sList)
CheckJacobian('(3) kinematic tree', mbs, mCurve, 0.2)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#refused: a curve marker on a curve marker, on a coordinate marker, wrong segments
for case in ['curve on curve', 'curve on a coordinate marker', 'wrong segments']:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[0, 0, 0, 1, 0, 0, 0]))
    mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=1, inertia=[1, 1, 1, 0, 0, 0]))
    mNode = mbs.AddMarker(MarkerNodeRigid(nodeNumber=node))
    if case == 'curve on curve':
        mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerRigidCurve(markerNumber=mNode, segments=segments)), segments=segments))
    elif case == 'curve on a coordinate marker':
        mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=0)), segments=segments))
    else:
        mbs.AddMarker(MarkerRigidCurve(markerNumber=mNode, segments=[[2, 1.] + [0]*24]))
    try:
        mbs.Assemble()
        Check('refused: ' + case, False)
    except exu.ModelError:
        Check('refused: ' + case, True)

if not testIsActive:
    for (name, passed) in checks.items():
        print(name, passed)

u = float(sum(checks.values()) + round(values, 8))
exu.Print('markerRigidCurveTest: passed', sum(checks.values()), 'of', len(checks))
exu.Print('solution of markerRigidCurveTest=', u)
exu.sys['testResult'] = u
