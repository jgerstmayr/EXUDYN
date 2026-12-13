#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The outputs ForceLocal and TorqueLocal of GenericJoint, RevoluteJointZ, PrismaticJointX and HelicalJointZ
#           (#3555, #3581) and Torque of PrismaticJoint2D (#3583): a rigid body held by the joint to the ground, the
#           joint frame J0 rotated by RotXYZ(0.3, -0.5, 0.7), loaded at the joint point by a force and a torque with
#           the J0 components F = (1, 2, 3), T = (0.4, -0.5, 0.6) in the constrained directions. In equilibrium the
#           joint acts on the ground, marker 0, with +F and +T: ForceLocal = F and TorqueLocal = T in J0, with the
#           markers swapped -F and -T; the same after SolveStatic and generalized-alpha, and for a rotated body.
#           HelicalJointZ with the pitch h couples the axial force and the torque, T_z = -h F_z. PrismaticJoint2D: a
#           2D rigid body held by the joint, loaded by a torque M about z: Torque = (0, 0, M) on the ground.
#           GenericJoint refuses alternativeConstraints (#3582; the test uses deprecated names on purpose). The spring-dampers give the same sign as the
#           constraints (#3588): ObjectConnectorRigidBodySpringDamper as GenericJoint, and for a mass point hanging under
#           gravity SpringDamper as DistanceConstraint (the tension) and CartesianSpringDamper as SphericalJoint. The
#           result is the number of failed checks plus the sum of the components of the outputs of the first case.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-18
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

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('jointForce3DTest: FAILED: ' + message)
        failed += 1

R = RotXYZ2RotationMatrix([0.3, -0.5, 0.7]) #the joint frame J0 in global coordinates
stiff = 1e6 #the stiffness of the spring-dampers compared with the constraints (#3588)

def Model(kind, F, T, swap=False, bodyRotation=np.eye(3), constrainedAxes=[1,1,1,1,1,1], pitch=0.1, alternative=False):
    """a rigid body held by the joint to the ground and loaded by F and T, given in J0, at the joint point"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[0,0,0] + list(RotationMatrix2EulerParameters(bodyRotation))))
    body = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=1, inertia=[1,1,1,0,0,0],
                                         visualization=VObjectRigidBody(graphicsData=[graphics.Brick(size=[0.4,0.2,0.1], color=graphics.color.dodgerblue)])))
    ground = mbs.AddObject(ObjectGround())
    #the markers in the joint frame: J0 = R in the ground and bodyRotation^T R in the body
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground, localHT=exu.HT(rotation=R, translation=[0,0,0])))
    mBody = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localHT=exu.HT(rotation=bodyRotation.T @ R, translation=[0,0,0])))
    markers = [mBody, mGround] if swap else [mGround, mBody]
    if kind == 'generic':
        joint = mbs.AddObject(GenericJoint(markerNumbers=markers, constrainedAxes=constrainedAxes, alternativeConstraints=alternative))
    elif kind == 'revoluteZ':
        joint = mbs.AddObject(ObjectJointRevoluteZ(markerNumbers=markers))
    elif kind == 'prismaticX':
        joint = mbs.AddObject(ObjectJointPrismaticX(markerNumbers=markers))
    elif kind == 'helicalZ':
        joint = mbs.AddObject(ObjectJointHelicalZ(markerNumbers=markers, pitch=pitch))
    elif kind == 'rigidBodySpringDamper': #a stiff spring-damper in place of the joint (#3588)
        joint = mbs.AddObject(ObjectConnectorRigidBodySpringDamper(markerNumbers=markers, stiffness=np.diag([stiff]*6)))
    mCenter = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body))
    mbs.AddLoad(LoadForceVector(markerNumber=mCenter, loadVector=list(R @ F)))
    mbs.AddLoad(LoadTorqueVector(markerNumber=mCenter, loadVector=list(R @ T)))
    mbs.Assemble()
    return SC, mbs, joint

def Solve(mbs, solver):
    s = exu.SimulationSettings()
    s.solution.file.write = False
    s.staticSolver.verboseMode = 0
    s.timeIntegration.verboseMode = 0
    s.linearSolver.solverType = exu.LinearSolverType.EXUdense
    if solver == 'static':
        mbs.SolveStatic(s)
    else: #two short steps: a free axis makes the static problem singular
        s.timeIntegration.numberOfSteps = 2
        s.timeIntegration.endTime = 1e-4
        mbs.SolveDynamic(s)

F = np.array([1., 2., 3.])
T = np.array([0.4, -0.5, 0.6])
#the joint, the constrained axes, the loads in the constrained directions, the solver
cases = [('generic', [1,1,1,1,1,1], F, T, 'static'),
         ('generic', [1,1,1,1,1,1], F, T, 'dynamic'),
         ('generic', [1,1,0,1,1,1], F*[1,1,0], T, 'dynamic'),
         ('generic', [1,1,1,1,1,0], F, T*[1,1,0], 'dynamic'),
         ('revoluteZ', None, F, T*[1,1,0], 'dynamic'),
         ('prismaticX', None, F*[0,1,1], T, 'dynamic'),
         ('helicalZ', None, F, np.array([T[0], T[1], -0.1*F[2]]), 'dynamic')]
result = 0
for (kind, axes, f, t, solver) in cases:
    for swap in [False, True]:
        sign = -1 if swap else 1
        SC, mbs, joint = Model(kind, f, t, swap=swap, constrainedAxes=axes if axes else [1]*6)
        Solve(mbs, solver)
        forceLocal = mbs.GetObjectOutput(joint, exu.OutputVariableType.ForceLocal)
        torqueLocal = mbs.GetObjectOutput(joint, exu.OutputVariableType.TorqueLocal)
        label = kind + str(axes) + ' ' + solver + (' swapped' if swap else '')
        exu.Print(label, ': ForceLocal', np.round(forceLocal, 6), ', TorqueLocal', np.round(torqueLocal, 6))
        Check(cMath.norm(forceLocal - sign*f) < 1e-5, label + ' ForceLocal')
        Check(cMath.norm(torqueLocal - sign*t) < 1e-5, label + ' TorqueLocal')
        if result == 0:
            result = sum(forceLocal) + sum(torqueLocal)

#a rotated body does not change the outputs
SC, mbs, joint = Model('generic', F, T, bodyRotation=RotXYZ2RotationMatrix([0.2, 0.1, -0.3]))
Solve(mbs, 'static')
Check(cMath.norm(mbs.GetObjectOutput(joint, exu.OutputVariableType.TorqueLocal) - T) < 1e-8, 'rotated body TorqueLocal')

#alternativeConstraints refused
SC, mbs, joint = Model('generic', F, T) #a valid model, then the flag set
mbs.SetObjectParameter(joint, 'alternativeConstraints', True)
try:
    mbs.Assemble()
    Check(False, 'alternativeConstraints not refused')
except Exception:
    exu.Print('alternativeConstraints refused, as expected')

#the spring-dampers against the constraints (#3588): the same sign and, up to 1/stiffness, the same value
#GenericJoint and ObjectConnectorRigidBodySpringDamper with the load of the first case
for swap in [False, True]:
    values = []
    for kind in ['generic', 'rigidBodySpringDamper']:
        SC, mbs, joint = Model(kind, F, T, swap=swap)
        Solve(mbs, 'static')
        values.append(np.hstack([mbs.GetObjectOutput(joint, exu.OutputVariableType.ForceLocal),
                                 mbs.GetObjectOutput(joint, exu.OutputVariableType.TorqueLocal)]))
    exu.Print('GenericJoint / RigidBodySpringDamper' + (' swapped' if swap else '') + ':', np.round(values[0], 6), np.round(values[1], 6))
    Check(cMath.norm(values[0] - values[1]) < 1e-4, 'GenericJoint against RigidBodySpringDamper') #the frames of the spring turned by its deflection, about 1/stiff
#a mass point hanging under gravity at L below the ground point: DistanceConstraint and SpringDamper (the tension),
#SphericalJoint and CartesianSpringDamper (the force on marker 0, the ground)
(m, g, L) = (2., 10., 0.5)
for swap in [False, True]:
    values = {}
    for kind in ['DistanceConstraint', 'SpringDamper', 'SphericalJoint', 'CartesianSpringDamper']:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        nPoint = mbs.AddNode(NodePoint(referenceCoordinates=[0, -L, 0]))
        point = mbs.AddObject(MassPoint(mass=m, nodeNumber=nPoint))
        mGroundCoordinate = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
        for c in ([0, 2] if kind in ['DistanceConstraint', 'SpringDamper'] else []): #x, z fixed for a regular static problem
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGroundCoordinate, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nPoint, coordinate=c))]))
        mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerBodyPosition(bodyNumber=point)), loadVector=[0, -m*g, 0]))
        markers = [mbs.AddMarker(MarkerBodyPosition(bodyNumber=mbs.AddObject(ObjectGround()), localPosition=[0, 0, 0] if 'Distance' in kind or 'SpringDamper' == kind else [0, -L, 0])),
                   mbs.AddMarker(MarkerBodyPosition(bodyNumber=point))]
        if swap:
            markers.reverse()
        if kind == 'DistanceConstraint':
            item = mbs.AddObject(DistanceConstraint(markerNumbers=markers, distance=L))
        elif kind == 'SpringDamper':
            item = mbs.AddObject(SpringDamper(markerNumbers=markers, referenceLength=L, stiffness=stiff))
        elif kind == 'SphericalJoint':
            item = mbs.AddObject(SphericalJoint(markerNumbers=markers))
        else:
            item = mbs.AddObject(CartesianSpringDamper(markerNumbers=markers, stiffness=[stiff]*3))
        mbs.Assemble()
        Solve(mbs, 'static')
        values[kind] = np.array(mbs.GetObjectOutput(item, exu.OutputVariableType.ForceLocal if kind == 'SpringDamper' else exu.OutputVariableType.Force))
    exu.Print('mass point' + (' swapped' if swap else '') + ':', {k: np.round(v, 6) for (k, v) in values.items()})
    Check(abs(values['DistanceConstraint'] - values['SpringDamper']) < 1e-6 and values['SpringDamper'] > 0, 'DistanceConstraint against SpringDamper')
    Check(cMath.norm(values['SphericalJoint'] - values['CartesianSpringDamper']) < 1e-6, 'SphericalJoint against CartesianSpringDamper')

#PrismaticJoint2D: a 2D rigid body held to the ground, loaded by a torque M about z
M = 0.7
for swap in [False, True]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    node = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0,0,0]))
    body = mbs.AddObject(ObjectRigidBody2D(nodeNumber=node, mass=1, inertia=1))
    markers = [mbs.AddMarker(MarkerBodyRigid(bodyNumber=b)) for b in [mbs.AddObject(ObjectGround()), body]]
    if swap:
        markers.reverse()
    joint = mbs.AddObject(PrismaticJoint2D(markerNumbers=markers, axisMarker0=[1,0,0], normalMarker1=[0,1,0]))
    mbs.AddLoad(LoadTorqueVector(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=body)), loadVector=[0,0,M]))
    mbs.Assemble()
    Solve(mbs, 'dynamic')
    torque = mbs.GetObjectOutput(joint, exu.OutputVariableType.Torque)
    exu.Print('PrismaticJoint2D' + (' swapped' if swap else '') + ': Torque', np.round(torque, 6))
    Check(cMath.norm(torque - (-1 if swap else 1)*np.array([0,0,M])) < 1e-5, 'PrismaticJoint2D Torque')

if not testIsActive: #run alone: the body on the revolute joint, swinging under the load
    SC, mbs, joint = Model('revoluteZ', F, T*[1,1,0])
    s = exu.SimulationSettings()
    s.timeIntegration.endTime = 4
    s.timeIntegration.numberOfSteps = 400
    s.solution.file.writePeriod = 0.01
    s.solution.file.write = False
    s.solution.storeInternal = True #for the SolutionViewer
    mbs.SolveDynamic(s)
    SC.visualizationSettings.connectors.showJointAxes = True
    mbs.SolutionViewer()

exu.Print('jointForce3DTest: failed checks:', failed)
exu.sys['testResult'] = failed + result
