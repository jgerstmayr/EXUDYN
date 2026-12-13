#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The output Force of DistanceConstraint, SphericalJoint and RevoluteJoint2D (#3554): a body of mass m = 2
#           hangs under gravity g = 10 in -y, held by the constraint: a mass point L below the ground point
#           (DistanceConstraint), a mass point at the joint (SphericalJoint), a 2D rigid body with its center L below
#           the joint (RevoluteJoint2D); at rest in the equilibrium, the constraint carries the weight. (1) DistanceConstraint: Force = lambda of c = |p_m1 - p_m0| - d, the
#           force on marker 0 is lambda e (e the unit vector from marker 0 to marker 1), on marker 1 -lambda e:
#           lambda = +m g, positive in tension; the same with the markers swapped. (2) SphericalJoint, (3)
#           RevoluteJoint2D: Force = lambda of c = p_m1 - p_m0 in global coordinates, the force on marker 0: with the
#           ground as marker 0, Force = (0, -m g, 0), the force on the ground; with the markers swapped (0, +m g, 0);
#           the 2D body rotated by 0.7 does not change it. Each case after SolveStatic and the implicit solvers
#           (generalized-alpha with index 3 and index 2, TrapezoidalIndex2). The result is the number of failed checks
#           plus the sum of the y components of the forces of (2), those with the markers swapped negated.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-17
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
        exu.Print('jointForceBasicTest: FAILED: ' + message)
        failed += 1

DST = exu.DynamicSolverType
(m, g, L) = (2., 10., 0.5)
weight = m*g

def Solve(mbs, solver, SC=None):
    s = exu.SimulationSettings()
    s.solution.file.write = False
    s.timeIntegration.verboseMode = 0
    s.staticSolver.verboseMode = 0
    s.timeIntegration.endTime = 0.2
    s.timeIntegration.numberOfSteps = 20
    if solver == 'static':
        mbs.SolveStatic(s)
    elif solver == 'index2':
        s.timeIntegration.generalizedAlpha.useIndex2Constraints = True
        s.timeIntegration.generalizedAlpha.useNewmark = True
        mbs.SolveDynamic(s)
    elif solver == 'show': #run alone: a short swing from a deflected position
        s.timeIntegration.endTime = 2
        s.timeIntegration.numberOfSteps = 400
        s.solution.storeInternal = True #for the SolutionViewer
        s.solution.file.writePeriod = 0.01
        mbs.SolveDynamic(s)
        SC.visualizationSettings.connectors.showJointAxes = True
        SC.visualizationSettings.loads.show = False
        mbs.SolutionViewer()
    else:
        mbs.SolveDynamic(s, solverType=solver)

def Model(kind, swap=False, rotated=False, deflected=False):
    """a body hanging at (0, -L, 0) below the ground point at the origin; kind: 'distance', 'spherical', 'revolute2D'"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, -1.2*L, 0], normal=[0, 1, 0], size=2*L)])
    position = [L*cMath.sin(0.5), -L*cMath.cos(0.5), 0] if deflected else [0, -L, 0]
    rotation = RotationMatrixZ(0.7) if rotated else np.eye(3) #of the 2D rigid body
    gBody = [graphics.Sphere(radius=0.08*L, color=graphics.color.orange), graphics.Basis(length=0.2*L)]
    if kind == 'revolute2D': #a 2D rigid body, rotated by 0.7 if rotated
        nBody = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[position[0], position[1], 0.7 if rotated else 0.]))
        oBody = mbs.AddObject(ObjectRigidBody2D(mass=m, inertia=0.01, nodeNumber=nBody,
                                                visualization=VObjectRigidBody2D(graphicsData=gBody)))
        mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerBodyPosition(bodyNumber=oBody)), loadVector=[0, -weight, 0]))
        if not deflected: #the rotation is free, singular in the static solver; held, it carries no torque
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0)),
                                                              mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nBody, coordinate=2))]))
    else:
        oBody = mbs.CreateMassPoint(mass=m, referencePosition=position, gravity=[0, -g, 0], graphicsDataList=gBody[0:1])
    #the spherical joint holds the mass point at its position; the distance and the revolute joint at the ground point
    mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=position if kind == 'spherical' else [0, 0, 0]))
    mBody = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oBody, localPosition=[0, 0, 0]))
    if kind == 'revolute2D': #the joint at the ground point: the body marker at the local position of the ground point
        mBody = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oBody, localPosition=list(-np.array(position) @ rotation)))
    markers = [mBody, mGround] if swap else [mGround, mBody]
    if kind == 'distance':
        oJoint = mbs.AddObject(DistanceConstraint(markerNumbers=markers, distance=L))
        if not deflected: #the distance leaves x and z free, singular in the static solver; held, they carry no force
            nBody = mbs.GetObject(oBody)['nodeNumber']
            for c in [0, 2]:
                mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0)),
                                                                  mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nBody, coordinate=c))]))
    elif kind == 'spherical':
        oJoint = mbs.AddObject(SphericalJoint(markerNumbers=markers, constrainedAxes=[1, 1, 1]))
    else:
        oJoint = mbs.AddObject(RevoluteJoint2D(markerNumbers=markers))
    mbs.Assemble()
    return SC, mbs, oJoint

solvers = ['static', DST.GeneralizedAlpha, 'index2', DST.TrapezoidalIndex2]
result = 0

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) DistanceConstraint: lambda = +m g in tension, independent of the order of the markers
for swap in [False, True]:
    for solver in solvers:
        SC, mbs, oJoint = Model('distance', swap=swap)
        Solve(mbs, solver)
        force = mbs.GetObjectOutput(oJoint, exu.OutputVariableType.Force)
        exu.Print('(1) distance, swap =', swap, ',', solver, ': Force =', force)
        Check(abs(force - weight) < 1e-8, 'DistanceConstraint, swap=' + str(swap) + ', ' + str(solver) + ': ' + str(force))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) SphericalJoint (the mass point held at its position), (3) RevoluteJoint2D (the body at L below the joint): the
#force on marker 0 in global coordinates
for kind in ['spherical', 'revolute2D']:
    for (swap, rotated) in [(False, False), (True, False)] + ([(False, True)] if kind == 'revolute2D' else []):
        for solver in solvers:
            SC, mbs, oJoint = Model(kind, swap=swap, rotated=rotated)
            Solve(mbs, solver)
            force = np.array(mbs.GetObjectOutput(oJoint, exu.OutputVariableType.Force))
            expected = np.array([0, weight if swap else -weight, 0])
            exu.Print('(2,3)', kind, ', swap =', swap, ', rotated =', rotated, ',', solver, ': Force =', force)
            Check(np.max(np.abs(force - expected)) < 1e-8, kind + ', swap=' + str(swap) + ', rotated=' + str(rotated) +
                  ', ' + str(solver) + ': ' + str(force))
            if kind == 'spherical':
                result += -force[1] if swap else force[1]

exu.Print('jointForceBasicTest: failed checks =', failed)
exu.sys['testResult'] = failed + result
exu.Print('jointForceBasicTest result =', exu.sys['testResult'])

if not testIsActive: #the pendulum on the distance constraint, swinging from a deflected position
    SC, mbs, oJoint = Model('distance', deflected=True)
    Solve(mbs, 'show', SC)
