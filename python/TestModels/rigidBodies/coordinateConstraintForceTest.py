#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The output Force of CoordinateConstraint and CoordinateVectorConstraint (#3552, #3553): the Lagrange
#           multiplier lambda of the constraint c = k q_m1 - q_m0 - l_off, which is the generalized force on marker 0;
#           the force on marker 1 is -k lambda, for CoordinateVectorConstraint -X_m1^T lambda. A NodePoint held at
#           x = 0.1 against a spring of stiffness 100 to the ground needs +10 from the constraint: (1) with the ground
#           as marker 0, Force = -10 after SolveStatic and after the implicit solvers (generalized-alpha with index 3
#           and index 2, TrapezoidalIndex2, Radau5), the same sign in all; (2) factor1 = 2: Force = -5; (3) the
#           markers swapped: Force = +10, the force on the node; (4) a rotation coordinate held against a torsional
#           spring: the torque; (5) CoordinateVectorConstraint with X_m1 = diag(2, 1). The result is the number of
#           failed checks plus the sum of the forces of (1).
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
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('coordinateConstraintForceTest: FAILED: ' + message)
        failed += 1

DST = exu.DynamicSolverType
k = 100. #the stiffness of the springs

def Settings():
    s = exu.SimulationSettings()
    s.solution.file.write = False
    s.timeIntegration.verboseMode = 0
    s.staticSolver.verboseMode = 0
    s.timeIntegration.endTime = 1
    s.timeIntegration.numberOfSteps = 100
    return s

def Solve(mbs, solver):
    s = Settings()
    if solver == 'static':
        mbs.SolveStatic(s)
    elif solver == 'index2':
        s.timeIntegration.generalizedAlpha.useIndex2Constraints = True
        s.timeIntegration.generalizedAlpha.useNewmark = True
        mbs.SolveDynamic(s)
    else:
        mbs.SolveDynamic(s, solverType=solver)

def SpringModel(factor1=1., swap=False):
    """a NodePoint at x = 0.1, a spring of stiffness k to the ground; the constraint holds it there"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    n = mbs.AddNode(NodePoint(referenceCoordinates=[0, 0, 0], initialCoordinates=[0.1, 0, 0]))
    mbs.AddObject(MassPoint(mass=1, nodeNumber=n))
    g = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    mx = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=n, coordinate=0))
    mbs.AddObject(CoordinateSpringDamper(markerNumbers=[g, mx], stiffness=k, damping=20))
    for c in [1, 2]:
        mbs.AddObject(CoordinateConstraint(markerNumbers=[g, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=n, coordinate=c))]))
    if not swap: #factor1*q_node - q_ground - 0.1*factor1 = 0
        c = mbs.AddObject(CoordinateConstraint(markerNumbers=[g, mx], offset=0.1*factor1, factor1=factor1))
    else: #q_ground - q_node + 0.1 = 0
        c = mbs.AddObject(CoordinateConstraint(markerNumbers=[mx, g], offset=-0.1))
    mbs.Assemble()
    return mbs, n, c

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the same Force in the static and the implicit solvers
result = 0
for solver in ['static', DST.GeneralizedAlpha, 'index2', DST.TrapezoidalIndex2, DST.Radau5]:
    mbs, n, c = SpringModel()
    Solve(mbs, solver)
    force = mbs.GetObjectOutput(c, exu.OutputVariableType.Force)
    x = mbs.GetNodeOutput(n, exu.OutputVariableType.Displacement)[0]
    exu.Print('(1)', solver, ': x =', round(x, 8), ', Force =', force)
    Check(abs(force + 10) < 1e-8 and abs(x - 0.1) < 1e-10, 'the Force of ' + str(solver) + ': ' + str(force))
    result += force

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) factor1 = 2: the force on the node is -2*lambda = +10
for solver in ['static', DST.GeneralizedAlpha]:
    mbs, n, c = SpringModel(factor1=2.)
    Solve(mbs, solver)
    force = mbs.GetObjectOutput(c, exu.OutputVariableType.Force)
    Check(abs(force + 5) < 1e-8, 'factor1 = 2, ' + str(solver) + ': ' + str(force))

#(3) the node as marker 0: Force is the force on the node
for solver in ['static', DST.GeneralizedAlpha]:
    mbs, n, c = SpringModel(swap=True)
    Solve(mbs, solver)
    force = mbs.GetObjectOutput(c, exu.OutputVariableType.Force)
    Check(abs(force - 10) < 1e-8, 'markers swapped, ' + str(solver) + ': ' + str(force))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) the angle of a 2D rigid body held at 0.1 rad against a torsional spring: lambda = -10, a torque
for solver in ['static', DST.GeneralizedAlpha]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    n = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0, 0, 0], initialCoordinates=[0, 0, 0.1]))
    mbs.AddObject(ObjectRigidBody2D(mass=1, inertia=1, nodeNumber=n))
    g = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for cc in [0, 1]:
        mbs.AddObject(CoordinateConstraint(markerNumbers=[g, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=n, coordinate=cc))]))
    mPhi = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=n, coordinate=2))
    mbs.AddObject(CoordinateSpringDamper(markerNumbers=[g, mPhi], stiffness=k, damping=20))
    c = mbs.AddObject(CoordinateConstraint(markerNumbers=[g, mPhi], offset=0.1))
    mbs.Assemble()
    Solve(mbs, solver)
    force = mbs.GetObjectOutput(c, exu.OutputVariableType.Force)
    Check(abs(force + 10) < 1e-8, 'the torque of a rotation coordinate, ' + str(solver) + ': ' + str(force))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) CoordinateVectorConstraint, X_m1 = diag(2, 1), a NodePoint2D at (0.1, 0.2) against two springs: the node needs
#(+10, +20) = -X_m1^T lambda, lambda = (-5, -20)
for solver in ['static', DST.GeneralizedAlpha]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    n = mbs.AddNode(NodePoint2D(referenceCoordinates=[0, 0], initialCoordinates=[0.1, 0.2]))
    mbs.AddObject(MassPoint2D(mass=1, nodeNumber=n))
    nGround = mbs.AddNode(NodePointGround())
    g = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    for cc in [0, 1]:
        mbs.AddObject(CoordinateSpringDamper(markerNumbers=[g, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=n, coordinate=cc))],
                                             stiffness=k, damping=20))
    c = mbs.AddObject(CoordinateVectorConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinates(nodeNumber=nGround)),
                                                                mbs.AddMarker(MarkerNodeCoordinates(nodeNumber=n))],
                                                 scalingMarker1=np.diag([2., 1.]), offset=[0.2, 0.2]))
    mbs.Assemble()
    Solve(mbs, solver)
    force = mbs.GetObjectOutput(c, exu.OutputVariableType.Force)
    exu.Print('(5)', solver, ': Force =', force)
    Check(np.max(np.abs(force - np.array([-5, -20]))) < 1e-8, 'CoordinateVectorConstraint, ' + str(solver) + ': ' + str(force))

if not testIsActive: #run alone: the node released from the constraint, oscillating on the spring about x = 0
    mbs, n, c = SpringModel()
    mbs.SetObjectParameter(c, 'activeConnector', False)
    s = Settings()
    s.timeIntegration.endTime = 2
    s.timeIntegration.numberOfSteps = 400
    s.solution.storeInternal = True #for the SolutionViewer
    s.solution.file.writePeriod = 0.01
    mbs.SolveDynamic(s)
    mbs.SolutionViewer()

exu.Print('coordinateConstraintForceTest: failed checks =', failed)
exu.sys['testResult'] = failed + result
exu.Print('coordinateConstraintForceTest result =', exu.sys['testResult'])
