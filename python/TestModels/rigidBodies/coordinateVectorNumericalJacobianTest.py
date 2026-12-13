#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  CoordinateVectorConstraint with a constraintUserFunction and without a jacobianUserFunction: the Jacobian
#           is computed by central differences of the user function. A double pendulum of mass points whose two
#           distance constraints are user functions, simulated with the analytic Jacobian (a numpy array), with the
#           same Jacobian as sparse triplets of an exu.MatrixContainer and without a Jacobian; the three agree to
#           the tolerance of the Newton iteration. The result is the sum of the coordinates of the first mass at the end
#           with the analytic Jacobian plus the number of agreeing variants.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-29
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

(L, mass, g) = (0.8, 2.5, 9.81)

def Distance(q):
    """the distance of the two points in q = [x0, y0, x1, y1] less L, and its gradient"""
    d = np.array([q[2] - q[0], q[3] - q[1]])
    f = np.sqrt(d @ d)
    return f - L, np.array([-d[0], -d[1], d[0], d[1]])/f

def UFconstraint(mbs, t, itemNumber, q, q_t, velocityLevel):
    return [Distance(q)[0]]

def UFjacobian(mbs, t, itemNumber, q, q_t, velocityLevel):
    return Distance(q)[1].reshape((1, 4))

def UFjacobianSparse(mbs, t, itemNumber, q, q_t, velocityLevel):
    jacobian = Distance(q)[1]
    mc = exu.MatrixContainer()
    mc.SetWithSparseMatrix([[0, j, jacobian[j]] for j in range(4)], numberOfRows=1, numberOfColumns=4, useDenseMatrix=False)
    return mc

def Simulate(jacobianUserFunction, storeSolution=False):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsData=[graphics.CheckerBoard(point=[0, -L, -0.1], size=4*L)])))
    nGround = mbs.AddNode(NodePointGround())
    nodes = [mbs.AddNode(Point2D(referenceCoordinates=[L*(i + 1), 0])) for i in range(2)]
    for n in nodes:
        mbs.AddObject(MassPoint2D(nodeNumber=n, mass=mass, visualization=VMassPoint2D(graphicsData=[graphics.Sphere(radius=0.05, color=graphics.color.steelblue)])))
        mbs.AddLoad(Force(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=n)), loadVector=[0, -mass*g, 0]))
    for (n0, n1) in [(nGround, nodes[0]), (nodes[0], nodes[1])]:
        arguments = dict(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinates(nodeNumber=n0)), mbs.AddMarker(MarkerNodeCoordinates(nodeNumber=n1))],
                         scalingMarker0=np.zeros((1, 2)), constraintUserFunction=UFconstraint)
        if n0 == nGround: #the ground has no coordinates: the point [0, 0] in front of those of the first mass
            arguments['constraintUserFunction'] = lambda mbs, t, i, q, q_t, v: UFconstraint(mbs, t, i, [0, 0] + list(q), q_t, v)
            if jacobianUserFunction is not None:
                arguments['jacobianUserFunction'] = lambda mbs, t, i, q, q_t, v: UFjacobian(mbs, t, i, [0, 0] + list(q), q_t, v)[:, 2:]
        elif jacobianUserFunction is not None:
            arguments['jacobianUserFunction'] = jacobianUserFunction
        mbs.AddObject(CoordinateVectorConstraint(**arguments))
        mbs.AddObject(DistanceConstraint(markerNumbers=[mbs.AddMarker(MarkerNodePosition(nodeNumber=n0)), mbs.AddMarker(MarkerNodePosition(nodeNumber=n1))],
                                         distance=L, activeConnector=False)) #only drawn
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.numberOfSteps = 500
    settings.timeIntegration.endTime = 0.5
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.newton.relativeTolerance = 1e-10
    settings.solution.file.write = False
    settings.solution.storeInternal = storeSolution
    mbs.SolveDynamic(settings)
    return mbs, np.array(mbs.systemData.GetODE2Coordinates())

(mbs, q) = Simulate(UFjacobian, storeSolution=not testIsActive)
agree = 0
for (name, jacobian) in [('sparse', UFjacobianSparse), ('numerical', None)]:
    (mbs2, q2) = Simulate(jacobian)
    difference = np.max(np.abs(q2 - q))
    exu.Print('the Jacobian ' + name + ' against the analytic one: largest difference of the coordinates', difference)
    agree += int(difference < 1e-8)

testResult = q[0] + q[1] + agree
exu.Print('solution of coordinateVectorNumericalJacobianTest=', testResult)
exu.sys['testResult'] = testResult

if not testIsActive:
    mbs.SolutionViewer()
