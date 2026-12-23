#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  mbs.SolveKinematic with a flexible component: a coordinate x1 driven by x1 = sin(2t), a mass at x2 held
#           by a spring to x1 and a nonlinear spring with damper to the ground (degree of freedom 1); x2 follows the
#           static equilibrium, its velocity and acceleration are the time derivatives of the equilibrium, against the
#           analytic tangent; the drive force with the inertia loads, the deflection of x2 under them to first order;
#           without the springs the free coordinate stops the solver at the first time point.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-06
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

checks = []
(m1, m2) = (2., 3.)
(k1, k2, k3, d) = (100., 50., 400., 3.)   #springs, the cubic stiffness of the second, a damper

def Model(withSprings):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsData=[
        graphics.CheckerBoard(point=[0, 0, -0.1], size=3, nTiles=12)])))
    nGround = mbs.AddNode(NodePointGround())
    n1 = mbs.AddNode(Node1D(referenceCoordinates=[0]))
    n2 = mbs.AddNode(Node1D(referenceCoordinates=[0]))
    #the masses drawn at y = 0.5 (driven) and y = 0 (on the springs), moving along x
    mbs.AddObject(Mass1D(nodeNumber=n1, mass=m1, referencePosition=[0, 0.5, 0], visualization=VMass1D(graphicsData=[
        graphics.Brick(size=[0.1, 0.1, 0.1], color=graphics.color.red)])))
    mbs.AddObject(Mass1D(nodeNumber=n2, mass=m2, referencePosition=[0, 0, 0], visualization=VMass1D(graphicsData=[
        graphics.Sphere(radius=0.08, color=graphics.color.blue, nTiles=24)])))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    m1x = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=n1, coordinate=0))
    m2x = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=n2, coordinate=0))
    if withSprings:
        mbs.AddObject(CoordinateSpringDamper(markerNumbers=[m1x, m2x], stiffness=k1))
        mbs.AddObject(CoordinateSpringDamper(markerNumbers=[mGround, m2x], stiffness=k2, damping=d,
            springForceUserFunction=lambda mbs, t, itemNumber, u, v, k, d, offset: k*u + k3*u**3 + d*v))
    oDrive = mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, m1x],
                                                offsetUserFunction=lambda mbs, t, itemNumber, offset: cMath.sin(2*t)))
    sDrive = mbs.AddSensor(SensorObject(objectNumber=oDrive, outputVariableType=exu.OutputVariableType.Force, storeInternal=True))
    mbs.Assemble()
    return SC, mbs, n1, n2, sDrive

SC, mbs, n1, n2, sDrive = Model(True)
settings = exu.SimulationSettings()
settings.kinematicSolver.endTime = np.pi
settings.kinematicSolver.numberOfSteps = 40
settings.kinematicSolver.verboseMode = 0
settings.solution.file.write = False
settings.solution.storeInternal = not testIsActive #for the SolutionViewer
outputs = []
for n in [n1, n2]:
    for variableType in [exu.OutputVariableType.Coordinates, exu.OutputVariableType.Coordinates_t, exu.OutputVariableType.Coordinates_tt]:
        outputs += [mbs.AddSensor(SensorNode(nodeNumber=n, outputVariableType=variableType, storeInternal=False, writeToFile=False))]
mbs.Assemble()
result = mbs.SolveKinematic(settings, outputs=outputs)
t = result['time']
(x1, v1, a1, x2, v2, a2) = result['outputs'].T
#the equilibrium of the mass: k1 (x2 - x1) + k2 x2 + k3 x2^3 = 0; its tangent stiffness Kt; dx2/dx1 = k1/Kt
Kt = k1 + k2 + 3*k3*x2**2
ratio = k1/Kt
x1d, x1dd = 2*cMath.cos(2*t), -4*cMath.sin(2*t)
v2Analytic = ratio*x1d
a2Analytic = ratio*x1dd - ratio*6*k3*x2*v2Analytic/Kt*x1d
#the drive force: m1 a1 + k1 (x1 - x2) and the force k1 dx2 of the deflection dx2 = (m2 a2 + d v2)/Kt of the mass
#under its inertia and damping load
force = m1*a1 + k1*(x1 - x2) + k1*(m2*a2 + d*v2)/Kt
errors = [np.max(abs(x1 - cMath.sin(2*t))), np.max(abs(k1*(x2 - x1) + k2*x2 + k3*x2**3)), np.max(abs(v1 - x1d)),
          np.max(abs(v2 - v2Analytic)), np.max(abs(a1 - x1dd)), np.max(abs(a2 - a2Analytic)),
          np.max(abs(mbs.GetSensorStoredData(sDrive)[:, 1] + force))]
exu.Print('compliant: errors x1, equilibrium, v1, v2, a1, a2, drive force', errors, '; x2 in', [min(x2), max(x2)])
checks += [errors[0] < 1e-14, errors[1] < 1e-11, errors[2] < 1e-10, errors[3] < 1e-10, errors[4] < 1e-8,
           errors[5] < 1e-8, errors[6] < 1e-6]
checks += [max(x2) > 0.3, min(x2) < -0.3]
if not testIsActive:
    mbs.SolutionViewer()

#without the springs, the mass has no stiffness: the solver stops at the first time point and names the degree of freedom
SC, mbs, n1, n2, sDrive = Model(False)
message = ''
try:
    mbs.SolveKinematic(settings)
except exu.SolverError as error:
    message = str(error) + ' '.join(getattr(error, '__notes__', []))
exu.Print('a free coordinate:', message.split('\n')[0])
checks += ['singular' in message, 'degree of freedom 1' in message]

failed = len(checks) - sum(checks)
exu.Print('failed checks:', failed, checks)
testResult = failed
exu.Print('solution of kinematicSolverCompliantTest=', testResult)
exu.sys['testResult'] = testResult
