#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  SolveStatic with ODE1 coordinates, next to a spring-mass system of ODE2 coordinates: with
#           staticSolver.constrainODE1Coordinates=True (the default) the ODE1 coordinates of an ObjectGenericODE1,
#           ydot = A y + f, keep their initial values; with False they are solved for the steady state
#           y = -A^{-1} f. The ODE2 coordinate takes its static deflection in both cases.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-05
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

A = np.array([[-2., 1.], [0.5, -3.]])   #the ODE1 equations ydot = A y + f
f = np.array([1., 4.])
y0 = [5., 2.]                           #the initial ODE1 coordinates
(k, force) = (2000., 10.)               #the spring of the ODE2 coordinate and its load

result = 0
for constrain in [True, False]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nODE1 = mbs.AddNode(NodeGenericODE1(referenceCoordinates=[0, 0], initialCoordinates=y0, numberOfODE1Coordinates=2))
    mbs.AddObject(ObjectGenericODE1(nodeNumbers=[nODE1], systemMatrix=A, rhsVector=f))

    nMass = mbs.AddNode(Node1D(referenceCoordinates=[0]))
    mbs.AddObject(Mass1D(mass=1, nodeNumber=nMass))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    mMass = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nMass, coordinate=0))
    mbs.AddObject(CoordinateSpringDamper(markerNumbers=[mGround, mMass], stiffness=k))
    mbs.AddLoad(LoadCoordinate(markerNumber=mMass, load=force))
    mbs.Assemble()

    settings = exu.SimulationSettings()
    settings.staticSolver.constrainODE1Coordinates = constrain
    settings.staticSolver.verboseMode = 0
    settings.solution.file.write = False
    mbs.SolveStatic(settings)

    y = mbs.systemData.GetODE1Coordinates()
    u = mbs.GetNodeOutput(nMass, exu.OutputVariableType.Coordinates)
    yExpected = np.array(y0) if constrain else -np.linalg.solve(A, f)
    exu.Print('constrainODE1Coordinates =', constrain, ': y =', y, ', expected', yExpected, '; u =', u, ', expected', force/k)
    result += sum(y) + u

testResult = result
exu.Print('solution of staticSolverODE1Test=', testResult)
exu.sys['testResult'] = testResult
