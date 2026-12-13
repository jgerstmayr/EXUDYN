#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  exudyn.analysis.nonlinear.BifurcationDiagram with the Duffing oscillator in a double well,
#           xddot + delta xdot - x + x^3 = F cos(omega t), delta = 0.3, omega = 1.2: over the load amplitude F the
#           period doubling into chaos of Guckenheimer and Holmes 1983 - period 1 at F = 0.2, 2 at 0.28, 4 at 0.29,
#           5 at 0.37, chaos at 0.5 - in the stroboscopic section; the maxima and the crossing of the velocity
#           through zero as the other sections; carryState following the branch.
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
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
from exudyn.analysis import BifurcationDiagram
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)
storedCheckMemoryAllocations = exu.solver.solverCheckMemoryAllocations
exu.solver.solverCheckMemoryAllocations = False #the Python user functions allocate in every step

(delta, omega) = (0.3, 1.2)
T = 2*np.pi/omega   #the period of the excitation

SC = exu.SystemContainer()
mbs = SC.AddSystem()
nMass = mbs.AddNode(Node1D(referenceCoordinates=[0], initialCoordinates=[1.]))
mbs.AddObject(Mass1D(nodeNumber=nMass, mass=1))
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
mMass = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nMass, coordinate=0))

def SpringForce(mbs, t, itemNumber, u, v, k, d, offset): #the double well: negative linear, positive cubic stiffness
    return -u + u**3 + delta*v
mbs.AddObject(CoordinateSpringDamper(markerNumbers=[mGround, mMass], springForceUserFunction=SpringForce))

mbs.variables['F'] = 0.
def LoadFunction(mbs, t, load):
    return mbs.variables['F']*cMath.cos(omega*t)
mbs.AddLoad(LoadCoordinate(markerNumber=mMass, load=1, loadUserFunction=LoadFunction))

#the position and the velocity in one sensor, [x, v]
def StateSensor(mbs, t, sensorNumbers, factors, configuration):
    return [mbs.GetNodeOutput(nMass, exu.OutputVariableType.Coordinates, configuration),
            mbs.GetNodeOutput(nMass, exu.OutputVariableType.Coordinates_t, configuration)]
sState = mbs.AddSensor(SensorUserFunction(sensorUserFunction=StateSensor, storeInternal=True, writeToFile=False))
mbs.Assemble()

def SetLoadAmplitude(mbs, value):
    mbs.variables['F'] = value

def NumberOfPoints(points, tolerance=1e-3):
    """the number of distinct points: one more than the gaps between the sorted points larger than tolerance"""
    if len(points) == 0:
        return 0
    return 1 + int(np.sum(np.diff(np.sort(points)) > tolerance))

checks = []
amplitudes = [0.2, 0.28, 0.29, 0.37, 0.5]
expected = [1, 2, 4, 5, None] #None: chaos, every point another
settings = dict(tTransient=100*T, tRecord=32*T, stepSize=T/60, solverType=exu.DynamicSolverType.RK44)

#the stroboscopic section, each amplitude from the same initial values
(F, x) = BifurcationDiagram(mbs, SetLoadAmplitude, amplitudes, sState, sectionPeriod=T, **settings)
for (value, n) in zip(amplitudes, expected):
    points = x[F == value]
    exu.Print('F =', value, ':', len(points), 'points in the stroboscopic section,', NumberOfPoints(points), 'distinct')
    checks += [len(points) == 32]
    checks += [NumberOfPoints(points) == n] if n is not None else [NumberOfPoints(points) > 25]

#the period-2 motion in the other sections: the maxima of the position, and the position where the velocity
#crosses zero upwards (its minima); a value of each per period, two distinct ones
(F, xMaxima) = BifurcationDiagram(mbs, SetLoadAmplitude, [0.28], sState, **settings)
(F, xMinima) = BifurcationDiagram(mbs, SetLoadAmplitude, [0.28], sState, crossingComponent=1, **settings)
exu.Print('F = 0.28: maxima', NumberOfPoints(xMaxima), 'distinct of', len(xMaxima), '; minima', NumberOfPoints(xMinima),
          'distinct of', len(xMinima))
checks += [NumberOfPoints(xMaxima) == 2, NumberOfPoints(xMinima) == 2, np.all(xMinima < np.min(xMaxima))]

#carryState: the branch followed as the amplitude rises, each simulation from the end of the previous one
(F, x) = BifurcationDiagram(mbs, SetLoadAmplitude, amplitudes[0:3], sState, sectionPeriod=T, carryState=True,
                            **settings)
counts = [NumberOfPoints(x[F == value]) for value in amplitudes[0:3]]
exu.Print('carryState: distinct points', counts)
checks += [counts == expected[0:3]]
checks += [mbs.systemData.GetSystemState(exu.ConfigurationType.Initial)[0][0] == 1.] #the initial values set back

exu.solver.solverCheckMemoryAllocations = storedCheckMemoryAllocations

failed = len(checks) - sum(checks)
exu.Print('failed checks:', failed, checks)
testResult = failed
exu.Print('solution of bifurcationDiagramTest=', testResult)
exu.sys['testResult'] = testResult
