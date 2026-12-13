#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  exudyn.analysis.nonlinear.LargestLyapunovExponent and exudyn.signalProcessing.ZeroOneTestForChaos:
#           the Lorenz system (ODE1, sigma=10, rho=28, b=8/3) with its exponent 0.906 and K near 1; a damped
#           oscillator, whose exponent is -d/(2m), with the weights that scale positions and velocities; a double
#           pendulum of two mass points on distance constraints, regular at small swings (exponent about 0, K near 0)
#           and chaotic from the horizontal (a positive exponent), with the neighbour on the constraints and a solver
#           that keeps the constraints on the velocity level.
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
from exudyn.analysis import LargestLyapunovExponent
from exudyn.signalProcessing import ZeroOneTestForChaos
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the Lorenz system as ODE1 equations
(sigma, rho, b) = (10., 28., 8./3.)
def Lorenz(mbs):
    n = mbs.AddNode(NodeGenericODE1(referenceCoordinates=[0, 0, 0], initialCoordinates=[1., 1., 1.],
                                    numberOfODE1Coordinates=3))
    def RHS(mbs, t, itemNumber, q):
        return [sigma*(q[1] - q[0]), q[0]*(rho - q[2]) - q[1], q[0]*q[1] - b*q[2]]
    mbs.AddObject(ObjectGenericODE1(nodeNumbers=[n], rhsUserFunction=RHS))
    return mbs.AddSensor(SensorNode(nodeNumber=n, outputVariableType=exu.OutputVariableType.Coordinates,
                                    storeInternal=True, writeToFile=False))

(exponent, times, estimates) = LargestLyapunovExponent(Lorenz, tEnd=210, interval=1., stepSize=0.01, tTransient=10)
exu.Print('Lorenz: largest Lyapunov exponent', exponent, '(literature 0.906)')
checks += [abs(exponent - 0.906) < 0.05, len(times) == 200 and times[-1] == 210]

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a damped linear oscillator: the distance decays as exp(-d/(2m) t); with the positions weighted by the natural
#frequency the norm of the state does not oscillate within a period
(m, k, d) = (1., 100., 2.)
def Oscillator(mbs):
    n = mbs.AddNode(Node1D(referenceCoordinates=[0], initialCoordinates=[0.1]))
    mbs.AddObject(Mass1D(nodeNumber=n, mass=m))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    mMass = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=n, coordinate=0))
    mbs.AddObject(CoordinateSpringDamper(markerNumbers=[mGround, mMass], stiffness=k, damping=d))

(exponent, times, estimates) = LargestLyapunovExponent(Oscillator, tEnd=20, interval=0.5, stepSize=0.001,
                                                       weights=[np.sqrt(k/m), 1.])
exu.Print('damped oscillator: exponent', exponent, ', -d/(2m) =', -d/(2*m))
checks += [abs(exponent + d/(2*m)) < 0.01]

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a double pendulum of two mass points on distance constraints, started at rest at the angle phi0 of both links
(L, g) = (1., 9.81)
def DoublePendulum(mbs, phi0):
    nGround = mbs.AddNode(NodePointGround())
    markers = [mbs.AddMarker(MarkerNodePosition(nodeNumber=nGround))]
    for i in [1, 2]:
        n = mbs.AddNode(Point2D(referenceCoordinates=[i*L*cMath.sin(phi0), -i*L*cMath.cos(phi0)]))
        mbs.AddObject(MassPoint2D(nodeNumber=n, mass=1))
        markers += [mbs.AddMarker(MarkerNodePosition(nodeNumber=n))]
        mbs.AddLoad(Force(markerNumber=markers[-1], loadVector=[0, -g, 0]))
        mbs.AddObject(DistanceConstraint(markerNumbers=markers[-2:], distance=L))
    return mbs.AddSensor(SensorNode(nodeNumber=n, outputVariableType=exu.OutputVariableType.Position,
                                    storeInternal=True, writeToFile=False))

settings = exu.SimulationSettings()
settings.solution.file.write = False
settings.timeIntegration.verboseMode = 0
pendulum = dict(tEnd=100, interval=0.5, stepSize=0.002, simulationSettings=settings,
                solverType=exu.DynamicSolverType.TrapezoidalGGL)
(exponentSmall, times, estimates) = LargestLyapunovExponent(lambda mbs: DoublePendulum(mbs, 0.1), **pendulum)
(exponentLarge, times, estimates) = LargestLyapunovExponent(lambda mbs: DoublePendulum(mbs, 2.5), **pendulum)
exu.Print('double pendulum: exponent', exponentSmall, 'at small swings,', exponentLarge, 'from phi0 = 2.5')
checks += [abs(exponentSmall) < 0.05, exponentLarge > 0.5]
checks += [settings.timeIntegration.automaticStepSize == True] #set back

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the 0-1 test on one signal: x of the Lorenz system, the horizontal position of the lower mass at small swings
def Signal(CreateModel, tEnd, stepSize, solverType, simulationSettings):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    sensor = CreateModel(mbs)
    mbs.Assemble()
    simulationSettings.timeIntegration.endTime = tEnd
    simulationSettings.timeIntegration.numberOfSteps = int(round(tEnd/stepSize))
    mbs.SolveDynamic(simulationSettings, solverType=solverType)
    return mbs.GetSensorStoredData(sensor)

data = Signal(Lorenz, 300, 0.01, exu.DynamicSolverType.RK44, settings)
KLorenz = ZeroOneTestForChaos(data[2000::10, 1]) #after the transient, every 0.1 s
data = Signal(lambda mbs: DoublePendulum(mbs, 0.1), 200, 0.005, exu.DynamicSolverType.TrapezoidalGGL, settings)
KPendulum = ZeroOneTestForChaos(data[::100, 1]) #every 0.5 s
exu.Print('0-1 test: K =', KLorenz, 'for the Lorenz system,', KPendulum, 'for the double pendulum at small swings')
checks += [KLorenz > 0.9, abs(KPendulum) < 0.2]

failed = len(checks) - sum(checks)
exu.Print('failed checks:', failed, checks)
testResult = failed
exu.Print('solution of lyapunovExponentTest=', testResult)
exu.sys['testResult'] = testResult
