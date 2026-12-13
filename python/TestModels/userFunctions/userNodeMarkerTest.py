#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  MarkerNodeUser (#3236), a coordinate marker on several nodes whose value and Jacobian are Python user
#           functions of the coordinates of these nodes. (1) The sum of the x-displacements of two mass points held
#           at zero by a CoordinateConstraint: the mass points keep their opposite velocities. (2) The distance of two
#           mass points as the coordinate, held at its initial value by a CoordinateConstraint, against
#           ObjectConnectorDistance; the second point swings about the first, which is fixed, under gravity. (3) A
#           CoordinateSpringDamper and a LoadCoordinate on the marker of one coordinate, against MarkerNodeCoordinate.
#           (4) What the marker refuses: a connector without the Jacobian function at Assemble, a Jacobian of the
#           wrong size, a node with ODE1 coordinates; and the type it reports. Run alone, it shows the pendulum of (2).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-14
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('userNodeMarkerTest: FAILED:', text)

def Settings(numberOfSteps=200, endTime=1.):
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = numberOfSteps
    simulationSettings.timeIntegration.endTime = endTime
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.solution.file.write = False
    return simulationSettings

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the sum of two displacements held at zero
SC = exu.SystemContainer()
mbs = SC.AddSystem()
nA = mbs.AddNode(NodePoint(referenceCoordinates=[0,0,0], initialVelocities=[0.5,0,0]))
nB = mbs.AddNode(NodePoint(referenceCoordinates=[1,0,0], initialVelocities=[-0.5,0,0]))
mbs.AddObject(MassPoint(nodeNumber=nA, mass=1))
mbs.AddObject(MassPoint(nodeNumber=nB, mass=3))
def UFsum(mbs, t, itemNumber, qRef, qTotal, q_t, parameters):
    return (qTotal[0]-qRef[0]) + (qTotal[3]-qRef[3])
def UFsumJacobian(mbs, t, itemNumber, qRef, qTotal, q_t, parameters):
    return [1,0,0, 1,0,0]
mSum = mbs.AddMarker(MarkerNodeUser(nodeNumbers=[nA, nB], coordinateUserFunction=UFsum, coordinateJacobianUserFunction=UFsumJacobian))
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mSum]))
mbs.Assemble()
Check(mbs.GetMarker(mSum)['markerType'] == 'NodeUser', 'markerType ' + str(mbs.GetMarker(mSum)['markerType']))
mbs.SolveDynamic(Settings())
#no force acts: the mass points keep their velocities, which fulfill the constraint, u_A = 0.5 and u_B = -0.5 at t=1
uA = mbs.GetNodeOutput(nA, exu.OutputVariableType.Displacement)[0]
uB = mbs.GetNodeOutput(nB, exu.OutputVariableType.Displacement)[0]
Check(abs(uA + uB) < 1e-10 and abs(uA - 0.5) < 1e-10, 'displacements %g, %g' % (uA, uB))
u = uA
exu.Print('(1) u_A = %.12f' % uA)

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the distance of two points as the coordinate, against ObjectConnectorDistance
L = 0.8
def Pendulum(userMarker):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nFixed = mbs.AddNode(NodePointGround(referenceCoordinates=[0,0,0]))
    nMoving = mbs.AddNode(NodePoint(referenceCoordinates=[L,0,0], initialVelocities=[0,0,1]))
    mbs.AddObject(MassPoint(nodeNumber=nMoving, mass=2, visualization=VMassPoint(graphicsData=[graphics.Sphere(radius=0.05, color=graphics.color.red)])))
    mbs.AddLoad(Force(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nMoving)), loadVector=[0,-9.81*2,0]))
    if userMarker:
        def UFdistance(mbs, t, itemNumber, qRef, qTotal, q_t, parameters):
            return cMath.norm(np.array(qTotal[0:3]))
        def UFdistanceJacobian(mbs, t, itemNumber, qRef, qTotal, q_t, parameters):
            p = np.array(qTotal[0:3])
            return p/cMath.norm(p)
        #the ground node has no coordinates: the user functions get those of the moving node only
        mDistance = mbs.AddMarker(MarkerNodeUser(nodeNumbers=[nFixed, nMoving], coordinateUserFunction=UFdistance,
                                                 coordinateJacobianUserFunction=UFdistanceJacobian))
        mOffset = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nFixed, coordinate=0))
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mOffset, mDistance], offset=L))
    else:
        mbs.AddObject(DistanceConstraint(markerNumbers=[mbs.AddMarker(MarkerNodePosition(nodeNumber=nFixed)),
                                                        mbs.AddMarker(MarkerNodePosition(nodeNumber=nMoving))], distance=L))
    mbs.Assemble()
    simulationSettings = Settings(400, 1.)
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = userMarker and not testIsActive #for the SolutionViewer
    simulationSettings.timeIntegration.newton.useModifiedNewton = True #the Jacobian of the user marker has no derivative
    mbs.SolveDynamic(simulationSettings)
    return (SC, mbs, np.array(mbs.GetNodeOutput(nMoving, exu.OutputVariableType.Position)))

(SCpendulum, mbsPendulum, pUser) = Pendulum(True)
(_, _, pDistance) = Pendulum(False)
exu.Print('(2) position', pUser, 'ConnectorDistance', pDistance)
Check(cMath.norm(pUser - pDistance) < 1e-7, 'distance marker against ObjectConnectorDistance: %g' % cMath.norm(pUser - pDistance))
Check(abs(cMath.norm(pUser) - L) < 1e-8, 'distance kept')
u += pUser[1]

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) a spring-damper and a load on the marker of one coordinate, against MarkerNodeCoordinate
def Oscillator(userMarker):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    n = mbs.AddNode(NodePoint(referenceCoordinates=[0.5,0,0], initialCoordinates=[0,0.1,0]))
    mbs.AddObject(MassPoint(nodeNumber=n, mass=1))
    if userMarker:
        m = mbs.AddMarker(MarkerNodeUser(nodeNumbers=[n], coordinateUserFunction=lambda mbs, t, i, qRef, q, q_t, par: q[1]-qRef[1],
                                         coordinateJacobianUserFunction=lambda mbs, t, i, qRef, q, q_t, par: [0,1,0]))
    else:
        m = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=n, coordinate=1))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    mbs.AddObject(CoordinateSpringDamper(markerNumbers=[mGround, m], stiffness=100, damping=1))
    mbs.AddLoad(LoadCoordinate(markerNumber=m, load=2))
    mbs.Assemble()
    mbs.SolveDynamic(Settings())
    return mbs.GetNodeOutput(n, exu.OutputVariableType.Displacement)[1]

(yUser, yNode) = (Oscillator(True), Oscillator(False))
exu.Print('(3) y', yUser, 'MarkerNodeCoordinate', yNode)
Check(abs(yUser - yNode) < 1e-8, #the Jacobian of the spring-damper on the user marker is numerical
      'spring-damper and load against MarkerNodeCoordinate: %g' % (yUser - yNode))
u += yUser

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) what the marker refuses
def Raises(function, text):
    try:
        function()
    except Exception:
        return
    Check(False, text + ' was not refused')

def Refused(case):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    n = mbs.AddNode(NodePoint(referenceCoordinates=[0,0,0]))
    mbs.AddObject(MassPoint(nodeNumber=n, mass=1))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    value = lambda mbs, t, i, qRef, q, q_t, par: q[0]
    if case == 'noJacobian':
        m = mbs.AddMarker(MarkerNodeUser(nodeNumbers=[n], coordinateUserFunction=value))
    elif case == 'jacobianSize':
        m = mbs.AddMarker(MarkerNodeUser(nodeNumbers=[n], coordinateUserFunction=value,
                                         coordinateJacobianUserFunction=lambda mbs, t, i, qRef, q, q_t, par: [1,0]))
    else: #a node with ODE1 coordinates
        nODE1 = mbs.AddNode(NodeGenericODE1(referenceCoordinates=[0], initialCoordinates=[0], numberOfODE1Coordinates=1))
        m = mbs.AddMarker(MarkerNodeUser(nodeNumbers=[n, nODE1], coordinateUserFunction=value,
                                         coordinateJacobianUserFunction=lambda mbs, t, i, qRef, q, q_t, par: [1,0,0]))
    mbs.AddObject(CoordinateSpringDamper(markerNumbers=[mGround, m], stiffness=100))
    def Run():
        mbs.Assemble()
        mbs.SolveDynamic(Settings(10, 0.01))
    Raises(Run, case)

for case in ['noJacobian', 'jacobianSize', 'ODE1node']:
    Refused(case)

exu.Print('userNodeMarkerTest: failed checks:', errors)
u += errors
exu.Print('solution of userNodeMarkerTest=', u)

exu.sys['testResult'] = u

if not testIsActive:
    mbsPendulum.SolutionViewer()
