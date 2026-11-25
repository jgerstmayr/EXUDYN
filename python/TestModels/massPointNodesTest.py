#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Mass points on nodes with more coordinates than the position: MassPoint2D on NodePoint2D,
#           NodePoint2DSlope1 and NodeRigidBody2D, MassPoint on NodePoint, NodePointSlope1, NodePointSlope12 and
#           NodeRigidBodyRxyz, each a pendulum on a spring with gravity on MarkerBodyMass and a force on
#           MarkerNodePosition, the further coordinates of the node fixed; all move as the mass point on the plain point
#           node, implicit and explicit. A point mass at the tip of an ANCFCable2D cantilever under gravity bends it as
#           the force m g at the tip node. ObjectRigidBody2D and ObjectBeamGeometricallyExact2D on NodePoint2DSlope1, and
#           ObjectBeamGeometricallyExact on NodePointSlope23 are refused at Assemble.
#           The result is the number of passed checks plus the tip deflection of the cable in mm.
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-22
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []

#the node with the position [1,0(,0)] and further coordinates of its kind
def AddNode(mbs, kind):
    if kind == 'Point2D': return mbs.AddNode(NodePoint2D(referenceCoordinates=[1, 0])), 2
    if kind == 'Point2DSlope1': return mbs.AddNode(NodePoint2DSlope1(referenceCoordinates=[1, 0, 1, 0])), 4
    if kind == 'RigidBody2D': return mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[1, 0, 0])), 3
    if kind == 'Point': return mbs.AddNode(NodePoint(referenceCoordinates=[1, 0, 0])), 3
    if kind == 'PointSlope1': return mbs.AddNode(NodePointSlope1(referenceCoordinates=[1, 0, 0, 1, 0, 0])), 6
    if kind == 'PointSlope12': return mbs.AddNode(NodePointSlope12(referenceCoordinates=[1, 0, 0, 1, 0, 0, 0, 1, 0])), 9
    if kind == 'RigidBodyRxyz': return mbs.AddNode(NodeRigidBodyRxyz(referenceCoordinates=[1, 0, 0, 0, 0, 0])), 6

def Pendulum(nodeKind, is2D, explicit):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ground = mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsData=[
        graphics.CheckerBoard(point=[0, 0, -0.1], normal=[0, 0, 1], size=4)])))
    node, nCoordinates = AddNode(mbs, nodeKind)
    gList = [graphics.Sphere(radius=0.05, color=graphics.color.red)]
    if is2D:
        body = mbs.AddObject(MassPoint2D(nodeNumber=node, mass=2, visualization=VMassPoint2D(graphicsData=gList)))
    else:
        body = mbs.AddObject(MassPoint(nodeNumber=node, mass=2, visualization=VMassPoint(graphicsData=gList)))
    mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=ground))
    mBody = mbs.AddMarker(MarkerBodyPosition(bodyNumber=body))
    mbs.AddObject(SpringDamper(markerNumbers=[mGround, mBody], stiffness=1000, damping=1, referenceLength=1))
    mbs.AddLoad(Gravity(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=body)), loadVector=[0, -9.81, 0]))
    mbs.AddLoad(Force(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=node)), loadVector=[0.5, 0, 0]))
    #the coordinates beyond the position have no mass here: fixed
    mFixed = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for i in range(2 if is2D else 3, nCoordinates):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mFixed, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=i))],
                                           visualization=VCoordinateConstraint(show=False)))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.endTime = 0.5
    settings.timeIntegration.numberOfSteps = 2000 if explicit else 200
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    mbs.SolveDynamic(settings, solverType=exu.DynamicSolverType.RK44 if explicit else exu.DynamicSolverType.GeneralizedAlpha)
    return SC, mbs, mbs.GetNodeOutput(node, exu.OutputVariableType.Position)

positions = []
for (is2D, nodes) in [(True, ['Point2D', 'Point2DSlope1', 'RigidBody2D']),
                      (False, ['Point', 'PointSlope1', 'PointSlope12', 'RigidBodyRxyz'])]:
    for explicit in [False, True]:
        p0 = None
        for nodeKind in nodes:
            SC, mbs, p = Pendulum(nodeKind, is2D, explicit)
            if p0 is None:
                p0 = p
                positions += [p]
            exu.Print(nodeKind, 'explicit' if explicit else 'implicit', p)
            checks += [np.max(np.abs(p - p0)) < 1e-12]
exu.Print('2D and 3D mass point equal:', np.max(np.abs(positions[0] - positions[2])) < 1e-12)

#a point mass at the tip of a cantilever cable, statically under gravity, against the force m g at the tip node
def Cantilever(tipMass):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    L, nElements, m, g = 1., 8, 0.5, 9.81
    nodes = [mbs.AddNode(NodePoint2DSlope1(referenceCoordinates=[i*L/nElements, 0, 1, 0])) for i in range(nElements+1)]
    for i in range(nElements):
        mbs.AddObject(ObjectANCFCable2D(nodeNumbers=[nodes[i], nodes[i+1]], physicsLength=L/nElements, physicsMassPerLength=0.1,
                                        physicsBendingStiffness=10, physicsAxialStiffness=1e5))
    mFixed = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for i in range(4): #clamped
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mFixed, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[0], coordinate=i))]))
    tipNode = nodes[-1]
    if tipMass:
        tip = mbs.AddObject(MassPoint2D(nodeNumber=tipNode, mass=m))
        mbs.AddLoad(Gravity(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=tip)), loadVector=[0, -g, 0]))
    else:
        mbs.AddLoad(Force(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=tipNode)), loadVector=[0, -m*g, 0]))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.staticSolver.verboseMode = 0
    settings.solution.file.write = False
    mbs.SolveStatic(settings)
    return -mbs.GetNodeOutput(tipNode, exu.OutputVariableType.Displacement)[1]

deflection = Cantilever(True)
deflectionForce = Cantilever(False)
exu.Print('tip deflection with the mass point', deflection, ', with the force', deflectionForce, ', linear m g L^3/(3 EI)', 0.5*9.81/30)
checks += [abs(deflection - deflectionForce) < 1e-12]

#refused: rigid bodies and geometrically exact beams on nodes of slopes
def Refused(kind):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    if kind == 'RigidBody2D':
        n = mbs.AddNode(NodePoint2DSlope1(referenceCoordinates=[0, 0, 1, 0]))
        mbs.AddObject(ObjectRigidBody2D(nodeNumber=n, physicsMass=1, physicsInertia=1))
    elif kind == 'Beam2D':
        n0 = mbs.AddNode(NodePoint2DSlope1(referenceCoordinates=[0, 0, 1, 0]))
        n1 = mbs.AddNode(NodePoint2DSlope1(referenceCoordinates=[1, 0, 1, 0]))
        mbs.AddObject(ObjectBeamGeometricallyExact2D(nodeNumbers=[n0, n1], physicsLength=1, physicsMassPerLength=1,
                                                     physicsCrossSectionInertia=1, physicsBendingStiffness=1,
                                                     physicsAxialStiffness=1, physicsShearStiffness=1))
    else:
        n0 = mbs.AddNode(NodePointSlope23(referenceCoordinates=[0, 0, 0, 0, 1, 0, 0, 0, 1]))
        n1 = mbs.AddNode(NodePointSlope23(referenceCoordinates=[1, 0, 0, 0, 1, 0, 0, 0, 1]))
        mbs.AddObject(ObjectBeamGeometricallyExact(nodeNumbers=[n0, n1], physicsLength=1))
    try:
        mbs.Assemble()
        return False
    except exu.ExudynError as e:
        exu.Print(kind, 'refused:', str(e).split('\n')[0][:120])
        return True

checks += [Refused('RigidBody2D'), Refused('Beam2D'), Refused('Beam3D')]

if not testIsActive:
    SC, mbs, p = Pendulum('Point2DSlope1', True, False)
    SC.visualizationSettings.openGL.light0.shadow = 0.3
    SC.visualizationSettings.nodes.show = False
    mbs.SolutionViewer()

u = float(sum(checks) + round(deflection*1e3, 6))
exu.Print('checks', checks)
exu.Print('solution of massPointNodesTest=', u)
exu.sys['testResult'] = u
