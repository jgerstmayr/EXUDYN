#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  GeneralContact with dry friction, the implicit solvers against an explicit one: each model is solved with
#           generalized-alpha and with the implicit trapezoidal rule (TrapezoidalIndex2), step 1e-4 s, and with RK44,
#           step 2e-5 s, as the reference; the positions and velocities of the bodies at the end are compared:
#           (A) sphere-sphere: a ball sliding and spinning on a large ground sphere, and two free balls colliding off
#               center, one of them spinning;
#           (B) triangles on a rigid body against spheres: a cube meshed into triangles sliding and turning on four
#               ground spheres until it sticks, and a ball sliding and spinning on its top face until it rolls;
#           (C) ANCFCable2D against circles: a free cable sliding over two ground rollers until it sticks, and a free
#               disc sliding on the cable between them until it rolls; frictionProportionalZone = 0.1 m/s;
#           (C') the model (C) with frictionProportionalZone = 0.01 m/s and keepContactWhilePenetrating = True;
#           (D) spheres on a flexible body: a free ANCFCable2D with a sphere on a MarkerBodyRigid in the middle of each
#               element falls onto a large ground sphere and slides on it.
#           All bodies have friction 0.3 against each other. Measured, the largest difference of a position, a
#           velocity and an angular velocity against RK44: (A) 1.5e-4 m, 1.9e-3 m/s, 1.7e-3 rad/s, from the collision,
#           which the implicit solvers resolve with their step (4e-5 m with a step of 1e-5 s); (B) 1.1e-6 m,
#           5.2e-5 m/s, 3.5e-3 rad/s (the ball, rolling at 17 rad/s); (C) 8.6e-6 m, 2.3e-4 m/s, 1.9e-3 rad/s (the
#           disc, rolling at 6.5 rad/s); (C') 2.1e-6 m, 8.9e-5 m/s, 4.3e-4 rad/s; (D) 2.4e-5 m, 2.3e-3 m/s, converging with the step (1.2e-6 m, 2.4e-4 m/s with
#           a step of 1e-5 s; RK44 with 1e-5 s differs from 2e-5 s by 1e-4 m/s, as the cable vibrates). The
#           tolerances are about 3 times these; the two implicit solvers give the same differences to 2 digits.
#           (B) and (C) do not converge to RK44 with smaller steps (3e-3 rad/s and 1.3e-3 rad/s with a step of 1e-5 s):
#           the implicit solvers end a contact where its force stops pressing, the explicit ones where the penetration
#           ends, while the damping pulls (contactComparisonTest.py); with keepContactWhilePenetrating = True they
#           converge, (B) to 6e-5 rad/s and (C') to 2.1e-7 m, 8.5e-6 m/s, 4.3e-5 rad/s with a step of 1e-5 s.
#           The result is the number of passed checks plus the final velocities of the sliding ball of (A), the cube of
#           (B), the disc of (C) and (C') and the first node of the cable of (D) of generalized-alpha.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-14
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.beams import GenerateBeamElementsAlongLine
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

g = 9.81
mu = 0.3            #dry friction of all pairs
k = 1e5             #contact stiffness of each contact item; two items in contact act in series
d = 50              #contact damping of each contact item; two items in contact act in parallel
tEnd = 0.2

def Build(SC, case):
    """build the model of case 'spheres', 'triangles' or 'ANCF'; return mbs, the bodies to compare and the number of rigid bodies among them, which come first"""
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround()
    gContact = mbs.AddGeneralContact()
    gContact.SetFrictionPairings(mu*np.eye(1))

    def Ball(radius, mass, position, velocity, angularVelocity, gravity, color):
        body = mbs.CreateRigidBody(inertia=InertiaSphere(mass=mass, radius=radius), nodeType=exu.NodeType.RotationRotationVector,
                                   referencePosition=position, initialVelocity=velocity, initialAngularVelocity=angularVelocity,
                                   gravity=gravity, graphicsDataList=[graphics.Sphere(radius=radius, color=color, nTiles=16, addEdges=True)])
        gContact.AddSphereWithMarker(mbs.AddMarker(MarkerBodyRigid(bodyNumber=body)), radius=radius, contactStiffness=k,
                                     contactDamping=d, frictionMaterialIndex=0)
        return body

    def GroundSphere(radius, position):
        gContact.AddSphereWithMarker(mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=position))),
                                     radius=radius, contactStiffness=k, contactDamping=d, frictionMaterialIndex=0)

    if case == 'spheres':
        gContact.frictionProportionalZone = 1e-3
        gContact.SetSearchTreeCellSize(numberOfCells=[2, 2, 2])
        (r, R, m) = (0.05, 1, 0.5)
        GroundSphere(R, [0, 0, -R])
        mbs.SetObjectParameter(oGround, 'VgraphicsData', [graphics.Sphere([0, 0, -R], R, color=graphics.color.lightgrey, nTiles=48)])
        #the ball sliding on the ground sphere starts in its static penetration (two stiffnesses in series)
        bodies = [Ball(r, m, [0, 0, r - m*g/(0.5*k)], [0.5, 0.2, 0], [0, 0, 10], [0, 0, -g], graphics.color.orange),
                  Ball(r, m, [0, 1, 0.5], [1, 0, 0], [0, 0, 30], [0, 0, 0], graphics.color.steelblue),
                  Ball(r, m, [0.2, 1.06, 0.5], [0, 0, 0], [0, 0, 0], [0, 0, 0], graphics.color.steelblue)]
    elif case == 'triangles':
        gContact.frictionProportionalZone = 1e-3
        gContact.SetSearchTreeCellSize(numberOfCells=[4, 4, 2])
        (a, r) = (0.2, 0.02)
        inertiaCube = InertiaCuboid(density=1000, sideLengths=[a, a, a])
        zCube = r + 0.5*a - 0.25*inertiaCube.Mass()*g/(0.5*k) #static penetration on four spheres
        cube = mbs.CreateRigidBody(inertia=inertiaCube, nodeType=exu.NodeType.RotationRotationVector,
                                   referencePosition=[0, 0, zCube], initialVelocity=[0.3, 0.1, 0], initialAngularVelocity=[0, 0, 1],
                                   gravity=[0, 0, -g], graphicsDataList=[graphics.Brick([0, 0, 0], [a, a, a], color=graphics.color.lightgrey, addEdges=True)])
        [points, triangles] = graphics.ToPointsAndTrigs(graphics.Brick([0, 0, 0], [a, a, a]))
        gContact.AddTrianglesRigidBodyBased(rigidBodyMarkerIndex=mbs.AddMarker(MarkerBodyRigid(bodyNumber=cube)), contactStiffness=k,
                                            contactDamping=d, frictionMaterialIndex=0, pointList=points, triangleList=triangles)
        graphicsGround = []
        for (x, y) in [(-0.05, -0.05), (0.05, -0.05), (0.05, 0.05), (-0.05, 0.05)]:
            GroundSphere(r, [x, y, 0])
            graphicsGround += [graphics.Sphere([x, y, 0], r, color=graphics.color.steelblue, nTiles=16)]
        mbs.SetObjectParameter(oGround, 'VgraphicsData', graphicsGround)
        bodies = [cube, Ball(r, 0.1, [-0.05, 0, zCube + 0.5*a + r], [0.5, 0, 0], [0, 0, 20], [0, 0, -g], graphics.color.orange)]
    elif case == 'flexible':
        gContact.frictionProportionalZone = 1e-3
        gContact.SetSearchTreeCellSize(numberOfCells=[4, 2, 1])
        (L, nElements, b, h, E, r, R) = (0.3, 3, 0.01, 0.01, 1e8, 0.02, 1)
        cable = Cable2D(massPerLength=1000*b*h, bendingStiffness=E*b*h**3/12, axialStiffness=E*b*h,
                        bendingDamping=1e-5*E*b*h**3/12, axialDamping=1e-5*E*b*h, visualization=VCable2D(drawHeight=h))
        beamInfo = GenerateBeamElementsAlongLine(mbs, [0, r, 0], [L, r, 0], nElements, beamTemplate=cable, gravity=[0, -g, 0])
        for node in beamInfo['nodes']:
            mbs.SetNodeParameter(node, 'initialVelocities', [0.3, 0, 0, 0])
        graphicsGround = [graphics.Cylinder([0.5*L, -R, -0.01], [0, 0, 0.02], R, color=graphics.color.lightgrey, nTiles=64)]
        GroundSphere(R, [0.5*L, -R, 0])
        for element in beamInfo['elements']:
            gContact.AddSphereWithMarker(mbs.AddMarker(MarkerBodyRigid(bodyNumber=element, localHT=exu.HT(translation=[0.5*L/nElements, 0, 0]))),
                                         radius=r, contactStiffness=k, contactDamping=d, frictionMaterialIndex=0)
        mbs.SetObjectParameter(oGround, 'VgraphicsData', graphicsGround)
        SC.visualizationSettings.contact.show.spheres = True #the spheres on the cable
        bodies = beamInfo['elements']
    else: #'ANCF', and 'ANCFsmallZone' with a small frictionProportionalZone, the contact kept while penetrating
        gContact.frictionProportionalZone = 0.1 if case == 'ANCF' else 0.01
        gContact.keepContactWhilePenetrating = (case == 'ANCFsmallZone')
        gContact.SetSearchTreeCellSize(numberOfCells=[8, 2, 1])
        gContact.ancfCableUseExactMethod = False
        gContact.ancfCableNumberOfContactSegments = 8
        (L, nElements, b, h, E) = (0.6, 6, 0.01, 0.01, 1e9)
        cable = Cable2D(massPerLength=1000*b*h, bendingStiffness=E*b*h**3/12, axialStiffness=E*b*h,
                        bendingDamping=1e-5*E*b*h**3/12, axialDamping=1e-5*E*b*h, visualization=VCable2D(drawHeight=h))
        beamInfo = GenerateBeamElementsAlongLine(mbs, [0, 0, 0], [L, 0, 0], nElements, beamTemplate=cable, gravity=[0, -g, 0])
        for node in beamInfo['nodes']:
            mbs.SetNodeParameter(node, 'initialVelocities', [0.3, 0, 0, 0])
        for element in beamInfo['elements']:
            gContact.AddANCFCable(objectIndex=element, halfHeight=0, contactStiffness=k, contactDamping=d, frictionMaterialIndex=0)
        (r, m) = (0.05, 0.2)
        graphicsGround = []
        for x in [0.1, 0.4]:
            GroundSphere(r, [x, -r, 0])
            graphicsGround += [graphics.Cylinder([x, -r, -0.01], [0, 0, 0.02], r, color=graphics.color.steelblue, nTiles=32)]
        mbs.SetObjectParameter(oGround, 'VgraphicsData', graphicsGround)
        nDisc = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0.2, r, 0], initialVelocities=[0.5, 0, 0]))
        disc = mbs.AddObject(ObjectRigidBody2D(nodeNumber=nDisc, mass=m, inertia=0.5*m*r**2,
                             visualization=VObjectRigidBody2D(graphicsData=[graphics.Cylinder([0, 0, -0.01], [0, 0, 0.02], r, color=graphics.color.orange, nTiles=32),
                                                                            graphics.Arrow([0, 0, 0.011], [0.9*r, 0, 0], 0.1*r, color=graphics.color.black)])))
        mDisc = mbs.AddMarker(MarkerNodeRigid(nodeNumber=nDisc))
        mbs.AddLoad(LoadForceVector(markerNumber=mDisc, loadVector=[0, -m*g, 0]))
        gContact.AddSphereWithMarker(mDisc, radius=r, contactStiffness=k, contactDamping=d, frictionMaterialIndex=0)
        bodies = [disc, beamInfo['elements'][0], beamInfo['elements'][-1]]
    mbs.Assemble()
    nRigid = {'ANCF': 1, 'ANCFsmallZone': 1, 'flexible': 0}.get(case, len(bodies))
    return (mbs, bodies, nRigid)

def Solve(case, solverType, stepSize, show=False):
    """the positions and velocities of the bodies at the end, and the angular velocities of the rigid bodies"""
    SC = exu.SystemContainer()
    (mbs, bodies, nRigid) = Build(SC, case)
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = int(round(tEnd/stepSize))
    simulationSettings.timeIntegration.endTime = tEnd
    simulationSettings.timeIntegration.newton.useModifiedNewton = False
    simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = show #for the SolutionViewer
    mbs.SolveDynamic(simulationSettings, solverType=solverType, index2CheckConstraints=False) #there are no constraints
    if show:
        SC.visualizationSettings.openGL.light0.shadow = 0.3
        mbs.SolutionViewer()
    O = exu.OutputVariableType
    return [np.concatenate([mbs.GetObjectOutputBody(body, variable, [0, 0, 0]) for body in bodies]) for variable in [O.Position, O.Velocity]] + [
            np.concatenate([mbs.GetObjectOutputBody(body, O.AngularVelocity, [0, 0, 0]) for body in bodies[0:nRigid]] + [[0.]])]

#tolerances of the position, the velocity and the angular velocity; (D) has no rigid body
tolerances = {'spheres': [5e-4, 6e-3, 5e-3], 'triangles': [5e-6, 2e-4, 1e-2], 'ANCF': [2.5e-5, 7e-4, 6e-3],
              'ANCFsmallZone': [6e-6, 2.7e-4, 1.3e-3], 'flexible': [6e-5, 6e-3, 1]}
checks = []
u = 0
for (case, tol) in tolerances.items():
    reference = Solve(case, exu.DynamicSolverType.RK44, 2e-5)
    for solverType in [exu.DynamicSolverType.GeneralizedAlpha, exu.DynamicSolverType.TrapezoidalIndex2]:
        result = Solve(case, solverType, 1e-4)
        differences = [np.max(np.abs(result[i] - reference[i])) for i in range(3)]
        exu.Print(case + ',', str(solverType).split('.')[-1], 'against RK44: largest difference of position, velocity, angular velocity', differences)
        checks += [differences[i] < tol[i] for i in range(3)]
        if solverType == exu.DynamicSolverType.GeneralizedAlpha:
            u += np.sum(result[1][0:3])

u += sum(checks)
exu.Print('checks:', checks)
exu.Print('solution of generalContactImplicitFrictionTest=', u)
exu.sys['testResult'] = u

if not testIsActive:
    for case in tolerances:
        Solve(case, exu.DynamicSolverType.GeneralizedAlpha, 1e-4, show=True)
