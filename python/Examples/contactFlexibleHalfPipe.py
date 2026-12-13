#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A flexible half-pipe of Tet4 (a block mesh bent to a radius of 0.5 m, an ObjectSolidFEM with linearKinematics,
#           which computes its element matrices once, whose outer face rests on springs), its inner face as smooth
#           triangles (MarkerSuperElementSurface with patchType = 1): a ball (ObjectContactSphereSurface, with friction)
#           rolls from one side to the other across the edges of the triangles without feeling them, and a cube
#           (ObjectContactSurfaceSurface, its faces as plane patches of MarkerRigidSurface) slides down the other side
#           with friction and comes to rest where the slope is below the friction coefficient. The contour shows the
#           von Mises stress under the ball and the cube.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-02
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.surfaces as surfaces
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn import cMath
import numpy as np

SC = exu.SystemContainer()
mbs = SC.AddSystem()
g = 9.81

#the half-pipe from -angle to angle about the bottom: a block x along the arc, y across, z outward from the radius R
(R, thickness, width, angle) = (0.5, 0.04, 0.4, 1.1)
fem = FEMmodel()
fem.CreateBlockMesh(size=[2*angle*R, width, thickness], divisions=[22, 4, 1], transformation=exu.HT(translation=[-angle*R, -0.5*width, 0]))
block = fem.GetNodePositionsAsArray().copy()
fem.nodes['Position'] = np.array([[(R + z)*cMath.sin(-x/R), y, R - (R + z)*cMath.cos(x/R)] for (x, y, z) in block])
[oPipe, nodes] = CreateSolidFEM(mbs, fem, MaterialSolidBasic(density=1000, youngsModulus=5e6, poissonsRatio=0.3),
                               linearKinematics=True, color=[0.6, 0.6, 0.8, 1])
oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.1], size=1.4)])
mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround))
positions = fem.GetNodePositionsAsArray()
for i in np.nonzero(np.abs(block[:, 2] - thickness) < 1e-12)[0]: #the outer face on springs
    mNode = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oPipe, meshNodeNumbers=[int(i)], weightingFactors=[1]))
    mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGround, mNode], offset=positions[i], stiffness=[2e5]*3, damping=[1e3]*3,
                                        visualization=VCartesianSpringDamper(show=False)))
#the inner face (z = 0 of the block), its triangles towards the axis, as smooth triangles over the mesh nodes
triangles = np.array(fem.GetSurfaceTriangles(), dtype=int)
inner = triangles[[np.all(np.abs(block[t, 2]) < 1e-12) for t in triangles]]
mSurface = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=oPipe, faces=inner, patchType=1))

#a ball released on one side, rolling with friction; a bar through it shows its rotation
(rS, mS, phiBall) = (0.05, 2., 0.8)
ball = mbs.CreateRigidBody(inertia=InertiaSphere(mS, rS), referencePosition=[-(R - rS)*cMath.sin(phiBall), 0.12, R - (R - rS)*cMath.cos(phiBall)],
                           gravity=[0, 0, -g], graphicsDataList=[graphics.Sphere(radius=rS, color=graphics.color.red, nTiles=24),
                                                                 graphics.Brick(size=[0.02, 2.1*rS, 0.02], color=graphics.color.grey)])
nDataBall = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6, initialCoordinates=[-1, 0.5, 0.5, -1e-10, 0, 0])) #patch found at Assemble, in contact
mbs.AddObject(ObjectContactSphereSurface(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=ball)), mSurface], nodeNumber=nDataBall,
                                         sphereRadius=rS, contactStiffness=1e6, contactDamping=1e3, dynamicFriction=0.5,
                                         frictionProportionalZone=1e-3))

#a cube released on the other side, 2 mm above the surface, its six faces with 3 x 3 points each against the half-pipe
(a, mC, phiCube, nP) = (0.1, 2., 0.7, 3)
def CubeFaces():
    """the six faces of the cube about its center as plane patches, the normals outward"""
    (half, e) = (0.5*a, np.eye(3))
    faces = []
    for i in range(3):
        (j, l) = ((i + 1) % 3, (i + 2) % 3)
        for s in [-1, 1]: #edgeU x edgeV along s e_i
            (eU, eV) = (a*e[j], a*e[l]) if s > 0 else (a*e[l], a*e[j])
            faces.append(surfaces.PlanePatch(list(s*half*e[i] - 0.5*eU - 0.5*eV), list(eU), list(eV)))
    return surfaces.SurfaceMatrix(faces)
rCube = R - 0.5*a - 0.002
oCube = mbs.CreateRigidBody(referencePosition=[rCube*cMath.sin(phiCube), -0.1, R - rCube*cMath.cos(phiCube)],
                            referenceRotationMatrix=RotationMatrixY(-phiCube), inertia=InertiaCuboid(mC/a**3, [a]*3), gravity=[0, 0, -g],
                            graphicsDataList=[graphics.Brick(size=[a]*3, color=graphics.color.orange, roundness=0.05)])
mFaces = mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oCube)), patches=CubeFaces(),
                                          visualization=VMarkerRigidSurface(show=False)))
nPoints = 6*nP**2
nDataCube = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6*nPoints, initialCoordinates=[-1, 0.5, 0.5, 1, 0, 0]*nPoints))
mbs.AddObject(ObjectContactSurfaceSurface(markerNumbers=[mFaces, mSurface], nodeNumber=nDataCube, pointsPerPatch=nP,
                                          contactStiffness=1e8, contactDamping=1e5, dynamicFriction=0.2, frictionProportionalZone=1e-2))
mbs.Assemble()

tEnd = 2
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/2e-3)
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.timeIntegration.discontinuous.iterationTolerance = 1e-3
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.solution.file.writePeriod = 0.01

SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal #the stresses under the ball and the cube
SC.visualizationSettings.contour.outputVariableComponent = -1 #von Mises
SC.visualizationSettings.contour.automaticRange = False
SC.visualizationSettings.contour.minValue = 0
SC.visualizationSettings.contour.maxValue = 1500
SC.visualizationSettings.nodes.show = False
SC.visualizationSettings.markers.show = False
SC.visualizationSettings.loads.show = False #the gravity of the ball and the cube
SC.visualizationSettings.openGL.light0.shadow = 0.3
SC.visualizationSettings.contact.show.forces = True
SC.visualizationSettings.contact.forcesFactor = 0.005
SC.visualizationSettings.openGL.advanced.initialModelRotation = (RotationMatrixX(-1.2)@RotationMatrixZ(-0.3)).T.tolist()

SC.renderer.Start()         #the render window shows the simulation while it runs
SC.renderer.DoIdleTasks()   #press SPACE to start
mbs.SolveDynamic(simulationSettings)
SC.renderer.DoIdleTasks()   #press Q to continue to the SolutionViewer
SC.renderer.Stop()

#the cube at rest where the slope is below the friction coefficient: within the angle atan(0.2) from the bottom, |x| < 0.088
exu.Print('the cube at rest at x =', mbs.GetObjectOutputBody(oCube, exu.OutputVariableType.Position)[0],
          ', the ball at', mbs.GetObjectOutputBody(ball, exu.OutputVariableType.Position))
mbs.SolutionViewer()
