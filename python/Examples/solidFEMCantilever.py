#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A cantilever of nonlinear tetrahedra, ObjectSolidFEM (#3531), against a geometrically exact beam: a bar
#           2 x 0.2 x 0.2 of a soft material, TET10 of FEMinterface.CreateTetrahedralBlockMesh, clamped at x = 0 and
#           bent by a force at its end, distributed on the nodes of the end face by their areas; the
#           static solution in load steps, at large deflection, against ObjectBeamGeometricallyExact with the
#           same section; then the same force applied suddenly to the straight bar, whose end swings between the
#           straight position and 1.6 times the static deflection, with a period of about 1 s; the bending stress as
#           contour colors. meshRefinement refines the mesh in all directions.
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-16
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.FEM import FEMinterface
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np

L, a = 2., 0.2                      #length and the side of the square section
youngsModulus, density = 1e7, 1000. #a soft material; Poisson's ratio 0, so that the beam has the same section
EI = youngsModulus*a**4/12
force = -2*EI/L**2                  #a large deflection: P L^2/(E I) = 2
meshRefinement = 1                  #1: 480 TET10, 2: 3840, 3: 12960
numberOfThreads = 8
#the sparse factorization dominates the static solve of a fine mesh: EigenSparse factorizes on one thread whatever
#numberOfThreads is, PardisoMKL (where MKL is installed) on all of them; it is faster for the static solve from
#meshRefinement = 2 on and slower for the dynamic one, which back-substitutes far more often than it factorizes
usePardiso = meshRefinement >= 2 and exu.special.solver.PardisoInfo()['available']

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the bar of tetrahedra
SC = exu.SystemContainer()
mbs = SC.AddSystem()
fem = FEMinterface()
fem.CreateTetrahedralBlockMesh(size=[L, a, a], divisions=[20*meshRefinement, 2*meshRefinement, 2*meshRefinement], meshOrder=2, position=[0, -a/2, -a/2])
material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=0))
[oBar, nodes] = CreateSolidFEM(mbs, fem, material)
exu.Print('the bar:', len(fem.GetSolidElements()), 'TET10,', len(nodes), 'nodes')

mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for k in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]): #clamped
    for c in range(3):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[k], coordinate=c))]))
endFace = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
weights = fem.GetNodeWeightsFromSurfaceAreas(endFace)
#the force on the nodes of the end face, as a force on a MarkerSuperElementPosition of these nodes and weights would
#distribute it; the marker gives the mean position of the end face
loadsEnd = [mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[k])), loadVector=[0, 0, w*force]))
            for (k, w) in zip(endFace, weights)]
mEnd = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBar, meshNodeNumbers=endFace, weightingFactors=weights))
sEnd = mbs.AddSensor(SensorMarker(markerNumber=mEnd, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
mbs.Assemble()

settings = exu.SimulationSettings()
settings.linearSolver.solverType = exu.LinearSolverType.PardisoMKL if usePardiso else exu.LinearSolverType.EigenSparse
settings.parallel.numberOfThreads = numberOfThreads
settings.staticSolver.numberOfLoadSteps = 10
settings.staticSolver.verboseMode = 1
settings.solution.file.write = True
SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
SC.visualizationSettings.contour.outputVariableComponent = 0
SC.visualizationSettings.nodes.show = False
SC.renderer.Start()                 #shows the state of the solver during the solve
mbs.SolveStatic(settings)
endBar = mbs.GetSensorValues(sEnd)
mbs.SolutionViewer()

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the geometrically exact beam with the same section, Poisson's ratio 0: shear modulus E/2, shear correction 5/6,
#the torsion constant of the square 0.1406 a^4; a second system of the same container, along the axis of the bar
mbsBeam = SC.AddSystem()
nElements = 20
section = exu.BeamSection()
G = youngsModulus/2
section.stiffnessMatrix = np.diag([youngsModulus*a*a, G*a*a*5/6, G*a*a*5/6, G*0.1406*a**4, EI, EI])
section.massPerLength = density*a*a
section.inertia = density*a**4/12*np.diag([2, 1, 1])
beamNodes = [mbsBeam.AddNode(NodeRigidBodyEP(referenceCoordinates=[L*k/nElements, 0, 0, 1, 0, 0, 0])) for k in range(nElements + 1)]
for k in range(nElements):
    mbsBeam.AddObject(ObjectBeamGeometricallyExact(nodeNumbers=beamNodes[k:k+2], length=L/nElements, sectionData=section))
oGround = mbsBeam.AddObject(ObjectGround())
mbsBeam.AddObject(GenericJoint(markerNumbers=[mbsBeam.AddMarker(MarkerBodyRigid(bodyNumber=oGround)),
                                              mbsBeam.AddMarker(MarkerNodeRigid(nodeNumber=beamNodes[0]))]))
mbsBeam.AddLoad(LoadForceVector(markerNumber=mbsBeam.AddMarker(MarkerNodePosition(nodeNumber=beamNodes[-1])), loadVector=[0, 0, force]))
mbsBeam.Assemble()
settingsBeam = exu.SimulationSettings()
settingsBeam.staticSolver.numberOfLoadSteps = 10
settingsBeam.solution.file.write = False
mbsBeam.SolveStatic(settingsBeam)
endBeam = mbsBeam.GetNodeOutput(beamNodes[-1], exu.OutputVariableType.Position)
exu.Print('the end of the bar  ', endBar)
exu.Print('the end of the beam ', endBeam)
exu.Print('difference relative to the deflection', np.linalg.norm(endBar - endBeam)/abs(endBeam[2]))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the same force applied suddenly to the straight bar, two periods of the swing; the mesh gives one task per 64
#elements
settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
settings.timeIntegration.numberOfSteps = 1000 #the suddenly applied force excites high frequencies: steps of 5 ms diverge
settings.timeIntegration.endTime = 2
settings.timeIntegration.verboseMode = 1
settings.timeIntegration.newton.useModifiedNewton = True
settings.solution.file.write = True
settings.solution.file.writePeriod = 0.01
SC.visualizationSettings.view0.scene.hideMbs = [1] #the beam, system 1, stays in its static deflection
mbs.SolveDynamic(settings)
exu.Print('the end of the bar after 2 s', mbs.GetSensorValues(sEnd))

mbs.SolutionViewer()
