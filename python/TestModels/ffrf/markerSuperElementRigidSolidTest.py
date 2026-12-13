#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Which rotationMode of MarkerSuperElementRigid fits a superelement without a reference frame (#3451, #3613):
#           a cantilever of nonlinear tetrahedra (ObjectSolidFEM, TET10), clamped at x = 0, bent by an end moment
#           M = phi E I/L on a MarkerSuperElementRigid of its end face, which bends it into a circular arc with the
#           end rotation phi (elastica, nu = 0). The marker carries the whole rotation of the face:
#           - BestFit: the end face follows the elastica at any rotation - the mode for these bodies;
#           - Alternative (the default): right for small rotations; its rotation vector is a linearization about
#             the reference geometry, and the moment loses its effect at large rotations (0.76 of phi at 1 rad);
#           - Standard (deprecated): half the bending rotation of a flat face at any rotation.
#           The rotation of the end face is measured by a second, unloaded BestFit marker on the same nodes; static
#           solution in load steps. Run directly, it runs several rotations up to 2.5 rad with the full mesh and
#           shows the bent cantilever in the renderer; the test suite runs a coarse mesh at 1 rad.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-20
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)
RM = exu.MarkerRotationMode

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#parameters; run directly, change these
(L, h, E) = (1., 0.05, 1e7)  #length, square cross section h x h, Young's modulus; nu = 0
I = h**4/12
divisions = [40, 2, 2]       #cells of the tetrahedral mesh
rotations = [0.5, 1., 0.5*np.pi, 2.5] #the end rotations phi of the elastica
loadSteps = 20
modes = [RM.BestFit, RM.Alternative, RM.Standard]
if testIsActive:
    (divisions, rotations, loadSteps) = ([10, 1, 1], [1.], 5)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def Cantilever(phi, mode, storeSolution=False):
    """the cantilever with the end moment of the elastica phi on a marker of rotationMode mode; returns the rotation of
    the end face and the Newton iterations"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(youngsModulus=E, poissonsRatio=0.))
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, h, h], divisions=divisions, elementType='Tet10', transformation=exu.HT(translation=[0, -h/2, -h/2]))
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, material)
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for i in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
        for c in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=c))]))
    end = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
    weights = list(fem.GetNodeWeightsFromSurfaceAreas(end))
    marker = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oMesh, meshNodeNumbers=end, weightingFactors=weights, rotationMode=mode))
    mbs.AddLoad(LoadTorqueVector(markerNumber=marker, loadVector=[0, -phi*E*I/L, 0]))
    mFace = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oMesh, meshNodeNumbers=end, weightingFactors=weights, rotationMode=RM.BestFit,
                                                  visualization=VMarkerSuperElementRigid(show=False)))
    sFace = mbs.AddSensor(SensorMarker(markerNumber=mFace, outputVariableType=exu.OutputVariableType.RotationMatrix, storeInternal=True))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.solution.storeInternal = storeSolution #for the SolutionViewer
    settings.staticSolver.numberOfLoadSteps = loadSteps
    settings.staticSolver.verboseMode = 0
    settings.staticSolver.newton.relativeTolerance = 1e-10
    settings.staticSolver.newton.maxIterations = 50
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    mbs.SolveStatic(settings, storeSolver=True)
    R = np.array(mbs.GetSensorValues(sFace)).reshape(3, 3)
    return cMath.atan2(R[2, 0], R[0, 0]), mbs.sys['staticSolver'].it.newtonStepsCount, mbs

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
testResult = 0.
exu.Print('the end rotation of the face against the elastica phi = M L/(E I); Newton iterations of', loadSteps, 'load steps')
for phi in rotations:
    for mode in modes:
        (phiFace, newtonSteps, mbs) = Cantilever(phi, mode)
        exu.Print('  phi = %.4f, %s: end face %.5f, %.4f of phi, %d Newton iterations' % (phi, str(mode).split('.')[-1].ljust(11),
                  phiFace, phiFace/phi, newtonSteps))
        testResult += phiFace

if not testIsActive: #the bent cantilever with the best fit in the renderer
    (phiFace, newtonSteps, mbs) = Cantilever(rotations[-1], RM.BestFit, storeSolution=True)
    mbs.SolutionViewer()

exu.Print('solution of markerSuperElementRigidSolidTest=', testResult)
exu.sys['testResult'] = testResult
