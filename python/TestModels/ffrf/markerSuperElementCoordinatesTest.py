#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The coordinates of MarkerSuperElementRigid and MarkerSuperElementPosition on ObjectSolidFEM: a marker on
#           mesh nodes depends on the coordinates of these nodes only. A cantilever of two blocks of nonlinear
#           tetrahedra (TET10), clamped at x = 0 by a GenericJoint on a MarkerSuperElementRigid of the clamped face,
#           the blocks joined at their cut faces by a GenericJoint and an ObjectConnectorTorsionalSpringDamper between
#           two BestFit markers, a force on a MarkerSuperElementPosition of the end face. The Jacobians of the markers
#           have the columns of their face nodes (mbs.ComputeItem), and the static solution equals that of the same
#           markers on ObjectGenericODE2 'views' without matrices on the face nodes, which depend on these coordinates
#           by construction. Run directly, a finer mesh, the time of a Jacobian and the bent cantilever in the
#           renderer.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-21
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np
import time

testIsActive = exu.sys.get('testIsActive', False)
RM = exu.MarkerRotationMode

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#parameters; run directly, change these
(L, h, E) = (1., 0.1, 1e7)  #length of the cantilever, square cross section h x h, Young's modulus
divisions = [5, 8, 8]       #cells of each of the two blocks
force = [0, 1., -2.]        #the force at the end face
if testIsActive:
    divisions = [2, 2, 2]

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def Solve(onView, storeSolution=False):
    """the static solution of the cantilever with the markers on the solids, or on views of their faces (onView);
    returns the end position, the columns of the rotation Jacobian of a cut marker, the time of a Newton Jacobian and mbs"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(youngsModulus=E, poissonsRatio=0.3, density=1000))
    oGround = mbs.AddObject(ObjectGround())
    markers = []
    for k in range(2):
        fem = FEMmodel()
        fem.CreateBlockMesh(size=[L/2, h, h], divisions=divisions, elementType='Tet10', transformation=exu.HT(translation=[k*L/2, -h/2, -h/2]))
        [oMesh, nodes] = CreateSolidFEM(mbs, fem, material)
        for x in [k*L/2, (k+1)*L/2]:
            face = list(fem.GetNodesInPlane([x, 0, 0], [1, 0, 0]))
            weights = list(fem.GetNodeWeightsFromSurfaceAreas(face))
            (oBody, meshNodes) = (oMesh, face)
            if onView: #the nodes of the face only, without mass and stiffness
                oBody = mbs.AddObject(ObjectGenericODE2(nodeNumbers=[nodes[i] for i in face], massMatrix=exu.MatrixContainer(),
                                                        stiffnessMatrix=exu.MatrixContainer(), visualization=VObjectGenericODE2(show=False)))
                meshNodes = list(range(len(face)))
            if k == 1 and x == L: #the end face: a position marker with the force
                markers.append(mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBody, meshNodeNumbers=meshNodes, weightingFactors=weights)))
            else:
                markers.append(mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oBody, meshNodeNumbers=meshNodes, weightingFactors=weights,
                                                                     rotationMode=RM.BestFit)))
    [mClamp, mCut0, mCut1, mEnd] = markers
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
    mbs.AddObject(GenericJoint(markerNumbers=[mGround, mClamp], constrainedAxes=[1]*6, visualization=VGenericJoint(show=False)))
    #the cut: the joint leaves the rotation about z free, which the torsional spring (about z) takes
    mbs.AddObject(GenericJoint(markerNumbers=[mCut0, mCut1], constrainedAxes=[1, 1, 1, 1, 1, 0], visualization=VGenericJoint(show=False)))
    mbs.AddObject(ObjectConnectorTorsionalSpringDamper(markerNumbers=[mCut0, mCut1], stiffness=100., visualization=VObjectConnectorTorsionalSpringDamper(show=False)))
    mbs.AddLoad(LoadForceVector(markerNumber=mEnd, loadVector=force))
    mbs.Assemble()

    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.solution.storeInternal = storeSolution #for the SolutionViewer
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.staticSolver.numberOfLoadSteps = 2
    settings.staticSolver.verboseMode = 0
    settings.staticSolver.newton.relativeTolerance = 1e-10

    columns = np.array(mbs.ComputeItem(mCut1, exu.ComputeItemType.RotationJacobian)).shape[1]
    solver = exu.MainSolverStatic()
    solver.InitializeSolver(mbs, settings)
    t0 = time.time()
    solver.ComputeNewtonJacobian(mbs, settings)
    timeJacobian = time.time() - t0
    solver.FinalizeSolver(mbs, settings)

    mbs.SolveStatic(settings)
    return np.array(mbs.GetMarkerOutput(mEnd, exu.OutputVariableType.Position)), columns, timeJacobian, mbs

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
(pSolid, columnsSolid, timeSolid, mbs) = Solve(onView=False)
(pView, columnsView, timeView, mbsView) = Solve(onView=True)
faceNodes = (2*divisions[1]+1)*(2*divisions[2]+1)
exu.Print('end position', pSolid, ', on the views', pView, ', difference', np.max(np.abs(pSolid-pView)))
exu.Print('columns of the Jacobian of the cut marker:', columnsSolid, '(on the views', columnsView, ') for', faceNodes, 'face nodes')
if not testIsActive:
    exu.Print('time of a Newton Jacobian: %.3f s, on the views %.3f s' % (timeSolid, timeView))

testResult = pSolid[1] + pSolid[2] + (columnsSolid == 3*faceNodes) + 1e3*np.max(np.abs(pSolid-pView))

if not testIsActive: #the bent cantilever in the renderer
    (p, columns, t, mbs) = Solve(onView=False, storeSolution=True)
    mbs.SolutionViewer()

exu.Print('solution of markerSuperElementCoordinatesTest=', testResult)
exu.sys['testResult'] = testResult
