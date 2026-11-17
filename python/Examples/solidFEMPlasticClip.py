#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A C-shaped clip of steel bent open beyond its yield stress and released: ObjectSolidFEM of TET10 with
#           MaterialSolidBasic and LawPlasticityJ2 (#3550), one data node per element for the plastic history. The
#           clip is a ring of mean radius 20 mm, cross section 5 mm x 2 mm, open over 60 degrees; its mesh is a
#           block mesh of FEMinterface.CreateTetrahedralBlockMesh mapped onto the ring. One end is clamped; a force at
#           the other end, tangential to the ring and away from the gap, rises to its maximum and falls back to zero
#           in static load steps (a load user function of the load factor), so that the clip opens, yields at the far
#           side and springs back to a permanently opened shape. The SolutionViewer shows the load steps with the
#           stress as contour colors; the console prints the gap at the maximum force and after the release, and
#           those of a purely elastic clip.
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-17
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMinterface
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

#the clip: mean radius, width (along z), thickness (radial), the gap angle
(radius, width, thickness) = (0.02, 0.005, 0.002)
gapAngle = np.pi/3
arcAngle = 2*np.pi - gapAngle
maximumForce = 45.                   #the force at the free end, far beyond the elastic limit
divisions = [36, 1, 2]               #along the arc, the width and the thickness
numberOfLoadSteps = 60

def Simulate(plastic, show):
    """the clip loaded and unloaded; returns the system container, the mbs and the gap before, at the maximum force and
    after the release"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3,
                                                  plasticity=LawPlasticityJ2(yieldStress=3e8 if plastic else 0.,
                                                                             hardeningModulus=1e9)))
    fem = FEMinterface()
    fem.CreateTetrahedralBlockMesh(size=[arcAngle, width, thickness], divisions=divisions, meshOrder=2,
                                   position=[0, 0, -0.5*thickness])
    clampedEnd = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
    freeEnd = fem.GetNodesInPlane([arcAngle, 0, 0], [1, 0, 0])
    #the block onto the ring: x is the angle from the gap, z the radial coordinate, y the width along z
    block = fem.nodes['Position'].copy()
    angle = 0.5*gapAngle + block[:, 0]
    r = radius + block[:, 2]
    fem.nodes['Position'] = np.column_stack([r*cMath.cos(angle), r*cMath.sin(angle), block[:, 1]])
    [oClip, nodes] = fem.CreateSolidFEM(mbs, material, color=[0.6, 0.6, 0.7, 1.])

    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in clampedEnd:
        for c in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[k], coordinate=c))]))
    #the force on the free end along the tangent of the ring, away from the gap, distributed on the nodes of the end
    #face; it rises and falls with the load factor t of the static solver, from 0 to 1
    endAngle = 0.5*gapAngle + arcAngle
    direction = np.array([cMath.sin(endAngle), -cMath.cos(endAngle), 0])
    weights = fem.GetNodeWeightsFromSurfaceAreas(freeEnd)
    def LoadUserFunction(mbs, t, load):
        return list(np.array(load)*cMath.sin(np.pi*t))
    for (k, w) in zip(freeEnd, weights):
        mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[k])),
                                    loadVector=list(w*maximumForce*direction), loadVectorUserFunction=LoadUserFunction))
    mGap = [mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oClip, meshNodeNumbers=end,
                                                     weightingFactors=fem.GetNodeWeightsFromSurfaceAreas(end)))
            for end in [clampedEnd, freeEnd]]
    sGap = [mbs.AddSensor(SensorMarker(markerNumber=m, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
            for m in mGap]
    mbs.Assemble()

    settings = exu.SimulationSettings()
    settings.staticSolver.numberOfLoadSteps = numberOfLoadSteps
    settings.staticSolver.verboseMode = 1
    settings.staticSolver.newton.relativeTolerance = 1e-7
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.solution.file.write = show
    settings.solution.file.writePeriod = 1/numberOfLoadSteps
    settings.parallel.numberOfThreads = 8
    mbs.SolveStatic(settings)

    #the gap, the distance of the two end faces, over the load steps
    (p0, p1) = [mbs.GetSensorStoredData(s) for s in sGap]
    gaps = np.sqrt(np.sum((p1[:, 1:4] - p0[:, 1:4])**2, axis=1))
    return SC, mbs, gaps[0], np.max(gaps), gaps[-1]

SC, mbs, gap0, gapLoaded, gapReleased = Simulate(plastic=True, show=True)
_, _, _, gapElastic, gapElasticReleased = Simulate(plastic=False, show=False)
exu.Print(f'the gap of the clip: {1000*gap0:.2f} mm unloaded, {1000*gapLoaded:.2f} mm at the maximum force ({1000*gapElastic:.2f} mm '
          f'if elastic), {1000*gapReleased:.2f} mm after the release ({1000*gapElasticReleased:.2f} mm if elastic)')

SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
SC.visualizationSettings.contour.outputVariableComponent = -1 #the norm of the stress components
SC.visualizationSettings.nodes.show = False
SC.visualizationSettings.connectors.show = False
SC.visualizationSettings.loads.show = False
SC.visualizationSettings.openGL.multiSampling = 4
mbs.SolutionViewer()
