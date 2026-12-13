#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Two C-shaped clips of steel bent open beyond the yield stress and released, side by side in one system:
#           the left one with LawPlasticityJ2 (#3550), the right one purely elastic. Each clip is an ObjectSolidFEM of
#           TET10 with MaterialSolidBasic, the plastic one with one data node per element for the plastic history. A
#           clip is a ring of mean radius 20 mm, cross section 5 mm x 2 mm, open over 60 degrees; its mesh is a block
#           mesh of FEMmodel.CreateBlockMesh mapped onto the ring. One end is clamped; a force at the
#           other end, tangential to the ring and away from the gap, rises to its maximum and falls back to zero in
#           static load steps (a load user function of the load factor), so that the plastic clip opens, yields at the
#           far side and springs back to a permanently opened shape, while the elastic one closes again. The
#           SolutionViewer shows the load steps with the equivalent plastic strain as contour colors (StrainPlasticLocal,
#           #3575); the console prints the gaps at the maximum force and after the release.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-17
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

#the clip: mean radius, width (along z), thickness (radial), the gap angle
(radius, width, thickness) = (0.02, 0.005, 0.002)
gapAngle = np.pi/3
arcAngle = 2*np.pi - gapAngle
maximumForce = 45.                   #the force at the free end, far beyond the elastic limit
divisions = [36, 1, 2]               #along the arc, the width and the thickness
numberOfLoadSteps = 60
distance = 0.06                      #the distance of the two clips along x

SC = exu.SystemContainer()
mbs = SC.AddSystem()
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))

def LoadUserFunction(mbs, t, load):
    """the force rises and falls with the load factor t of the static solver, from 0 to 1"""
    return list(np.array(load)*cMath.sin(np.pi*t))

def AddClip(plastic, offset):
    """a clip with its center at offset, clamped at one end and loaded at the other; returns the sensors of the
    positions of the two end faces"""
    material = mbs.AddMaterial(MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3,
                                                  plasticity=LawPlasticityJ2(yieldStress=3e8 if plastic else 0.,
                                                                             hardeningModulus=1e9)))
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[arcAngle, width, thickness], divisions=divisions, elementType='Tet10', transformation=exu.HT(translation=[0, 0, -0.5*thickness]))
    clampedEnd = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
    freeEnd = fem.GetNodesInPlane([arcAngle, 0, 0], [1, 0, 0])
    #the block onto the ring: x is the angle from the gap, z the radial coordinate, y the width along z
    block = fem.nodes['Position'].copy()
    angle = 0.5*gapAngle + block[:, 0]
    r = radius + block[:, 2]
    fem.nodes['Position'] = np.column_stack([offset[0] + r*cMath.cos(angle), offset[1] + r*cMath.sin(angle),
                                             offset[2] + block[:, 1]])
    [oClip, nodes] = CreateSolidFEM(mbs, fem, material, color=[0.6, 0.6, 0.7, 1.])

    for k in clampedEnd:
        for c in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[k], coordinate=c))]))
    #the force on the free end along the tangent of the ring, away from the gap, distributed on the nodes of the end face
    endAngle = 0.5*gapAngle + arcAngle
    direction = np.array([cMath.sin(endAngle), -cMath.cos(endAngle), 0])
    weights = fem.GetNodeWeightsFromSurfaceAreas(freeEnd)
    for (k, w) in zip(freeEnd, weights):
        mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[k])),
                                    loadVector=list(w*maximumForce*direction), loadVectorUserFunction=LoadUserFunction))
    mEnds = [mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oClip, meshNodeNumbers=end,
                                                      weightingFactors=fem.GetNodeWeightsFromSurfaceAreas(end)))
             for end in [clampedEnd, freeEnd]]
    return [mbs.AddSensor(SensorMarker(markerNumber=m, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
            for m in mEnds]

sensorsPlastic = AddClip(plastic=True, offset=[-0.5*distance, 0, 0])
sensorsElastic = AddClip(plastic=False, offset=[0.5*distance, 0, 0])
mbs.Assemble()

settings = exu.SimulationSettings()
settings.staticSolver.numberOfLoadSteps = numberOfLoadSteps
settings.staticSolver.verboseMode = 1
settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
settings.solution.file.writePeriod = 1/numberOfLoadSteps
settings.parallel.numberOfThreads = 8
mbs.SolveStatic(settings)

def Gaps(sensors):
    """the gap, the distance of the two end faces, unloaded, at the maximum force and after the release"""
    (p0, p1) = [mbs.GetSensorStoredData(s) for s in sensors]
    gaps = np.sqrt(np.sum((p1[:, 1:4] - p0[:, 1:4])**2, axis=1))
    return gaps[0], np.max(gaps), gaps[-1]

(gap0, gapLoaded, gapReleased) = Gaps(sensorsPlastic)
(_, gapElastic, gapElasticReleased) = Gaps(sensorsElastic)
exu.Print(f'the gap of the clip: {1000*gap0:.2f} mm unloaded, {1000*gapLoaded:.2f} mm at the maximum force ({1000*gapElastic:.2f} mm '
          f'if elastic), {1000*gapReleased:.2f} mm after the release ({1000*gapElasticReleased:.2f} mm if elastic)')

#the equivalent plastic strain, which stays after the release in the plastic clip and is zero in the elastic one;
#StressLocal shows the Mises stress
SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StrainPlasticLocal
SC.visualizationSettings.contour.outputVariableComponent = -1 #the equivalent strain
SC.visualizationSettings.nodes.show = False
SC.visualizationSettings.connectors.show = False
SC.visualizationSettings.loads.show = False
SC.visualizationSettings.openGL.multiSampling = 4
mbs.SolutionViewer()
