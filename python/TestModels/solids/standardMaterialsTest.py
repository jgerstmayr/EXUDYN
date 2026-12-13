#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The standard materials of exudyn.materials: StandardMaterial for every MaterialName gives a
#           MaterialSolidBasic with the values of standardMaterialData, also by the name as a string; the groups
#           select the data ('solid', 'mechanical', 'thermal'), an unknown group and an unknown material raise.
#           Then a cantilever of linear TET10 elements under a tip load, of copper and of titanium, which have the
#           same Poisson's ratio: the deflections are in the inverse ratio of Young's moduli. The result is the number
#           of passed checks plus the deflection of the titanium cantilever in micrometers.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-25
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.materials import MaterialName, StandardMaterial, standardMaterialData
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []
SC = exu.SystemContainer()
mbs = SC.AddSystem()

#every standard material, as enum and as string
for materialName in MaterialName:
    solid = standardMaterialData[materialName.value]['solid']
    d = mbs.GetMaterial(mbs.AddMaterial(StandardMaterial(materialName)))
    checks += [d['name'] == materialName.value and d['density'] == solid['density']
               and d['youngsModulus'] == solid['youngsModulus'] and d['poissonsRatio'] == solid['poissonsRatio']]
checks += [mbs.GetMaterial(mbs.AddMaterial(StandardMaterial('PMMA', name='window')))['name'] == 'window']

#the groups: 'solid' and 'mechanical' select the solid law, [] only the density
d = StandardMaterial(MaterialName.Aluminium, groups=['mechanical'])
checks += [d.youngsModulus == 70e9]
d = StandardMaterial(MaterialName.Aluminium, groups=[])
checks += [d.youngsModulus == 0 and d.density == 2700.]
d = StandardMaterial(MaterialName.Copper, groups=['thermal']) #the thermal expansion, conduction and capacity
checks += [d.youngsModulus == 0 and d.thermalExpansion.coefficient == 16.5e-6 and d.thermalConduction.conductivity == 400.
           and d.thermalCapacity.specificHeat == 385.]
for (args, kwargs) in [(('Unobtainium',), {}), (('Steel',), {'groups': 'solid'}),
                       (('Steel',), {'groups': ['electrical']})]:
    try:
        StandardMaterial(*args, **kwargs)
        checks += [False]
    except ValueError as e:
        exu.Print('refused as expected:', e)
        checks += [True]

#a cantilever of copper and of titanium (the same Poisson's ratio), linear, static: the deflection is inverse to Young's modulus
deflections = []
for materialName in [MaterialName.Copper, MaterialName.Titanium]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nMaterial = mbs.AddMaterial(StandardMaterial(materialName))
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[0.2, 0.02, 0.02], divisions=[8, 1, 1], elementType='Tet10')
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, nMaterial, linearKinematics=True)
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for i in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
        for k in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))]))
    tip = fem.GetNodesInPlane([0.2, 0, 0], [1, 0, 0])
    for i in tip:
        mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[i])), loadVector=[0, 0, -1./len(tip)]))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    #the Jacobian of the mesh is numerical: one Newton step leaves a relative error of 1e-6, which differs between
    #platforms; a second step reaches the round-off level
    settings.staticSolver.newton.relativeTolerance = 1e-14
    settings.staticSolver.newton.absoluteTolerance = 1e-11
    mbs.SolveStatic(settings)
    deflections += [-mbs.GetNodeOutput(nodes[tip[0]], exu.OutputVariableType.Displacement)[2]]
    if not testIsActive:
        SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.Displacement
        SC.visualizationSettings.contour.outputVariableComponent = 2
        mbs.SolutionViewer()

ratio = deflections[1]/deflections[0]
exu.Print('tip deflections of copper and titanium', deflections, ', ratio', ratio)
checks += [abs(ratio - 120/114) < 1e-9*ratio]

exu.Print('checks', checks)
testResult = sum(checks) + 1e6*deflections[1]
exu.Print('solution of standardMaterialsTest=', testResult)
exu.sys['testResult'] = testResult
