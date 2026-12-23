#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The plastic strain of the solid tetrahedra at the nodes (#3596). A cantilever of TET10 (ObjectSolidFEM,
#           MaterialSolidBasic with LawPlasticityJ2) is bent by a prescribed deflection of its end beyond the yield
#           stress. The plastic strain exists only at the 4 integration points of each element, in its data node; its
#           output at a node (StrainPlasticLocal, GetObjectOutputSuperElement) is the linear field through the 4 points
#           of each element at the node, averaged over the elements of the node. (1) The nodal output equals that field
#           computed here from the data nodes, and so does the history of all 7 variables (HistoryLocal), with the
#           equivalent plastic strain. (2) A single element on the mesh (CreateSolidElementsFromFEM, a view) gives at an
#           integration point the value of the point, the plastic strain and the history. (3) At the surface the nodes see the field of the
#           points: the largest equivalent plastic strain of the nodes is not below that of the points. (4) The stresses
#           at a node (StressLocal) are the linear field of the stresses of the integration points
#           (GetObjectOutputIntegrationPoints) in the same way, not the stress of the strain at the node minus the plastic
#           strain there, which exceeds the yield stress (#3598); (5) the view gives the stress of a point at the point.
#           The result is the number of failed checks plus the largest equivalent plastic strain of the nodes.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-18
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import numpy as np
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM, CreateSolidElementsFromFEM

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the bent cantilever

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidPlasticStrainNodesTest: FAILED: ' + message)
        failed += 1

(length, height) = (1., 0.1)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
material = mbs.AddMaterial(MaterialSolidBasic(density=100, youngsModulus=1000, poissonsRatio=0.3,
                                              plasticity=LawPlasticityJ2(yieldStress=10, hardeningModulus=100)))
fem = FEMmodel()
fem.CreateBlockMesh(size=[length, height, height], divisions=[16, 2, 2], elementType='Tet10')
[oMesh, nodes] = CreateSolidFEM(mbs, fem, material)
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for i in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]): #clamped
    for k in range(3):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))]))
tip = [mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=2))]))
       for i in fem.GetNodesInPlane([length, 0, 0], [1, 0, 0])]
#a view on the element at the clamped edge z = 0, where the plastic strain is largest
[[oView], viewLocal] = CreateSolidElementsFromFEM(mbs, oMesh, point=[0.02, 0.025, 0.01], activeElement=False)
mbs.Assemble()

settings = exu.SimulationSettings()
settings.solution.file.write = False
settings.solution.storeInternal = not testIsActive #for the SolutionViewer
settings.staticSolver.verboseMode = 0
settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
for deflection in [0.04, 0.08, 0.12]: #the elastic limit at about 0.067
    for c in tip:
        mbs.SetObjectParameter(c, 'offset', deflection)
    mbs.SolveStatic(settings)
    mbs.systemData.SetSystemState(mbs.systemData.GetSystemState(exu.ConfigurationType.Current), exu.ConfigurationType.Initial)

def Equivalent(e): #sqrt(2/3 e':e') of a Voigt vector with engineering shear, as the contour colors
    d01, d12, d20 = e[0] - e[1], e[1] - e[2], e[2] - e[0]
    return np.sqrt(abs(2/9*(d01**2 + d12**2 + d20**2) + 1/3*(e[3]**2 + e[4]**2 + e[5]**2)))

#the integration points of TET10 in natural coordinates, in the order of the history, and the nodes of C3D10
(a, b) = (0.5854101966249685, 0.1381966011250105)
points = np.array([[b, b, b], [a, b, b], [b, a, b], [b, b, a]])
corners = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]])
nodeLocal = np.vstack([corners, [0.5*(corners[i] + corners[j]) for (i, j) in [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)]]])
basis = np.column_stack([np.ones(4), points])
elements = fem.GetSolidElements()
dataNodes = mbs.GetObject(oMesh)['dataNodeNumbers']
history = [np.array(mbs.GetNodeOutput(n, exu.OutputVariableType.Coordinates)).reshape(4, 7) for n in dataNodes]

#(1) the field of the points at the nodes, averaged over the elements of a node; of all 7 history variables, the plastic
#strain and the equivalent plastic strain alpha
nodalSum = np.zeros((len(fem.nodes['Position']), 7))
count = np.zeros(len(fem.nodes['Position']))
for (element, h) in zip(elements, history):
    coefficients = np.linalg.solve(basis, h)
    for (local, node) in enumerate(element):
        nodalSum[node] += np.concatenate([[1], nodeLocal[local]]) @ coefficients
        count[node] += 1
expectedHistory = nodalSum/count[:, None]
expected = expectedHistory[:, :6]
output = np.array([mbs.GetObjectOutputSuperElement(oMesh, exu.OutputVariableType.StrainPlasticLocal, k) for k in range(len(expected))])
error = np.abs(output - expected).max()
exu.Print('the nodal plastic strain against the field of the integration points: error', error, ', largest', np.abs(expected).max())
Check(np.abs(expected).max() > 1e-3 and error < 1e-12*max(1, np.abs(expected).max()), 'the nodal plastic strain is the field of the points: ' + str(error))
outputHistory = np.array([mbs.GetObjectOutputSuperElement(oMesh, exu.OutputVariableType.HistoryLocal, k) for k in range(len(expected))])
errorHistory = np.abs(outputHistory - expectedHistory).max() if outputHistory.shape == expectedHistory.shape else np.inf
exu.Print('the nodal history (HistoryLocal, 7 variables) against the field of the integration points: error', errorHistory, ', largest alpha', expectedHistory[:, 6].max())
Check(expectedHistory[:, 6].max() > 1e-3 and errorHistory < 1e-12*np.abs(expectedHistory).max(), 'the nodal history is the field of the points: ' + str(errorHistory))

#(2) the view gives the value of an integration point at the point
viewHistory = np.array(mbs.GetNodeOutput(mbs.GetObject(oView)['dataNodeNumber'], exu.OutputVariableType.Coordinates)).reshape(4, 7)
errorView = max(np.abs(np.array(mbs.GetObjectOutputBody(oView, exu.OutputVariableType.StrainPlasticLocal, list(points[g]))) - viewHistory[g, :6]).max()
                for g in range(4))
exu.Print('the view at its integration points: error', errorView, ', equivalent plastic strain', [round(Equivalent(viewHistory[g, :6]), 6) for g in range(4)])
Check(Equivalent(viewHistory[0, :6]) > 1e-3 and errorView < 1e-14, 'the view at an integration point: ' + str(errorView))
errorViewHistory = max(np.abs(np.array(mbs.GetObjectOutputBody(oView, exu.OutputVariableType.HistoryLocal, list(points[g]))) - viewHistory[g]).max()
                       for g in range(4))
exu.Print('the view: the history (7 variables) at its integration points, error', errorViewHistory)
Check(errorViewHistory < 1e-14, 'the view: the history at an integration point: ' + str(errorViewHistory))

#(3) the nodes at the surface reach the values of the points
maxNodes = max(Equivalent(e) for e in output)
maxPoints = max(Equivalent(h[g, :6]) for h in history for g in range(4))
exu.Print('largest equivalent plastic strain: nodes', maxNodes, ', integration points', maxPoints)
Check(maxNodes >= maxPoints, 'the nodes reach the plastic strain of the points: ' + str([maxNodes, maxPoints]))

#(4) the stresses at the nodes are the field of the stresses of the points (#3598)
pointStress = np.array(mbs.GetObjectOutputIntegrationPoints(oMesh, exu.OutputVariableType.StressLocal)).reshape(len(elements), 4, 6)
nodalSum = np.zeros((len(fem.nodes['Position']), 6))
for (element, S) in zip(elements, pointStress):
    coefficients = np.linalg.solve(basis, S)
    for (local, node) in enumerate(element):
        nodalSum[node] += np.concatenate([[1], nodeLocal[local]]) @ coefficients
expectedStress = nodalSum/count[:, None]
outputStress = np.array([mbs.GetObjectOutputSuperElement(oMesh, exu.OutputVariableType.StressLocal, k) for k in range(len(expected))])
errorStress = np.abs(outputStress - expectedStress).max()
exu.Print('the nodal stress against the field of the stresses of the points: error', errorStress, ', largest', np.abs(expectedStress).max())
Check(errorStress < 1e-12*np.abs(expectedStress).max(), 'the nodal stress is the field of the points: ' + str(errorStress))

#(5) the view gives the stress of an integration point at the point
viewStress = np.array(mbs.GetObjectOutputIntegrationPoints(oView, exu.OutputVariableType.StressLocal))
errorViewStress = max(np.abs(np.array(mbs.GetObjectOutputBody(oView, exu.OutputVariableType.StressLocal, list(points[g]))) - viewStress[g]).max()
                      for g in range(4))
exu.Print('the view: the stress at its integration points, error', errorViewStress)
Check(errorViewStress < 1e-12*np.abs(viewStress).max(), 'the view: the stress at an integration point: ' + str(errorViewStress))

if not testIsActive: #the bent cantilever with the equivalent plastic strain as contour
    SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StrainPlasticLocal
    SC.visualizationSettings.contour.outputVariableComponent = -1
    SC.visualizationSettings.nodes.show = False
    SC.visualizationSettings.connectors.show = False
    mbs.SolutionViewer()

exu.Print('solidPlasticStrainNodesTest: failed checks:', failed)
result = failed + round(maxNodes, 8)
exu.Print('solution of solidPlasticStrainNodesTest=', result)
exu.sys['testResult'] = result
