#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectSolidFEM of several materials (materialNumbers, elementMaterials): a bar of TET10 elements of two
#           materials, stored per element set in the FEMmodel, as one object of CreateSolidFEM against two objects, one
#           per element set, on the same nodes: (1) a dynamic run of a cantilever under a tip load, one material plastic
#           with its history, the other elastic and without data coordinates: the same motion, history and nodal
#           stresses, these averaged per material; (2) linearKinematics: the nodal stresses of the object against
#           exudyn.cFEM.MeshNodalOutputs with the materials per element; (3) the steady heat conduction
#           through the two materials of different conductivity against the piecewise linear profile; (4)
#           CreateSolidElementsFromFEM takes the material of each element; (5) DeleteMaterial renumbers
#           materialNumbers and refuses a material in use; (6) the refusals. The result is the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-10
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM, CreateSolidElementsFromFEM
from exudyn.cFEM import MeshNodalOutputs
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidFEMMaterialsTest: FAILED: ' + message)
        failed += 1

L, h = 1., 0.1          #the bar along x, its square cross-section; the materials A for x < L/2 and B for x > L/2
conductivityA, conductivityB = 100., 25.
def Materials(plastic=False):
    """the materials A and B"""
    plasticity = {'plasticity': LawPlasticityJ2(yieldStress=1e4, hardeningModulus=1e5)} if plastic else {}
    materialA = MaterialSolidBasic(density=1000., youngsModulus=1e7, poissonsRatio=0.3,
                                   thermalConduction=LawThermalConduction(conductivity=conductivityA),
                                   thermalCapacity=LawThermalCapacity(specificHeat=10.), **plasticity)
    materialB = MaterialSolidBasic(density=3000., youngsModulus=3e7, poissonsRatio=0.25,
                                   thermalConduction=LawThermalConduction(conductivity=conductivityB),
                                   thermalCapacity=LawThermalCapacity(specificHeat=10.))
    return (materialA, materialB)

def Bar(plastic=False, divisions=4):
    """the mesh of the bar, TET10, with the materials stored per element set"""
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, h, h], divisions=[divisions, 1, 1], elementType='Tet10')
    (numbers, elements) = fem.GetSolidElementsByType()['Tet10']
    centers = fem.GetNodePositionsAsArray()[elements].mean(axis=1)
    fem.AddElementSet('left', numbers[centers[:, 0] < 0.5*L])
    fem.AddElementSet('right', numbers[centers[:, 0] > 0.5*L])
    (materialA, materialB) = Materials(plastic)
    fem.SetMaterial(materialA, 'left')
    fem.SetMaterial(materialB, 'right')
    return fem

def Clamp(mbs, fem, nodes):
    """the nodes at x = 0 fixed"""
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
        for c in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[k], coordinate=c))],
                                               visualization=VCoordinateConstraint(show=False)))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) a dynamic run, one object of both materials against one object per element set
force = 20.                 #the tip load in -z, on the nodes at x = L
def Cantilever(onePerSet):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    fem = Bar(plastic=True)
    if onePerSet:
        [oLeft, nodes] = CreateSolidFEM(mbs, fem, elementSet='left')
        [oRight, nodes] = CreateSolidFEM(mbs, fem, elementSet='right', nodeNumbers=nodes)
        objects = [oLeft, oRight]
    else:
        [oMesh, nodes] = CreateSolidFEM(mbs, fem)
        objects = [oMesh]
    Clamp(mbs, fem, nodes)
    tip = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
    for k in tip:
        mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[k])),
                                    loadVector=[0, 0, -force/len(tip)]))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.numberOfSteps = 20
    settings.timeIntegration.endTime = 0.05
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.newton.relativeTolerance = 1e-10
    settings.solution.file.write = False
    settings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
    mbs.SolveDynamic(settings)
    return (mbs, fem, objects, nodes)

(mbs, fem, [oMesh], nodes) = Cantilever(False)
(mbs2, fem2, [oLeft, oRight], nodes2) = Cantilever(True)
data = mbs.GetObject(oMesh)
(numbers, elements) = fem.GetSolidElementsByType()['Tet10']
left = np.zeros(len(numbers), dtype=bool)
left[fem.GetElementSet('left')] = True
Check(len(data['materialNumbers']) == 2 and np.array_equal(np.array(data['elementMaterials']), np.where(left, 0, 1)),
      'CreateSolidFEM: the materials of the element sets as materialNumbers and elementMaterials')
dataCoordinates = np.array([mbs.GetNodeParameter(n, 'numberOfDataCoordinates') for n in data['dataNodeNumbers']])
Check(np.array_equal(dataCoordinates, np.where(left, 4*7, 0)),
      'CreateSolidFEM: the data nodes of the history of the plastic material only')
faceColors = np.array(mbs.GetObjectParameter(oMesh, 'VfaceColors'))
Check(len(faceColors) == len(mbs.GetObjectParameter(oMesh, 'VtriangleMesh')) and len(np.unique(faceColors, axis=0)) == 2,
      'CreateSolidFEM: the faces in the colors of the two materials')

u = np.array([mbs.GetNodeOutput(n, exu.OutputVariableType.Displacement) for n in nodes])
u2 = np.array([mbs2.GetNodeOutput(n, exu.OutputVariableType.Displacement) for n in nodes2])
error = np.max(np.abs(u - u2))
exu.Print('one object against two: tip displacement', u[fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])[0]],
          ', difference', error)
Check(error < 1e-12, 'the motion of one object of both materials against one object per material')
history = np.sort([cMath.norm(mbs.GetNodeOutput(n, exu.OutputVariableType.Coordinates))
                   for n in data['dataNodeNumbers'] if mbs.GetNodeParameter(n, 'numberOfDataCoordinates')])
history2 = np.sort([cMath.norm(mbs2.GetNodeOutput(n, exu.OutputVariableType.Coordinates))
                    for n in mbs2.GetObject(oLeft)['dataNodeNumbers']])
exu.Print('the plastic history: largest norm', history[-1], ', difference', np.max(np.abs(history - history2)))
Check(history[-1] > 1e-4 and np.max(np.abs(history - history2)) < 1e-12, 'the plastic history of material A')

#the nodal stresses averaged per material: at a node of both materials those of A, as of the object of A alone
leftNodes = np.unique(elements[left])
stressError = 0.
for k in range(len(nodes)):
    obj = oLeft if k in leftNodes else oRight
    stress = mbs.GetObjectOutputSuperElement(oMesh, exu.OutputVariableType.StressLocal, k)
    stress2 = mbs2.GetObjectOutputSuperElement(obj, exu.OutputVariableType.StressLocal,
                                               [int(n) for n in mbs2.GetObject(obj)['nodeNumbers']].index(int(nodes2[k])))
    stressError = max(stressError, np.max(np.abs(np.array(stress) - stress2)))
exu.Print('the nodal stresses per material: difference', stressError)
Check(stressError < 1e-6, 'the nodal stresses averaged over the elements of the material of the node')
result = u[fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])[0], 2] + history[-1]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) linearKinematics: the nodal stresses against MeshNodalOutputs with the materials per element
SC = exu.SystemContainer()
mbs = SC.AddSystem()
fem = Bar()
[oMesh, nodes] = CreateSolidFEM(mbs, fem, linearKinematics=True)
Clamp(mbs, fem, nodes)
tip = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
for k in tip:
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[k])),
                                loadVector=[0.2/len(tip), 0, -1./len(tip)]))
mbs.Assemble()
settings = exu.SimulationSettings()
settings.staticSolver.verboseMode = 0
mbs.SolveStatic(settings)
u = np.array([mbs.GetNodeOutput(n, exu.OutputVariableType.Displacement) for n in nodes])
(numbers, elements) = fem.GetSolidElementsByType()['Tet10']
reference = MeshNodalOutputs(fem.GetNodePositionsAsArray(), elements, u.reshape(-1, 1), list(Materials()),
                                  exu.OutputVariableType.StressLocal, mbs.GetObject(oMesh)['elementMaterials'])
stress = np.array([mbs.GetObjectOutputSuperElement(oMesh, exu.OutputVariableType.StressLocal, k) for k in range(len(nodes))])
error = np.max(np.abs(stress - reference))/np.max(np.abs(reference))
exu.Print('linear: the nodal stresses against MeshNodalOutputs, relative difference', error)
Check(error < 1e-10, 'the nodal stresses against MeshNodalOutputs')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) the steady heat conduction with convection at both ends through the two materials
Ta0, TaL, hc = 400., 300., 500.
SC = exu.SystemContainer()
mbs = SC.AddSystem()
fem = Bar()
nodes0 = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
faces = np.vstack([fem.GetSolidElementFaces(nodes0), fem.GetSolidElementFaces(fem.GetNodesInPlane([L, 0, 0], [1, 0, 0]))])
nFaces0 = len(fem.GetSolidElementFaces(nodes0))
[oMesh, nodes] = CreateSolidFEM(mbs, fem, initialTemperature=Ta0, linearKinematics=True, convectionFaces=faces,
                                convectionCoefficients=[hc], ambientTemperatures=[Ta0]*nFaces0 + [TaL]*(len(faces) - nFaces0))
Clamp(mbs, fem, nodes)
mbs.Assemble()
settings = exu.SimulationSettings()
settings.staticSolver.verboseMode = 0
settings.staticSolver.constrainODE1Coordinates = False #the steady state: the rates of the temperatures zero
mbs.SolveStatic(settings)
flux = (Ta0 - TaL)/(2/hc + 0.5*L/conductivityA + 0.5*L/conductivityB)
x = fem.GetNodePositionsAsArray()[:, 0]
Texact = np.where(x < 0.5*L, Ta0 - flux/hc - flux/conductivityA*x,
                  TaL + flux/hc + flux/conductivityB*(L - x))
T = np.array(mbs.GetNodeOutput(mbs.GetObjectParameter(oMesh, 'temperatureNodeNumber'), exu.OutputVariableType.Coordinates))
error = np.max(np.abs(T - Texact))
exu.Print('steady heat conduction through two materials: error against the piecewise linear profile', error)
Check(error < 1e-9, 'the steady heat conduction through two materials')
result += 1e-3*T[np.argmin(np.abs(x - 0.5*L))]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) single tetrahedra take the material and the history of their element
(mbs, fem, [oMesh], nodes) = Cantilever(False)
data = mbs.GetObject(oMesh)
views = CreateSolidElementsFromFEM(mbs, oMesh)
materials = [mbs.GetObjectParameter(o, 'materialNumber') for o in views]
dataNodes = [mbs.GetObjectParameter(o, 'dataNodeNumber') for o in views]
Check(all(int(m) == int(data['materialNumbers'][k]) for (m, k) in zip(materials, data['elementMaterials'])),
      'CreateSolidElementsFromFEM: the material of each element')
Check(all((d != exu.InvalidIndex()) == (k == 0) for (d, k) in zip(dataNodes, data['elementMaterials'])),
      'CreateSolidElementsFromFEM: the data node of the history for the plastic material only')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) DeleteMaterial renumbers materialNumbers and refuses a material in use
SC = exu.SystemContainer()
mbs = SC.AddSystem()
mUnused = mbs.AddMaterial(MaterialSolidBasic(density=1., youngsModulus=1., poissonsRatio=0.))
fem = Bar()
[oMesh, nodes] = CreateSolidFEM(mbs, fem)
Check([int(m) for m in mbs.GetObjectParameter(oMesh, 'materialNumbers')] == [1, 2], 'the materials added after the first')
mbs.DeleteMaterial(mUnused)
Check([int(m) for m in mbs.GetObjectParameter(oMesh, 'materialNumbers')] == [0, 1],
      'DeleteMaterial: materialNumbers follow the numbers of the materials')
try:
    mbs.DeleteMaterial(1)
    Check(False, 'DeleteMaterial of a material in use')
except ValueError:
    pass

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(6) the refusals
def Refused(**parameters):
    """True if Assemble refuses the object with the parameters changed"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    [oMesh, nodes] = CreateSolidFEM(mbs, Bar())
    for (name, value) in parameters.items():
        mbs.SetObjectParameter(oMesh, name, value)
    try:
        printToConsole = exu.config.printToConsole
        exu.config.printToConsole = False #the message of the refusal
        mbs.Assemble()
    except exu.ExudynError:
        return True
    finally:
        exu.config.printToConsole = printToConsole
    return False

Check(Refused(materialNumbers=[]), 'no material')
Check(Refused(elementMaterials=[0, 1, 0]), 'elementMaterials of a wrong length')
Check(Refused(elementMaterials=[2]*8), 'an index of elementMaterials out of range')

testResult = result + failed
exu.Print('solution of solidFEMMaterialsTest=', testResult)
exu.sys['testResult'] = testResult
