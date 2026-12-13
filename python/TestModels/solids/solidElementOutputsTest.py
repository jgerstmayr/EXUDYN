#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The outputs of ObjectSolidElement for each element type and each of its integration rules, on an affine
#           element in a homogeneous deformation and a translation: Position, Displacement, Velocity, Acceleration,
#           Temperature, StrainLocal, StressLocal, Strain, Stress at the nodes (the apex of PYRAMID5 included) and at
#           inner points against the analytic values, at the integration points, KineticEnergy and PotentialEnergy; the
#           initial stress of the points, linear in the natural coordinates, as the field at the nodes; the nodal
#           strains and stresses of exudyn.cFEM.MeshNodalOutputs on meshes of FEMmodel.CreateBlockMesh of
#           each type against the elements; a material with a history and the output StrainPlasticLocal refused for
#           each type. The result is the number of failed checks plus the strain energy of the five types.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-09
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.FEM import FEMmodel
from exudyn.cFEM import MeshNodalOutputs
import numpy as np

testIsActive = exu.sys.get('testIsActive', False) #run alone: the deformed elements drawn with their stress

youngsModulus, poissonsRatio, density = 1000., 0.3, 100.
lam = youngsModulus*poissonsRatio/((1 + poissonsRatio)*(1 - 2*poissonsRatio)) #Lame parameters
mu = youngsModulus/(2*(1 + poissonsRatio))

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidElementOutputsTest: FAILED: ' + message)
        failed += 1

#the natural coordinates of the nodes, in the node order of Abaqus, and the volume of the element in them
hexCorners = [np.array(c, dtype=float) for c in [(-1, -1, -1), (1, -1, -1), (1, 1, -1), (-1, 1, -1), (-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)]]
hexEdges = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)]
wedgeCorners = [np.array(c, dtype=float) for c in [(0, 0, -1), (1, 0, -1), (0, 1, -1), (0, 0, 1), (1, 0, 1), (0, 1, 1)]]
wedgeEdges = [(0, 1), (1, 2), (2, 0), (3, 4), (4, 5), (5, 3), (0, 3), (1, 4), (2, 5)]
naturalNodes = {'Hex8': hexCorners,
                'Hex20': hexCorners + [0.5*(hexCorners[a] + hexCorners[b]) for (a, b) in hexEdges],
                'Wedge6': wedgeCorners,
                'Wedge15': wedgeCorners + [0.5*(wedgeCorners[a] + wedgeCorners[b]) for (a, b) in wedgeEdges],
                'Pyramid5': hexCorners[:4] + [np.array([0., 0., 1.])]}
naturalVolume = {'Hex8': 8., 'Hex20': 8., 'Wedge6': 1., 'Wedge15': 1., 'Pyramid5': 8./3.}
innerPoints = {'Hex8': [[0.3, -0.2, 0.5], [0, 0, 0]], 'Wedge6': [[0.2, 0.5, 0.3], [1/3, 1/3, -0.6]],
               'Pyramid5': [[0.1, -0.2, 0.4], [0, 0, 0.9]]}
innerPoints['Hex20'] = innerPoints['Hex8']
innerPoints['Wedge15'] = innerPoints['Wedge6']
#the rules of the forces by their number of points: the default first, the reduced rule last
rules = {'Hex8': [8, 27], 'Hex20': [27, 8], 'Wedge6': [6, 2], 'Wedge15': [9, 18, 6], 'Pyramid5': [8, 27]}

A = np.array([[0.6, 0.1, 0.05], [-0.05, 0.4, 0.1], [0.08, -0.03, 0.5]]) #the affine map of the natural coordinates
X0 = np.array([0.2, -0.1, 0.3])
F = np.array([[1.10, 0.05, 0.02], [0.03, 0.95, 0.04], [-0.02, 0.01, 1.05]]) #the homogeneous deformation x = F X + c
c = np.array([0.1, -0.2, 0.05])
v0 = np.array([0.5, -1., 2.]) #the translation
temperatureGradient = np.array([10., -5., 20.])

def Reference(elementType, p):
    """the reference position of the natural coordinates p; of PYRAMID5 those of the collapsed hexahedron"""
    p = np.array(p, dtype=float)
    if elementType == 'Pyramid5':
        p = np.array([0.5*p[0]*(1 - p[2]), 0.5*p[1]*(1 - p[2]), p[2]])
    return X0 + A @ p
def Natural(elementType, X):
    """the natural coordinates of the reference position X, inverse of Reference"""
    p = np.linalg.solve(A, X - X0)
    if elementType == 'Pyramid5':
        p = np.array([2*p[0]/(1 - p[2]), 2*p[1]/(1 - p[2]), p[2]])
    return p

def Displacement(X):
    return F @ X + c - X
def Temperature(X):
    return 300. + temperatureGradient @ X
def Voigt(S):
    return np.array([S[0, 0], S[1, 1], S[2, 2], S[1, 2], S[0, 2], S[0, 1]])
def VoigtStrain(E):
    return np.array([E[0, 0], E[1, 1], E[2, 2], 2*E[1, 2], 2*E[0, 2], 2*E[0, 1]])

E = 0.5*(F.T @ F - np.eye(3)) #Green-Lagrange
S = lam*np.trace(E)*np.eye(3) + 2*mu*E #MaterialSolidBasic, second Piola-Kirchhoff
Finv = np.linalg.inv(F)
expected = {exu.OutputVariableType.StrainLocal: VoigtStrain(E),
            exu.OutputVariableType.StressLocal: Voigt(S),
            exu.OutputVariableType.Strain: VoigtStrain(0.5*(np.eye(3) - Finv.T @ Finv)), #Euler-Almansi
            exu.OutputVariableType.Stress: Voigt(F @ S @ F.T/np.linalg.det(F))} #Cauchy
energyDensity = 0.5*lam*np.trace(E)**2 + mu*np.sum(E*E)

def Element(mbs, elementType, deformed, **parameters):
    """the affine element of the type; deformed: in the homogeneous deformation, with the translation"""
    material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
    X = [X0 + A @ p for p in naturalNodes[elementType]]
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(Xi), initialCoordinates=list(Displacement(Xi)) if deformed else [0, 0, 0],
                                   initialVelocities=list(v0) if deformed else [0, 0, 0])) for Xi in X]
    return mbs.AddObject(ObjectSolidElement(nodeNumbers=nodes, materialNumber=material, temperature=[Temperature(Xi) for Xi in X],
                                            visualization={'color': graphics.color.lightgreen}, **parameters))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the outputs of the homogeneous deformation, for each type and rule, at the nodes and at inner points
strainEnergy = 0.
drawn = [] #the systems drawn when run alone
for elementType in naturalNodes:
    volume = naturalVolume[elementType]*np.linalg.det(A)
    for points in rules[elementType]:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        oElement = Element(mbs, elementType, True, numberOfIntegrationPoints=points)
        mbs.Assemble()
        name = elementType + ' with ' + str(points) + ' points'
        error = 0.
        for p in [list(q) for q in naturalNodes[elementType]] + innerPoints[elementType]:
            X = Reference(elementType, p)
            values = {exu.OutputVariableType.Position: F @ X + c, exu.OutputVariableType.Displacement: Displacement(X),
                      exu.OutputVariableType.Velocity: v0, exu.OutputVariableType.Acceleration: np.zeros(3),
                      exu.OutputVariableType.Temperature: np.array([Temperature(X)])}
            values.update(expected)
            for (variable, value) in values.items():
                error = max(error, np.max(np.abs(mbs.GetObjectOutputBody(oElement, variable, localPosition=p) - value))/max(1, np.max(np.abs(value))))
        for (variable, value) in expected.items():
            pointValues = mbs.GetObjectOutputIntegrationPoints(oElement, variable)
            Check(pointValues.shape == (points, 6), name + ': the shape of ' + str(variable) + ' at the integration points ' + str(pointValues.shape))
            error = max(error, np.max(np.abs(pointValues - value))/np.max(np.abs(value)))
        kineticEnergy = mbs.GetObjectOutputBody(oElement, exu.OutputVariableType.KineticEnergy, localPosition=[0, 0, 0])
        potentialEnergy = mbs.GetObjectOutputBody(oElement, exu.OutputVariableType.PotentialEnergy, localPosition=[0, 0, 0])
        error = max(error, abs(kineticEnergy/(0.5*density*volume*(v0 @ v0)) - 1), abs(potentialEnergy/(energyDensity*volume) - 1))
        exu.Print(name + ': the largest error of the outputs', error)
        Check(error < 1e-12, name + ': the outputs of the homogeneous deformation: ' + str(error))
        if points == rules[elementType][0]:
            strainEnergy += potentialEnergy
            drawn.append(SC)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the initial stress of the integration points, linear in their natural coordinates, is the same field at the nodes and
#at inner points - the field fitted to the points; for the two points of WEDGE6 along zeta only
for elementType in naturalNodes:
    for points in rules[elementType]:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        oElement = Element(mbs, elementType, False, numberOfIntegrationPoints=points)
        mbs.Assemble()
        pointPositions = mbs.GetObjectOutputIntegrationPoints(oElement, exu.OutputVariableType.Position, configuration=exu.ConfigurationType.Reference)
        pointNatural = [Natural(elementType, x) for x in pointPositions]
        a = np.array([1., 2., 3., 4., 5., 6.])
        B = np.array([[1., -2., 0.5], [0.3, 1., -1.], [2., 0., 1.], [-1., 0.5, 0.2], [0., 1.5, -0.5], [0.7, -0.3, 1.]])
        if points == 2:
            B[:, 0:2] = 0
        mbs.SetObjectParameter(oElement, 'initialStress', np.concatenate([a + B @ p for p in pointNatural]))
        mbs.Assemble()
        error = max(np.max(np.abs(mbs.GetObjectOutputBody(oElement, exu.OutputVariableType.StressLocal, localPosition=list(p)) - (a + B @ np.array(p))))
                    for p in [list(q) for q in naturalNodes[elementType]] + innerPoints[elementType])
        Check(error < 1e-12, elementType + ' with ' + str(points) + ' points: the initial stress as a field: ' + str(error))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#MeshNodalOutputs on a block of each type, a quadratic displacement field, against the outputs of the elements in
#linear kinematics at their nodes, averaged over the elements of each node
for elementType in naturalNodes:
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 0.6, 0.5], divisions=[2, 2, 1], elementType=elementType)
    positions = fem.GetNodePositionsAsArray()
    elements = np.array(fem.elements[0][elementType])
    field = np.array([[0.01*x*y + 0.02*z*z, -0.01*x*x + 0.03*y*z, 0.02*x*z - 0.01*y*y] for (x, y, z) in positions]).flatten()
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio)
    nMaterial = mbs.AddMaterial(material)
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(p), initialCoordinates=list(field[3*i:3*i + 3]))) for (i, p) in enumerate(positions)]
    objects = [mbs.AddObject(ObjectSolidElement(nodeNumbers=[nodes[n] for n in element], materialNumber=nMaterial, linearKinematics=True))
               for element in elements]
    mbs.Assemble()
    for variable in [exu.OutputVariableType.StrainLocal, exu.OutputVariableType.StressLocal]:
        nodal = MeshNodalOutputs(positions, elements, field, material, variable)
        sums = np.zeros((len(positions), 6))
        counts = np.zeros(len(positions))
        for (element, oElement) in zip(elements, objects):
            for (k, n) in enumerate(element):
                sums[n] += mbs.GetObjectOutputBody(oElement, variable, localPosition=list(naturalNodes[elementType][k]))
                counts[n] += 1
        error = np.max(np.abs(nodal - sums/counts[:, None]))/np.max(np.abs(nodal))
        Check(error < 1e-13, elementType + ': MeshNodalOutputs of ' + str(variable) + ' against the elements: ' + str(error))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#refused for each type: a material with a history (at Assemble) and the output StrainPlasticLocal
def UFstress(mbs, t, itemNumber, X, E, E_t, h0, h, parameters):
    return [0.]*6
historyMaterials = [MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio,
                                       plasticity=LawPlasticityJ2(yieldStress=10., hardeningModulus=100.)),
                    MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio,
                                       viscoelasticity=LawViscoelasticMaxwell(shearModuli=[100.], relaxationTimes=[0.1])),
                    MaterialSolidUser(density=density, stressUserFunction=UFstress, numberOfHistoryVariables=6)]
printToConsole = exu.config.printToConsole #the error messages are expected
exu.config.printToConsole = False
for elementType in naturalNodes:
    for material in historyMaterials:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(X0 + A @ p))) for p in naturalNodes[elementType]]
        mbs.AddObject(ObjectSolidElement(nodeNumbers=nodes, materialNumber=mbs.AddMaterial(material)))
        refused = False
        try:
            mbs.Assemble()
        except exu.ExudynError as error:
            refused = 'history' in str(error) and elementType in str(error)
        Check(refused, elementType + ': a material with a history is refused')
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oElement = Element(mbs, elementType, False)
    mbs.Assemble()
    for Output in [lambda: mbs.GetObjectOutputBody(oElement, exu.OutputVariableType.StrainPlasticLocal, localPosition=[0, 0, 0]),
                   lambda: mbs.GetObjectOutputIntegrationPoints(oElement, exu.OutputVariableType.StrainPlasticLocal)]:
        refused = False
        try:
            Output()
        except exu.ExudynError:
            refused = True
        except ValueError:
            refused = True
        Check(refused, elementType + ': StrainPlasticLocal is refused')
exu.config.printToConsole = printToConsole

if not testIsActive: #the elements of the default rules in the homogeneous deformation, with the stress xx
    for SC in drawn:
        SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
        SC.visualizationSettings.contour.outputVariableComponent = 0
        SC.renderer.Start()
        SC.renderer.DoIdleTasks()
        SC.renderer.Stop()

exu.Print('failed checks:', failed)
u = failed + strainEnergy
exu.Print('solution of solidElementOutputsTest=', u)
exu.sys['testResult'] = u
