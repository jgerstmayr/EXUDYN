#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The surface pressure on ObjectSolidFEM by LoadSurfacePressure on a MarkerSuperElementSurface, the faces
#           from FEMmodel.GetSolidElementFaces and GetSolidElementFaceNodes. (1) A unit cube of 2 x 2 x 2 cells of
#           TET4 and of TET10, linearKinematics, on symmetry conditions, a pressure on the face z = 1: the displacement
#           -p/E and the stress -p, exactly. (2) A free cube of Neo-Hooke under a follower pressure on all six faces:
#           the Cauchy stress -p at the nodes. (3) The analytic follower stiffness against the numerical Jacobian of a
#           deformed mesh. (4) A thick-walled cylinder of TET10 under an internal pressure, a quarter in plane strain:
#           the radial displacement of the inner surface against the solution of Lame. (5) The cube of (1) of J2
#           plasticity, with its data nodes, and of the heat equation, with its temperature node: below the yield stress
#           the displacements of the elastic cube, above it the uniaxial strain of linear isotropic hardening. The result
#           is the number of failed checks plus the radial displacement of (4).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import numpy as np
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the cylinder

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidFEMPressureTest: FAILED: ' + message)
        failed += 1

E, nu, p = 1000., 0.3, 2.

def StaticSettings():
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.staticSolver.verboseMode = 0
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    return settings

def Fix(mbs, mGround, node, k):
    mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=k))]))

def Pressure(mbs, oMesh, fem, faces, pressure, pressureMode):
    """the pressure on the faces, rows [element, face], of the mesh of CreateSolidFEM"""
    mSurface = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=oMesh, faces=fem.GetSolidElementFaceNodes(faces)))
    mbs.AddLoad(LoadSurfacePressure(markerNumber=mSurface, pressure=pressure, pressureMode=pressureMode))

def Cube(meshOrder, material, linearKinematics, allFaces, pressure, initialDeformation=0., numericalJacobian=False,
         pressureMode=exu.PressureMode.Follower, initialTemperature=None):
    """the unit cube of 2 x 2 x 2 cells as ObjectSolidFEM with the pressure on its faces of z = 1 on symmetry
    conditions, or on all faces, free (3-2-1)"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nMaterial = mbs.AddMaterial(material)
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 1, 1], divisions=[2, 2, 2], elementType=('Tet4' if meshOrder == 1 else 'Tet10'))
    positions = fem.GetNodePositionsAsArray()
    if allFaces:
        nodesOfFaces = [fem.GetNodesInPlane(list(v*np.eye(3)[k]), list(np.eye(3)[k])) for k in range(3) for v in [0, 1]]
    else:
        nodesOfFaces = [fem.GetNodesInPlane([0, 0, 1], [0, 0, 1])]
    faces = np.vstack([fem.GetSolidElementFaces(nodes) for nodes in nodesOfFaces])
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, nMaterial, linearKinematics=linearKinematics, numericalJacobian=numericalJacobian,
                                    initialTemperature=initialTemperature)
    Pressure(mbs, oMesh, fem, faces, pressure, pressureMode)
    if initialDeformation != 0: #a deformed mesh, for the Jacobian
        rng = np.random.default_rng(1)
        for n in nodes:
            mbs.SetNodeParameter(n, 'initialCoordinates', list(initialDeformation*rng.standard_normal(3)))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    if not allFaces: #symmetry conditions
        for k in range(3):
            for i in fem.GetNodesInPlane([0, 0, 0], list(np.eye(3)[k])):
                Fix(mbs, mGround, nodes[i], k)
    else: #3-2-1, no reaction for a self-equilibrated pressure
        node = lambda x: nodes[int(np.argmin(np.linalg.norm(positions - np.array(x), axis=1)))]
        for k in range(3): Fix(mbs, mGround, node([0, 0, 0]), k)
        for k in [1, 2]: Fix(mbs, mGround, node([1, 0, 0]), k)
        Fix(mbs, mGround, node([0, 1, 0]), 2)
    corner = int(np.argmin(np.linalg.norm(positions - np.array([1, 1, 1]), axis=1)))
    mbs.Assemble()
    return SC, mbs, oMesh, nodes, corner, len(faces)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) uniaxial stress under the pressure on z = 1, on the reference face as for the linear solution
for meshOrder in [1, 2]:
    SC, mbs, oMesh, nodes, corner, nFaces = Cube(meshOrder, MaterialSolidBasic(youngsModulus=E, poissonsRatio=nu),
                                                 linearKinematics=True, allFaces=False, pressure=p, pressureMode=exu.PressureMode.Reference)
    mbs.SolveStatic(StaticSettings())
    u = mbs.GetNodeOutput(nodes[corner], exu.OutputVariableType.Displacement)
    stress = np.array([mbs.GetObjectOutputSuperElement(oMesh, exu.OutputVariableType.StressLocal, k) for k in range(len(nodes))])
    stressError = np.max(np.abs(stress - np.array([0, 0, -p, 0, 0, 0])))
    exu.Print('TET' + str(4 if meshOrder == 1 else 10) + ':', nFaces, 'faces, displacement of the corner', u, ', stress error', stressError)
    Check(nFaces == 8 and abs(u[2] + p/E) < 1e-12 and abs(u[0] - nu*p/E) < 1e-12 and abs(u[1] - nu*p/E) < 1e-12,
          'the displacement of the corner, mesh order ' + str(meshOrder) + ': ' + str(u))
    Check(stressError < 1e-10, 'the stress -p in z, mesh order ' + str(meshOrder) + ': ' + str(stressError))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) a free cube of Neo-Hooke under a follower pressure on all faces: the Cauchy stress -p
pLarge = 100.
SC, mbs, oMesh, nodes, corner, nFaces = Cube(2, MaterialSolidNeoHooke(youngsModulus=E, poissonsRatio=nu), linearKinematics=False,
                                             allFaces=True, pressure=pLarge)
settings = StaticSettings()
settings.staticSolver.numberOfLoadSteps = 4
mbs.SolveStatic(settings)
stress = np.array([mbs.GetObjectOutputSuperElement(oMesh, exu.OutputVariableType.Stress, k) for k in range(len(nodes))])
error = np.max(np.abs(stress - np.array([-pLarge]*3 + [0]*3)))/pLarge
exu.Print('Neo-Hooke under the follower pressure:', nFaces, 'faces, stretch', 1 + mbs.GetNodeOutput(nodes[corner], exu.OutputVariableType.Displacement)[0],
          ', error of the Cauchy stress', error)
Check(nFaces == 48 and error < 1e-8, 'the Cauchy stress -p under the pressure on all faces: ' + str(error))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) the analytic follower stiffness against the numerical Jacobian of the whole system (by its larger steps 1e-7 apart), a deformed mesh of TET10
def Jacobian(numericalJacobian):
    SC, mbs, oMesh, nodes, corner, nFaces = Cube(2, MaterialSolidNeoHooke(youngsModulus=E, poissonsRatio=nu), linearKinematics=False,
                                                 allFaces=True, pressure=30., initialDeformation=0.03, numericalJacobian=numericalJacobian)
    solver = exu.MainSolverStatic()
    settings = StaticSettings()
    settings.staticSolver.newton.numericalDifferentiation.doSystemWideDifferentiation = numericalJacobian #the loads included
    solver.InitializeSolver(mbs, settings)
    n = mbs.systemData.ODE2Size()
    solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=1, scalarFactor_ODE2_t=0, scalarFactor_ODE1=0, computeLoadsJacobian=1)
    return np.array(solver.GetSystemJacobian())[:n, :n]

numericalJacobian = Jacobian(True)
difference = np.max(np.abs(Jacobian(False) - numericalJacobian))/np.max(np.abs(numericalJacobian))
exu.Print('the Jacobian with the follower pressure against the numerical one:', difference)
Check(difference < 1e-6, 'the follower stiffness against the numerical Jacobian: ' + str(difference))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) a thick-walled cylinder under internal pressure, a quarter in plane strain, against Lame
(a, b, height) = (1., 2., 0.25)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
nMaterial = mbs.AddMaterial(MaterialSolidBasic(youngsModulus=E, poissonsRatio=nu))
fem = FEMmodel()
fem.CreateBlockMesh(size=[0.5*np.pi, height, b - a], divisions=[8, 1, 4], elementType='Tet10')
inner = fem.GetNodesInPlane([0, 0, 0], [0, 0, 1])
(symmetryY, symmetryX) = (fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]), fem.GetNodesInPlane([0.5*np.pi, 0, 0], [1, 0, 0]))
#the block onto the quarter ring: x is the angle, z the radial coordinate, y the axis
block = fem.nodes['Position'].copy()
r = a + block[:, 2]
fem.nodes['Position'] = np.column_stack([r*cMath.cos(block[:, 0]), r*cMath.sin(block[:, 0]), block[:, 1]])
faces = fem.GetSolidElementFaces(inner)
[oCylinder, nodes] = CreateSolidFEM(mbs, fem, nMaterial, linearKinematics=True)
Pressure(mbs, oCylinder, fem, faces, p, exu.PressureMode.Reference) #linear: on the reference faces
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for n in nodes:
    Fix(mbs, mGround, n, 2) #plane strain
for i in symmetryY:
    Fix(mbs, mGround, nodes[i], 1)
for i in symmetryX:
    Fix(mbs, mGround, nodes[i], 0)
mbs.Assemble()
mbs.SolveStatic(StaticSettings())
radial = [np.dot(mbs.GetNodeOutput(nodes[i], exu.OutputVariableType.Displacement)[0:2], fem.nodes['Position'][i, 0:2])/a for i in inner]
uLame = (1 + nu)*p*a/(E*(b**2 - a**2))*((1 - 2*nu)*a**2 + b**2)
errorLame = (max(radial) - min(radial) + abs(np.mean(radial) - uLame))/uLame
exu.Print('the cylinder:', len(faces), 'inner faces, radial displacement of the inner surface', np.mean(radial), ', Lame', uLame,
          ', relative error', errorLame)
Check(len(faces) == 16 and errorLame < 5e-3, 'the cylinder against Lame: ' + str(errorLame))
result = np.mean(radial)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) the pressure on a mesh with nodes without ODE2 coordinates: the data nodes of J2 plasticity, the temperature node
#of the heat equation; the uniaxial stress of (1) below and above the yield stress
yieldStress, H = 1., 100.
def CubeDisplacements(material, pressure, initialTemperature=None):
    SC, mbs, oMesh, nodes, corner, nFaces = Cube(1, material, linearKinematics=True, allFaces=False, pressure=pressure,
                                                 pressureMode=exu.PressureMode.Reference, initialTemperature=initialTemperature)
    mbs.SolveStatic(StaticSettings())
    return np.array([mbs.GetNodeOutput(n, exu.OutputVariableType.Displacement) for n in nodes]), corner, len(mbs.GetObject(oMesh)['dataNodeNumbers'])

elastic = MaterialSolidBasic(youngsModulus=E, poissonsRatio=nu)
plastic = MaterialSolidBasic(youngsModulus=E, poissonsRatio=nu, plasticity=LawPlasticityJ2(yieldStress=yieldStress, hardeningModulus=H))
pSmall = 0.5*yieldStress
uElastic = CubeDisplacements(elastic, pSmall)[0]
uPlastic, corner, nData = CubeDisplacements(plastic, pSmall)
uHeat = CubeDisplacements(MaterialSolidBasic(density=1., youngsModulus=E, poissonsRatio=nu, thermalConduction=LawThermalConduction(conductivity=1.),
                                           thermalCapacity=LawThermalCapacity(specificHeat=1.)), pSmall, initialTemperature=0.)[0]
exu.Print('below the yield stress:', nData, 'data nodes, J2 against elastic', np.max(np.abs(uPlastic - uElastic)),
          ', with the heat equation against elastic', np.max(np.abs(uHeat - uElastic)))
Check(nData == 48 and np.max(np.abs(uPlastic - uElastic)) < 1e-15, 'the pressure on the J2 mesh below the yield stress: ' + str(np.max(np.abs(uPlastic - uElastic))))
Check(np.max(np.abs(uHeat - uElastic)) < 1e-15, 'the pressure on the mesh of the heat equation: ' + str(np.max(np.abs(uHeat - uElastic))))
pPlastic = 3*yieldStress
uPlastic, corner, nData = CubeDisplacements(plastic, pPlastic)
alpha = (pPlastic - yieldStress)/H #the equivalent plastic strain of the uniaxial stress -p, isochoric
uAnalytic = np.array([nu*pPlastic/E + 0.5*alpha, nu*pPlastic/E + 0.5*alpha, -pPlastic/E - alpha])
exu.Print('above the yield stress: the corner', uPlastic[corner], ', analytic', uAnalytic)
Check(np.max(np.abs(uPlastic[corner] - uAnalytic)) < 1e-12, 'the pressure on the J2 mesh above the yield stress: ' + str(uPlastic[corner] - uAnalytic))

if not testIsActive: #the cylinder under the pressure, deformed, with the radial stress at the nodes
    mbs.Reset()
    mbs.Assemble()
    settings = StaticSettings()
    settings.solution.storeInternal = True #for the SolutionViewer
    settings.solution.file.writePeriod = 0
    mbs.SolveStatic(settings)
    SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
    SC.visualizationSettings.contour.outputVariableComponent = 0
    SC.visualizationSettings.bodies.deformationScaleFactor = 100
    SC.visualizationSettings.nodes.show = False
    SC.visualizationSettings.connectors.show = False
    mbs.SolutionViewer()

exu.Print('solidFEMPressureTest: failed checks =', failed)
result += failed
exu.Print('solution of solidFEMPressureTest=', result)
exu.sys['testResult'] = result
