#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The heat equation of ObjectSolidFEM (#3916): the temperatures of the mesh nodes are the ODE1 coordinates of
#           a NodeGenericODE1 (temperatureNodeNumber, CreateSolidFEM with initialTemperature), with the material groups
#           thermalConduction and thermalCapacity. A bar meshed with tetrahedra: (1) insulated, with an initial
#           temperature of a cosine along the bar, the transient conduction against the analytic solution
#           T0 + A cos(pi x/L) exp(-kappa pi^2 t/L^2), TET4 and TET10; (2) a uniform heat source in the insulated bar
#           heats it at q/(rho c); (3) the steady state with convection at the ends (SolveStatic) against the linear
#           profile and the thermal expansion of the bar driven by the computed temperature, TET10 with
#           linearKinematics on a statically determinate support, against alpha_T times the integral of the
#           temperature; (4) the analytic Jacobians of the heat equation and of the forces by the temperatures
#           against the numerical differentiation of the system, at a deformed state, nonlinear and linear; (5) four
#           threads equal to one in a coupled dynamic run; the refusals. The result is the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-05
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM, CreateSolidElementsFromFEM
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidHeatEquationTest: FAILED: ' + message)
        failed += 1

L, h = 1., 0.1                              #the bar along x, its square cross-section
density, specificHeat, conductivity = 1000., 10., 100.
kappa = conductivity/(density*specificHeat) #the thermal diffusivity, 0.01 m^2/s
youngsModulus, poissonsRatio = 1e7, 0.3
alpha, Tref = 1e-4, 300.

def Material(expansion=0.):
    return MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio,
                              thermalExpansion=LawThermalExpansion(coefficient=expansion, referenceTemperature=Tref),
                              thermalConduction=LawThermalConduction(conductivity=conductivity),
                              thermalCapacity=LawThermalCapacity(specificHeat=specificHeat))

def Bar(order, divisions, initialTemperature, expansion=0., **parameters):
    """a bar of tetrahedra with the heat equation; returns mbs, fem, the object, its nodes and its temperature node"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, h, h], divisions=[divisions, 1, 1], elementType=('Tet4' if order == 1 else 'Tet10'))
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, Material(expansion), initialTemperature=initialTemperature, **parameters)
    nTemperature = mbs.GetObjectParameter(oMesh, 'temperatureNodeNumber')
    return (SC, mbs, fem, oMesh, nodes, nTemperature)

def Settings(steps, endTime, threads=1):
    settings = exu.SimulationSettings()
    settings.timeIntegration.numberOfSteps = steps
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.verboseMode = 0
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.solution.file.write = False
    settings.parallel.numberOfThreads = threads
    return settings

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the material groups
SC = exu.SystemContainer()
mbs = SC.AddSystem()
m = mbs.AddMaterial(Material())
d = mbs.GetMaterial(m)
Check(d['thermalConduction'] == {'lawType': 'ThermalConduction', 'conductivity': conductivity}
      and d['thermalCapacity'] == {'lawType': 'ThermalCapacity', 'specificHeat': specificHeat}, 'the groups in the dictionary')
mbs.SetMaterialParameter(m, 'thermalConduction.conductivity', 2*conductivity)
Check(mbs.GetMaterialParameter(m, 'thermalConduction.conductivity') == 2*conductivity and m.thermalCapacity.specificHeat == specificHeat,
      'SetMaterialParameter and the handle')
Check(MaterialSolidBasic().thermalConduction.conductivity == 0 and MaterialSolidBasic().thermalCapacity.specificHeat == 0,
      'no heat conduction and capacity by default')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the transient conduction in the insulated bar: one mode of the cosine series
T0, amplitude, endTime = 300., 10., 5.
decay = cMath.exp(-kappa*np.pi**2*endTime/L**2)
def Mode(x):
    return np.array([cMath.cos(np.pi*xi/L) for xi in x])
#the amplitude of the mode converges with the mesh along the bar; the lumped heat capacity adds a small variation over
#the cross-section of one element, which decays and converges with the mesh over the cross-section
for (order, divisions) in [(1, 16), (2, 8)]:
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, h, h], divisions=[divisions, 1, 1], elementType=('Tet4' if order == 1 else 'Tet10'))
    x = fem.GetNodePositionsAsArray()[:, 0]
    (SC, mbs, fem, oMesh, nodes, nTemperature) = Bar(order, divisions, T0 + amplitude*Mode(x))
    mbs.Assemble()
    mbs.SolveDynamic(Settings(20, endTime))
    T = np.array(mbs.GetNodeOutput(nTemperature, exu.OutputVariableType.Coordinates))
    mode = Mode(x)
    amplitudeFE = np.dot(T - T0, mode)/np.dot(mode, mode) #the least squares fit of the mode
    errorAmplitude = abs(amplitudeFE/(amplitude*decay) - 1)
    error = np.max(np.abs(T - (T0 + amplitude*decay*mode)))/(amplitude*decay)
    exu.Print('TET' + str(4 if order == 1 else 10), 'transient conduction: relative errors of the amplitude and of the temperatures',
              errorAmplitude, error)
    Check(errorAmplitude < 4e-3 and error < 2.5e-2, 'transient conduction against the analytic solution, order ' + str(order))
    Check(abs(mbs.GetObjectOutputSuperElement(oMesh, exu.OutputVariableType.Temperature, 0) - T[0]) < 1e-12,
          'the output Temperature at a mesh node')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) a heat source per volume in the insulated bar: dT/dt = q/(rho c) at every node
q = 2e4
(SC, mbs, fem, oMesh, nodes, nTemperature) = Bar(2, 2, T0, heatSource=[q])
mbs.Assemble()
mbs.SolveDynamic(Settings(4, 1.))
T = np.array(mbs.GetNodeOutput(nTemperature, exu.OutputVariableType.Coordinates))
error = np.max(np.abs(T - (T0 + q/(density*specificHeat))))
exu.Print('heat source: error of the temperatures', error)
Check(error < 1e-10, 'the uniform heating by the heat source')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) the steady state with convection at both ends, and the thermal expansion of the bar, TET10, linearKinematics
Ta0, TaL, hc = 400., 300., 500.
fem = FEMmodel()
fem.CreateBlockMesh(size=[L, h, h], divisions=[4, 1, 1], elementType='Tet10')
faces = np.vstack([fem.GetSolidElementFaces(fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])),
                   fem.GetSolidElementFaces(fem.GetNodesInPlane([L, 0, 0], [1, 0, 0]))])
nFaces0 = len(fem.GetSolidElementFaces(fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])))
ambient = [Ta0]*nFaces0 + [TaL]*(len(faces) - nFaces0)
(SC, mbs, fem, oMesh, nodes, nTemperature) = Bar(2, 4, Tref, expansion=alpha, linearKinematics=True,
                                                 convectionFaces=faces, convectionCoefficients=[hc],
                                                 ambientTemperatures=ambient)
positions = fem.GetNodePositionsAsArray()
def NodeAt(p):
    return nodes[int(np.argmin(np.linalg.norm(positions - np.array(p), axis=1)))]
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for (p, coordinates) in [([0, 0, 0], [0, 1, 2]), ([0, h, 0], [2]), ([L, 0, 0], [1, 2])]: #statically determinate
    for k in coordinates:
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=NodeAt(p), coordinate=k))]))
mbs.Assemble()
settings = Settings(1, 1)
settings.staticSolver.verboseMode = 0
settings.staticSolver.constrainODE1Coordinates = False #the steady state: the rates of the temperatures zero
mbs.SolveStatic(settings)
flux = (Ta0 - TaL)/(2/hc + L/conductivity)
Texact = Ta0 - flux/hc - flux/conductivity*positions[:, 0]
T = np.array(mbs.GetNodeOutput(nTemperature, exu.OutputVariableType.Coordinates))
error = np.max(np.abs(T - Texact))
exu.Print('steady state: error of the temperatures against the linear profile', error)
Check(error < 1e-9, 'the steady state with convection against the linear profile')
elongation = mbs.GetNodeOutput(NodeAt([L, 0, 0]), exu.OutputVariableType.Displacement)[0]
elongationExact = alpha*L*(0.5*(Texact.max() + Texact.min()) - Tref)
exu.Print('thermal elongation', elongation, ', exact', elongationExact)
Check(abs(elongation - elongationExact) < 1e-12*L, 'the elongation by the computed temperature')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) the Jacobians at a deformed state against the numerical differentiation of the system
def Jacobian(order, linear, numerical):
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, h, h], divisions=[2, 1, 1], elementType=('Tet4' if order == 1 else 'Tet10'))
    positions = fem.GetNodePositionsAsArray()
    temperatures = Tref + 50*positions[:, 0] + 200*positions[:, 1]
    faces = fem.GetSolidElementFaces(fem.GetNodesInPlane([L, 0, 0], [1, 0, 0]))
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = Material(alpha*100)
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(p), initialCoordinates=[0.01*p[1], 0.02*p[0]*p[2], -0.01*p[0]])) for p in positions]
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, material, nodeNumbers=nodes, initialTemperature=temperatures, linearKinematics=linear,
                                    heatSource=[1e3], convectionFaces=faces, convectionCoefficients=[200.], ambientTemperatures=[350.])
    mbs.Assemble()
    settings = Settings(1, 1)
    settings.linearSolver.solverType = exu.LinearSolverType.EXUdense
    settings.timeIntegration.newton.numericalDifferentiation.doSystemWideDifferentiation = numerical
    settings.timeIntegration.newton.numericalDifferentiation.relativeEpsilon = 1e-8
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, settings)
    solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=1, scalarFactor_ODE2_t=0, scalarFactor_ODE1=1)
    solver.ComputeJacobianODE1RHS(mbs, scalarFactor_ODE2=1, scalarFactor_ODE2_t=0, scalarFactor_ODE1=1)
    J = np.array(solver.GetSystemJacobian())
    solver.FinalizeSolver(mbs, settings)
    return (J, 3*len(nodes))

for (order, linear) in [(1, False), (2, False), (2, True)]:
    (J, nODE2) = Jacobian(order, linear, False)
    (Jnumerical, nODE2) = Jacobian(order, linear, True)
    errors = []
    for (rows, columns) in [(slice(None, nODE2), slice(nODE2, None)), (slice(nODE2, None), slice(nODE2, None)),
                            (slice(nODE2, None), slice(None, nODE2))]:
        scale = max(1., np.max(np.abs(Jnumerical[rows, columns])))
        errors.append(np.max(np.abs(J[rows, columns] - Jnumerical[rows, columns]))/scale)
    exu.Print('TET' + str(4 if order == 1 else 10), 'linear' if linear else 'nonlinear',
              ': relative errors of the Jacobians ODE2-ODE1, ODE1-ODE1, ODE1-ODE2 against the numerical ones', errors)
    Check(max(errors) < 1e-6, 'the analytic Jacobians by the temperatures')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) a coupled dynamic run on 4 threads equal to 1 thread, the mesh in several tasks
results = []
for threads in [1, 4]:
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, h, h], divisions=[8, 1, 1], elementType='Tet4')
    x = fem.GetNodePositionsAsArray()[:, 0]
    (SC, mbs, fem, oMesh, nodes, nTemperature) = Bar(1, 8, Tref + 100*x, expansion=alpha, elementsPerTask=8)
    for i in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
        mbs.AddObject(SphericalJoint(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=mbs.AddObject(ObjectGround()), localPosition=list(fem.GetNodePositionsAsArray()[i]))),
                                                    mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[i]))]))
    mbs.Assemble()
    settings = Settings(10, 0.01, threads)
    settings.timeIntegration.newton.useModifiedNewton = True
    settings.parallel.multithreadedLowerLimitJacobians = 1
    settings.parallel.multithreadedLowerLimitResiduals = 1
    mbs.SolveDynamic(settings)
    results.append(np.hstack([mbs.GetNodeOutput(nTemperature, exu.OutputVariableType.Coordinates),
                              mbs.GetNodeOutput(nodes[-1], exu.OutputVariableType.Displacement)]))
difference = np.max(np.abs(results[0] - results[1]))
exu.Print('4 threads against 1 thread:', difference)
Check(difference < 1e-10, 'the coupled run on threads')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the refusals: the temperature node with the prescribed temperatures, the heat source without the heat equation, a
#material without heat capacity, single tetrahedra of a mesh with the heat equation
def Refused(function, message):
    try:
        function()
        Check(False, 'not refused: ' + message)
    except Exception as e:
        exu.Print('refused as expected:', str(e).split('\n')[0][:160])

(SC, mbs, fem, oMesh, nodes, nTemperature) = Bar(1, 2, T0)
Refused(lambda: CreateSolidElementsFromFEM(mbs, oMesh), 'views of a mesh with the heat equation')
mbs.SetObjectParameter(oMesh, 'temperature', [T0]*len(nodes))
Refused(mbs.Assemble, 'temperature with a temperatureNodeNumber')
(SC, mbs, fem, oMesh, nodes, nTemperature) = Bar(1, 2, None, heatSource=[1.])
Refused(mbs.Assemble, 'a heat source without the heat equation')
(SC, mbs, fem, oMesh, nodes, nTemperature) = Bar(1, 2, T0)
mbs.SetMaterialParameter(mbs.GetObjectParameter(oMesh, 'materialNumbers')[0], 'thermalCapacity.specificHeat', 0.)
Refused(mbs.Assemble, 'a material without heat capacity')

testResult = failed
exu.Print('solution of solidHeatEquationTest=', testResult)
exu.sys['testResult'] = testResult
