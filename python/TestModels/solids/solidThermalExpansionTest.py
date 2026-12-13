#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Thermal expansion of the solid tetrahedra (#3533) with LawThermalExpansion of the material (#3522): the
#           group in the material dictionary; a cube of TET4 and TET10 as ObjectSolidFEM, heated uniformly - free on a
#           statically determinate support it expands by alpha_T dT without stress, clamped its stress is that of the
#           elastic part F/theta, in closed form for MaterialSolidBasic and MaterialSolidNeoHooke and for the linear
#           limit -; a bar of TET10 with linearKinematics and a temperature linear over its height bends without stress
#           to the exact deflection; the analytic Jacobian against central differences with a varying
#           temperature, for the mesh and the single element; a temperature changed by SetObjectParameter; the output
#           Temperature at a mesh node and, interpolated, in a single TET10 (#3586). The result is the number of failed
#           checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-16
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
import numpy as np

testIsActive = exu.sys.get('testIsActive', False) #run alone: the renderer shows the bent bar

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidThermalExpansionTest: FAILED: ' + message)
        failed += 1

youngsModulus, poissonsRatio, density = 1000., 0.3, 100.
alpha, T0 = 1e-3, 293.15
lam = youngsModulus*poissonsRatio/((1 + poissonsRatio)*(1 - 2*poissonsRatio)) #Lame parameters
mu = youngsModulus/(2*(1 + poissonsRatio))
expansion = LawThermalExpansion(coefficient=alpha, referenceTemperature=T0)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the group in the material
SC = exu.SystemContainer()
mbs = SC.AddSystem()
material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio,
                                              thermalExpansion=expansion))
Check(mbs.GetMaterial(material)['thermalExpansion'] == {'lawType': 'ThermalExpansion', 'coefficient': alpha, 'referenceTemperature': T0},
      'the group thermalExpansion of the material')
mbs.SetMaterialParameter(material, 'thermalExpansion.coefficient', 2*alpha)
Check(mbs.GetMaterialParameter(material, 'thermalExpansion.coefficient') == 2*alpha, 'SetMaterialParameter of the coefficient')
Check(MaterialSolidBasic().thermalExpansion.coefficient == 0, 'no thermal expansion by default')

def Block(mbs, materialClass, order, size, divisions, temperature, **parameters):
    """a block of tetrahedra as ObjectSolidFEM; temperature: a function of the reference position"""
    fem = FEMmodel()
    fem.CreateBlockMesh(size=size, divisions=divisions, elementType=('Tet4' if order == 1 else 'Tet10'))
    material = mbs.AddMaterial(materialClass(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio,
                                             thermalExpansion=expansion))
    temperatures = [temperature(p) for p in fem.GetNodePositionsAsArray()]
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, material, temperature=temperatures, **parameters)
    return (fem, oMesh, nodes)

def Support(mbs, fem, nodes, clamped=False, atStart=False):
    """all coordinates fixed (clamped), or a statically determinate support: the corner 0 fixed, the corner on the x
    axis in y and z, the corner on the y axis in z; atStart: the corner 0 fixed, the corner on the y axis in x and z, the
    corner on the z axis in x, so that the block is free beyond x = 0"""
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    size = np.max(fem.GetNodePositionsAsArray(), axis=0)
    if clamped:
        fixed = [(k, c) for k in range(len(nodes)) for c in range(3)]
    elif atStart:
        fixed = ([(fem.GetNodeAtPoint([0, 0, 0]), c) for c in range(3)] + [(fem.GetNodeAtPoint([0, size[1], 0]), c) for c in [0, 2]]
                 + [(fem.GetNodeAtPoint([0, 0, size[2]]), 0)])
    else:
        fixed = ([(fem.GetNodeAtPoint([0, 0, 0]), c) for c in range(3)] + [(fem.GetNodeAtPoint([size[0], 0, 0]), c) for c in [1, 2]]
                 + [(fem.GetNodeAtPoint([0, size[1], 0]), 2)])
    for (k, c) in fixed:
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[k], coordinate=c))]))

def SolveStatic(mbs):
    settings = exu.SimulationSettings()
    settings.staticSolver.verboseMode = 0
    settings.staticSolver.newton.relativeTolerance = 1e-13 #the free expansion of Neo-Hooke to round-off
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.solution.file.write = False
    mbs.SolveStatic(settings)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a cube heated by dT: free, the expansion alpha dT without stress; clamped, the stress of the elastic part F/theta
dT = 50.
theta = 1 + alpha*dT
stressClamped = {'Basic': theta*(3*lam + 2*mu)*0.5*(1/theta**2 - 1), #S = theta S(I/theta) of St. Venant-Kirchhoff
                 'NeoHooke': theta*(mu*(1 - theta**2) + lam*cMath.log(theta**-3)*theta**2), #S(Fe) = mu (I - Ce^-1) + lam ln Je Ce^-1
                 'linear': -(3*lam + 2*mu)*alpha*dT}
for order in [1, 2]:
    for (law, materialClass, linear) in [('Basic', MaterialSolidBasic, False), ('NeoHooke', MaterialSolidNeoHooke, False),
                                         ('linear', MaterialSolidBasic, True)]:
        for clamped in [False, True]:
            SC = exu.SystemContainer()
            mbs = SC.AddSystem()
            (fem, oMesh, nodes) = Block(mbs, materialClass, order, [1, 1, 1], [2, 2, 2], lambda p: T0 + dT, linearKinematics=linear)
            Support(mbs, fem, nodes, clamped)
            mbs.Assemble()
            SolveStatic(mbs)
            stress = np.array([mbs.GetObjectOutputSuperElement(oMesh, exu.OutputVariableType.StressLocal, k) for k in range(len(nodes))])
            name = 'TET' + ('4' if order == 1 else '10') + ' ' + law + (' clamped' if clamped else ' free')
            if clamped:
                expected = np.array([1, 1, 1, 0, 0, 0])*stressClamped[law]
                error = np.max(np.abs(stress - expected))/abs(stressClamped[law])
                exu.Print(name + ': S_xx =', stress[0][0], ', expected', stressClamped[law], ', relative error', error)
                Check(error < 1e-12, 'the stress of the clamped cube, ' + name)
            else:
                displacement = np.array([mbs.GetNodeOutput(n, exu.OutputVariableType.Displacement) for n in nodes])
                error = np.max(np.abs(displacement - alpha*dT*fem.GetNodePositionsAsArray()))
                exu.Print(name + ': displacement error', error, ', largest stress', np.max(np.abs(stress)))
                Check(error < 1e-13 and np.max(np.abs(stress)) < 1e-10, 'the free expansion of the cube, ' + name)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a bar of TET10, linearKinematics, the temperature linear over the height: bent without stress, curvature alpha g;
#the displacement without stress, u_z = alpha g ((z - h/2)^2 - x^2 - y^2)/2 with the origin fixed, is quadratic, which
#TET10 represents exactly
L, h, gradient = 4., 0.5, 20.
SC = exu.SystemContainer()
mbs = SC.AddSystem()
(fem, oBar, nodes) = Block(mbs, MaterialSolidBasic, 2, [L, h, h], [8, 1, 1], lambda p: T0 + gradient*(p[2] - h/2),
                           linearKinematics=True)
Support(mbs, fem, nodes, atStart=True)
mbs.Assemble()
SolveStatic(mbs)
deflection = alpha*gradient*(L**2/2 + h**2/8) #u_z at (L, 0, h/2) against the origin
end = mbs.GetNodeOutput(nodes[fem.GetNodeAtPoint([L, 0, h/2])], exu.OutputVariableType.Displacement)
energy = mbs.GetObjectOutputBody(oBar, exu.OutputVariableType.PotentialEnergy, [0, 0, 0])
exu.Print('the bar bent by the temperature: deflection', end[2], ', expected', -deflection, ', strain energy', energy)
Check(abs(end[2] + deflection) < 1e-12 and abs(energy) < 1e-20, 'the bar bent by the temperature')
if not testIsActive: #the bent bar
    SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StrainLocal
    SC.visualizationSettings.contour.outputVariableComponent = 0
    SC.visualizationSettings.openGL.advanced.initialModelRotation = [[1,0,0],[0,0,1],[0,-1,0]] #the x-z plane of the bending
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()

#a temperature changed by SetObjectParameter: the new reference data, the bar bent the other way
mbs.SetObjectParameter(oBar, 'temperature', [T0 - gradient*(p[2] - h/2) for p in fem.GetNodePositionsAsArray()])
SolveStatic(mbs)
end = mbs.GetNodeOutput(nodes[fem.GetNodeAtPoint([L, 0, h/2])], exu.OutputVariableType.Displacement)
Check(abs(end[2] - deflection) < 1e-12, 'the temperature changed by SetObjectParameter')

#the output Temperature (#3586): at the mesh nodes the prescribed temperature
iTop = fem.GetNodeAtPoint([L, 0, h])
temperatureTop = mbs.GetObjectOutputSuperElement(oBar, exu.OutputVariableType.Temperature, iTop)
Check(abs(temperatureTop - (T0 - gradient*h/2)) < 1e-12, 'the output Temperature at a mesh node')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the output Temperature of a single TET10 at a local position: the quadratic temperature field interpolated exactly;
#without temperature, the reference temperature of the material
def TemperatureField(p):
    return T0 + 80*p[0] - 40*p[1]*p[2]
SC = exu.SystemContainer()
mbs = SC.AddSystem()
fem = FEMmodel()
fem.CreateBlockMesh(size=[1, 1, 1], divisions=[1, 1, 1], elementType='Tet10')
material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio,
                                              thermalExpansion=expansion))
positions = fem.GetNodePositionsAsArray()
nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(p))) for p in positions]
element = fem.GetSolidElements()[0]
oHeated = mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=[nodes[k] for k in element], materialNumber=material,
                                               temperature=[TemperatureField(positions[k]) for k in element]))
oPlain = mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=[nodes[k] for k in element], materialNumber=material))
mbs.Assemble()
localPosition = [0.2, 0.3, 0.1]
point = mbs.GetObjectOutputBody(oHeated, exu.OutputVariableType.Position, localPosition, exu.ConfigurationType.Reference)
temperature = mbs.GetObjectOutputBody(oHeated, exu.OutputVariableType.Temperature, localPosition)
exu.Print('Temperature at a local position:', temperature, ', expected', TemperatureField(point))
Check(abs(temperature - TemperatureField(point)) < 1e-10, 'the output Temperature at a local position')
Check(mbs.GetObjectOutputBody(oPlain, exu.OutputVariableType.Temperature, localPosition) == T0,
      'the output Temperature without temperature')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the analytic Jacobian against central differences, at a deformed, moving state with a varying temperature
def Deformed(p):
    return 0.05*np.array([cMath.sin(p[0] + 0.3*p[1]), cMath.cos(2*p[2] + p[0]) - 1, p[0]*p[1]])
def Jacobians(order, materialClass, single, numericalJacobian):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 1, 1], divisions=[1, 1, 1], elementType=('Tet4' if order == 1 else 'Tet10'))
    material = mbs.AddMaterial(materialClass(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio,
                                             thermalExpansion=expansion, damping=LawDampingRayleigh(beta=0.02)))
    positions = fem.GetNodePositionsAsArray()
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(p), initialCoordinates=list(Deformed(p)),
                                   initialVelocities=[0.3*p[1], -0.2*p[2], 0.5*p[0]])) for p in positions]
    temperatures = [T0 + 80*p[0] - 40*p[1]*p[2] for p in positions]
    if single:
        for element in fem.GetSolidElements():
            mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=[nodes[k] for k in element], materialNumber=material,
                                                 temperature=[temperatures[k] for k in element], numericalJacobian=numericalJacobian))
    else:
        CreateSolidFEM(mbs, fem, material, nodeNumbers=nodes, temperature=temperatures, numericalJacobian=numericalJacobian)
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.linearSolver.solverType = exu.LinearSolverType.EXUdense
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, settings)
    n = mbs.systemData.ODE2Size()
    result = []
    for (factorODE2, factorODE2_t) in [(1, 0), (0, 1)]:
        solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=factorODE2, scalarFactor_ODE2_t=factorODE2_t, scalarFactor_ODE1=0)
        result.append(np.array(solver.GetSystemJacobian())[:n, :n])
    return result

for order in [1, 2]:
    for (law, materialClass) in [('Basic', MaterialSolidBasic), ('NeoHooke', MaterialSolidNeoHooke)]:
        for single in [False, True]:
            analytic = Jacobians(order, materialClass, single, False)
            numerical = Jacobians(order, materialClass, single, True)
            difference = max(np.max(np.abs(a - b))/np.max(np.abs(b)) for (a, b) in zip(analytic, numerical))
            exu.Print('Jacobian with temperatures, TET' + ('4' if order == 1 else '10'), law, 'single elements' if single else 'mesh',
                      ': relative difference', difference)
            Check(difference < 1e-7, 'the Jacobian with temperatures, ' + law)

exu.Print('failed checks:', failed)
u = failed
exu.Print('solution of solidThermalExpansionTest=', u)
exu.sys['testResult'] = u
