#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The initial stress of the solid tetrahedra (#3597): initialStress of ObjectSolidFEM, one row of 6 values
#           (Voigt) per integration point, added to the stress of the law. (1) A free cube of TET10 with a constant
#           initial stress relaxes in a static solve to the strain -D0^-1 S0 and zero stress, linear and nonlinear, its
#           strain energy is -1/2 S0 D0^-1 S0 V; the points of mbs.GetObjectOutputIntegrationPoints and a single element
#           of CreateSolidElementsFromFEM give the same stress. (2) A bar clamped at both ends with an axial initial
#           stress: the square of its first bending frequency rises by the stress stiffening as the Rayleigh quotient of
#           the clamped beam predicts (10 elements of TET10 along the bar), and the analytic and the numerical Jacobian
#           give the same frequency on a bar of 4 elements. (3) An open ring with a hoop
#           stress from InitialStressFromFunction becomes stress-free: the hoop strain is -sigma/E, the radial strain
#           nu sigma/E, so that its radius grows by nu sigma/E and its gap opens. (4) LawPlasticityJ2 with a residual stress in a
#           cube pulled along it yields earlier, at (yieldStress - S0)/E; the residual stress from InitialStressFromFunction
#           on the mesh and on a single element with their data nodes, the stress S0 at the points of the reference
#           configuration, which has zero history also with nonzero initial values of the data nodes. (5) An initialStress of the wrong size is
#           refused. The result is the number of failed checks plus the ratio of the frequencies of (2).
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
from exudyn.FEM.nonlinear import CreateSolidFEM, CreateSolidElementsFromFEM, InitialStressFromFunction
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the ring

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidInitialStressTest: FAILED: ' + message)
        failed += 1

(E, nu, density) = (1000., 0.3, 100.)
lam, mu = E*nu/((1 + nu)*(1 - 2*nu)), E/(2*(1 + nu))
D0 = np.zeros((6, 6)) #the linear elasticity in Voigt form with engineering shear
D0[0:3, 0:3] = lam
D0[0:3, 0:3] += 2*mu*np.eye(3)
D0[3:6, 3:6] = mu*np.eye(3)

def StaticSettings():
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.staticSolver.verboseMode = 0
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    return settings

def Mesh(mbs, size, divisions, material, **parameters):
    fem = FEMmodel()
    fem.CreateBlockMesh(size=size, divisions=divisions, elementType='Tet10')
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, material, **parameters)
    return fem, oMesh, nodes

def Fix(mbs, mGround, node, coordinates):
    for k in coordinates:
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=k))]))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) a free cube with a constant initial stress, supported statically determinate
S0 = np.array([10., -5., 3., 2., 1., -4.])
for linear in [True, False]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=E, poissonsRatio=nu))
    fem, oCube, nodes = Mesh(mbs, [1, 1, 1], [2, 2, 2], material, linearKinematics=linear)
    nPoints = 4*len(fem.GetSolidElements())
    mbs.SetObjectParameter(oCube, 'initialStress', np.tile(S0, (nPoints, 1)))
    [[oView], _] = CreateSolidElementsFromFEM(mbs, oCube, point=[0.3, 0.2, 0.1], activeElement=False)
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    X = fem.nodes['Position']
    corner = lambda p: int(np.argmin(np.sqrt(np.sum((X - np.array(p))**2, axis=1))))
    Fix(mbs, mGround, nodes[corner([0, 0, 0])], [0, 1, 2])
    Fix(mbs, mGround, nodes[corner([1, 0, 0])], [1, 2])
    Fix(mbs, mGround, nodes[corner([0, 1, 0])], [2])
    mbs.Assemble()
    positions = mbs.GetObjectOutputIntegrationPoints(oCube, exu.OutputVariableType.Position, exu.ConfigurationType.Reference)
    Check(positions.shape == (nPoints, 3) and positions.min() > 0 and positions.max() < 1, 'the integration points: ' + str(positions.shape))
    stress0 = mbs.GetObjectOutputIntegrationPoints(oCube, exu.OutputVariableType.StressLocal, exu.ConfigurationType.Initial)
    Check(np.abs(stress0 - S0).max() < 1e-12, 'the stress of the undeformed cube is S0: ' + str(np.abs(stress0 - S0).max()))
    mbs.SolveStatic(StaticSettings())
    stress = mbs.GetObjectOutputIntegrationPoints(oCube, exu.OutputVariableType.StressLocal)
    strain = mbs.GetObjectOutputIntegrationPoints(oCube, exu.OutputVariableType.StrainLocal)
    strainExpected = -np.linalg.solve(D0, S0)
    energy = mbs.GetObjectOutputBody(oCube, exu.OutputVariableType.PotentialEnergy)
    energyExpected = -0.5*S0 @ np.linalg.solve(D0, S0)
    viewStress = mbs.GetObjectOutputIntegrationPoints(oView, exu.OutputVariableType.StressLocal)
    exu.Print('free cube, linear', linear, ': stress', np.abs(stress).max(), ', strain error', np.abs(strain - strainExpected).max(),
              ', energy', energy, energyExpected)
    Check(np.abs(stress).max() < 1e-8*np.abs(S0).max(), 'the free cube relaxes to zero stress, linear ' + str(linear) + ': ' + str(np.abs(stress).max()))
    Check(np.abs(strain - strainExpected).max() < 1e-10, 'the strain -D0^-1 S0, linear ' + str(linear) + ': ' + str(np.abs(strain - strainExpected).max()))
    Check(abs(energy - energyExpected) < 1e-10*abs(energyExpected), 'the strain energy -1/2 S0 D0^-1 S0, linear ' + str(linear) + ': ' + str([energy, energyExpected]))
    Check(np.abs(viewStress).max() < 1e-8*np.abs(S0).max(), 'the single element on the mesh: ' + str(np.abs(viewStress).max()))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the first bending frequency of a clamped-clamped bar with an axial initial stress sigma
(L, h) = (1., 0.05)
def Omega2(sigma, numericalJacobian=False, divisions=10):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=E, poissonsRatio=nu))
    fem, oBar, nodes = Mesh(mbs, [L, h, h], [divisions, 1, 1], material, numericalJacobian=numericalJacobian)
    mbs.SetObjectParameter(oBar, 'initialStress', np.tile([sigma, 0, 0, 0, 0, 0], (4*len(fem.GetSolidElements()), 1)))
    mbs.Assemble()
    clamped = [mbs.GetNodeODE2Index(nodes[i]) + k for x in [0, L] for i in fem.GetNodesInPlane([x, 0, 0], [1, 0, 0]) for k in range(3)]
    values = mbs.ComputeODE2Eigenvalues(simulationSettings=StaticSettings(), constrainedCoordinates=clamped, convert2Frequencies=False)[0] #the settings of EigenSparse, for the size of the system
    return min(values)

#the Rayleigh quotient of the first mode of the clamped beam: d(omega^2)/d(sigma) = c/(rho L^2), c = L^2 int phi'^2 / int phi^2
beta = 4.730040744862704/L
x = np.linspace(0, L, 20001)
k = (cMath.cosh(beta*L) - cMath.cos(beta*L))/(cMath.sinh(beta*L) - cMath.sin(beta*L))
phi = cMath.cosh(beta*x) - cMath.cos(beta*x) - k*(cMath.sinh(beta*x) - cMath.sin(beta*x))
dphi = np.gradient(phi, x)
c = L**2*np.trapezoid(dphi**2, x)/np.trapezoid(phi**2, x)
sigma = 2.
omega2 = [Omega2(0.), Omega2(sigma)]
#the numerical Jacobian gives a non-symmetric stiffness and a dense eigenvalue solver, so it is compared on a coarser mesh
omega2Jacobian = [Omega2(sigma, divisions=4), Omega2(sigma, numericalJacobian=True, divisions=4)]
rise = omega2[1] - omega2[0]
riseExpected = sigma*c/(density*L**2)
exu.Print('clamped bar: omega^2', omega2, ', rise', rise, ', Rayleigh', riseExpected, ', analytic and numerical Jacobian', omega2Jacobian)
Check(abs(rise/riseExpected - 1) < 0.03 and rise > 0.1*omega2[0], 'the stress stiffening of the clamped bar: ' + str([rise, riseExpected]))
Check(abs(omega2Jacobian[1]/omega2Jacobian[0] - 1) < 1e-4, 'the analytic and the numerical Jacobian of the initial stress: ' + str(omega2Jacobian))
frequencyRatio = np.sqrt(omega2[1]/omega2[0])

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) an open ring with a hoop stress from a function of the position, free, supported statically determinate
(radius, width, thickness, sigmaHoop) = (0.02, 0.005, 0.001, 5.)
arcAngle = 5/3*np.pi
SCring = exu.SystemContainer()
mbsRing = SCring.AddSystem()
material = mbsRing.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=E, poissonsRatio=nu))
fem = FEMmodel()
fem.CreateBlockMesh(size=[arcAngle, width, thickness], divisions=[40, 1, 1], elementType='Tet10', transformation=exu.HT(translation=[0, 0, -0.5*thickness]))
block = fem.nodes['Position'].copy()
fem.nodes['Position'] = np.column_stack([(radius + block[:, 2])*cMath.cos(block[:, 0]), (radius + block[:, 2])*cMath.sin(block[:, 0]), block[:, 1]])
[oRing, nodesRing] = CreateSolidFEM(mbsRing, fem, material)
mGround = mbsRing.AddMarker(MarkerNodeCoordinate(nodeNumber=mbsRing.AddNode(NodePointGround()), coordinate=0))
X = fem.nodes['Position']
nearest = lambda p: int(np.argmin(np.sqrt(np.sum((X - np.array(p))**2, axis=1))))
a = 0.5*arcAngle
Fix(mbsRing, mGround, nodesRing[nearest([radius*cMath.cos(a), radius*cMath.sin(a), 0])], [0, 1, 2])
Fix(mbsRing, mGround, nodesRing[nearest([radius*cMath.cos(a), radius*cMath.sin(a), width])], [0, 1])
Fix(mbsRing, mGround, nodesRing[nearest([radius, 0, 0])], [2])
mbsRing.Assemble()
def Hoop(p, point):
    e = np.array([-p[1], p[0], 0])/cMath.norm(p[0:2])
    return sigmaHoop*np.outer(e, e)
mbsRing.SetObjectParameter(oRing, 'initialStress', InitialStressFromFunction(mbsRing, oRing, Hoop))
mbsRing.Assemble()
settings = StaticSettings()
settings.solution.file.write = False
settings.solution.storeInternal = not testIsActive #for the SolutionViewer
mbsRing.SolveStatic(settings)
#the radius of the deformed middle line, a circle fitted through its nodes
middle = [i for i in range(len(X)) if abs(cMath.norm(X[i, 0:2]) - radius) < 1e-12]
p = np.array([mbsRing.GetNodeOutput(nodesRing[i], exu.OutputVariableType.Position) for i in middle])
A = np.column_stack([2*p[:, 0], 2*p[:, 1], np.ones(len(p))])
(cx, cy, cc) = np.linalg.lstsq(A, p[:, 0]**2 + p[:, 1]**2, rcond=None)[0]
radiusDeformed = np.sqrt(cc + cx**2 + cy**2)
#the stress-free state of the eigenstrain -D0^-1 S0: hoop strain -sigma/E, radial strain nu sigma/E; a ring r -> (1 + nu sigma/E) r
#with its angles scaled by (1 - sigma/E)/(1 + nu sigma/E) has both, so the radius grows and the gap opens
strain = mbsRing.GetObjectOutputIntegrationPoints(oRing, exu.OutputVariableType.StrainLocal)
positions = mbsRing.GetObjectOutputIntegrationPoints(oRing, exu.OutputVariableType.Position, exu.ConfigurationType.Reference)
hoopStrain = []
for (position, e6) in zip(positions, strain):
    e = np.array([-position[1], position[0], 0])/cMath.norm(position[0:2])
    Em = np.array([[e6[0], e6[5]/2, e6[4]/2], [e6[5]/2, e6[1], e6[3]/2], [e6[4]/2, e6[3]/2, e6[2]]])
    hoopStrain.append(e @ Em @ e)
exu.Print('ring: hoop strain', min(hoopStrain), max(hoopStrain), ', -sigma/E', -sigmaHoop/E, '; relative change of the radius',
          radiusDeformed/radius - 1, ', nu sigma/E', nu*sigmaHoop/E)
Check(max(abs(np.array(hoopStrain)/(-sigmaHoop/E) - 1)) < 2e-3, 'the hoop strain of the ring is -sigma/E: ' + str([min(hoopStrain), max(hoopStrain)]))
#within 1 percent: one element of TET10 through the thickness of the curved ring
Check(abs((radiusDeformed/radius - 1)/(nu*sigmaHoop/E) - 1) < 1e-2, 'the radius of the ring grows by nu sigma/E: ' + str(radiusDeformed/radius - 1))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) LawPlasticityJ2 with a residual stress along the pulling direction: the cube yields earlier
(yieldStress, H, S0x) = (10., 100., 5.)
def Analytic(strains, s0):
    stress, plastic, alpha, result = 0., 0., 0., []
    for eps in strains:
        trial = s0 + E*(eps - plastic)
        f = abs(trial) - (yieldStress + H*alpha)
        if f > 0:
            dgamma = f/(E + H)
            plastic += dgamma*np.sign(trial)
            alpha += dgamma
            trial = s0 + E*(eps - plastic)
        result.append(trial)
    return result
SC = exu.SystemContainer()
mbs = SC.AddSystem()
material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=E, poissonsRatio=nu,
                                              plasticity=LawPlasticityJ2(yieldStress=yieldStress, hardeningModulus=H)))
fem, oCube, nodes = Mesh(mbs, [1, 1, 1], [2, 2, 2], material, linearKinematics=True)
mbs.Assemble() #the points of InitialStressFromFunction, in the reference configuration, the undeformed state with zero history
residualStress = lambda p, point: [S0x, 0, 0, 0, 0, 0]
mbs.SetObjectParameter(oCube, 'initialStress', InitialStressFromFunction(mbs, oCube, residualStress))
[[oView], _] = CreateSolidElementsFromFEM(mbs, oCube, point=[0.3, 0.2, 0.1], activeElement=False) #a TET10 of J2 with its own data node
mbs.Assemble()
viewStress = np.array(InitialStressFromFunction(mbs, oView, residualStress)).reshape(-1, 6)
stressReference = [mbs.GetObjectOutputIntegrationPoints(o, exu.OutputVariableType.StressLocal, exu.ConfigurationType.Reference) for o in [oCube, oView]]
exu.Print('residual stress of the J2 mesh: initialStress', np.abs(mbs.GetObject(oCube)['initialStress'] - [S0x, 0, 0, 0, 0, 0]).max(),
          ', of the single element', np.abs(viewStress - [S0x, 0, 0, 0, 0, 0]).max(), ', the stress at the points of the reference configuration',
          [np.abs(np.array(stress) - [S0x, 0, 0, 0, 0, 0]).max() for stress in stressReference])
Check(np.array(mbs.GetObject(oCube)['initialStress']).shape == (4*len(fem.GetSolidElements()), 6) and np.abs(mbs.GetObject(oCube)['initialStress'] - [S0x, 0, 0, 0, 0, 0]).max() == 0
      and viewStress.shape == (4, 6) and np.abs(viewStress - [S0x, 0, 0, 0, 0, 0]).max() == 0, 'InitialStressFromFunction on the J2 mesh and its single element')
Check(max(np.abs(np.array(stress) - [S0x, 0, 0, 0, 0, 0]).max() for stress in stressReference) < 1e-12, 'the stress S0 at the points of the reference configuration of J2')
#with a nonzero initial history the reference configuration stays the undeformed state with zero history, the initial
#configuration has the initial values of the data nodes
dataNodes = list(mbs.GetObject(oCube)['dataNodeNumbers']) + [mbs.GetObject(oView)['dataNodeNumber']]
for n in dataNodes:
    mbs.SetNodeParameter(n, 'initialCoordinates', [1e-3]*len(mbs.GetNode(n)['initialCoordinates']))
mbs.Assemble()
plastic = {c: [np.array(mbs.GetObjectOutputIntegrationPoints(o, exu.OutputVariableType.StrainPlasticLocal, c)) for o in [oCube, oView]]
           for c in [exu.ConfigurationType.Reference, exu.ConfigurationType.Initial]}
stressReference = [mbs.GetObjectOutputIntegrationPoints(o, exu.OutputVariableType.StressLocal, exu.ConfigurationType.Reference) for o in [oCube, oView]]
exu.Print('nonzero initial history: plastic strain of the reference configuration', [np.abs(p).max() for p in plastic[exu.ConfigurationType.Reference]],
          ', of the initial configuration', [np.abs(p).max() for p in plastic[exu.ConfigurationType.Initial]])
Check(all(np.abs(p).max() == 0 for p in plastic[exu.ConfigurationType.Reference]) and all(np.abs(p).max() > 0 for p in plastic[exu.ConfigurationType.Initial])
      and max(np.abs(np.array(stress) - [S0x, 0, 0, 0, 0, 0]).max() for stress in stressReference) < 1e-12, 'the zero history of the reference configuration')
for n in dataNodes:
    mbs.SetNodeParameter(n, 'initialCoordinates', [0.]*len(mbs.GetNode(n)['initialCoordinates']))
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for k in range(3): #symmetry conditions on x = 0, y = 0, z = 0; the face x = 1 pulled
    for i in fem.GetNodesInPlane([0, 0, 0], list(np.eye(3)[k])):
        Fix(mbs, mGround, nodes[i], [k])
loaded = [mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=0))]))
          for i in fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])]
mbs.Assemble()
path = [0., 0.004, 0.008, 0.012, 0.02]
stresses = []
for strainX in path:
    for cLoaded in loaded:
        mbs.SetObjectParameter(cLoaded, 'offset', strainX)
    mbs.SolveStatic(StaticSettings())
    mbs.systemData.SetSystemState(mbs.systemData.GetSystemState(exu.ConfigurationType.Current), exu.ConfigurationType.Initial)
    stresses.append(-sum(mbs.GetObjectOutput(cLoaded, exu.OutputVariableType.Force) for cLoaded in loaded)) #the face has the area 1
analytic = Analytic(path, S0x)
exu.Print('residual stress and yield: stresses', np.round(stresses, 6), ', analytic', np.round(analytic, 6), ', without S0', np.round(Analytic(path, 0.), 6))
Check(max(abs(s - a) for (s, a) in zip(stresses, analytic)) < 1e-8, 'the residual stress in the yield limit: ' + str(stresses))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) an initialStress of the wrong size is refused
try:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=E, poissonsRatio=nu))
    fem, oCube, nodes = Mesh(mbs, [1, 1, 1], [1, 1, 1], material, initialStress=np.zeros((5, 6)))
    mbs.Assemble()
    Check(False, 'an initialStress of the wrong size raises')
except Exception as e:
    Check('initialStress' in str(e), 'the error names initialStress: ' + str(e)[:200])

if not testIsActive: #the ring shrunk by its hoop stress, the hoop stress left in it as contour
    SCring.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
    SCring.visualizationSettings.contour.outputVariableComponent = -1
    SCring.visualizationSettings.nodes.show = False
    SCring.visualizationSettings.connectors.show = False
    mbsRing.SolutionViewer()

exu.Print('solidInitialStressTest: failed checks:', failed)
result = failed + round(frequencyRatio, 8)
exu.Print('solution of solidInitialStressTest=', result)
exu.sys['testResult'] = result
