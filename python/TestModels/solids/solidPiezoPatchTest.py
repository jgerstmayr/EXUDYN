#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A piezoelectric patch actuator as user material law MaterialSolidUser: a steel cantilever of TET10
#           (ObjectSolidFEM) with a layer of PZT on top, of which the part near the clamping has electrodes. The law of
#           the PZT is linear in the stress-charge form, S = C E - e^T Ef, D = e E + eps Ef, with the electric field
#           Ef = -(V/t_p) n of the voltage V across the layer thickness t_p, poled along n = z; the voltage, a ramp in
#           the time of the static solver, acts where the reference position X of the integration point lies under the
#           electrodes. The charge density D_z is the history of the points (the sensor effect). Checks: the tip
#           deflection equals that of MaterialSolidBasic with the eigenstress -e^T Ef as initialStress to round-off,
#           and that of the beam theory of the two-layer strip (Timoshenko's bimetal) within 5%; D_z at the mesh nodes
#           equals e31 (E_xx + E_yy) + eps33 Ef_z of the strains there, to 1% of the part of the strains (the two
#           outputs are taken to the nodes differently). The result is the number of failed checks plus
#           the tip deflection in mm.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-24
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.advancedUtilities import CreateSymbolicUserFunction
import numpy as np
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
esym = exu.symbolic

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the bent cantilever

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidPiezoPatchTest: FAILED: ' + message)
        failed += 1

#the strip: steel below, PZT on top, clamped at x = 0; electrodes on the PZT for x < Le
L, b, tSteel, tPZT, Le = 0.1, 0.01, 1e-3, 0.5e-3, 0.05
Esteel, nuSteel, rhoSteel = 2.1e11, 0.3, 7850.
Epzt, nuPzt, rhoPzt = 6.3e10, 0.3, 7600.  #PZT-5A taken isotropic for the stiffness
e31, eps33 = -5.4, 8.1e-9                 #[C/m^2], [F/m]
Vmax = 100.                               #[V], the voltage between the electrodes at the end of the ramp
Efield = -Vmax/tPZT                       #Ef_z, poled along +z, the top electrode at the voltage V

def UFpiezo(mbs, t, itemNumber, X, E, E_t, h0, h, parameters):
    """St. Venant-Kirchhoff plus the eigenstress -e^T Ef of the voltage V = Vmax t under the electrodes; the history:
    the charge density D_z"""
    lam, mu, e31, eps33, Vmax, tp, Le = [parameters[i] for i in range(7)]
    Ef = esym.IfThenElse(X[0] < Le, -Vmax*t/tp, 0.) #the field of the voltage ramp, t from 0 to 1
    trace = E[0] + E[1] + E[2]
    S = [lam*trace + 2*mu*E[i] if i < 3 else mu*E[i] for i in range(6)]
    S[0] = S[0] - e31*Ef
    S[1] = S[1] - e31*Ef
    Dz = e31*(E[0] + E[1]) + eps33*Ef
    return S + [Dz]

lamPzt = Epzt*nuPzt/((1 + nuPzt)*(1 - 2*nuPzt))
muPzt = Epzt/(2*(1 + nuPzt))

SC = exu.SystemContainer()
mbs = SC.AddSystem()
piezoSymbolic = CreateSymbolicUserFunction(mbs, UFpiezo, 'stressUserFunction', itemTypeName='MaterialSolidUser')

def Strip(pzt, eigenstress):
    """the strip with the material pzt of the PZT layer; eigenstress: the initial stress of the electrode part (static)"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    steel = mbs.AddMaterial(MaterialSolidBasic(density=rhoSteel, youngsModulus=Esteel, poissonsRatio=nuSteel))
    nPzt = mbs.AddMaterial(pzt)
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, b, tSteel + tPZT], divisions=[10, 2, 3], elementType='Tet10')
    elements = fem.GetSolidElements()
    positions = fem.GetNodePositionsAsArray()
    centroids = np.array([np.mean(positions[element[0:4]], axis=0) for element in elements])
    inPzt = centroids[:, 2] > tSteel
    fem.elementSets = [{'Name': 'steel', 'ElementNumbers': np.where(~inPzt)[0]},
                       {'Name': 'pzt', 'ElementNumbers': np.where(inPzt)[0]}]
    [oSteel, nodes] = CreateSolidFEM(mbs, fem, steel, elementSet='steel', color=[0.6, 0.6, 0.65, 1])
    nPoints = 4 #of the TET10
    parameters = {'numberOfIntegrationPoints': nPoints}
    if eigenstress:
        S0 = np.zeros((int(np.sum(inPzt))*nPoints, 6))
        for k, x in enumerate(centroids[inPzt, 0]):
            if x < Le: S0[k*nPoints:(k + 1)*nPoints, 0:2] = -e31*Efield
        parameters['initialStress'] = S0
    [oPzt, _] = CreateSolidFEM(mbs, fem, nPzt, elementSet='pzt', nodeNumbers=nodes, color=[0.9, 0.7, 0.2, 1], **parameters)
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for i in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
        for k in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))]))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.staticSolver.numberOfLoadSteps = 1
    settings.staticSolver.verboseMode = 0
    settings.staticSolver.newton.relativeTolerance = 1e-12
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    mbs.SolveStatic(settings)
    tip = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
    deflection = np.mean([mbs.GetNodeOutput(nodes[i], exu.OutputVariableType.Displacement)[2] for i in tip])
    return deflection, SC, mbs, oPzt, fem, nodes

piezo = MaterialSolidUser(density=rhoPzt, stressUserFunction=piezoSymbolic, numberOfHistoryVariables=1,
                          userParameters=[lamPzt, muPzt, e31, eps33, Vmax, tPZT, Le])
wUser, SCview, mbsView, oPzt, fem, nodes = Strip(piezo, False)
wEigenstress, _, _, _, _, _ = Strip(MaterialSolidBasic(density=rhoPzt, youngsModulus=Epzt, poissonsRatio=nuPzt), True)

#the beam theory of the two-layer strip (Timoshenko's bimetal): the free strain of the electrode part of the PZT in
#plane stress, eps0 = sigma0 (1 - nu)/E of the biaxial eigenstress sigma0 = -e31 Ef, the curvature kappa of the part
#with electrodes, the tip deflection kappa Le (L - Le/2)
sigma0 = -e31*Efield
eps0 = -sigma0*(1 - nuPzt)/Epzt #the strain of the free layer that relaxes the eigenstress
m, n = tSteel/tPZT, Esteel/Epzt
h = tSteel + tPZT
kappa = 6*eps0*(1 + m)**2/(h*(3*(1 + m)**2 + (1 + m*n)*(m**2 + 1/(m*n))))
wBeam = -kappa*Le*(L - Le/2) #the expanding layer on top bends the strip down
exu.Print('tip deflection: user law', wUser, ', eigenstress', wEigenstress, ', beam theory', wBeam)
Check(abs(wUser - wEigenstress) < 1e-10*abs(wEigenstress), 'the user law against the eigenstress: ' + str(wUser - wEigenstress))
Check(abs(wUser - wBeam) < 0.05*abs(wBeam), 'the user law against the beam theory: ' + str(wUser/wBeam - 1))

#the charge density at the nodes of the electrode part, against the strains there
#the mesh nodes of the PZT object are its nodes in the order of the mesh; those inside the electrode part
pztNodes = np.unique(fem.GetSolidElements('pzt'))
positions = fem.GetNodePositionsAsArray()
mesh = [k for k, i in enumerate(pztNodes) if positions[i][0] < Le - 1e-9 and positions[i][2] > tSteel + 1e-9]
Dz = np.array([mbsView.GetObjectOutputSuperElement(oPzt, exu.OutputVariableType.HistoryLocal, k) for k in mesh])
strain = np.array([mbsView.GetObjectOutputSuperElement(oPzt, exu.OutputVariableType.StrainLocal, k) for k in mesh])
DzStrain = e31*(strain[:, 0] + strain[:, 1]) + eps33*Efield
exu.Print('the charge density D_z at', len(mesh), 'nodes: mean', np.mean(Dz), ', largest difference to the strains', np.max(np.abs(Dz - DzStrain)))
Check(np.max(np.abs(Dz - DzStrain)) < 1e-2*np.max(np.abs(e31*(strain[:, 0] + strain[:, 1]))), 'D_z against the strains')

if not testIsActive: #the bent strip, the stress xx as contour
    SCview.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
    SCview.visualizationSettings.contour.outputVariableComponent = 0
    SCview.visualizationSettings.bodies.deformationScaleFactor = 1000 #the deflection is 0.03 mm
    SCview.visualizationSettings.connectors.show = False
    mbsView.SolutionViewer()

exu.Print('solidPiezoPatchTest: failed checks:', failed)
result = failed + round(wUser*1000, 8)
exu.Print('solution of solidPiezoPatchTest=', result)
exu.sys['testResult'] = result
