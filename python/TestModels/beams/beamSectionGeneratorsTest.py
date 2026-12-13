#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The generators with a section: GenerateBeamElementsAlongLine with beamSection and no template (ObjectANCFBeam)
#           and with a template of ObjectANCFCable2D, whose other parameters stay; GenerateBeamElementsAlongCurve with
#           beamSection and beamType ObjectBeamGeometricallyExact; ShellMesh with a plateSection against ShellMesh with
#           Young's modulus, Poisson's ratio, density and thickness, also for a thickness at the nodes, and the refused
#           combination. Three cantilevers under a tip force, statically, against F L^3/(3 EI).
#           The result is the sum of the three tip deflections in mm plus the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-25
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.beams import GenerateBeamElementsAlongLine, GenerateBeamElementsAlongCurve
from exudyn.shells import ShellMesh
import exudyn.curves as curves
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)
SC = exu.SystemContainer()
mbs = SC.AddSystem()

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('beamSectionGeneratorsTest: FAILED: ' + message)
        failed += 1

#a square steel section 10 x 10 mm
(E, G, rho, a) = (2.1e11, 8e10, 7850., 0.01)
(A, I) = (a*a, a**4/12)
section = exu.BeamSection(stiffnessMatrix=np.diag([E*A, G*A, G*A, G*2*I, E*I, E*I]), massPerLength=rho*A,
                          inertia=np.diag([2*rho*I, rho*I, rho*I]))
(L, nElements, F) = (0.5, 4, -2.)

def TipLoad(node, force):
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=node)), loadVector=force))

#ObjectANCFBeam from the section alone, along y = 0
beamsANCF = GenerateBeamElementsAlongLine(mbs, positionStart=[0, 0, 0], positionEnd=[L, 0, 0], numberOfElements=nElements,
                                          beamSection=section, groundConstraintsStart=[True]*9)
Check(mbs.GetObject(beamsANCF['elements'][0])['objectType'] == 'ANCFBeam', 'the default beamType ObjectANCFBeam')
TipLoad(beamsANCF['nodes'][-1], [0, 0, F])

#ObjectANCFCable2D from a template whose integration stays, and the section, along y = 0.2
template = Cable2D(useReducedOrderIntegration=2)
cables = GenerateBeamElementsAlongLine(mbs, positionStart=[0, 0.2, 0], positionEnd=[L, 0.2, 0], numberOfElements=nElements,
                                       beamTemplate=template, beamSection=section, groundConstraintsStart=[True, True, False, True])
cable = mbs.GetObject(cables['elements'][0])
Check(cable['bendingStiffness'] == E*I and cable['useReducedOrderIntegration'] == 2, 'the template with the section')
Check(template.bendingStiffness == 0., 'the template itself unchanged')
TipLoad(cables['nodes'][-1], [0, F, 0])

#ObjectBeamGeometricallyExact along a curve, from the section and beamType, along y = 0.4
curve = curves.CurveBuilder(position=[0, 0.4, 0], tangent=[1, 0, 0], up=[0, 0, 1]).Line(L)
beamsGE = GenerateBeamElementsAlongCurve(mbs, curve, numberOfElements=2*nElements, beamSection=section,
                                         beamType='ObjectBeamGeometricallyExact', groundConstraintsStart=[True]*7)
TipLoad(beamsGE['nodes'][-1], [0, 0, F])

try:
    GenerateBeamElementsAlongLine(mbs, positionStart=[0, 0, 0], positionEnd=[L, 0, 0], numberOfElements=1)
    Check(False, 'no template and no section raise')
except ValueError:
    pass

#ShellMesh with a PlateSection: the same elements as with the material
(h, nu) = (0.002, 0.3)
Db = E/(1 - nu**2)*np.array([[1, nu, 0], [nu, 1, 0], [0, 0, (1 - nu)/2]])
plate = exu.PlateSection(thickness=h, density=rho, strainCoefficients=[Db*h], curvatureCoefficients=[Db*h**3/12],
                         stiffnessProportionalDamping=1e-4)
vertices = [[0, 1, 0], [0.4, 1, 0], [0.4, 1.2, 0], [0, 1.2, 0]]
def PlateDicts(**kwargs):
    """the dictionaries of the plate elements of a ShellMesh, in a system of their own"""
    mbsPlate = exu.SystemContainer().AddSystem()
    mesh = ShellMesh(vertices=vertices, numberOfElementsX=2, numberOfElementsY=1, **kwargs)
    mesh.CreateANCFThinPlateElements(mbsPlate)
    return str([mbsPlate.GetObject(o) for o in mesh.elementNumbers])
Check(PlateDicts(plateSection=plate) == PlateDicts(youngsModulus=E, poissonsRatio=nu, density=rho, thickness=h,
                                                   stiffnessProportionalDamping=1e-4), 'ShellMesh: the plate section')
nodesThickness = [h, 1.1*h, 1.2*h, h, 1.1*h, 1.2*h]
Check(PlateDicts(plateSection=plate, thicknessAtNodes=nodesThickness) ==
      PlateDicts(youngsModulus=E, poissonsRatio=nu, density=rho, thickness=h, stiffnessProportionalDamping=1e-4,
                 thicknessAtNodes=nodesThickness), 'ShellMesh: the plate section with a thickness at the nodes')
try:
    ShellMesh(vertices=vertices, plateSection=plate, density=rho)
    Check(False, 'a plate section and the density raise')
except ValueError:
    pass

mbs.Assemble()
simulationSettings = exu.SimulationSettings()
mbs.SolveStatic(simulationSettings)

wEB = F*L**3/(3*E*I)
deflections = [mbs.GetNodeOutput(beamsANCF['nodes'][-1], exu.OutputVariableType.Displacement)[2],
               mbs.GetNodeOutput(cables['nodes'][-1], exu.OutputVariableType.Displacement)[1],
               mbs.GetNodeOutput(beamsGE['nodes'][-1], exu.OutputVariableType.Displacement)[2]]
exu.Print('tip deflections =', deflections, ', Euler-Bernoulli =', wEB)
for (name, w) in zip(['ObjectANCFBeam', 'ObjectANCFCable2D', 'ObjectBeamGeometricallyExact'], deflections):
    Check(abs(w/wEB - 1) < 2e-2, name + ': the tip deflection against Euler-Bernoulli') #4 linear ANCFBeam: 1.5 percent stiffer

if not testIsActive:
    SC.visualizationSettings.bodies.deformationScaleFactor = 20
    mbs.SolutionViewer()

exu.Print('failed checks:', failed)
u = 1000*sum(deflections) + failed #in mm
exu.Print('solution of beamSectionGeneratorsTest=', u)
exu.sys['testResult'] = u
