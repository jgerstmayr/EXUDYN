#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  exudyn.materials: BeamSectionFromMaterial for a rectangle, a circle and a tube against their formulas, the
#           damping matrix from the Rayleigh beta of the material, the refused polygons (centroid off the axis, axes not
#           principal); PlateSectionFromMaterial against the coefficients of ShellMesh; a cantilever of
#           ObjectBeamGeometricallyExact on a steel tube, StandardMaterial and TubeSection, statically against
#           F L^3/(3 EI) with EI = E pi (ro^4 - ri^4)/4.
#           The result is the tip deflection in mm plus the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-26
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.beams import GenerateBeamElementsAlongLine
from exudyn.materials import (StandardMaterial, MaterialName, BeamSectionFromMaterial, PlateSectionFromMaterial,
                              RectangularSection, CircularSection, TubeSection, PlaneStressMatrix)
from exudyn.shells import ShellMesh
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)
SC = exu.SystemContainer()
mbs = SC.AddSystem()

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('beamSectionFromMaterialTest: FAILED: ' + message)
        failed += 1

def Close(a, b):
    return np.allclose(a, b, rtol=1e-12, atol=0)

(E, nu, rho, beta) = (2.1e11, 0.3, 7850., 1e-4)
G = E/(2*(1 + nu))
material = MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu, damping=LawDampingRayleigh(alpha=0.5, beta=beta))

#a rectangle 20 x 10 mm: y the wide side
(b, h) = (0.02, 0.01)
s = BeamSectionFromMaterial(material, RectangularSection(b, h))
(A, Iy, Iz) = (b*h, b*h**3/12, h*b**3/12)
J = b*h**3*(1/3 - 0.21*h/b*(1 - (h/b)**4/12))
k = 10*(1 + nu)/(12 + 11*nu)
Check(Close(np.diag(s.stiffnessMatrix), [E*A, k*G*A, k*G*A, G*J, E*Iy, E*Iz]), 'the stiffness of the rectangle')
Check(Close(s.dampingMatrix, beta*s.stiffnessMatrix), 'the damping matrix beta C')
Check(Close(s.massPerLength, rho*A) and Close(np.diag(s.inertia), [rho*(Iy + Iz), rho*Iy, rho*Iz]), 'the mass and inertia of the rectangle')

#a circle and a tube
r = 0.01
s = BeamSectionFromMaterial(material, CircularSection(r))
Check(Close(np.diag(s.stiffnessMatrix), [E*np.pi*r**2, 6*(1 + nu)/(7 + 6*nu)*G*np.pi*r**2, 6*(1 + nu)/(7 + 6*nu)*G*np.pi*r**2,
                                         G*np.pi*r**4/2, E*np.pi*r**4/4, E*np.pi*r**4/4]), 'the stiffness of the circle')
(ro, ri) = (0.02, 0.016)
tube = TubeSection(ro, ri)
s = BeamSectionFromMaterial(material, tube)
Check(Close([s.stiffnessMatrix[0, 0], s.stiffnessMatrix[3, 3], s.stiffnessMatrix[5, 5]],
            [E*np.pi*(ro**2 - ri**2), G*np.pi*(ro**4 - ri**4)/2, E*np.pi*(ro**4 - ri**4)/4]), 'the stiffness of the tube')

#a triangle is refused (centroid off the axis), a rotated rectangle too (axes not principal)
for (points, what) in [([[0, 0], [1, 0], [0, 1]], 'the centroid off the axis'),
                       ([[-1, -0.2], [1, 0.2], [0.9, 0.7], [-1.1, 0.3]], 'the axes not principal')]:
    try:
        BeamSectionFromMaterial(material, exu.BeamSectionGeometry(polygonalPoints=points))
        Check(False, what + ' raises')
    except ValueError:
        pass

#the plate section is the one of ShellMesh
plate = PlateSectionFromMaterial(material, 0.002)
mesh = ShellMesh(vertices=[[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]], youngsModulus=E, poissonsRatio=nu, density=rho, thickness=0.002)
mesh.CreateANCFThinPlateElements(exu.SystemContainer().AddSystem())
Check(Close(plate.strainCoefficients[0], mesh.Dstrain[0]) and Close(plate.curvatureCoefficients[0], mesh.Dcurvature[0]),
      'the plate coefficients against ShellMesh')
Check(plate.massProportionalDamping == 0.5 and plate.stiffnessProportionalDamping == beta, 'the plate damping')
Check(Close(PlaneStressMatrix(E, nu)[2, 2], G), 'the shear entry of the plane-stress matrix')

#a cantilever on a steel tube from the database
steel = StandardMaterial(MaterialName.Steel)
section = BeamSectionFromMaterial(steel, tube)
(L, F) = (1., -100.)
beams = GenerateBeamElementsAlongLine(mbs, positionStart=[0, 0, 0], positionEnd=[L, 0, 0], numberOfElements=8, beamSection=section,
                                      beamType='ObjectBeamGeometricallyExact', groundConstraintsStart=[1, 1, 1, 0, 1, 1, 1])
for element in beams['elements']:
    mbs.SetObjectParameter(element, 'VsectionGeometry', tube)
mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=beams['nodes'][-1])), loadVector=[0, 0, F]))
mbs.Assemble()
simulationSettings = exu.SimulationSettings()
mbs.SolveStatic(simulationSettings)

w = mbs.GetNodeOutput(beams['nodes'][-1], exu.OutputVariableType.Displacement)[2]
wEB = F*L**3/(3*210e9*np.pi*(ro**4 - ri**4)/4)
exu.Print('tip deflection =', w, ', Euler-Bernoulli =', wEB)
Check(abs(w/wEB - 1) < 1e-2, 'the tip deflection against Euler-Bernoulli') #shear adds a little, 8 linear elements take a little

if not testIsActive:
    SC.visualizationSettings.general.circleTiling = 24
    SC.visualizationSettings.bodies.deformationScaleFactor = 50
    mbs.SolutionViewer()

exu.Print('failed checks:', failed)
u = 1000*w + failed #in mm
exu.Print('solution of beamSectionFromMaterialTest=', u)
exu.sys['testResult'] = u
