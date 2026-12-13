#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  sectionData of the item classes with scalar section parameters: ObjectANCFCable2D, ObjectALEANCFCable2D,
#           ObjectANCFCable, ObjectBeamGeometricallyExact2D take a BeamSection and ObjectANCFThinPlate a PlateSection,
#           which fill their parameters; the dictionaries are compared with those of the parameters given directly, and
#           the refused combinations raise (a section with a parameter, a bending stiffness a 3D cable cannot
#           represent, a coupling of the entries used, a PlateSection for a cable). A cantilever of ObjectANCFCable2D
#           on a section, bent by a tip force, against F L^3/(3 EI).
#           The result is the tip deflection in mm plus the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-25
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

#uses deprecated names on purpose: it tests them (the check of the current names leaves it out)
import exudyn as exu
from exudyn.utilities import *
from exudyn.beams import GenerateBeamElementsAlongLine
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)
SC = exu.SystemContainer()
mbs = SC.AddSystem()

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('beamSectionDataTest: FAILED: ' + message)
        failed += 1

def Raises(function, exception, message):
    """True if function() raises exception"""
    try:
        function()
    except exception:
        return True
    Check(False, message + ' raises')
    return False

#a rectangular steel section of 10 x 2 mm, bending in the plane about z
(E, G, rho, b, h) = (2.1e11, 8e10, 7850., 0.01, 0.002)
(A, Iy, Iz) = (b*h, h*b**3/12, b*h**3/12)
section = exu.BeamSection(stiffnessMatrix=np.diag([E*A, G*A, G*A, G*(Iy+Iz), E*Iy, E*Iz]), massPerLength=rho*A,
                          dampingMatrix=np.diag([1e-3*E*A, 0, 0, 0, 0, 1e-3*E*Iz]), inertia=np.diag([rho*(Iy+Iz), rho*Iy, rho*Iz]))
scalars = {'massPerLength': rho*A, 'axialStiffness': E*A, 'bendingStiffness': E*Iz, 'axialDamping': 1e-3*E*A,
           'bendingDamping': 1e-3*E*Iz}

#the section fills the parameters as given directly
for (objectClass, extra) in [(ObjectANCFCable2D, {}), (ObjectALEANCFCable2D, {}),
                             (ObjectBeamGeometricallyExact2D, {'shearStiffness': G*A, 'crossSectionInertia': rho*Iz})]:
    Check(str(dict(objectClass(sectionData=section))) == str(dict(objectClass(**scalars, **extra))),
          objectClass.__name__ + ': the parameters from the section')
Check(str(dict(ObjectANCFCable2D())) == str(dict(ObjectANCFCable2D(massPerLength=0., bendingStiffness=0.))),
      'ObjectANCFCable2D: the parameters not given are 0')

#the 3D cable takes one bending stiffness: an isotropic section
round = exu.BeamSection(stiffnessMatrix=np.diag([E*A, G*A, G*A, 2*G*Iz, E*Iz, E*Iz]), massPerLength=rho*A)
Check(ObjectANCFCable(sectionData=round).bendingStiffness == E*Iz, 'ObjectANCFCable: the bending stiffness of an isotropic section')

#refused: a section and a parameter, a bending stiffness the 3D cable cannot represent, a coupling, a plate section
Raises(lambda: ObjectANCFCable2D(sectionData=section, bendingDamping=0.1), ValueError, 'a section with a parameter')
Raises(lambda: ObjectANCFCable2D(sectionData=section, physicsMassPerLength=1.), ValueError, 'a section with a deprecated parameter')
Raises(lambda: ObjectANCFCable(sectionData=section), ValueError, 'two different bending stiffnesses of the 3D cable')
coupled = exu.BeamSection(stiffnessMatrix=section.stiffnessMatrix + np.diag([1.], k=5) + np.diag([1.], k=-5))
Raises(lambda: ObjectANCFCable2D(sectionData=coupled), ValueError, 'an axial-bending coupling')
plate = exu.PlateSection(thickness=h, density=rho, strainCoefficients=[np.eye(3)*E*h], curvatureCoefficients=[np.eye(3)*E*h**3/12],
                         stiffnessProportionalDamping=1e-4)
Raises(lambda: ObjectANCFCable2D(sectionData=plate), TypeError, 'a PlateSection for a cable')

#the plate takes a PlateSection
Check(str(dict(ObjectANCFThinPlate(sectionData=plate))) ==
      str(dict(ObjectANCFThinPlate(thickness=[h], density=rho, strainCoefficients=[np.eye(3)*E*h],
                                   curvatureCoefficients=[np.eye(3)*E*h**3/12], stiffnessProportionalDamping=1e-4))),
      'ObjectANCFThinPlate: the parameters from the section')

#a cantilever of ANCFCable2D on the section, small deflection
(L, nElements, F) = (0.5, 8, -0.05)
cable = GenerateBeamElementsAlongLine(mbs, positionStart=[0, 0, 0], positionEnd=[L, 0, 0], numberOfElements=nElements,
                                      beamTemplate=Cable2D(sectionData=section), groundConstraintsStart=[True, True, False, True])
tipNode = cable['nodes'][-1]
mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=tipNode)), loadVector=[0, F, 0]))
mbs.Assemble()
Check(mbs.GetObject(cable['elements'][0])['bendingStiffness'] == E*Iz, 'the bending stiffness in the system')

simulationSettings = exu.SimulationSettings()
mbs.SolveStatic(simulationSettings)

w = mbs.GetNodeOutput(tipNode, exu.OutputVariableType.Displacement)[1]
wEB = F*L**3/(3*E*Iz)
exu.Print('tip deflection =', w, ', Euler-Bernoulli =', wEB)
Check(abs(w/wEB - 1) < 1e-3, 'the tip deflection against Euler-Bernoulli')

if not testIsActive:
    SC.visualizationSettings.bodies.deformationScaleFactor = 10
    mbs.SolutionViewer()

exu.Print('failed checks:', failed)
u = 1000*w + failed #the deflection in mm
exu.Print('solution of beamSectionDataTest=', u)
exu.sys['testResult'] = u
