#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The section classes BeamSection, BeamSectionGeometry and PlateSection: created with keyword arguments,
#           converted to and from a dict, pickled, copied and created again from their representation; a cantilever of
#           ObjectBeamGeometricallyExact with a section of keyword arguments, bent by a tip force, against the
#           Euler-Bernoulli deflection F L^3/(3 EI); the section read back from the object.
#           The result is the tip deflection in mm plus the number of failed checks.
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
import numpy as np
import pickle
import copy

testIsActive = exu.sys.get('testIsActive', False)
SC = exu.SystemContainer()
mbs = SC.AddSystem()

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('beamSectionClassesTest: FAILED: ' + message)
        failed += 1

def Same(a, b):
    """two dicts of the section classes alike: the same keys, the values equal"""
    if a.keys() != b.keys():
        return False
    for key in a:
        (va, vb) = (a[key], b[key])
        if isinstance(va, list):
            if len(va) != len(vb) or not all(np.allclose(x, y) for (x, y) in zip(va, vb)):
                return False
        elif isinstance(va, (float, int, np.ndarray)):
            if not np.allclose(va, vb):
                return False
        elif va != vb:
            return False
    return True

#the classes with keyword arguments, their dict, pickle, copy and representation
(EA, GA, GJ, EI) = (2e8, 8e7, 2e3, 4e3)
section = exu.BeamSection(stiffnessMatrix=np.diag([EA, GA, GA, GJ, EI, EI]), massPerLength=7.8,
                          inertia=np.diag([2e-3, 1e-3, 1e-3]))
geometry = exu.BeamSectionGeometry(crossSectionType=exu.CrossSectionType.Tube, crossSectionRadiusY=0.03, innerRadius=0.02)
plate = exu.PlateSection(thickness=0.002, density=7850., strainCoefficients=[np.eye(3)*4e8], curvatureCoefficients=[np.eye(3)*130.])

for (name, data) in [('BeamSection', section), ('BeamSectionGeometry', geometry), ('PlateSection', plate)]:
    d = data.GetDictionary()
    Check(Same(pickle.loads(pickle.dumps(data)).GetDictionary(), d), name + ': pickled')
    Check(Same(copy.deepcopy(data).GetDictionary(), d), name + ': copied')
    Check(Same(eval('exu.' + repr(data), {'exu': exu, 'CrossSectionType': exu.CrossSectionType}).GetDictionary(), d),
          name + ': created from its representation')
    other = type(data)()
    other.SetDictionary(d)
    Check(Same(other.GetDictionary(), d), name + ': SetDictionary')
    try:
        other.SetDictionary({'unknownMember': 0})
        Check(False, name + ': an unknown key raises')
    except exu.ExudynError:
        pass
Check(section.massPerLength == 7.8 and section.dampingMatrix[0, 0] == 0, 'BeamSection: the members not given are zero')
Check(plate.bendingStiffnessProportionalDamping == -1., 'PlateSection: the default of the bending damping')

#a cantilever of geometrically exact beams on this section, a tip force in -z
(L, nElements, F) = (1., 8, -2.)
oGround = mbs.CreateGround()
nodes = [mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[L*i/nElements, 0, 0, 1, 0, 0, 0])) for i in range(nElements+1)]
for i in range(nElements):
    mbs.AddObject(ObjectBeamGeometricallyExact(nodeNumbers=[nodes[i], nodes[i+1]], length=L/nElements, sectionData=section,
                                               visualization=VObjectBeamGeometricallyExact(sectionGeometry=geometry)))
mbs.AddObject(ObjectJointGeneric(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)),
                                                mbs.AddMarker(MarkerNodeRigid(nodeNumber=nodes[0]))], constrainedAxes=[1]*6))
mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[-1])), loadVector=[0, 0, F]))
sTip = mbs.AddSensor(SensorNode(nodeNumber=nodes[-1], storeInternal=True, outputVariableType=exu.OutputVariableType.Displacement))
mbs.Assemble()

Check(Same(mbs.GetObject(1)['sectionData'].GetDictionary(), section.GetDictionary()), 'the section read back from the beam')

simulationSettings = exu.SimulationSettings()
simulationSettings.solution.sensors.writePeriod = 1
mbs.SolveStatic(simulationSettings)

w = mbs.GetSensorValues(sTip)[2]
wEB = F*L**3/(3*EI)
exu.Print('tip deflection =', w, ', Euler-Bernoulli =', wEB)
Check(abs(w/wEB - 1) < 1e-2, 'the tip deflection against Euler-Bernoulli') #8 linear elements: 0.4 percent stiffer

if not testIsActive:
    SC.visualizationSettings.general.circleTiling = 24
    SC.visualizationSettings.bodies.deformationScaleFactor = 20
    mbs.SolutionViewer()

exu.Print('failed checks:', failed)
u = 1000*w + failed #the deflection in mm
exu.Print('solution of beamSectionClassesTest=', u)
exu.sys['testResult'] = u
