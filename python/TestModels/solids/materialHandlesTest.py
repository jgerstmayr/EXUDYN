#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The material handles: the index that mbs.AddMaterial and mbs.GetMaterialNumber return, and the
#           materialNumber of an object, knows its system. The parameters of the material are its attributes
#           (mSteel.youngsModulus = ...), a group is an attribute object with the parameters of its law
#           (mSteel.damping.beta = ...); dict(mSteel) and dict(mSteel.damping) give the attributes, GetItemDict() the
#           dict of mbs.GetMaterial; the parameter IDs of itemInterface (MaterialSolidBasic.parameterIDs.damping.beta)
#           read and write a path like its name. Assigning a whole group, an unknown name, a plain index, an ID of
#           another material type and a handle of a reset system are refused with clear errors.
#           A block of tetrahedra under gravity is solved statically, then again with Young's modulus doubled through
#           the handle; the result is the sum of the two deflections of the tip plus the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-04
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn.materials import BeamSectionFromMaterial, RectangularSection
import pickle
import numpy as np

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('materialHandlesTest: FAILED:', text)

def Refused(function, errorType):
    """True if function raises errorType"""
    try:
        function()
    except errorType:
        return True
    except Exception as e:
        exu.Print('materialHandlesTest: unexpected', type(e).__name__, e)
    return False

SC = exu.SystemContainer()
mbs = SC.AddSystem()

mSteel = mbs.AddMaterial(MaterialSolidBasic(name='steel', density=7850, youngsModulus=2.1e11, poissonsRatio=0.3,
                                            damping=LawDampingRayleigh(beta=1e-4)))
mRubber = mbs.AddMaterial(MaterialSolidMooneyRivlin(density=1100, c10=1e5, c01=2e4, bulkModulus=1e8))

#the attributes: name, type, system and the parameters of the material
Check(isinstance(mSteel, exu.MaterialIndex) and int(mRubber) == 1, 'the material numbers')
Check(mSteel.typeName == 'MaterialSolidBasic' and mRubber.typeName == 'MaterialSolidMooneyRivlin', 'typeName')
Check(mSteel.name == 'steel' and mRubber.name == 'material1' and mSteel.mainSystem is mbs, 'name and mainSystem')
Check(mSteel.youngsModulus == 2.1e11 and mRubber.c01 == 2e4, 'the parameters as attributes')
mSteel.youngsModulus = 2e11 #the same as mbs.SetMaterialParameter(mSteel, 'youngsModulus', 2e11)
Check(mbs.GetMaterialParameter(mSteel, 'youngsModulus') == 2e11, 'a parameter set as an attribute')
nSteel = mbs.GetMaterialNumber('steel')
Check(int(nSteel) == 0 and nSteel.density == 7850, 'GetMaterialNumber gives a handle')

#a group: an attribute object with the parameters of its law
Check(mSteel.damping.beta == 1e-4 and mSteel.damping.alpha == 0 and mSteel.damping.typeName == 'LawDampingRayleigh',
      'the parameters of a group')
mSteel.damping.beta = 2e-4 #the path 'damping.beta'
mRubber.thermalExpansion.coefficient = 1e-4
Check(mbs.GetMaterialParameter(mSteel, 'damping.beta') == 2e-4
      and mbs.GetMaterial(mRubber)['thermalExpansion']['coefficient'] == 1e-4, 'a parameter of a group set as an attribute')

#the dicts: of the attributes, and of the material as mbs.GetMaterial
Check(dict(mSteel.damping) == {'typeName': 'LawDampingRayleigh', 'alpha': 0., 'beta': 2e-4}, 'dict of a group')
dSteel = dict(mSteel)
Check(dSteel['typeName'] == 'MaterialSolidBasic' and dSteel['youngsModulus'] == 2e11 and dSteel['damping'] == dict(mSteel.damping)
      and list(dSteel) == ['typeName', 'name', 'density', 'youngsModulus', 'poissonsRatio', 'damping', 'thermalExpansion',
                           'plasticity', 'viscoelasticity', 'thermalConduction', 'thermalCapacity'], 'dict of the handle')
Check(mSteel.GetItemDict() == mbs.GetMaterial(mSteel) and mSteel.GetItemDict()['damping']['lawType'] == 'DampingRayleigh',
      'GetItemDict')

#the parameter IDs: the same parameter as its path
pBeta = MaterialSolidBasic.parameterIDs.damping.beta
Check(mbs.GetMaterialParameter(mSteel, pBeta) == 2e-4, 'a parameter by its ID')
mbs.SetMaterialParameter(mRubber, MaterialSolidMooneyRivlin.parameterIDs.c10, 2e5)
Check(mRubber.c10 == 2e5, 'a parameter set by its ID')
Check(mbs.GetMaterialParameter(mSteel, MaterialSolidBasic.parameterIDs.damping.group) == mbs.GetMaterial(mSteel)['damping'],
      'a group by its ID')
mbs.SetMaterialParameter(mSteel, 'damping', {'alpha': 0.5}) #a group is set from the dict of its parameters, as before
Check(mSteel.damping.alpha == 0.5 and mSteel.damping.beta == 2e-4, 'a group set by SetMaterialParameter')

#the materialNumber of an object is a handle, as each of its materialNumbers; a handle works with the helpers of exudyn.materials
section = BeamSectionFromMaterial(mSteel, RectangularSection(0.1, 0.2))
Check(abs(section.stiffnessMatrix[0][0] - 2e11*0.02) < 1e-3, 'BeamSectionFromMaterial with a handle')

#the handle is still the number of the material
Check(int(mRubber) == 1 and mRubber + 1 == 2 and int(pickle.loads(pickle.dumps(mRubber))) == 1, 'the number')

#what is refused
Check(Refused(lambda: setattr(mSteel, 'damping', LawDampingRayleigh(beta=1e-3)), AttributeError), 'assigning a whole group')
Check(Refused(lambda: exu.MaterialIndex(0).density, AttributeError), 'a plain index has no attributes')
Check(Refused(lambda: mSteel.E, AttributeError), 'an unknown parameter')
Check(Refused(lambda: getattr(mSteel, 'damping.beta'), AttributeError), 'a path as an attribute of the handle')
Check(Refused(lambda: mSteel.damping.gamma, AttributeError), 'an unknown parameter of a group')
Check(Refused(lambda: setattr(mSteel.damping, 'gamma', 1), AttributeError), 'set an unknown parameter of a group')
Check(Refused(lambda: mSteel.visualization, AttributeError), 'a material has no visualization')
Check(Refused(lambda: setattr(mSteel, 'name', 'material1'), exu.ExudynValueError), 'a name used twice')
Check(Refused(lambda: setattr(mSteel, 'poissonsRatio', 0.5), exu.ExudynValueError), 'an invalid value')
Check(Refused(lambda: mbs.GetMaterialParameter(mSteel, MaterialSolidMooneyRivlin.parameterIDs.c10), exu.ExudynValueError),
      'the ID of another material type')
Check(Refused(lambda: mbs.GetMaterialParameter(mSteel, ObjectMassPoint.parameterIDs.mass), exu.ExudynValueError),
      'the ID of an item')
#a refused change changes nothing: neither the keys before the refused one nor the group parameters before it
Check(Refused(lambda: mbs.ModifyMaterial(mSteel, {'density': 1000., 'unknownKey': 3}), exu.ExudynValueError)
      and mSteel.density == 7850, 'a refused ModifyMaterial')
Check(Refused(lambda: mbs.SetMaterialParameter(mSteel, 'damping', {'alpha': 5., 'beta': -1}), exu.ExudynValueError)
      and mSteel.damping.alpha == 0.5, 'a refused group')
#== and hash of the handles: by number and system
Check(mSteel == nSteel and mSteel != mRubber and mSteel == 0 and hash(mSteel) == hash(0), '== and hash of material handles')

#a block of tetrahedra under gravity, clamped at x = 0, solved again with the stiffness doubled through the handle
fem = FEMmodel()
fem.CreateBlockMesh(size=(1, 0.2, 0.2), divisions=(4, 1, 1))
mBlock = mbs.AddMaterial(MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3))
[oMesh, nodes] = CreateSolidFEM(mbs, fem, mBlock)
Check(oMesh.materialNumbers[0].typeName == 'MaterialSolidBasic' and oMesh.materialNumbers[0].youngsModulus == 1e7,
      'the materialNumbers of the object as handles')
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for (k, p) in enumerate(fem.GetNodePositionsAsArray()):
    if p[0] == 0:
        for c in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[k], coordinate=c))]))
mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=oMesh)), loadVector=[0, 0, -9.81]))
nTip = nodes[fem.GetNodeAtPoint([1, 0.2, 0.2])]
mbs.Assemble()

settings = exu.SimulationSettings()
settings.staticSolver.verboseMode = 0
settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
settings.solution.file.write = False
mbs.SolveStatic(settings)
deflection1 = mbs.GetNodeOutput(nTip, exu.OutputVariableType.Displacement)[2]
oMesh.materialNumbers[0].youngsModulus = 2e7 #the change counter: the object recomputes at its next evaluation
mbs.SolveStatic(settings)
deflection2 = mbs.GetNodeOutput(nTip, exu.OutputVariableType.Displacement)[2]
exu.Print('materialHandlesTest: deflections', deflection1, deflection2)
Check(deflection1 < 0 and abs(deflection2/deflection1 - 0.5) < 1e-3, 'twice the stiffness, half the deflection')

#a handle of a reset system, and a group kept over the reset; the new material with the same number stays unchanged
steelDamping = mSteel.damping
mbs.Reset()
Check(Refused(lambda: mSteel.density, exu.ExudynValueError), 'a handle of a reset system')
mNew = mbs.AddMaterial(MaterialSolidBasic(youngsModulus=1e9, density=1000, damping=LawDampingRayleigh(beta=1e-3)))
Check(int(mNew) == int(mSteel), 'the new material has the number of the old one')
Check(Refused(lambda: steelDamping.beta, exu.ExudynValueError), 'a group of a reset system, read')
def SetBeta(): steelDamping.beta = 5.
Check(Refused(SetBeta, exu.ExudynValueError), 'a group of a reset system, written')
Check(mNew.damping.beta == 1e-3, 'the new material is not changed by the old group')

exu.Print('materialHandlesTest: failed checks', errors)
exu.sys['testResult'] = deflection1 + deflection2 + errors
exu.Print('solution of materialHandlesTest=', exu.sys['testResult'])
