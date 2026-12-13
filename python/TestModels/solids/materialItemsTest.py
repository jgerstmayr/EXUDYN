#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Materials as items (#3522): mbs.AddMaterial with the dictionary of a material type - SolidBasic,
#           SolidNeoHooke, SolidMooneyRivlin, each with the density and the groups damping (DampingRayleigh) and
#           thermalExpansion (ThermalExpansion) -,
#           GetMaterial, GetMaterialNumber, GetMaterialDefaults, ModifyMaterial, GetMaterialParameter and
#           SetMaterialParameter (by a path, 'damping.beta'), DeleteMaterial (refused for a material in use), the materials in a pickled system, and
#           the refusals: an unknown type, parameter or law, an invalid value, a name used twice, a changed type, an
#           index of another kind; the classes of exudyn.itemInterface (MaterialSolidBasic, ..., LawDampingRayleigh)
#           agree with the dictionaries of the C++ side.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-16
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import pickle
import exudyn as exu
from exudyn.itemInterface import MaterialSolidBasic, MaterialSolidNeoHooke, MaterialSolidMooneyRivlin, LawDampingRayleigh, NodePoint, ObjectSolidTetrahedron

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('materialItemsTest: FAILED: ' + message)
        failed += 1

SC = exu.SystemContainer()
mbs = SC.AddSystem()
steel = mbs.AddMaterial({'materialType': 'SolidBasic', 'name': 'steel', 'density': 7850, 'youngsModulus': 2.1e11,
                         'poissonsRatio': 0.3, 'damping': {'lawType': 'DampingRayleigh', 'alpha': 0, 'beta': 1e-4}})
rubber = mbs.AddMaterial({'materialType': 'SolidMooneyRivlin', 'density': 1100, 'c10': 1e5, 'c01': 2e4, 'bulkModulus': 1e8})
foam = mbs.AddMaterial({'materialType': 'SolidNeoHooke', 'name': 'foam', 'youngsModulus': 1e6, 'poissonsRatio': 0.2})
exu.Print(mbs.GetMaterial(steel))
Check(isinstance(steel, exu.MaterialIndex) and int(foam) == 2, 'the material numbers')
Check(mbs.systemData.NumberOfMaterials() == 3, 'NumberOfMaterials')
Check(int(mbs.GetMaterialNumber('steel')) == 0 and int(mbs.GetMaterialNumber('material1')) == 1, 'the names, the default name')
Check(mbs.GetMaterial(rubber)['c01'] == 2e4 and mbs.GetMaterial(rubber)['damping']['beta'] == 0, 'the dictionary')
Check(mbs.GetMaterialDefaults('SolidNeoHooke') == {'materialType': 'SolidNeoHooke', 'name': '', 'density': 0.,
      'youngsModulus': 0., 'poissonsRatio': 0., 'damping': {'lawType': 'DampingRayleigh', 'alpha': 0., 'beta': 0.},
      'thermalExpansion': {'lawType': 'ThermalExpansion', 'coefficient': 0., 'referenceTemperature': 0.},
      'thermalConduction': {'lawType': 'ThermalConduction', 'conductivity': 0.},
      'thermalCapacity': {'lawType': 'ThermalCapacity', 'specificHeat': 0.},
      'plasticity': {'lawType': 'PlasticityJ2', 'yieldStress': 0., 'hardeningModulus': 0.}, #(#3545)
      'viscoelasticity': {'lawType': 'ViscoelasticMaxwell', 'shearModuli': [], 'relaxationTimes': []}}, #(#3551)
      'the defaults: every parameter zero')

for (typeName, materialClass) in [('SolidBasic', MaterialSolidBasic), ('SolidNeoHooke', MaterialSolidNeoHooke),
                                  ('SolidMooneyRivlin', MaterialSolidMooneyRivlin)]: #the classes agree with the C++ defaults
    Check(dict(materialClass()) == mbs.GetMaterialDefaults(typeName), 'the defaults of ' + materialClass.__name__)
aluminium = mbs.AddMaterial(MaterialSolidBasic(name='aluminium', density=2700, youngsModulus=7e10, poissonsRatio=0.33,
                                               damping=LawDampingRayleigh(alpha=0.5)))
Check(mbs.GetMaterial(aluminium) == dict(MaterialSolidBasic(name='aluminium', density=2700, youngsModulus=7e10,
      poissonsRatio=0.33, damping=LawDampingRayleigh(alpha=0.5))), 'AddMaterial with a class')
mbs.ModifyMaterial(aluminium, MaterialSolidBasic(name='aluminium', youngsModulus=6.9e10))
Check(mbs.GetMaterialParameter(aluminium, 'youngsModulus') == 6.9e10, 'ModifyMaterial with a class')
mbs.DeleteMaterial(aluminium)

mbs.SetMaterialParameter(steel, 'damping.beta', 2e-4)
mbs.ModifyMaterial(steel, {'youngsModulus': 7e10})
Check(mbs.GetMaterialParameter(steel, 'damping.beta') == 2e-4 and mbs.GetMaterialParameter(steel, 'youngsModulus') == 7e10
      and mbs.GetMaterialParameter(steel, 'poissonsRatio') == 0.3, 'SetMaterialParameter, ModifyMaterial keep the rest')

copied = pickle.loads(pickle.dumps(mbs)) #the materials go with the system
Check(copied.GetMaterial(0) == mbs.GetMaterial(0) and copied.systemData.NumberOfMaterials() == 3, 'pickle')

refused = 0
for (call, what) in [(lambda: mbs.AddMaterial({'materialType': 'SolidLinear'}), 'an unknown type'),
                     (lambda: mbs.AddMaterial({'density': 1000}), 'no type'),
                     (lambda: mbs.AddMaterial(LawDampingRayleigh(beta=1e-3)), 'a law, not a material'),
                     (lambda: mbs.AddMaterial({'materialType': 'SolidBasic', 'E': 1e9}), 'an unknown parameter'),
                     (lambda: mbs.AddMaterial({'materialType': 'SolidBasic', 'poissonsRatio': 0.5}), 'poissonsRatio 0.5'),
                     (lambda: mbs.AddMaterial({'materialType': 'SolidBasic', 'density': -1}), 'a negative density'),
                     (lambda: mbs.AddMaterial({'materialType': 'SolidBasic', 'damping': {'lawType': 'DampingModal'}}), 'an unknown law'),
                     (lambda: mbs.AddMaterial({'materialType': 'SolidBasic', 'name': 'steel'}), 'a name used twice'),
                     (lambda: mbs.ModifyMaterial(steel, {'materialType': 'SolidNeoHooke'}), 'a changed type'),
                     (lambda: mbs.SetMaterialParameter(steel, 'name', 'foam'), 'a name used twice by SetMaterialParameter'),
                     (lambda: mbs.GetMaterialParameter(steel, 'damping.gamma'), 'an unknown path'),
                     (lambda: mbs.GetMaterial(3), 'an invalid number'),
                     (lambda: mbs.GetMaterial(exu.ObjectIndex(0)), 'an index of another kind')]:
    try:
        call()
        Check(False, 'not refused: ' + what)
    except (ValueError, TypeError, IndexError):
        refused += 1
Check(mbs.systemData.NumberOfMaterials() == 3, 'a refused material is not added')

mbs.DeleteMaterial(steel)
Check(mbs.systemData.NumberOfMaterials() == 2 and mbs.GetMaterial(0)['name'] == 'material0'
      and int(mbs.GetMaterialNumber('foam')) == 1, 'DeleteMaterial renumbers, the default names follow')

#a material that an object uses is not deleted; an object on a material after a deleted one follows its number
nodes = [mbs.AddNode(NodePoint(referenceCoordinates=p)) for p in [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]]
tet = mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=nodes, materialNumber=mbs.GetMaterialNumber('foam')))
try:
    mbs.DeleteMaterial(mbs.GetMaterialNumber('foam'))
except ValueError:
    refused += 1
mbs.DeleteMaterial(0)
Check(mbs.systemData.NumberOfMaterials() == 1 and int(mbs.GetObjectParameter(tet, 'materialNumber')) == 0
      and mbs.GetMaterial(0)['name'] == 'foam', 'DeleteMaterial refuses a used material, the objects follow the numbers')

exu.Print('refused calls:', refused, ', failed checks:', failed)
u = refused + failed
exu.Print('solution of materialItemsTest=', u)
exu.sys['testResult'] = u
