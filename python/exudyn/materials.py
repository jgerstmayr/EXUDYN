#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  Helpers of the material items: a database of standard materials with typical values at room temperature,
#           for examples and first models, not for design (the values vary with the grade, the treatment and the
#           temperature)
#
# Authors:  Johannes Gerstmayr
# Date:     2026-11-25
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from enum import Enum
from exudyn.itemInterface import MaterialSolidBasic

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'MaterialName', 'standardMaterialData', 'StandardMaterial',
    ]

class MaterialName(Enum):
    """the standard materials of StandardMaterial; their data are in standardMaterialData"""
    Steel = 'Steel'                     #: structural steel
    StainlessSteel = 'StainlessSteel'   #: austenitic stainless steel
    CastIron = 'CastIron'               #: grey cast iron
    Aluminium = 'Aluminium'             #: aluminium alloy
    Titanium = 'Titanium'               #: Ti-6Al-4V
    Copper = 'Copper'                   #: pure copper
    Glass = 'Glass'                     #: soda-lime glass
    Concrete = 'Concrete'               #: normal concrete
    ABS = 'ABS'                         #: acrylonitrile butadiene styrene, unfilled
    PLA = 'PLA'                         #: polylactide, unfilled
    PMMA = 'PMMA'                       #: polymethyl methacrylate (acrylic glass)
    Rubber = 'Rubber'                   #: soft natural rubber, Shore A about 40; linear only for small strains

#: the data of the standard materials, one row per material and one dict per group: 'solid' with the density (kg/m^3),
#: Young's modulus (Pa) and Poisson's ratio; nominal values at room temperature. The plastics creep and depend on the
#: temperature, and printed parts on the direction; Rubber is linear only for small strains (MaterialSolidNeoHooke for
#: large ones), and its Poisson's ratio of 0.49 needs meanDilatation in the solid elements against locking
standardMaterialData = {
    #name:                       density, Young's modulus, Poisson's ratio
    'Steel':          {'solid': {'density': 7850., 'youngsModulus': 210e9, 'poissonsRatio': 0.30}},
    'StainlessSteel': {'solid': {'density': 8000., 'youngsModulus': 193e9, 'poissonsRatio': 0.29}},
    'CastIron':       {'solid': {'density': 7200., 'youngsModulus': 110e9, 'poissonsRatio': 0.26}},
    'Aluminium':      {'solid': {'density': 2700., 'youngsModulus': 70e9,  'poissonsRatio': 0.33}},
    'Titanium':       {'solid': {'density': 4430., 'youngsModulus': 114e9, 'poissonsRatio': 0.34}},
    'Copper':         {'solid': {'density': 8960., 'youngsModulus': 120e9, 'poissonsRatio': 0.34}},
    'Glass':          {'solid': {'density': 2500., 'youngsModulus': 72e9,  'poissonsRatio': 0.22}},
    'Concrete':       {'solid': {'density': 2400., 'youngsModulus': 30e9,  'poissonsRatio': 0.20}},
    'ABS':            {'solid': {'density': 1050., 'youngsModulus': 2.3e9, 'poissonsRatio': 0.35}},
    'PLA':            {'solid': {'density': 1240., 'youngsModulus': 3.5e9, 'poissonsRatio': 0.36}},
    'PMMA':           {'solid': {'density': 1190., 'youngsModulus': 3.2e9, 'poissonsRatio': 0.37}},
    'Rubber':         {'solid': {'density': 1100., 'youngsModulus': 1e6,   'poissonsRatio': 0.49}},
    }

#the groups a selection may name: the physics and the groups of each physics
_groupsOfPhysics = {'mechanical': ['solid'], 'thermal': ['thermalExpansion']}

def StandardMaterial(materialName, groups=None, name=None):
    """a material item of a standard material: a MaterialSolidBasic with the density and the selected groups of the
    database standardMaterialData, the other groups at their defaults (inactive)

    Args:
        materialName: a MaterialName, or its name as a string, e.g. 'Steel'
        groups: None for every group the database has for the material; or a list of physics ('mechanical',
            'thermal') and groups ('solid', 'thermalExpansion'); a selected group without data for the material raises
        name: the name of the material item; None gives the name of the material

    Returns:
        a MaterialSolidBasic, to be added with mbs.AddMaterial(...)

    Example:
        steel = mbs.AddMaterial(StandardMaterial(MaterialName.Steel))
        housing = StandardMaterial('ABS', groups=['solid'], name='housing')
    """
    if isinstance(materialName, MaterialName):
        key = materialName.value
    elif isinstance(materialName, str) and materialName in standardMaterialData:
        key = materialName
    else:
        raise ValueError('StandardMaterial: unknown material ' + repr(materialName) + '; available: '
                         + ', '.join(standardMaterialData))
    data = standardMaterialData[key]
    if groups is None:
        selected = list(data)
    else:
        if isinstance(groups, str):
            raise ValueError("StandardMaterial: groups must be a list, e.g. ['solid'], not a string")
        allGroups = [group for physicsGroups in _groupsOfPhysics.values() for group in physicsGroups]
        selected = []
        for group in groups:
            if group in _groupsOfPhysics:
                selected += [g for g in _groupsOfPhysics[group] if g in data or group == 'thermal']
            elif group in allGroups:
                selected += [group]
            else:
                raise ValueError('StandardMaterial: unknown group ' + repr(group) + '; available: '
                                 + ', '.join(list(_groupsOfPhysics) + allGroups))
        for group in selected:
            if group not in data:
                raise ValueError('StandardMaterial: the database has no data of the group ' + repr(group)
                                 + ' for the material ' + key)
    solid = data['solid']
    parameters = {'name': key if name is None else name, 'density': solid['density']} #the density belongs to every material
    if 'solid' in selected:
        parameters.update(youngsModulus=solid['youngsModulus'], poissonsRatio=solid['poissonsRatio'])
    return MaterialSolidBasic(**parameters)
