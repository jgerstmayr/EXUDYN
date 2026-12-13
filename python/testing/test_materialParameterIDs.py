#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The parameter IDs of the material types (docs/dev/internals/itemHandles.md, section 2): the generated table
#           of each type against the switch of MainMaterial, written by hand - every path of every material type
#           ('youngsModulus', 'damping', 'damping.beta') gives the same by its name and by its ID,
#           MaterialSolidBasic.parameterIDs.damping.beta, in GetMaterialParameter and SetMaterialParameter; the paths of
#           parameterIDs are those of the C++ table and of the dict of GetMaterial; the IDs are unique over the item and
#           material types; an ID of another type is refused, naming both types.
#
# Usage:    pytest python/testing/test_materialParameterIDs.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-04
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import inspect

import numpy as np
import pytest

import exudyn as exu
import exudyn.itemInterface as itemInterface


def _MaterialClasses():
    """(class name, class) of every material type"""
    return [(className, materialClass) for (className, materialClass) in inspect.getmembers(itemInterface, inspect.isclass)
            if className.startswith('Material') and className == materialClass.__name__ and hasattr(materialClass, 'parameterIDs')]


def _Paths(materialClass):
    """(path, ID) of parameterIDs in the order of their IDs: a parameter, a group by the ID group, the parameters of a
    group as 'group.parameter'"""
    paths = []
    for (name, value) in vars(materialClass.parameterIDs).items():
        if name.startswith('_'):
            continue
        if isinstance(value, int):
            paths.append((name, value))
        else: #a group
            for (parameter, pID) in vars(value).items():
                if not parameter.startswith('_'):
                    paths.append((name if parameter == 'group' else name + '.' + parameter, pID))
    return sorted(paths, key=lambda path: path[1])


def _Same(a, b):
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(_Same(a[k], b[k]) for k in a)
    if isinstance(a, (list, tuple, np.ndarray)) or isinstance(b, (list, tuple, np.ndarray)):
        return np.array_equal(np.asarray(a), np.asarray(b))
    return a == b


def _AddedMaterials():
    """(class name, class, mbs, handle) of every material type, added with values that differ from parameter to
    parameter, so that a wrong number in the switch reads another value"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    materials = []
    for (className, materialClass) in _MaterialClasses():
        d = mbs.GetMaterialDefaults(className[len('Material'):])
        value = 0.01
        for (key, entry) in d.items():
            if isinstance(entry, float):
                value += 0.01
                d[key] = value
            elif isinstance(entry, dict):
                for subKey in entry:
                    if isinstance(entry[subKey], float):
                        value += 0.01
                        entry[subKey] = value
                    elif isinstance(entry[subKey], list): #the Maxwell branches
                        entry[subKey] = [value + 1, value + 2]
            elif isinstance(entry, list):
                d[key] = [value + 3, value + 4]
        d['name'] = className
        materials.append((className, materialClass, mbs, mbs.AddMaterial(d)))
    return SC, materials


def test_theIDsAreUniqueAndCarryTheirType():
    ids = {}
    for (className, itemClass) in inspect.getmembers(itemInterface, inspect.isclass): #the items
        if className == itemClass.__name__ and hasattr(itemClass, 'parameterIDs') and not className.startswith('Material'):
            for (name, value) in vars(itemClass.parameterIDs).items():
                if isinstance(value, int):
                    ids[value] = (className, name)
    for (className, materialClass) in _MaterialClasses():
        paths = _Paths(materialClass)
        values = [pID for (_, pID) in paths]
        assert values == list(range(values[0], values[0] + len(values))), className
        assert values[0] % 1024 == 0 and values[0] >= 1024, className
        for (path, value) in paths:
            assert value not in ids, (className, path, ids.get(value))
            ids[value] = (className, path)


def test_everyPathByNameAndByID():
    SC, materials = _AddedMaterials()
    assert [className for (className, _, _, _) in materials] == ['MaterialSolidBasic', 'MaterialSolidMooneyRivlin',
                                                                 'MaterialSolidNeoHooke', 'MaterialSolidUser']
    numberOfPaths = 0
    for (className, materialClass, mbs, handle) in materials:
        paths = _Paths(materialClass)
        #the paths of parameterIDs are those of the C++ table, which lists them in its message
        with pytest.raises(exu.ExudynValueError) as error:
            mbs.GetMaterialParameter(handle, 'noSuchParameter')
        assert str(error.value).split('its parameters are: ')[1].split(' [')[0] == ', '.join(path for (path, _) in paths)
        #the parameters and groups are the keys of GetMaterial, in their order
        materialDict = mbs.GetMaterial(handle)
        assert ['materialType'] + [path for (path, _) in paths if '.' not in path] == list(materialDict)
        for (path, pID) in paths:
            byName = mbs.GetMaterialParameter(handle, path)
            assert _Same(byName, mbs.GetMaterialParameter(handle, pID)), (className, path)
            (group, _, parameter) = path.partition('.')
            expected = materialDict[group][parameter] if parameter else materialDict[group]
            assert _Same(byName, expected), (className, path) #the switch reads the parameter of its number
            if path != 'name': #written by its ID, read by its name; the name must stay unique
                mbs.SetMaterialParameter(handle, pID, byName)
                assert _Same(byName, mbs.GetMaterialParameter(handle, path)), (className, path)
            numberOfPaths += 1
    assert numberOfPaths == 20 + 21 + 20 + 22 #with the groups thermalConduction and thermalCapacity, 2 paths each
    SC.Reset()


def test_aPathIsWrittenByItsID():
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    m = mbs.AddMaterial(itemInterface.MaterialSolidNeoHooke(youngsModulus=1e6, poissonsRatio=0.2))
    ids = itemInterface.MaterialSolidNeoHooke.parameterIDs
    mbs.SetMaterialParameter(m, ids.plasticity.yieldStress, 3e5)
    mbs.SetMaterialParameter(m, ids.viscoelasticity.group, {'shearModuli': [1e5], 'relaxationTimes': [0.1]})
    d = mbs.GetMaterial(m)
    assert d['plasticity']['yieldStress'] == 3e5 and d['viscoelasticity']['shearModuli'] == [1e5]
    with pytest.raises(exu.ExudynValueError, match='poissonsRatio must be in'):
        mbs.SetMaterialParameter(m, ids.poissonsRatio, 0.5)
    with pytest.raises(exu.ExudynValueError, match="unknown parameter 'damping.gamma'; the parameters of damping: lawType, alpha, beta"):
        mbs.SetMaterialParameter(m, ids.damping.group, {'gamma': 1})
    with pytest.raises(exu.ExudynValueError, match='damping must be a dictionary'):
        mbs.SetMaterialParameter(m, 'damping', 0.1)


def test_anIDOfAnotherTypeIsRefused():
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    m = mbs.AddMaterial(itemInterface.MaterialSolidBasic(youngsModulus=1e9, poissonsRatio=0.3))
    assert mbs.GetMaterialParameter(m, itemInterface.MaterialSolidBasic.parameterIDs.youngsModulus) == 1e9
    with pytest.raises(exu.ExudynValueError, match='belongs to MaterialSolidNeoHooke, but the item is MaterialSolidBasic'):
        mbs.GetMaterialParameter(m, itemInterface.MaterialSolidNeoHooke.parameterIDs.youngsModulus)
    with pytest.raises(exu.ExudynValueError, match='belongs to ObjectMassPoint, but the item is MaterialSolidBasic'):
        mbs.SetMaterialParameter(m, itemInterface.ObjectMassPoint.parameterIDs.mass, 2.)
    with pytest.raises(exu.ExudynValueError, match='is no parameter ID'):
        mbs.GetMaterialParameter(m, 3)
    with pytest.raises(exu.ExudynTypeError, match='by its name .str. or its ID .int.'):
        mbs.GetMaterialParameter(m, 1.)
    n = mbs.AddNode(itemInterface.NodePoint())
    with pytest.raises(exu.ExudynValueError, match='belongs to MaterialSolidBasic, but the item is NodePoint'):
        mbs.GetNodeParameter(n, itemInterface.MaterialSolidBasic.parameterIDs.density)
