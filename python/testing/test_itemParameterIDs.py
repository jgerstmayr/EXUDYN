#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The parameter IDs of the items (docs/dev/internals/itemHandles.md, section 2): every parameter of every
#           item type gives the same by its name and by its ID, ObjectMassPoint.parameterIDs.mass, in
#           Get{Kind}Parameter and Set{Kind}Parameter; the names of parameterIDs are those of the C++ table; the IDs
#           are unique over all item types; an ID of another item type is refused, naming both types.
#
# Usage:    pytest python/testing/test_itemParameterIDs.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-04
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import contextlib
import inspect
import io
import warnings

import numpy as np
import pytest

import exudyn as exu
import exudyn.itemInterface as itemInterface

itemKinds = ['Node', 'Object', 'Marker', 'Load', 'Sensor']


def _ItemClasses():
    """(class name, kind, class) of every item class with parameterIDs"""
    result = []
    for className, itemClass in inspect.getmembers(itemInterface, inspect.isclass):
        kind = [k for k in itemKinds if className.startswith(k)]
        if kind and className == itemClass.__name__ and hasattr(itemClass, 'parameterIDs'):
            result.append((className, kind[0], itemClass))
    return result


def _Names(itemClass):
    """the names of parameterIDs in the order of their IDs"""
    names = [name for name in vars(itemClass.parameterIDs) if not name.startswith('_')]
    return sorted(names, key=lambda name: getattr(itemClass.parameterIDs, name))


def _DefaultDict(itemClass, kind):
    """the dictionary of the item with the defaults of its class, as parameterConversionRecord.py builds it"""
    d = {kind.lower() + 'Type': itemClass.__name__[len(kind):]}
    signature = inspect.signature(itemClass).parameters
    sectionDefaults = dict(itemClass()) if 'sectionData' in signature else {}
    for name, parameter in signature.items():
        if name == 'visualization':
            for vName, value in dict(getattr(itemInterface, 'V' + itemClass.__name__)()).items():
                d['V' + vName] = value
        elif name in sectionDefaults:
            d[name] = sectionDefaults[name]
        elif name not in ['name', 'sectionData'] and parameter.default is not None:
            d[name] = parameter.default
    return d


def _Same(a, b):
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return len(a) == len(b) and all(_Same(x, y) for (x, y) in zip(a, b))
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(_Same(a[k], b[k]) for k in a)
    if isinstance(a, np.ndarray) or isinstance(b, np.ndarray):
        return np.array_equal(np.asarray(a), np.asarray(b))
    if isinstance(a, (exu.NodeIndex, exu.ObjectIndex, exu.MarkerIndex, exu.LoadIndex, exu.SensorIndex)):
        return type(a) is type(b) and int(a) == int(b)
    if callable(a):
        return a is b
    return a == b or (type(a) is type(b) and repr(a) == repr(b)) #a structure such as BeamSection has no ==


def _AddedItems():
    """(class name, kind, class, mbs, index) of every item type that can be added with the defaults of its class"""
    SC = exu.SystemContainer()
    items = []
    for (className, kind, itemClass) in _ItemClasses():
        mbs = SC.AddSystem()
        exu.special.exceptions.parameterRangeChecks = False #some defaults are placeholders outside their range
        try:
            with contextlib.redirect_stdout(io.StringIO()), warnings.catch_warnings():
                warnings.simplefilter('ignore', DeprecationWarning)
                index = getattr(mbs, 'Add' + kind)(_DefaultDict(itemClass, kind))
        except Exception:
            continue
        finally:
            exu.special.exceptions.parameterRangeChecks = True
        items.append((className, kind, itemClass, mbs, index))
    return SC, items


def test_theIDsAreUniqueAndCarryTheirType():
    ids = {}
    for (className, kind, itemClass) in _ItemClasses():
        names = _Names(itemClass)
        values = [getattr(itemClass.parameterIDs, name) for name in names]
        assert values == list(range(values[0], values[0] + len(values))), className
        assert values[0] % 1024 == 0 and values[0] >= 1024, className
        for (name, value) in zip(names, values):
            assert value not in ids, (className, name, ids.get(value))
            ids[value] = (className, name)


def test_everyParameterByNameAndByID():
    SC, items = _AddedItems()
    assert len(items) > 0.9*len(_ItemClasses()) #nearly every type can be added with its defaults
    numberOfParameters = 0
    for (className, kind, itemClass, mbs, index) in items:
        Get = getattr(mbs, 'Get' + kind + 'Parameter')
        Set = getattr(mbs, 'Set' + kind + 'Parameter')
        names = _Names(itemClass)
        #the names of parameterIDs are those of the C++ table, which lists them in its message
        with pytest.raises(exu.ExudynValueError) as error:
            Get(index, 'noSuchParameter')
        assert str(error.value).split('its parameters are: ')[1].split(' [')[0] == ', '.join(names)
        for name in names:
            pID = getattr(itemClass.parameterIDs, name)
            byName = Get(index, name)
            assert _Same(byName, Get(index, pID)), (className, name)
            #written by its ID, read by its name; a parameter that cannot be written back as read is skipped
            exu.special.exceptions.parameterRangeChecks = False
            try:
                with contextlib.redirect_stdout(io.StringIO()), warnings.catch_warnings():
                    warnings.simplefilter('ignore', DeprecationWarning) #a parameter that stays but is deprecated
                    Set(index, pID, byName)
            except Exception:
                continue
            finally:
                exu.special.exceptions.parameterRangeChecks = True
            assert _Same(byName, Get(index, name)), (className, name)
            numberOfParameters += 1
    assert numberOfParameters > 500
    SC.Reset()


def test_anIDOfAnotherTypeIsRefused():
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    n = mbs.AddNode(itemInterface.NodePoint())
    o = mbs.AddObject(itemInterface.ObjectMassPoint(nodeNumber=n, mass=2))
    assert mbs.GetObjectParameter(o, itemInterface.MassPoint.parameterIDs.mass) == 2 #the short name has them too
    with pytest.raises(exu.ExudynValueError, match='belongs to ObjectRigidBody, but the item is ObjectMassPoint'):
        mbs.GetObjectParameter(o, itemInterface.ObjectRigidBody.parameterIDs.name)
    with pytest.raises(exu.ExudynValueError, match='belongs to NodePoint, but the item is ObjectMassPoint'):
        mbs.SetObjectParameter(o, itemInterface.NodePoint.parameterIDs.name, 'x')
    with pytest.raises(exu.ExudynValueError, match='is no parameter ID'):
        mbs.GetObjectParameter(o, 3)
    with pytest.raises(exu.ExudynTypeError, match='by its name .str. or its ID .int.'):
        mbs.GetObjectParameter(o, 1.)
    with pytest.raises(exu.ExudynValueError, match='belongs to ObjectMassPoint, but the item is NodePoint'):
        mbs.GetNodeParameter(n, itemInterface.ObjectMassPoint.parameterIDs.mass)


def test_aDeprecatedNameWarnsAndForwardsToTheID():
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    o = mbs.AddObject(itemInterface.ObjectMassPoint(nodeNumber=mbs.AddNode(itemInterface.NodePoint()), mass=2))
    with pytest.warns(DeprecationWarning, match='physicsMass is deprecated'):
        assert mbs.GetObjectParameter(o, 'physicsMass') == 2
    assert not hasattr(itemInterface.ObjectMassPoint.parameterIDs, 'physicsMass')
