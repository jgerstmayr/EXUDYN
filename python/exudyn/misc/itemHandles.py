#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The functions of the item handles: an index that a MainSystem returns (mbs.AddObject(...),
#           mbs.GetObjectNumber(...), mbs.Create...(...), an index in a parameter) knows its system and gives
#           access to its item. The parameters are attributes of the handle (oBody.mass, in C++,
#           src/Main/ItemHandles.cpp); this module adds the functions that call MainSystem - GetItemDict, GetOutput,
#           Inspect, ... - the attributes visualization and createInfo, and the iteration of dict(oBody). They are
#           bound to the index classes by @extends, installed in mainSystemExtensions.py.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-04 (created)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from typing import Any

import exudyn as exu
import exudyn.itemInterface as _itemInterface
from exudyn.misc.extensionRegistry import extends

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'ItemVisualization', 'CreateInfo', 'StoreCreateInfo', 'HandleGetItemDict', 'HandleGetOutput', 'HandleGetOutputBody', 'HandleGetValues',
    'HandleGetStoredData', 'HandleSetStoredData', 'HandleInspect', 'HandleComputeItem',
    ]

#the kind of each index class: the word of the MainSystem functions
_kinds = {exu.NodeIndex: 'Node', exu.ObjectIndex: 'Object', exu.MarkerIndex: 'Marker', exu.LoadIndex: 'Load',
          exu.SensorIndex: 'Sensor'}


class ItemVisualization:
    """The visualization parameters of an item handle as attributes: oBody.visualization.show is the parameter
    'Vshow' of mbs.GetObjectParameter; an unknown name raises AttributeError with the names of the item;
    dict(oBody.visualization) gives the visualization parameters without their prefix V."""
    __slots__ = ('_handle', '_ids', '_kind')

    def __init__(self, handle):
        object.__setattr__(self, '_handle', handle)
        object.__setattr__(self, '_ids', getattr(_itemInterface, handle.typeName).parameterIDs)
        object.__setattr__(self, '_kind', _kinds[type(handle)])

    def _get(self, handle, parameterID):
        #the system through the handle at every access, which raises after a reset
        return getattr(handle.mainSystem, 'Get' + self._kind + 'Parameter')(handle, parameterID)

    def _set(self, handle, parameterID, value):
        getattr(handle.mainSystem, 'Set' + self._kind + 'Parameter')(handle, parameterID, value)

    def _Names(self):
        return [name[1:] for name in vars(self._ids) if name.startswith('V')]

    def _ID(self, name):
        pID = getattr(self._ids, 'V' + name, None)
        if name.startswith('_') or pID is None:
            raise AttributeError(self._handle.typeName + " has no visualization parameter '" + name + "'; its visualization "
                                 + 'parameters are: ' + ', '.join(self._Names()))
        return pID

    def __getattr__(self, name):
        return self._get(self._handle, self._ID(name))

    def __setattr__(self, name, value):
        self._set(self._handle, self._ID(name), value)

    def __iter__(self):
        for name in self._Names():
            yield (name, self._get(self._handle, self._ID(name)))

    def __repr__(self):
        return str(dict(self))


class CreateInfo(dict):
    """What a Create function added besides its main item: a dict of handles whose keys are also attributes,
    oBody.createInfo.loadNumber or oBody.createInfo['loadNumber']; a key that is not there raises AttributeError with
    the keys that are; empty for an item that no Create function made."""
    __slots__ = ()

    def __getattr__(self, name):
        if name in self:
            return self[name]
        raise AttributeError("createInfo has no '" + name + "'; it has: " + (', '.join(self) if len(self) else 'nothing'))


def _Visualization(self):
    """the visualization parameters of the item as attributes, oBody.visualization.show = False"""
    return ItemVisualization(self)


def _CreateInfo(self):
    """the items that the Create function of this item added besides it, a CreateInfo of handles
    (oBody.createInfo.loadNumber); empty for an item that no Create function made, made with returnDict=True, or after
    mbs.Reset() or a deletion"""
    store = self.mainSystem.sys.get('createInfo')
    entry = store.get((type(self).__name__, int(self))) if store else None
    if entry is None:
        return CreateInfo()
    mbs = self.mainSystem
    return CreateInfo({key: ([item._WithSystem(mbs) for item in value] if isinstance(value, list) else value._WithSystem(mbs))
                       for (key, value) in entry.items()})


def _Iterate(self):
    """the attributes of the handle as (name, value), so that dict(oBody) gives typeName, the parameters, the visualization
    parameters as a dict and createInfo"""
    kind = _kinds[type(self)]
    yield ('typeName', self.typeName)
    for name in getattr(self.mainSystem, 'Get' + kind)(self):
        if name != kind.lower() + 'Type' and not name.startswith('V'):
            yield (name, getattr(self, name))
    yield ('visualization', dict(self.visualization))
    yield ('createInfo', self.createInfo)


#the attributes: properties of the index classes, set here, since the registry binds functions
for _indexClass in _kinds:
    for (_name, _function) in [('visualization', _Visualization), ('createInfo', _CreateInfo)]:
        if not isinstance(getattr(_indexClass, _name, None), (property, type(None))):
            raise AttributeError('itemHandles: ' + _indexClass.__name__ + '.' + _name + ' already exists')
        setattr(_indexClass, _name, property(_function))
    _indexClass.__iter__ = _Iterate


def StoreCreateInfo(mbs, mainItem, info):
    """store what a Create function added besides its main item, read as mainItem.createInfo; called by the Create
    functions of mainSystemExtensions.py

    Args:
        mbs: the MainSystem
        mainItem: the index of the main item, which the Create function returns
        info: a dict of the added items, an index or a list of indices each; the entries with None are left out
    """
    entry = {}
    for (key, value) in info.items():
        if value is None or (not isinstance(value, list) and int(value) < 0): #not added, or an invalid index
            continue
        #plain numbers: a handle in the dict of the system would keep the system of a copy (mbs.GetDictionary)
        entry[key] = [type(item)(int(item)) for item in value] if isinstance(value, list) else type(value)(int(value))
    if len(entry):
        mbs.sys.setdefault('createInfo', {})[(type(mainItem).__name__, int(mainItem))] = entry


@extends(exu.NodeIndex, 'GetItemDict')
@extends(exu.ObjectIndex, 'GetItemDict')
@extends(exu.MarkerIndex, 'GetItemDict')
@extends(exu.LoadIndex, 'GetItemDict')
@extends(exu.SensorIndex, 'GetItemDict')
def HandleGetItemDict(self, addGraphicsData=False) -> dict:
    """the dictionary of the item, as mbs.GetObject(oBody), mbs.GetNode(...), ...; dict(oBody) gives the attributes of
    the handle instead, with createInfo

    Args:
        self: the handle of the item, a NodeIndex, ObjectIndex, MarkerIndex, LoadIndex or SensorIndex
        addGraphicsData: only for objects: if True, the graphicsData of the visualization is added

    Returns:
        :dict: the parameters of the item, with the type and the visualization parameters
    """
    kind = _kinds[type(self)]
    if kind == 'Object':
        return self.mainSystem.GetObject(self, addGraphicsData)
    return getattr(self.mainSystem, 'Get' + kind)(self)


@extends(exu.NodeIndex, 'GetOutput')
@extends(exu.ObjectIndex, 'GetOutput')
@extends(exu.MarkerIndex, 'GetOutput')
def HandleGetOutput(self, variableType, configuration=exu.ConfigurationType.Current) -> Any:
    """an output variable of the item, as mbs.GetObjectOutput(oBody, variableType, configuration), mbs.GetNodeOutput or
    mbs.GetMarkerOutput; the output of a body at a position is GetOutputBody

    Args:
        self: the handle of the item, a NodeIndex, ObjectIndex or MarkerIndex
        variableType: the exu.OutputVariableType
        configuration: the exu.ConfigurationType

    Returns:
        :Any: the value, a float or a numpy array
    """
    return getattr(self.mainSystem, 'Get' + _kinds[type(self)] + 'Output')(self, variableType, configuration)


@extends(exu.ObjectIndex, 'GetOutputBody')
def HandleGetOutputBody(self, variableType, localPosition=[0., 0., 0.], configuration=exu.ConfigurationType.Current) -> Any:
    """an output variable of a body at localPosition, as mbs.GetObjectOutputBody(oBody, variableType, localPosition,
    configuration)

    Args:
        self: the handle of the body, an ObjectIndex
        variableType: the exu.OutputVariableType
        localPosition: the position in the body
        configuration: the exu.ConfigurationType

    Returns:
        :Any: the value, a float or a numpy array
    """
    return self.mainSystem.GetObjectOutputBody(self, variableType, localPosition, configuration)


@extends(exu.LoadIndex, 'GetValues')
@extends(exu.SensorIndex, 'GetValues')
def HandleGetValues(self, configuration=exu.ConfigurationType.Current) -> Any:
    """the current values of a sensor, as mbs.GetSensorValues(sensor, configuration), or of a load, as
    mbs.GetLoadValues(load)

    Args:
        self: the handle of the sensor or the load, a SensorIndex or LoadIndex
        configuration: only for sensors: the exu.ConfigurationType

    Returns:
        :Any: the value, a float or a numpy array
    """
    if isinstance(self, exu.LoadIndex):
        return self.mainSystem.GetLoadValues(self)
    return self.mainSystem.GetSensorValues(self, configuration)


@extends(exu.SensorIndex, 'GetStoredData')
def HandleGetStoredData(self) -> Any:
    """the data the sensor stored internally (storeInternal=True), as mbs.GetSensorStoredData(sensor)

    Args:
        self: the handle of the sensor, a SensorIndex

    Returns:
        :Any: a numpy array, the time in the first column and the values in the others
    """
    return self.mainSystem.GetSensorStoredData(self)


@extends(exu.SensorIndex, 'SetStoredData')
def HandleSetStoredData(self, index, row) -> None:
    """set a row of the data the sensor stores internally (storeInternal=True), as mbs.SetSensorStoredData(sensor,
    index, row)

    Args:
        self: the handle of the sensor, a SensorIndex
        index: the row, counted as for a Python list; -1 is the last row; an index at or beyond the end (or -1 without
            rows) appends the row
        row: [time, value0, value1, ...], as GetStoredData() returns the rows

    Returns:
        :None: nothing
    """
    self.mainSystem.SetSensorStoredData(self, index, row)


@extends(exu.NodeIndex, 'Inspect')
@extends(exu.ObjectIndex, 'Inspect')
@extends(exu.MarkerIndex, 'Inspect')
@extends(exu.LoadIndex, 'Inspect')
@extends(exu.SensorIndex, 'Inspect')
def HandleInspect(self, what=None) -> Any:
    """what the item provides and requests, as mbs.Inspect(item, what)

    Args:
        self: the handle of the item, a NodeIndex, ObjectIndex, MarkerIndex, LoadIndex or SensorIndex
        what: as in mbs.Inspect

    Returns:
        :Any: as mbs.Inspect
    """
    return self.mainSystem.Inspect(self, what)


@extends(exu.NodeIndex, 'ComputeItem')
@extends(exu.ObjectIndex, 'ComputeItem')
@extends(exu.MarkerIndex, 'ComputeItem')
def HandleComputeItem(self, what=None, localPosition=[0., 0., 0.], vector=None) -> Any:
    """compute a function of the item at the current state of the system, as mbs.ComputeItem(item, what, localPosition,
    vector)

    Args:
        self: the handle of the item, a NodeIndex, ObjectIndex or MarkerIndex
        what: the exu.ComputeItemType
        localPosition: the position in a body, as in mbs.ComputeItem
        vector: the vector of a product, as in mbs.ComputeItem

    Returns:
        :Any: as mbs.ComputeItem
    """
    return self.mainSystem.ComputeItem(self, what, localPosition, vector)
