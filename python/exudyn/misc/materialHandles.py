#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The functions of the material handles: the index that mbs.AddMaterial and mbs.GetMaterialNumber return,
#           and the materialNumber of an object, knows its system and gives access to the material. The parameters
#           are attributes of the handle (mSteel.youngsModulus, in C++, src/Main/ItemHandles.cpp); a group is an
#           attribute object, MaterialGroup, with the parameters of its law as attributes (mSteel.damping.beta).
#           The handle and its groups are iterable over (name, value), so that dict(mSteel) and dict(mSteel.damping)
#           give their attributes; GetItemDict() gives the dict of mbs.GetMaterial. Bound to exu.MaterialIndex by
#           @extends, installed in mainSystemExtensions.py.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-04 (created)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from typing import Iterator

import exudyn as exu
import exudyn.itemInterface as _itemInterface
from exudyn.misc.extensionRegistry import extends

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'MaterialGroup', 'MaterialHandleGetItemDict', 'MaterialHandleIter',
    ]


def _AttributeDict(materialDict):
    """the dict of the attributes from the dict of mbs.GetMaterial: 'typeName' in place of the type keys, the class
    names 'MaterialSolidBasic' and 'LawDampingRayleigh'"""
    d = {'typeName': 'Material' + materialDict['materialType']}
    for (key, value) in materialDict.items():
        if key == 'materialType':
            continue
        if isinstance(value, dict): #a group
            value = dict([('typeName', 'Law' + value['lawType'])] + [(k, v) for (k, v) in value.items() if k != 'lawType'])
        d[key] = value
    return d


_groupIDs = {} #the class of parameterIDs of a group, by the ID of the group


class MaterialGroup:
    """A group of a material handle (mSteel.damping) with the parameters of its law as attributes: mSteel.damping.beta
    is the path 'damping.beta' of mbs.GetMaterialParameter and mbs.SetMaterialParameter; typeName is the class name of
    the law, 'LawDampingRayleigh'; dict(mSteel.damping) gives the attributes. An unknown name raises AttributeError
    with the parameters of the group. The group reaches the system through its handle at every access, so that it
    raises after mbs.Reset() or the deletion of the system, as the handle does."""
    __slots__ = ('_handle', '_name', '_ids')

    def __init__(self, handle, name, groupID=None):
        """made by the handle, mSteel.damping; groupID: the ID of the group, which identifies its class of
        parameterIDs"""
        ids = _groupIDs.get(groupID)
        if ids is None:
            ids = getattr(getattr(_itemInterface, handle.typeName).parameterIDs, name)
            _groupIDs[ids.group] = ids
        object.__setattr__(self, '_handle', handle)
        object.__setattr__(self, '_name', name)
        object.__setattr__(self, '_ids', ids)

    def _get(self, handle, parameterID):
        return handle.mainSystem.GetMaterialParameter(handle, parameterID) #mainSystem raises after a reset (#3893)

    def _set(self, handle, parameterID, value):
        handle.mainSystem.SetMaterialParameter(handle, parameterID, value)

    def _Names(self):
        return [name for name in vars(self._ids) if not name.startswith('_') and name != 'group']

    def _ID(self, name):
        pID = None if (name.startswith('_') or name == 'group') else getattr(self._ids, name, None)
        if pID is None:
            raise AttributeError(self._handle.typeName + '.' + self._name + " has no parameter '" + name
                                 + "'; its parameters are: " + ', '.join(self._Names()))
        return pID

    @property
    def typeName(self):
        """the class name of the law of the group, 'LawDampingRayleigh'"""
        return 'Law' + self._get(self._handle, self._ids.group)['lawType']

    def __getattr__(self, name):
        return self._get(self._handle, self._ID(name))

    def __setattr__(self, name, value):
        self._set(self._handle, self._ID(name), value)

    def __iter__(self):
        d = self._get(self._handle, self._ids.group)
        yield ('typeName', 'Law' + d.pop('lawType'))
        yield from d.items()

    def __repr__(self):
        return str(dict(self))


@extends(exu.MaterialIndex, 'GetItemDict')
def MaterialHandleGetItemDict(self) -> dict:
    """the dictionary of the material, as mbs.GetMaterial(mSteel), with the type keys 'materialType' and 'lawType'

    Args:
        self: the handle of the material, a MaterialIndex

    Returns:
        :dict: the parameters of the material, each group as a dict
    """
    return self.mainSystem.GetMaterial(self)


@extends(exu.MaterialIndex, '__iter__')
def MaterialHandleIter(self) -> Iterator:
    """(name, value) of the attributes of the material, for dict(mSteel): 'typeName', the parameters, each group as
    the dict of its attributes, as dict(mSteel.damping)

    Args:
        self: the handle of the material, a MaterialIndex

    Yields:
        Iterator: the pairs (name, value)
    """
    yield from _AttributeDict(self.mainSystem.GetMaterial(self)).items()
