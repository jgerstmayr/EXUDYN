#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The error of a setting name that a settings structure does not have: the structures of
#           SimulationSettings and VisualizationSettings raise an AttributeError that names the structure,
#           the current name of a former setting (simulationSettings.solution.writeSolutionToFile: the former
#           simulationSettings.solutionSettings.writeSolutionToFile is now simulationSettings.solution.file.write)
#           and otherwise the same name elsewhere in the settings and the closest names of the structure.
#           Installed at the import of exudyn.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-28 (created)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import difflib
import warnings
import re

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'Message', 'SettingsAttributeError', 'Install',
    ]

_roots = {'simulationSettings': 'SimulationSettings', 'visualizationSettings': 'VisualizationSettings'}
_tree = ({}, {})   #({class name: [paths of its structures]}, {setting name: [full paths]}), from _Walk


def _PublicNames(cls):
    return [name for name in dir(cls) if not name.startswith('_') and name not in ('GetDictionary', 'SetDictionary')]


def _Walk(module):
    """the classes and paths of the current settings structures and settings, from a new structure of each root;
    the former settings are not read, which would warn"""
    from exudyn.types.settings import formerSettings                          # noqa: PLC0415
    classes = {}
    leaves = {}
    for root, className in _roots.items():
        stack = [(root, getattr(module, className)())]
        while stack:
            (path, structure) = stack.pop()
            classes.setdefault(type(structure).__name__, []).append(path)
            former = formerSettings.get(type(structure).__name__, {})
            for name in _PublicNames(type(structure)):
                if not isinstance(getattr(type(structure), name, None), property) or name in former:
                    continue
                try:
                    value = getattr(structure, name)
                except Exception:
                    continue
                if type(value).__module__ == type(structure).__module__ and hasattr(type(value), 'GetDictionary'):
                    stack.append((path + '.' + name, value))
                else:
                    leaves.setdefault(name, []).append(path + '.' + name)
    return classes, leaves


def _FormerHints(classes, name):
    """the former settings of this name, anywhere: 'the former A is now B'"""
    from exudyn.types.settings import formerSettings                          # noqa: PLC0415
    hints = []
    for className, names in formerSettings.items():
        if name not in names:
            continue
        (root, current) = names[name]
        for path in classes.get(className, [names['_path']]):
            if current is None:
                hints.append('the former ' + path + '.' + name + ' has no successor')
            elif not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_.]*', current): #a text, e.g. of a former structure
                hints.append('the former ' + path + '.' + name + ': ' + current)
            else:
                hints.append('the former ' + path + '.' + name + ' is now '
                             + (path + '.' + current if '.' not in current else root + '.' + current))
    return hints


def Message(structure, name):
    """the text of the error for the setting name that structure does not have"""
    (classes, leaves) = _tree
    className = type(structure).__name__
    where = classes.get(className, [])
    hints = _FormerHints(classes, name)
    if not hints:
        elsewhere = [path for path in leaves.get(name, []) if path.rsplit('.', 1)[0] not in where]
        if elsewhere:
            hints.append(repr(name) + ' is ' + ' and '.join(sorted(elsewhere)))
        close = difflib.get_close_matches(name, _PublicNames(type(structure)), n=4, cutoff=0.6)
        if close:
            hints.append('the closest names of ' + className + ': ' + ', '.join(close))
    if not hints:
        hints.append('its settings are ' + ', '.join(_PublicNames(type(structure))))
    return className + (' (' + ', '.join(where) + ')' if where else '') + ' has no setting ' + repr(name) + '; ' + '; '.join(hints)


class SettingsAttributeError(AttributeError):
    """the AttributeError of a setting name that a settings structure does not have; its text is built when it
    is read, so that hasattr() and getattr() with a default stay cheap"""
    def __init__(self, structure, name):
        super().__init__(name)
        self.name = name
        self._arguments = (structure, name)

    def __str__(self):
        try:
            return Message(*self._arguments)
        except Exception: #the text must never hide the error
            return type(self._arguments[0]).__name__ + ' has no setting ' + repr(self.name)


def Install(module):
    """give the settings structures of the compiled module the error of a name they do not have"""
    global _tree                                                              # noqa: PLW0603
    _tree = _Walk(module)
    for className in sorted(_tree[0]):
        _InstallClass(module, getattr(module, className))


def _InstallClass(module, cls):
    from exudyn.types.settings import formerSettings                          # noqa: PLC0415
    baseSetattr = cls.__setattr__
    formerNames = set(formerSettings.get(cls.__name__, {})) - {'_path'}

    def __setattr__(self, name, value):
        try:
            if name in formerNames: #its DeprecationWarning is issued again for the line of the caller, not this one
                with warnings.catch_warnings(record=True) as caught:
                    warnings.simplefilter('always')
                    baseSetattr(self, name, value)
                for warning in caught:
                    warnings.warn(warning.message, warning.category, stacklevel=2)
            else:
                baseSetattr(self, name, value)
        except AttributeError:
            if name.startswith('_'):
                raise
            raise SettingsAttributeError(self, name) from None

    def __getattr__(self, name):
        if name.startswith('_'): #copy, pickle and pybind11 ask for these
            raise AttributeError(name)
        raise SettingsAttributeError(self, name)

    cls.__setattr__ = __setattr__
    cls.__getattr__ = __getattr__
