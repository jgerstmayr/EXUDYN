#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  exudyn.special.GetDictionary and SetDictionary: the flags that can be set, by group, as a
#           nested dictionary, and back; every settable attribute of the groups is in it, so that a new
#           flag is not forgotten in the list of src/Pymodules/Pybind_manual_classes.cpp.
#
# Usage:    pytest python/testing/test_specialDictionary.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-17
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import copy

import exudyn as exu

#what is deliberately not in the dictionary: deprecated, or a flag of the run rather than a setting
notInDictionary = {'solver.multiThreadingLoadBalancing', 'exceptions.stopRendererFlag'}


def SettableAttributes(item, prefix):
    """the paths of the attributes of item that can be written, recursing into the sub-objects of exudyn"""
    paths = set()
    for name in dir(type(item)):
        if name.startswith('_'):
            continue
        attribute = getattr(type(item), name)
        if not isinstance(attribute, property):
            continue
        value = getattr(item, name)
        if type(value).__module__.startswith('exudyn') and not isinstance(value, (bool, int, float, str)):
            paths |= SettableAttributes(value, prefix + name + '.')
        elif attribute.fset is not None:
            paths.add(prefix + name)
    return paths


def DictionaryPaths(d, prefix=''):
    paths = set()
    for key, value in d.items():
        if isinstance(value, dict):
            paths |= DictionaryPaths(value, prefix + key + '.')
        else:
            paths.add(prefix + key)
    return paths


def test_everySettableFlagIsInTheDictionary():
    groups = ['solver', 'exceptions', 'userInterface', 'renderer', 'deprecations']
    settable = set()
    for group in groups:
        settable |= SettableAttributes(getattr(exu.special, group), group + '.')
    assert DictionaryPaths(exu.special.GetDictionary()) == settable - notInDictionary


def test_theDictionaryHasTheValuesOfTheAttributes():
    d = exu.special.GetDictionary()
    assert d['solver']['timeout'] == exu.special.solver.timeout
    assert d['solver']['multithreading']['workersIdleSpinTime'] == exu.special.solver.multithreading.workersIdleSpinTime
    assert d['userInterface']['suppressPlots'] == exu.special.userInterface.suppressPlots


def test_setDictionarySetsWhatIsNamedAndLeavesTheRest():
    stored = exu.special.GetDictionary()
    try:
        d = copy.deepcopy(stored)
        d['solver']['timeout'] = 12.5
        d['solver']['multithreading']['workersIdleSpinTime'] = 2e-3
        d['deprecations'] = {'warnOnce': not stored['deprecations']['warnOnce'], 'notAFlag': 1}
        d['notAGroup'] = {'x': 1}
        del d['exceptions']
        exu.special.SetDictionary(d)
        assert exu.special.solver.timeout == 12.5
        assert exu.special.solver.multithreading.workersIdleSpinTime == 2e-3
        assert exu.special.deprecations.warnOnce == (not stored['deprecations']['warnOnce'])
        assert exu.special.GetDictionary()['exceptions'] == stored['exceptions']
    finally:
        exu.special.SetDictionary(stored)
    assert exu.special.GetDictionary() == stored
