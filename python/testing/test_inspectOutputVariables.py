#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  Every output variable that mbs.Inspect (#2203) lists for an item can be read: each
#           MiniExample runs, and for each of its objects, nodes and markers every OutputVariableType
#           of Inspect(item, InspectType.OutputVariables) is read with the default arguments. An item
#           that declares an output variable it cannot compute is an error of its definition or its
#           implementation - the first run found eight such items (#2768). Every item gives its dictionary
#           with its type by mbs.GetObject, GetNode, GetMarker, GetLoad, GetSensor (#3979). An output
#           variable with component names in the definition (exudyn.types) gives one value per name (#4137).
#
# Usage:    pytest python/testing/test_inspectOutputVariables.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-10-01
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import io
import contextlib
import os
import sys

import pytest

import exudyn as exu
from exudyn.types.items import items

testingDir = os.path.dirname(os.path.abspath(__file__))
pythonDir = os.path.dirname(testingDir)
sys.path.insert(0, pythonDir)
from MiniExamples.miniExamplesFileList import miniExamplesFileList         # noqa: E402

exu.special.userInterface.SuppressAll(True)
I = exu.InspectType



def RunMiniExample(fileName):
    """the MiniExample as the test suite runs it, quietly; returns its MainSystem"""
    namespace = {}
    exu.sys['testIsActive'] = True
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            exec(compile(open(os.path.join(pythonDir, 'MiniExamples', fileName), encoding='utf8').read(), fileName, 'exec'),
                 namespace)
    finally:
        exu.sys['testIsActive'] = False
    return namespace['mbs']


def ComponentNames(objectType):
    """{output variable: [names]} of the components the definition of the object names"""
    return items.get('Object' + objectType, {}).get('outputVariableComponentNames', {})


def ReadEveryOutputVariable(mbs):
    """(kind, item type, output variable) of every listed output variable that cannot be read, or that does not give
    one value per name of its components"""
    failures = set()
    sd = mbs.systemData
    for i in range(sd.NumberOfObjects()):
        index = exu.ObjectIndex(i)
        isBody = exu.ObjectType.Body in mbs.Inspect(index, I.ObjectType)
        objectType = mbs.GetObject(i)['objectType']
        for outputVariable in mbs.Inspect(index, I.OutputVariables):
            try:
                value = (mbs.GetObjectOutputBody if isBody else mbs.GetObjectOutput)(index, outputVariable)
            except Exception:
                failures.add(('object', objectType, outputVariable.name))
                continue
            names = ComponentNames(objectType).get(outputVariable.name)
            if names is not None and len(value) != len(names):
                failures.add(('object', objectType, outputVariable.name,
                              str(len(value)) + ' values, ' + str(len(names)) + ' component names'))
    for (kind, count, Index, Read, typeKey, Get) in [
            ('node', sd.NumberOfNodes(), exu.NodeIndex, mbs.GetNodeOutput, 'nodeType', mbs.GetNode),
            ('marker', sd.NumberOfMarkers(), exu.MarkerIndex, mbs.GetMarkerOutput, 'markerType', mbs.GetMarker)]:
        for i in range(count):
            for outputVariable in mbs.Inspect(Index(i), I.OutputVariables):
                try:
                    Read(Index(i), outputVariable)
                except Exception:
                    failures.add((kind, Get(i)[typeKey], outputVariable.name))
    return failures


@pytest.fixture
def outputDirectory(tmp_path):
    """what a MiniExample writes goes to tmp_path, and exu.config is restored for the next test in this process"""
    previous = exu.config.outputDirectory
    exu.config.outputDirectory = str(tmp_path)
    yield
    exu.config.outputDirectory = previous


@pytest.mark.parametrize('fileName', miniExamplesFileList)
def test_everyListedOutputVariableCanBeRead(fileName, outputDirectory):
    mbs = RunMiniExample(fileName)
    failures = ReadEveryOutputVariable(mbs)
    assert failures == set(), 'declared, but cannot be read:\n' + '\n'.join(str(f) for f in sorted(failures))


def test_everyItemWithComponentNamesHasMiniExample():
    """the check of the number of components above reaches every item with component names through its MiniExample"""
    withNames = [name for (name, data) in items.items() if data.get('outputVariableComponentNames')]
    assert len(withNames) != 0
    missing = [name for name in withNames if name + '.py' not in miniExamplesFileList]
    assert missing == [], 'items with component names but no MiniExample: ' + str(missing)


@pytest.mark.parametrize('fileName', miniExamplesFileList)
def test_everyItemDictionaryCanBeRead(fileName, outputDirectory):
    """mbs.GetObject, GetNode, GetMarker, GetLoad and GetSensor of every item give its dictionary with its type"""
    mbs = RunMiniExample(fileName)
    sd = mbs.systemData
    failures = []
    for (kind, count, Get, typeKey) in [('object', sd.NumberOfObjects(), mbs.GetObject, 'objectType'),
                                        ('node', sd.NumberOfNodes(), mbs.GetNode, 'nodeType'),
                                        ('marker', sd.NumberOfMarkers(), mbs.GetMarker, 'markerType'),
                                        ('load', sd.NumberOfLoads(), mbs.GetLoad, 'loadType'),
                                        ('sensor', sd.NumberOfSensors(), mbs.GetSensor, 'sensorType')]:
        for i in range(count):
            try:
                assert Get(i)[typeKey] != ''
            except Exception as e:
                failures.append((kind, i, str(e)))
    assert failures == [], 'the dictionary cannot be read:\n' + '\n'.join(str(f) for f in failures)

