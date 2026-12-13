#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  tools/checkDeprecations.py and the collection it reads, tools/generators/deprecationModel.py
#           (#2807): every deprecation is found with a version and a year, nothing is inconsistent, every
#           declaration warns at its use, and a deprecation fails once its year has come and warns in the year before.
#
# Usage:    pytest python/testing/test_checkDeprecations.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-10-03
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import importlib.util
import os
import subprocess
import sys

import pytest

root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
spec = importlib.util.spec_from_file_location('checkDeprecations', os.path.join(root, 'tools', 'checkDeprecations.py'))
checker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(checker)
deprecationModel = checker.deprecationModel


@pytest.fixture(scope='module')
def entries():
    return deprecationModel.Collect()


def testEverySourceIsCollected(entries):
    sources = set(entry['source'] for entry in entries)
    assert sources == {'settings', 'items', 'enums', 'functions', 'library'}
    names = [entry['name'] for entry in entries]
    assert 'ObjectJointGeneric.rotationMarker0' in names                  #an item parameter that stays
    assert 'exudyn.SolveDynamic' in names                                  #a function of the C++ module
    assert 'rigidBodyUtilities.AddRigidBody' in names                      #a function of the library
    assert 'processing.GeneticOptimization.numberOfChildren' in names      #an argument of the library
    assert 'MarkerRotationMode.Standard' in names                          #a value of an enumeration
    assert all(entry['since'] and isinstance(entry['expires'], int) for entry in entries)


def testNothingIsInconsistent():
    assert deprecationModel.Problems() == []


def testEveryDeclarationWarns(entries):
    """the other direction: a declaration is found with its warning, and one without a warning is not"""
    warned = deprecationModel.Warned()
    for name in ['exudyn.SolveDynamic', 'SystemContainer.AttachToRenderEngine', 'renderer.Detach',
                 'MatrixContainer.SetWithSparseMatrixCSR', 'MarkerBodyRigid.localPosition',
                 'MarkerSuperElementRigid.rotationMode = 0', 'SimulationSettings.solutionSettings']:
        entry = [entry for entry in entries if entry['name'] == name][0]
        assert deprecationModel.IsWarned(entry, warned), name
    for entry in [deprecationModel.Entry('functions', 'exudyn.NotWarned', ''), deprecationModel.Entry('items', 'MarkerBodyRigid.notWarned', ''),
                  deprecationModel.Entry('settings', 'SimulationSettings.notWarned', '')]:
        assert not deprecationModel.IsWarned(entry, warned), entry['name']


def testAYearThatHasComeFails(entries):
    first = min(entry['expires'] for entry in entries)
    (outdated, lastYear) = checker.Outdated(entries, first - 1)
    assert outdated == [] and len(lastYear) > 0
    (outdated, lastYear) = checker.Outdated(entries, first)
    assert len(outdated) > 0
    command = [sys.executable, os.path.join(root, 'tools', 'checkDeprecations.py'), '--check', '--quiet']
    assert subprocess.run(command + ['--year', str(first - 1)], capture_output=True).returncode == 0
    assert subprocess.run(command + ['--year', str(first)], capture_output=True).returncode == 1


def testTheRenamedSettingsAreAllInTheTestModel(entries):
    """simulationSettingsRenamesTest.py lists every simulation setting renamed in #2813; a new one added to the
    definitions and not to the test model fails here"""
    import ast
    source = open(os.path.join(root, 'python', 'TestModels', 'system', 'simulationSettingsRenamesTest.py'), encoding='utf-8').read()
    renames = None
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, ast.Assign) and getattr(node.targets[0], 'id', '') == 'renames':
            renames = ast.literal_eval(node.value)
    tested = set(old.split('.')[-1] for old in renames)
    declared = set(entry['name'].split('.')[-1] for entry in entries
                   if entry['source'] == 'settings' and entry['since'] == '1.12.256' and not entry['use'].startswith('deprecated')
                   and entry['use'].split('.')[-1] not in ('dummy', 'dummyBool')) #no effect, nothing to forward (#3205)
    assert declared - tested == set()
