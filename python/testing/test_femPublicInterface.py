#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The public interface of exudyn.FEM against the release 1.13.6: every name of its __all__
#           and every public method of its classes is still there with its parameters in the same
#           order, a parameter with a default keeps one, new parameters come last with a default -
#           except the names removed on purpose (docs/manual/revisions.md, 1.14). The reference
#           femInterface1136.json is the interface of python/exudyn/FEM.py at the tag v1.13.6.
#
# Usage:    pytest python/testing/test_femPublicInterface.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-25
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import inspect
import json
import os

import pytest

pytest.importorskip('scipy')
import exudyn.FEM as FEM                                                    # noqa: E402

with open(os.path.join(os.path.dirname(__file__), 'femInterface1136.json'), encoding='utf-8') as _f:
    reference = json.load(_f)

#the names of 1.13.6 removed for 1.14, each listed with its replacement in docs/manual/revisions.md
removedNames = {
    #the old sparse format, the NumPy 1.x and SciPy checks
    'useOldCSRformat', 'scipyInstalled', 'warnedCSRtoScipySparseCSR', 'warnedConvertDenseToCompressedRowMatrix',
    'WarnNumpy2', 'CheckForSciPyAndWarn', 'CheckForSciPyAndError', 'CheckForSciPyMatrix', 'MapSparseMatrixIndices',
    'AddEntryToCompressedRowSparseArray', 'CSRtoRowsAndColumns', 'CSRtoScipySparseCSR', 'ScipySparseCSRtoCSR',
    'ConvertDenseToCompressedRowMatrix',
    #internal helpers, private in their files
    'VectorDiadicUnitMatrix3D', 'CyclicCompareReversed', 'FileNameToMode', 'ConvertHexToTrigs', 'ConvertTetToTrigs',
    'ResortIndicesOfCSRmatrix', 'ResortIndicesOfNGvector', 'ResortIndicesExudyn2NGvector',
    'PostProcessingModesToStorage', 'PostProcessingModesFromStorage', 'MaterialBaseClass', 'FiniteElement', 'Tet4',
    }
removedMethods = {
    ('FEMinterface', 'CheckConsistency'),
    }


def Signature(function):
    """[name, hasDefault] of the parameters, as femInterface1136.json stores them"""
    result = []
    for p in inspect.signature(function).parameters.values():
        name = p.name
        if p.kind == p.VAR_POSITIONAL:
            name = '*' + name
        elif p.kind == p.VAR_KEYWORD:
            name = '**' + name
        result.append([name, p.default is not p.empty or p.kind in (p.VAR_POSITIONAL, p.VAR_KEYWORD)])
    return result


def CompatibleSignature(old, new):
    """None if a call valid with the old parameters is valid with the new ones, else the reason; **kwargs stays last"""
    if any(n.startswith('**') for n, _ in old):
        if not any(n.startswith('**') for n, _ in new):
            return 'the parameter ' + [n for n, _ in old if n.startswith('**')][0] + ' was removed'
        (old, new) = ([p for p in old if not p[0].startswith('**')], [p for p in new if not p[0].startswith('**')])
    if [n for n, _ in new[:len(old)]] != [n for n, _ in old]:
        return 'parameters ' + str([n for n, _ in old]) + ' became ' + str([n for n, _ in new])
    for (name, hadDefault), (_, hasDefault) in zip(old, new):
        if hadDefault and not hasDefault:
            return 'parameter ' + name + ' lost its default'
    for name, hasDefault in new[len(old):]:
        if not hasDefault:
            return 'new parameter ' + name + ' without a default'
    return None


def test_namesOf1136():
    missing = [name for name in reference if name not in removedNames and name not in FEM.__all__]
    assert missing == [], 'names of 1.13.6 missing in exudyn.FEM.__all__: ' + str(missing)


def test_removedNamesAreGone():
    present = [name for name in removedNames if name in FEM.__all__]
    assert present == [], 'removed names still in exudyn.FEM.__all__: ' + str(present)


def test_allNamesExist():
    assert [name for name in FEM.__all__ if not hasattr(FEM, name)] == []


def test_nonlinear():
    """the functions of ObjectSolidFEM are in exudyn.FEM.nonlinear, which the star import does not give"""
    import exudyn.FEM.nonlinear as nonlinear
    for name in ['CreateSolidFEM', 'CreateSolidElementsFromFEM', 'InitialStressFromFunction']:
        assert hasattr(nonlinear, name) and name not in FEM.__all__
    assert not hasattr(FEM.FEMinterface, 'CreateSolidFEM')


def test_allOfThePackage():
    """the literal __all__ of the package is that of its topic files, in the order of their star imports"""
    import ast
    import importlib
    source = open(FEM.__file__, encoding='utf-8').read()
    modules = [node.module for node in ast.parse(source).body if isinstance(node, ast.ImportFrom) and node.level == 1
               and [a.name for a in node.names] == ['*']]
    names = []
    for module in modules:
        names += importlib.import_module('exudyn.FEM.' + module).__all__
    assert FEM.__all__ == names


@pytest.mark.parametrize('name', [name for name in reference if name not in removedNames])
def test_signaturesOf1136(name):
    old = reference[name]
    obj = getattr(FEM, name)
    if isinstance(old, dict): #a class: its public methods
        errors = []
        for method, oldSignature in old.items():
            if (name, method) in removedMethods:
                assert not hasattr(obj, method), name + '.' + method + ' was removed'
                continue
            if not hasattr(obj, method):
                errors.append(method + ' missing')
                continue
            reason = CompatibleSignature(oldSignature, Signature(getattr(obj, method)))
            if reason is not None:
                errors.append(method + ': ' + reason)
        assert errors == [], name + ': ' + '; '.join(errors)
    else:
        reason = CompatibleSignature(old, Signature(obj))
        assert reason is None, name + ': ' + str(reason)
