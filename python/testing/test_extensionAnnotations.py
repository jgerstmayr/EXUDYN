#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The functions added to MainSystem (@extends) reach editors and type checkers through the
#           stub, which assigns them to the class (#2825); so their return types are their own
#           annotations (#2826). Every registered function has one, and it is the type its docstring
#           names under Returns:.
#
# Usage:    pytest python/testing/test_extensionAnnotations.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-10-04
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import inspect
import re

import pytest

import exudyn                                                                # noqa: F401 - installs the extensions
from exudyn.misc.extensionRegistry import _registry

registered = [(cls.__name__ + '.' + methodName, function) for (cls, methodName, function) in _registry]


def UnionForm(text):
    '''a union in the form Union[A, B], into which the form A | B, printed by Python 3.14 and later, is turned'''
    if text.startswith('Union[') or ' | ' not in text:
        return text
    return 'Union[' + ', '.join(text.split(' | ')) + ']'


def test_unionForm():
    assert UnionForm('dict | ObjectIndex') == 'Union[dict, ObjectIndex]'
    assert UnionForm('Union[dict, ObjectIndex]') == 'Union[dict, ObjectIndex]'
    assert UnionForm('ObjectIndex') == 'ObjectIndex'
    assert UnionForm('dict | ObjectIndex') != UnionForm('Union[ObjectIndex, dict]')


def test_extensionsAreRegistered():
    assert len(registered) >= 30


@pytest.mark.parametrize('name,function', registered, ids=[name for (name, function) in registered])
def test_everyAddedFunctionHasItsReturnAnnotation(name, function):
    annotation = inspect.signature(function).return_annotation
    assert annotation is not inspect.Signature.empty, name + ' has no return annotation'
    #Returns: with the type in colons; Yields: of a generator as pydoclint wants it, 'Iterator: text'
    documented = re.search(r'Returns:\s*\n\s*:([^:]*):|Yields:\s*\n\s*([^:\s]+):', inspect.getdoc(function) or '')
    assert documented is not None, name + ': no type under Returns: (Yields: for a generator)'
    documented = (documented.group(1) or documented.group(2)).strip()
    text = inspect.formatannotation(annotation)
    if documented.startswith('['):
        assert annotation is list, name + ': ' + text + ' for ' + documented
    elif documented == 'None':
        assert annotation is None, name + ': ' + text + ' for ' + documented
    else:
        text = UnionForm(text.replace('exudyn.exudynCPP.', '').replace('typing.', ''))
        assert text == UnionForm(documented), name + ': ' + text + ' for ' + documented
