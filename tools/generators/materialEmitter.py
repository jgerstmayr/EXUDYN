#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN maintainer tool
#
# Details:  The material types and the laws of their groups (#3522), from definitions/itemDefsMaterials.py:
#           their Python classes, which itemInterfaceEmitter.py appends to exudyn.itemInterface, and their
#           pages of the reference manual, which itemDocsEmitter.py writes next to those of the items.
#           Materials are a category without generated C++: CMaterial and MainMaterial are written by hand,
#           so the C++ emitters never read this file's definitions.
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-16 (created)
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import sys
import textwrap

toolsDirectory = os.path.dirname(os.path.abspath(__file__))
if toolsDirectory not in sys.path:
    sys.path.insert(0, toolsDirectory)

import itemModel as im                                                              # noqa: E402 - puts definitions/ on the path
import definitionTypes                                                              # noqa: E402
from itemModel import ExtractMathSymbol                                             # noqa: E402
from autoGenerateHelper import (SplitSummaryDescription, GoogleDocstringRenderer,  # noqa: E402
                                CleanStringForPyiDescription, MarkdownLabel, MarkdownHeading, MarkdownCell)
from latexToMarkdown import ConvertText as LatexText2Markdown                       # noqa: E402
from userFunctionModel import UserFunctionDocumentation                             # noqa: E402

space4 = '    '
materialModule = 'itemDefsMaterials'
pageKind = 'Materials'          #the entry of definitions/itemKindDefinitions.py


def MaterialDefinitions():
    """the material types and the laws, in the order of definitions/itemDefsMaterials.py"""
    return __import__(materialModule).definitions


def TypeKey(definition):
    """the key of the type name in the dictionary: materialType or lawType"""
    return 'materialType' if definition['classType'] == definitionTypes.ClassTypeMaterial else 'lawType'


def IsUserFunction(member):
    return member.get('userFunction') is not None


def DefaultPython(member):
    """the default as the Python of the class: a law of a group is created per instance, so it is None in the signature"""
    if IsUserFunction(member):
        return '0'
    if member['group'] != '':
        return 'None'
    if str(member['type']) == 'String':
        return repr(member['defaultValue'])
    return definitionTypes.PythonLiteral(member['defaultValue'], str(member['type']))


def DefaultDocument(member):
    if IsUserFunction(member):
        return '0'
    if member['group'] != '':
        return str(member['defaultValue'])
    if str(member['type']) == 'String':
        return repr(member['defaultValue'])
    return definitionTypes.DocumentLiteral(member['defaultValue'], str(member['type']))


def ActiveText(definition):
    """the rule when the solid law or the law is active (docs/dev/internals/materials.md, M8)"""
    (rule, names) = definition['active']
    what = 'The solid law is active' if definition['classType'] == definitionTypes.ClassTypeMaterial else 'The law is active'
    spelled = ['`' + name + '`' for name in names]
    if len(spelled) == 1:
        return what + ' if ' + spelled[0] + ' is not zero.'
    return (what + ' if ' + ', '.join(spelled[:-1]) + (' or ' if rule == 'any' else ' and ')
            + spelled[-1] + (' is' if rule == 'any' else ' are') + ' not zero.')


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def MaterialClass(definition):
    """the Python class of one material type or law"""
    className = definition['className']
    (summary, description) = SplitSummaryDescription(CleanStringForPyiDescription(definition['overallDescription']))
    docstring = {'kind': 'classFunction', 'notes': [ActiveText(definition).replace('`', '')], 'argTypes': False,
                 'summary': summary, 'description': description, 'inputs': []}
    signature, body, iterator = '', '', ''
    iterator += space4*2 + 'yield ' + repr(TypeKey(definition)) + ', ' + repr(definition['typeName']) + '\n'
    for member in definition['members']:
        name = member['pythonName']
        [text, _] = ExtractMathSymbol(member['description'])
        entry = CleanStringForPyiDescription(text).strip()
        if member['group'] != '':
            entry += '; a law of the group ' + member['group'] + ', default ' + str(member['defaultValue'])
        docstring['inputs'].append({'name': name, 'description': entry})
        signature += ', ' + name + ' = ' + DefaultPython(member)
        if member['group'] != '':
            body += (space4*2 + 'self.' + name + ' = ' + str(member['defaultValue']) + ' if ' + name + ' is None else '
                     + name + '\n')
            iterator += space4*2 + 'yield ' + repr(name) + ', dict(self.' + name + ')\n'
        else:
            body += space4*2 + 'self.' + name + ' = ' + name + '\n'
            iterator += space4*2 + 'yield ' + repr(name) + ', self.' + name + '\n'

    s = 'class ' + className + ':\n'
    s += GoogleDocstringRenderer().render(docstring, indent=space4) + '\n'
    s += space4 + 'def __init__(self' + signature + '):\n' + body + '\n'
    s += space4 + 'def __iter__(self):\n' + iterator + '\n'
    s += space4 + 'def __repr__(self):\n' + space4*2 + 'return str(dict(self))\n\n'
    return s


def MaterialClasses():
    """the section of exudyn.itemInterface with the laws first, as the material types create them as defaults"""
    definitions = MaterialDefinitions()
    s = '#+++++++++++++++++++++++++++++++\n#MATERIAL (#3522)\n'
    for classType in [definitionTypes.ClassTypeLaw, definitionTypes.ClassTypeMaterial]:
        for definition in definitions:
            if definition['classType'] == classType:
                s += MaterialClass(definition)
    return s


def MaterialSymbolicUserFunctions():
    """the user functions of the material types, as the symbolic user-function set of the items records them: the
    C++ of the recordings and userFunctionArgsDict are generated from it with those of the items"""
    result = []
    for definition in MaterialDefinitions():
        for member in definition['members']:
            if IsUserFunction(member):
                name = str(member['type'])
                result.append({'itemType': definition['typeName'], 'classType': definition['classType'],
                               'userFunctionName': member['pythonName'], 'pyUserFunctionType': name,
                               'stdFunctionType': im.pyFunctionTypeConversion[name], 'userFunction': member['userFunction']})
    return result


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def MaterialPage(definition):
    """the page of one material type or law"""
    className = definition['className']
    isMaterial = definition['classType'] == definitionTypes.ClassTypeMaterial
    s = (MarkdownLabel('sec:item:' + className) + '\n# ' + className + '\n\n'
         + LatexText2Markdown(definition['overallDescription']) + '\n\n')
    s += MarkdownHeading('Parameters', 1) + '\n\n'
    if isMaterial:
        s += ("The parameters of the material type; in a dictionary, its `materialType` is '" + definition['typeName']
              + "':\n\n")
    else:
        s += ("The parameters of the law, the content of the group `" + definition['group'] + "` of a material type; in a "
              "dictionary, its `lawType` is '" + definition['typeName'] + "':\n\n")
    s += '| name | type | default | description |\n|---|---|---|---|\n'
    for member in definition['members']:
        [text, symbol] = ExtractMathSymbol(member['description'])
        if symbol != '':
            text = '(symbol: ' + symbol + ') ' + text.strip()
        typeText = str(member['type'])
        if IsUserFunction(member):
            typeText = 'user function, see below'
        if member['group'] != '':
            typeText = 'a law of the group ' + member['group']
            text = text.strip() + '; the laws: ' + ', '.join(
                '[' + d['className'] + '](#sec-item-' + d['className'].lower() + ')'
                for d in MaterialDefinitions() if d['group'] == member['group'])
        s += ('| **' + member['pythonName'] + '** | ' + typeText + ' | ' + MarkdownCell(DefaultDocument(member)) + ' | '
              + MarkdownCell(LatexText2Markdown(text.strip())) + ' |\n')
    s += '\n' + MarkdownHeading('Active', 1) + '\n\n' + ActiveText(definition) + '\n'
    for member in definition['members']:
        if IsUserFunction(member):
            s += ('\n' + MarkdownHeading('User function ' + member['pythonName'], 1) + '\n\n'
                  + LatexText2Markdown(UserFunctionDocumentation(member)) + '\n')
    if definition['detailedDescription'].strip() != '':
        s += ('\n' + MarkdownHeading('Detailed description', 1) + '\n\n'
              + LatexText2Markdown(textwrap.dedent(definition['detailedDescription']).strip()) + '\n')
    return s


def WriteMaterialPages(Write, Banner, kindEntries):
    """the index page of the materials, its general page and one page per material type and law; returns the name of
    the index page for the toctree of the items and the number of pages written"""
    kindEntry = kindEntries[pageKind]
    clearPage = '\n```{raw} latex\n\\clearpage\n```\n\n'
    names = ['materialGeneral']
    general = LatexText2Markdown(textwrap.dedent(kindEntry['detailedDescription']).strip())
    (banner, rest) = Banner('General info for all materials').split('\n', 1)
    Write('materialGeneral.md', banner + clearPage + rest + general + '\n')
    for definition in MaterialDefinitions():
        (banner, _) = Banner(definition['className']).split('\n', 1)
        Write(definition['className'] + '.md', banner + clearPage + MaterialPage(definition))
        names.append(definition['className'])
    index = (Banner('Materials') + LatexText2Markdown(kindEntry['overallDescription']) + '\n\n'
             + '```{toctree}\n:maxdepth: 1\n\n' + '\n'.join(names) + '\n```\n')
    Write('materialIndex.md', index)
    return ('materialIndex', len(names) + 1)
