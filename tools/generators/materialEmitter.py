#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN maintainer tool
#
# Details:  The material types and the laws of their groups (#3522), from definitions/itemDefsMaterials.py:
#           their Python classes, which itemInterfaceEmitter.py appends to exudyn.itemInterface, and their
#           pages of the reference manual, which itemDocsEmitter.py writes next to those of the items.
#           CMaterial and MainMaterial are written by hand; the generated C++ of the materials is the table of
#           the parameter IDs of each material type (MaterialParameterIDs.h, written by itemHeaderEmitter.py)
#           and the recordings of their symbolic user functions.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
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
    if definition['classType'] == definitionTypes.ClassTypeMaterial:
        s += ParameterIDsClass(definition)
    s += space4 + 'def __init__(self' + signature + '):\n' + body + '\n'
    s += space4 + 'def __iter__(self):\n' + iterator + '\n'
    s += space4 + 'def __repr__(self):\n' + space4*2 + 'return str(dict(self))\n\n'
    return s


def _NamesAssignedToRange(names, first, indent):
    """the Python of '(a, b, ...) = range(first, first + len(names))', wrapped at 100 characters"""
    lines = ['']
    for name in names:
        if len(lines[-1]) + len(name) > 100:
            lines.append('')
        lines[-1] += name + ', '
    return (indent + '(' + ('\n' + indent + ' ').join(line.rstrip() for line in lines) + ') = range('
            + str(first) + ', ' + str(first + len(names)) + ')\n')


def ParameterIDsClass(definition):
    """the class parameterIDs inside the class of a material type: an int per parameter, a class per group with the
    ID of the whole group, group, and those of the parameters of its laws (docs/dev/internals/itemHandles.md, section 2)"""
    (names, groups) = im.MaterialParameterIDNames(definition)
    first = im.parameterIDFactor * im.ParameterTypeNumbers()[definition['className']]
    s = (space4 + 'class parameterIDs: #the IDs of the parameters, for Get/SetMaterialParameter; a class per group with '
         + 'the ID of the whole group, group, and those of its parameters\n')
    i = 0
    while i < len(names):
        j = i + 1
        if names[i] in groups: #the group, then its paths
            while j < len(names) and names[j].startswith(names[i] + '.'):
                j += 1
            s += space4*2 + 'class ' + names[i] + ':\n'
            s += _NamesAssignedToRange(['group'] + [name[len(names[i]) + 1:] for name in names[i+1:j]], first + i, space4*3)
        else: #the parameters up to the next group
            while j < len(names) and names[j] not in groups:
                j += 1
            s += _NamesAssignedToRange(names[i:j], first + i, space4*2)
        i = j
    return s + '\n'


def MaterialParameterIDsHeader():
    """the header MaterialParameterIDs.h: the table of the parameter IDs of each material type, the paths sorted with
    their numbers; MainMaterial switches on the numbers, written by hand"""
    s = '//AUTO: do not modify; written by tools/generators/itemHeaderEmitter.py\n'
    s += ('//the parameter IDs of the material types (docs/dev/internals/itemHandles.md, section 2): the paths sorted, with '
          + 'their numbers; ID = ' + str(im.parameterIDFactor) + '*typeNumber + number\n')
    s += '#ifndef MATERIALPARAMETERIDS__H\n#define MATERIALPARAMETERIDS__H\n\n'
    s += '#include "System/ItemParameterIDs.h"\n\n'
    s += "//! the table of the parameter IDs of a material type ('SolidBasic', ...); nullptr for an unknown type\n"
    s += 'inline const ParameterIDTable* MaterialParameterIDTable(const STDstring& materialType)\n{\n'
    types = [d for d in MaterialDefinitions() if d['classType'] == definitionTypes.ClassTypeMaterial]
    for definition in types:
        (names, _) = im.MaterialParameterIDNames(definition)
        typeName = definition['typeName']
        entries = ['{"' + name + '", ' + str(names.index(name)) + '}' for name in sorted(names)]
        lines = ['']
        for entry in entries:
            if len(lines[-1]) + len(entry) > 100:
                lines.append('')
            lines[-1] += entry + ', '
        s += space4 + 'static const ParameterIDEntry entries' + typeName + '[] = {\n'
        s += ''.join(space4*2 + line.rstrip() + '\n' for line in lines)
        s += space4 + '};\n'
        s += (space4 + 'static const ParameterIDTable table' + typeName + ' = {'
              + str(im.ParameterTypeNumbers()[definition['className']]) + ', "' + definition['className'] + '", '
              + ', '.join([str(len(names))]*3) + ', entries' + typeName + '}; //typeNumber, typeName, numberOfParameters, '
              + 'firstVisualizationParameter (none), numberOfEntries, entries\n')
    for definition in types:
        s += space4 + 'if (materialType == "' + definition['typeName'] + '") { return &table' + definition['typeName'] + '; }\n'
    s += space4 + 'return nullptr;\n}\n\n'
    s += '#endif //MATERIALPARAMETERIDS__H\n'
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
    #the material types, then the laws of their groups, each in alphabetical order
    for definition in sorted(MaterialDefinitions(), key=lambda d: (not d['className'].startswith('Material'),
                                                                   d['className'].lower())):
        (banner, _) = Banner(definition['className']).split('\n', 1)
        Write(definition['className'] + '.md', banner + clearPage + MaterialPage(definition))
        names.append(definition['className'])
    index = (Banner('Materials') + LatexText2Markdown(kindEntry['overallDescription']) + '\n\n'
             + '```{toctree}\n:maxdepth: 1\n\n' + '\n'.join(names) + '\n```\n')
    Write('materialIndex.md', index)
    return ('materialIndex', len(names) + 1)
