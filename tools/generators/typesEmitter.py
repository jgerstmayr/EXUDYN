#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN maintainer tool
#
# Details:  Emits python/exudyn/types/items.py - the type information of every item as Python data
#: its kind, type bits, requested node and marker types, access
#           function types and output variables, and per parameter the type, size, range, default,
#           must-be-given flag and description. Read from definitions/, so there is no second copy;
#           the query functions in python/exudyn/types/__init__.py work on this data.
#
# Usage:    python tools/generators/typesEmitter.py [--output FILE]
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-09-15 (created)
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import argparse
import io
import os
import re
import sys

toolsDirectory = os.path.dirname(os.path.abspath(__file__))
if toolsDirectory not in sys.path:
    sys.path.insert(0, toolsDirectory)

import itemModel as im                                                              # noqa: E402
import typeModel as tm                                                              # noqa: E402
from itemModel import ExtractMathSymbol                                            # noqa: E402
from autoGenerateHelper import CleanStringForPyiDescription                        # noqa: E402

#the C++ enum whose values GetType returns, per item kind
typeEnums = {'Node': 'Node', 'Marker': 'Marker', 'Object': 'CObjectType', 'Load': 'LoadType',
             'Sensor': 'SensorType'}


def Member(definition, pythonName):
    for member in definition['members']:
        if member.get('pythonName') == pythonName and im.IsFunction(member):
            return member
    return None


def TypeNames(definition):
    """the type bits of an item: declared for nodes and markers; parsed from the C++ body
    for objects, loads and sensors, whose enums are hand-written"""
    member = Member(definition, 'GetType')
    if member is not None and 'itemTypes' in member:
        return list(member['itemTypes'])
    if member is not None:
        body = member.get('implementation') or ''
    else: #inherited from a hand-written parent class, e.g. CObjectANCFCable2DBase
        parentHeader = os.path.join(im.repositoryRoot, 'src', 'ImplObjects',
                                    str(definition.get('cParentClass', '')) + '.h')
        if not os.path.isfile(parentHeader):
            #a definition WITHOUT a parent class has no header to read, which is normal; a
            #definition WITH one whose header is not found is a mistake that used to pass as an
            #empty type list
            if definition.get('cParentClass', ''):
                print('   WARNING: ' + definition['className'] + ' names the parent class '
                      + str(definition['cParentClass']) + ', whose header is not at '
                      + os.path.relpath(parentHeader, im.repositoryRoot)
                      + ' - its item types cannot be read')
            return []
        text = io.open(parentHeader, encoding='utf8', errors='replace').read()
        match = re.search(r'GetType\(\) const override\s*\{(.*?)\}', text, re.S)
        body = match.group(1) if match else ''
    body = '\n'.join(line.split('//')[0] for line in body.split('\n'))
    return [name for name in re.findall(typeEnums[definition['classType']] + r'::(\w+)', body) if name != '_None']


def Parameter(member):
    [description, mathSymbol] = ExtractMathSymbol(im.Description(member))
    if im.DeprecatedUseAdvice(member): #a parameter that stays but is deprecated says so first (#3860)
        description = member['deprecated'].Note() + '. ' + description
    typeName = im.TypeNameShown(member)
    return {'type': typeName,
            'size': im.Size(member),
            'range': tm.ConstraintNote(typeName).replace('must be ', '').replace('; ', ''),
            'default': im.DefaultValuePython(member),
            'mustBeGiven': 'Q' in (member.get('cFlags', '') or ''),
            'description': CleanStringForPyiDescription(description).strip()}


def ItemData(definition):
    data = {'kind': definition['classType'], 'types': TypeNames(definition)}
    for functionName, key in [('GetRequestedNodeType', 'requestedNodeTypes'),
                              ('GetRequestedMarkerType', 'requestedMarkerTypes')]:
        member = Member(definition, functionName)
        if member is not None and 'requestedTypes' in member:
            data[key] = list(member['requestedTypes'])
            if member['conditionalTypes']:
                data['conditional' + key[0].upper() + key[1:]] = [list(c) for c in member['conditionalTypes']]
    member = Member(definition, 'GetAccessFunctionTypes')
    if member is not None and 'accessFunctionTypes' in member:
        data['accessFunctionTypes'] = list(member['accessFunctionTypes'])
    data['outputVariables'] = [entry['outputVariable'].name for entry in (definition.get('outputVariables') or [])]
    componentNames = im.OutputVariableComponentNames(definition)
    if len(componentNames) != 0: #the default names of the sensor values, e.g. of Info (#4115)
        data['outputVariableComponentNames'] = componentNames
    parameters, visualization = {}, {}
    deprecated = {}
    for member in definition['members']:
        if im.IsDeprecatedItemParameter(member): #a renamed parameter: old name -> new name (#2589)
            deprecated[member['pythonName']] = im.Description(member)
        elif im.IsInterfaceParameter(member) and not im.IsReadOnly(member):
            target = visualization if 'V' in im.Destination(member) else parameters
            target[member['pythonName']] = Parameter(member)
    data['parameters'] = parameters
    data['visualization'] = visualization
    if len(deprecated) != 0:
        data['deprecatedParameters'] = deprecated
    return data


def ModuleText():
    items = {}
    for definition in im.ItemDefinitions():
        if im.HasPythonInterface(definition):
            items[definition['className']] = ItemData(definition)
    s = ('#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++\n'
         '# AUTO GENERATED FILE - DO NOT EDIT\n'
         '#\n'
         '# Details:  Type information of the Exudyn items, generated from definitions/ by\n'
         '#           tools/generators/typesEmitter.py. Type names are the\n'
         '#           values of exudyn.NodeType, exudyn.MarkerType, exudyn.AccessFunctionType and of the\n'
         '#           C++ enums CObjectType, LoadType, SensorType; defaults are Python source text.\n'
         '#           Use the query functions of exudyn.types instead of reading this dict directly.\n'
         '#\n'
         '# Copyright:This file is part of Exudyn. Exudyn is free software: see \'LICENSE.txt\'\n'
         '#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++\n'
         '\n'
         "__all__ = ['items']\n"
         '\n'
         '#item class name -> type information\n')
    #one line per item fact and per parameter: pprint wraps the long descriptions into many lines
    s += 'items = {\n'
    for className, data in items.items():
        s += '  ' + repr(className) + ': {\n'
        for key, value in data.items():
            if key in ('parameters', 'visualization'):
                s += '    ' + repr(key) + ': {\n'
                for name, parameter in value.items():
                    s += '      ' + repr(name) + ': ' + repr(parameter) + ',\n'
                s += '    },\n'
            else:
                s += '    ' + repr(key) + ': ' + repr(value) + ',\n'
        s += '  },\n'
    s += '}\n'
    return s


def FormerSettings():
    """the former names of the settings: {class name: {former name: (root, current name)}}; the current name is
    the path from the root (simulationSettings, visualizationSettings), a name of the same structure if it has no
    dot, or None for a setting without a successor; also the expired ones, so that their error still names the
    successor (#3787)"""
    import structureModel as sm                                                     # noqa: PLC0415
    result = {}
    for definition in sm.StructureDefinitions():
        className = definition['className']
        topClass = sm.TopClassName(className)
        if topClass == '':
            continue
        root = topClass[0].lower() + topClass[1:]
        for member in definition['members']:
            if member.get('deprecated') is None:
                continue
            currentName = sm.Description(member)
            if currentName.split('.')[-1] in ['dummy', 'dummyBool']:
                currentName = None
            result.setdefault(className, {})[member['pythonName']] = (root, currentName)
        if className in result: #the path of the structure, if it is not reached from the root (a former structure)
            result[className]['_path'] = root if topClass == className else root + '.' + sm.ConvertClassName2member(className)
    return result


def SettingsModuleText():
    s = ('#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++\n'
         '# AUTO GENERATED FILE - DO NOT EDIT\n'
         '#\n'
         '# Details:  The former names of the simulation and visualization settings, generated from definitions/\n'
         '#           by tools/generators/typesEmitter.py: per structure class, the former name, its root and its\n'
         '#           current name - a path from the root, a name of the same structure (no dot), or None (no\n'
         '#           successor). The error of a setting name that a structure does not have names them.\n'
         '#\n'
         "# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'\n"
         '#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++\n'
         '\n'
         "__all__ = ['formerSettings']\n"
         '\n'
         '#structure class -> {former name: (root, current name)}\n'
         'formerSettings = {\n')
    for className, names in FormerSettings().items():
        s += '  ' + repr(className) + ': {\n'
        for formerName, value in names.items():
            s += '    ' + repr(formerName) + ': ' + repr(value) + ',\n'
        s += '  },\n'
    s += '}\n'
    return s


def WriteIfChanged(path, text, label):
    existing = io.open(path, encoding='utf8').read() if os.path.isfile(path) else ''
    if existing != text:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        io.open(path, 'w', encoding='utf8', newline='\n').write(text)
        print(label + ' written')
    else:
        print(label + ' unchanged')


def main(argv=None):
    parser = argparse.ArgumentParser(description='Emit python/exudyn/types/items.py and settings.py from definitions/.')
    parser.add_argument('--output', default=os.path.join(im.repositoryRoot, 'python', 'exudyn', 'types', 'items.py'))
    args = parser.parse_args(argv)
    WriteIfChanged(args.output, ModuleText(), 'types/items.py')
    WriteIfChanged(os.path.join(os.path.dirname(args.output), 'settings.py'), SettingsModuleText(), 'types/settings.py')
    return 0


if __name__ == '__main__':
    sys.exit(main())
