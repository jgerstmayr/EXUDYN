#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN maintainer tool
#
# Details:  Emits the C++ structure headers (SimulationSettings.h, VisualizationSettings.h, ...),
#           DictionariesGetSet.h and Pybind_modules.h from definitions/. Moved out of
#           src/pythonGenerator/pythonAutoGenerateSystemStructures.py. Reads the
#           members directly through the predicates of structureModel.py.
#
# Usage:    python tools/generators/structureHeaderEmitter.py
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2018-05-18 (created as pythonAutoGenerateSystemStructures.py), 2026-09-14 (emitter)
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import sys

toolsDirectory = os.path.dirname(os.path.abspath(__file__))
if toolsDirectory not in sys.path:
    sys.path.insert(0, toolsDirectory)

import copy                                                             # noqa: E402

from structureModel import *                                            # noqa: E402,F403
import typeModel as tm                                                  # noqa: E402



#the Py access functions that a hand-written parent class declares virtual, by parent class (#2967)
overriddenPyAccess = {'MainSolverBase': ['InitializedSystemSizes']}

def CppPath(path):
    """a path of Python member names with the C++ names of the members: a member whose C++ name differs - explicit,
    a keyword of C++, is explicitSettings (#2813) - is written with it"""
    cppNames = {}
    for definition in StructureDefinitions():
        for member in definition['members']:
            if member.get('cplusplusName') and '.' not in member['cplusplusName']:
                cppNames[member['pythonName']] = member['cplusplusName']
    return '.'.join(cppNames.get(name, name) for name in path.split('.'))



#scalar types written through EPyUtils::FromPython: None and item
#indices raise as for items; the U.../P... forms carry their range check
scalarRangeForms = {'bool': None, 'float': None, 'Real': None, 'Index': None, 'Int': None,
                    'UReal': 'nonNegative', 'UFloat': 'nonNegative', 'UInt': 'nonNegative',
                    'PReal': 'positive', 'PFloat': 'positive', 'PInt': 'positive'}


#further member types with a FromPython overload and a context; vectors and index
#arrays are returned as lists through EPyUtils::ToPythonMember
convertedMemberTypes = list(scalarRangeForms) + ['String', 'FileName', 'Float2', 'Float3', 'Float4', 'Index2', 'ArrayIndex', 'MatrixI', 'IndexMap',
                                                 'LinearSolverType', 'DynamicSolverType', 'OutputVariableType',
                                                 'ItemType', 'CrossSectionType']
listMemberTypes = ['Float2', 'Float3', 'Float4', 'Index2', 'ArrayIndex', 'MatrixI']


def RangeArgument(typeName):
    rangeForm = scalarRangeForms.get(typeName, None)
    return '' if rangeForm is None else 'EPyUtils::RangeCheck::' + rangeForm + ', '


def IsDirectScalar(parameter):
    """a converted data member of the structure itself (not linked, not deprecated): its attribute
    access is bound with EPyUtils::MemberGetter/MemberSetter, without Get/Set functions in the header"""
    return (parameter['type'] in convertedMemberTypes and not IsLinked(parameter)
            and parameter['cplusplusName'].find('.') == -1 and not IsDeprecatedParameter(parameter))


#************************************************
def MemberDefaultLines(parameter):
    """the C++ assignments that give ONE sub-structure member its own starting values

    The values in memberDefaults are written as the sub-member's defaultValue would be, so the
    sub-structure's definition is looked up to know the sub-member's type - a String is the one
    that has to be quoted, exactly as the ordinary defaults are.
    """
    memberDefaults = MemberDefaults(parameter)
    if memberDefaults == {}:
        return []
    subDefinition = StructureDefinitionByName(parameter['type'])
    if subDefinition is None:
        raise ValueError('memberDefaults on ' + str(parameter['pythonName'])
                         + ': its type ' + str(parameter['type']) + ' is not a structure')
    subMembers = {member['pythonName']: member for member in subDefinition['members']}
    lines = []
    for name in memberDefaults:              #the order of the definition file is the order here
        if name not in subMembers:
            raise ValueError('memberDefaults on ' + str(parameter['pythonName']) + ': '
                             + str(parameter['type']) + ' has no member ' + str(name))
        subMember = subMembers[name]
        valueString = DefaultCpp(dict(subMember, defaultValue=memberDefaults[name]))
        if subMember['type'] in ['String', 'FileName']:
            valueString = '"' + valueString + '"'
        lines.append(parameter['cplusplusName'] + '.' + subMember['cplusplusName']
                     + ' = ' + valueString + ';')
    return lines


#************************************************
def CopyOperations(parseInfo, parameterListSorted):
    """copy constructor and assignment of the TOP settings class (#2603)

    The implicit ones copy the backlink of every sub-structure as well, so the copy would point
    at the original and a deprecated member of the copy would write into the original's
    replacement. Copying the members and then calling Init(this) is what makes a copy a copy.
    """
    className = Header(parseInfo, 'class')
    members = [parameter['cplusplusName'] for parameter in parameterListSorted
               if IsVariable(parameter) and not IsDeclarationOnly(parameter)
               and not (IsDeprecatedParameter(parameter) and not IsStructureParameter(parameter))] #a forwarding name is not stored
    assignments = ''.join('      ' + name + ' = other.' + name + ';\n' for name in members)
    return ('  //! AUTO: copy constructor: a copy links ITSELF, not the original (#2603)\n'
            + '  ' + className + '(const ' + className + '& other)\n'
            + '  {\n' + assignments.replace('      ', '    ') + '    Init(this);\n  }\n'
            + '  //! AUTO: copy assignment, for the same reason\n'
            + '  ' + className + '& operator=(const ' + className + '& other)\n'
            + '  {\n    if (this != &other)\n    {\n' + assignments
            + '      Init(this);\n    }\n    return *this;\n  }\n')


#************************************************
#create the C++ header text of one structure
#the settings whose SetDictionary takes a dictionary of an earlier Exudyn, or with only some keys (#2813, RG12.34.7)
forwardingRoots = ['SimulationSettings', 'VisualizationSettings']


def RenamedSettings(rootClassName):
    """[(old path, new path)] of a settings tree: every deprecated member, under the path of the structure it belongs
    to - also in a deprecated structure such as solutionSettings -, and the place its description names: a path with
    a dot from the top of the tree, a name without one in the same structure"""
    definitions = dict((definition['className'], definition) for definition in StructureDefinitions())
    renames = []
    def Walk(className, prefix):
        for member in definitions[className]['members']:
            typeName = str(member.get('type', ''))
            if typeName in definitions:
                Walk(typeName, prefix + member['pythonName'] + '.')
            elif member.get('deprecated') is not None:
                target = member['description'].strip()
                renames.append((prefix + member['pythonName'], target if '.' in target else prefix + target))
    Walk(rootClassName, '')
    return renames


#the helper that forwards a settings dictionary, written once into DictionariesGetSet.h (#2813)
forwardSettingsHelper = r'''
//! AUTO: a settings dictionary written onto the current settings (#2813): a key that is not given keeps its current value,
//! a key of an earlier Exudyn - a renamed or moved setting, renames is [(old path, new path)] - goes to its new place,
//! and a key that is neither is ignored, as SetDictionary always did; a dict is walked into, except where the current
//! settings have a value that is a dict (an IndexMap, #3633), which is set as a whole
inline py::dict ForwardSettingsDictionary(const py::dict& current, const py::dict& given,
    const std::vector<std::pair<std::string, std::string>>& renames)
{
    py::dict result = py::module_::import("copy").attr("deepcopy")(current);
    std::map<std::string, std::string> renameMap(renames.begin(), renames.end());
    auto SetPath = [&result](const std::string& path, const py::handle& value)
    {
        py::dict level = result;
        size_t start = 0;
        size_t dot = path.find('.');
        while (dot != std::string::npos)
        {
            std::string key = path.substr(start, dot - start);
            if (!level.contains(key) || !py::isinstance<py::dict>(level[key.c_str()])) { return; }
            level = py::cast<py::dict>(level[key.c_str()]);
            start = dot + 1;
            dot = path.find('.', start);
        }
        std::string key = path.substr(start);
        if (level.contains(key)) { level[key.c_str()] = value; }
    };
    auto IsDictValue = [&result](const std::string& path) //a setting whose value is a dict; a structure is a dict of named members, never empty
    {
        py::object level = result;
        size_t start = 0;
        while (true)
        {
            size_t dot = path.find('.', start);
            std::string key = path.substr(start, dot == std::string::npos ? std::string::npos : dot - start);
            if (!py::isinstance<py::dict>(level) || !py::cast<py::dict>(level).contains(key)) { return false; }
            level = py::cast<py::dict>(level)[key.c_str()];
            if (dot == std::string::npos) { break; }
            start = dot + 1;
        }
        if (!py::isinstance<py::dict>(level)) { return false; }
        if (py::len(level) == 0) { return true; }
        for (auto item : py::cast<py::dict>(level)) { return !py::isinstance<py::str>(item.first); }
        return false;
    };
    std::function<void(const py::dict&, const std::string&)> Walk = [&](const py::dict& level, const std::string& prefix)
    {
        for (auto item : level)
        {
            std::string path = prefix + py::cast<std::string>(item.first);
            auto rename = renameMap.find(path);
            if (rename != renameMap.end()) { SetPath(rename->second, item.second); }
            else if (py::isinstance<py::dict>(item.second) && !IsDictValue(path)) { Walk(py::cast<py::dict>(item.second), path + "."); }
            else { SetPath(path, item.second); }
        }
    };
    Walk(given, "");
    return result;
}

'''


def StructureCppHeader(parseInfo):
    """returns [header text, dictionary get/set text, implementation text]; parseInfo is the
    structure definition of definitions/"""
    parameterList = parseInfo['members']
    dateStr = GetDateStr()
    yearStr = dateStr.split('-')[0]
    cppText = Header(parseInfo, 'cppText') #.replace('\\n','\n') #this is the string for latex documentation
    sGetSetDictionarys = '' #goes into separate file

    #create name for #ifdef macro to include header files only once:
    sHeaderOnce = Header(parseInfo, 'writeFile').split('.')[0]

    #************************************
    #header
    s='' #generate a string for the output file
    #s+='//automatically generated file (pythonAutoGenerateInterfaces.py)\n'
    s+='/** ***********************************************************************************************\n'
    s+='* @class        '+Header(parseInfo, 'class')+'\n'
    s+='* @brief        '+Str2Doxygen(Header(parseInfo, 'classDescription'))+'\n'
    s+='*\n'
    s+='* @author       AUTO: Gerstmayr Johannes\n'
    s+='* @date         AUTO: 2019-07-01 (generated)\n'
    s+='* @date         AUTO: '+ dateStr+' (last modfied)\n'
    s+='*\n'
    s+='* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.\n'
    s+='* @note         Bug reports, support and further information:\n'
    s+='                - email: johannes.gerstmayr@uibk.ac.at\n'
    s+='                - weblink: missing\n'
    s+='                \n'
    s+='************************************************************************************************ **/\n'

    #include header files only once:    
    if Header(parseInfo, 'appendToFile') != 'True':
#        s+='#ifdef _MSC_VER\n'
#        s+='#pragma once\n'
#        s+='#endif\n'
        s+='\n'
        s+='#ifndef '+sHeaderOnce.upper()+'__H\n'
        s+='#define '+sHeaderOnce.upper()+'__H\n'
        s+='\n'
    
        s+='#include <ostream>\n'
        s+='\n'
        s+='#include "Utilities/ReleaseAssert.h"\n'
        s+='#include "Utilities/BasicDefinitions.h"\n'
        s+='#include "Main/OutputVariable.h"\n'
        s+='#include "Linalg/BasicLinalg.h"\n' #for std::array conversion
        s+='\n'

    if cppText != '':
        s += cppText
        s += '\n'

    classInitBackLink = ClassHasBackLink(Header(parseInfo, 'class'))
    classHasBackLink = ClassHasBackLink(Header(parseInfo, 'class')) and HasTopClass(Header(parseInfo, 'class'))

    implementationGetSetStr = '' #implementations that come in the end
    parameterListSorted = SortedParameters(parameterList)

    #************************************
    #class definition:
    strParentClass = ''
    constructorParentClass = ''
    if len(Header(parseInfo, 'parentClass')) != 0:
        strParentClass = ': public ' + Header(parseInfo, 'parentClass')
        constructorParentClass = ': '+Header(parseInfo, 'parentClass')+'()'
    s+='class ' + Header(parseInfo, 'class') + strParentClass + ' // AUTO: \n'
    s+='{\n'


    #************************************
    #member variables:
    sPublic = ''
    sPrivate = ''
    sProtected = ''
    for parameter in parameterListSorted:

        if ((IsVariable(parameter)) and 
            (not IsLinked(parameter)) and 
            (parameter['cplusplusName'].find('.') == -1) and 
            (not IsDeprecatedParameter(parameter) or IsStructureParameter(parameter)) ): #only if it is a member variable, but not linked
            typeStr = tm.Render(parameter['type'], 'cppStorage', 'structures')
            temp = '  ' + typeStr + ' ' + parameter['cplusplusName']+ ';'
            nChar = len(temp)
            alignment = 50
            insertSpaces = ''
            if nChar < alignment:
                insertSpaces = ' '*(alignment-nChar)
            temp += insertSpaces + '//!< AUTO: ' + tm.ConstraintNote(parameter['type']) + Str2Doxygen(ParameterDescription(parameter)) + '\n'

            if (FromParent(parameter)): #make variable private ==> no direct access via C++ or python!
                sPrivate += temp
            else:
                if (HasFlag(parameter, 'P')): #pybind of member variables in this case done via public member variable
                    sPublic += temp
                else:
                    sProtected += temp

    if classHasBackLink:
        #print('class with backlink:',Header(parseInfo, 'class'))
        sPrivate += '  ' + TopClassName(Header(parseInfo, 'class')) + '* backlink; //!< AUTO: backlink for global access of structure\n'

    if (sPublic !='' or sProtected !=''):
        s+='public: // AUTO: \n'
        s+=sPublic #public member variables
        s+=sProtected #protected member variables
        s+='\n'
#    if (sProtected !=''):
#        s+='protected: // AUTO: \n'
#        s+=sProtected #protected member variables
#        s+='\n'
    if (sPrivate !=''):
        s+='private: // AUTO: \n'
        s+=sPrivate #private member variables
        s+='\n'
            
    s+='\npublic: // AUTO: \n' #for member functions ...
    #************************************
    #count number of default parameters
    cntDefaultParameters = 0
    for parameter in parameterList:
        if (IsVariable(parameter)): #only if it is a member variable
            strDefault = DefaultCpp(parameter)
            if len(strDefault): 
                cntDefaultParameters += 1

    #constructor with default initialization:
    if classInitBackLink or cntDefaultParameters or len(Header(parseInfo, 'addConstructor')) != 0:
        s+='  //! AUTO: default constructor with parameter initialization\n'
        s+='  '+Header(parseInfo, 'class')+'()'+constructorParentClass+'\n'
        s+='  {\n'
        if classHasBackLink:
            #print('has backlink:',Header(parseInfo, 'class'))
            s+='    '+'backlink=nullptr;\n'

    
        for parameter in parameterListSorted:
            if (IsVariable(parameter)) and not IsDeprecatedParameter(parameter): #only if it is a member variable
                strDefault = DefaultCpp(parameter)
                if len(strDefault): #only add initialization if default value exists
                    if parameter['type'] == 'String' or parameter['type'] == 'FileName':
                        strDefault = '"' + strDefault + '"'
                    s+='    ' + parameter['cplusplusName'] + ' = ' + strDefault + ';\n'
        for parameter in parameterListSorted:
            #a sub-structure that starts from other values than its own defaults
            #; these values used to be set in C++ constructors
            #elsewhere, where neither the documentation nor the settings dialog could see them
            for line in MemberDefaultLines(parameter):
                s += '    ' + line + chr(10)
        if classInitBackLink and not classHasBackLink:
            #THE TOP CLASS LINKS ITSELF (#2603): Init was called in
            #exactly one place, for the settings of a SystemContainer, so a VisualizationSettings
            #that Python constructs had every backlink at nullptr and the first deprecated member
            #- all 93 of them forward through the backlink - dereferenced it: a segfault from two
            #lines of Python
            s+='    Init(this);\n'
        s+=Header(parseInfo, 'addConstructor').replace('\\n','\n')
        s+='  };\n'
        if classInitBackLink and not classHasBackLink:
            s+=CopyOperations(parseInfo, parameterListSorted)

    #++++++++++++
    #add initializatio nof backlink
    if classInitBackLink:
        s += '  void Init('+TopClassName(Header(parseInfo, 'class')) + '* backlinkInit) //!< AUTO: called from parent structure\n'
        s += '  {\n'
        if classHasBackLink: #not for top class itself
            s += '    backlink = backlinkInit;\n'
        for parameter in parameterListSorted:
            if IsStructureParameter(parameter):# and not IsDeprecatedParameter(parameter):
                s+='    ' + parameter['cplusplusName'] + '.Init(backlinkInit);\n'
        s += '  }\n'
    #++++++++++++

    s+='\n  // AUTO: access functions\n'

    #GetClone() function: #2020-01-03: not used any more
#    s+='  //! AUTO: clone object; specifically for copying instances of derived class, for automatic memory management e.g. in ObjectContainer\n'
#    s+='  virtual ' + Header(parseInfo, 'class') + '* GetClone() const { return new '+Header(parseInfo, 'class')+'(*this); }\n'
#    s+='  \n'
    sDictGet = ''
    sDictGet += '//! AUTO: read access to structure; converting into dictionary\n'
    sDictGet += 'inline py::dict GetDictionaryWithTypeInfo(const ' + Header(parseInfo, 'class') + '& data) {\n'
    sDictGet += '    auto structureDict = py::dict();\n'
    sDictGet += '    auto d = py::dict(); //local dict\n'
    #WHAT THE STRUCTURE IS, not what one of its values is: the settings dialog shows this
    #when the mouse is over a folder, where it had nothing to show at all (#2615).
    #'structureDescription' is reserved like 'itemIdentifier' below.
    classDescriptionStr = (str(Header(parseInfo, 'classDescription'))
                           .replace('\\_', '_')
                           .replace('\\', '\\\\')
                           .replace('$', '').replace('"', "'"))
    sDictGet += '    structureDict["structureDescription"] = "' + classDescriptionStr + '";\n'

    sDictGetPure = ''
    sDictGetPure += '//! AUTO: read access to structure; converting into dictionary without type info\n'
    sDictGetPure += 'inline py::dict GetDictionary(const ' + Header(parseInfo, 'class') + '& data) {\n'
    sDictGetPure += '    auto structureDict = py::dict();\n'

    sDictSet = ''
    sDictSet += '//! AUTO: write access to data structure; converting dictionary d into structure\n'
    if Header(parseInfo, 'class') in forwardingRoots:
        #a dictionary of an earlier Exudyn, or with only some keys, onto the current values (#2813)
        sDictSet += 'inline void SetDictionary(' + Header(parseInfo, 'class') + '& data, const py::dict& dGiven) {\n'
        sDictSet += '    py::dict d = ForwardSettingsDictionary(GetDictionary(data), dGiven, {\n'
        sDictSet += ''.join('        {"' + old + '", "' + new + '"},\n' for (old, new) in RenamedSettings(Header(parseInfo, 'class')))
        sDictSet += '        });\n'
    else:
        sDictSet += 'inline void SetDictionary(' + Header(parseInfo, 'class') + '& data, const py::dict& d) {\n'
    
    #************************************
    #access functions and dictionaries for visualization dialog ...:
    
    if (Header(parseInfo, 'class') == 'VisualizationSettings'):
        parameterListSorted2 = copy.deepcopy(parameterList) #unsorted, sorting as in definition file
    else:
        parameterListSorted2 = copy.deepcopy(parameterListSorted) 
        
        
    for parameter in parameterListSorted2:
        if (IsVariable(parameter)): #only if it is a member variable
            ISP = bool(IsStructureParameter(parameter))
            IDP = bool(IsDeprecatedParameter(parameter))
            IDPNS = bool(IsDeprecatedParameter(parameter)) and not ISP #IDP but not structure

            lineBreakIDP = ''
            deprecationWarning = ''
            if IDPNS:
                lineBreakIDP = '\n    '
                #a real Python DeprecationWarning, not a printed line (#2522): the user can filter
                #it, promote it with -W error::DeprecationWarning, and
                #sees it once per source location instead of on every read of the setting
                #source and name for exudyn.special.deprecations and exudyn.diagnostics.deprecation (#2804, #2806, #3638)
                topClass = TopClassName(Header(parseInfo, 'class')) or Header(parseInfo, 'class')
                isTopClass = (TopClassName(Header(parseInfo, 'class')) == Header(parseInfo, 'class'))
                deprecatedPath = ('' if isTopClass else ConvertClassName2member(Header(parseInfo, 'class'))+'.')+parameter['pythonName']
                deprecationWarning = ('PyDeprecated("' + topClass[0].lower() + topClass[1:] + '", "' + deprecatedPath + '", "'
                                      + topClass + ' parameter ' + deprecatedPath)
                newName = Description(parameter) #a rename in the same structure is named with its structure (#2588)
                if DeprecatedForwardsInStructure(parameter):
                    newName = ConvertClassName2member(Header(parseInfo, 'class')) + '.' + newName
                if Description(parameter).split('.')[-1] in ['dummy', 'dummyBool']: #a setting without a successor (#2897, #3205)
                    deprecationWarning += ' is deprecated and has no effect!");'+lineBreakIDP
                else:
                    deprecationWarning += ' is deprecated! use '+newName+' instead!");'+lineBreakIDP
                #and it must not dereference a backlink that was never set (#2603): a
                #standalone sub-structure has none, and a segfault is not a diagnosis; a rename
                #in the same structure needs no backlink (#2588)
                if not DeprecatedForwardsInStructure(parameter) and not isTopClass: #the top structure is its own target
                    deprecationWarning += ('if (backlink == nullptr) { CHECKandTHROWstring("'
                        + ConvertClassName2member(Header(parseInfo, 'class')) + '.'
                        + parameter['pythonName'] + ' is deprecated and forwards to '
                        + Description(parameter) + ', which needs the settings structure it belongs'
                        ' to; this one was constructed on its own and is not linked"); }'
                        + lineBreakIDP)
                (version, expDate) = DParameter2VersionExpiration(parameter)
                if expDate <= yearStr:
                    print('parameter outdated '+expDate+':', Header(parseInfo, 'class')+'::'+parameter['cplusplusName'])
                    continue #not included any more with backlinks!
                
                
            origType = parameter['type']
            typeStr = tm.Render(parameter['type'], 'cppStorage', 'structures')
            paramStr = parameter['cplusplusName']
            paramAccessStr = paramStr if not IDPNS else 'backlink->'+CppPath(Description(parameter))
            if IDPNS and (DeprecatedForwardsInStructure(parameter) or TopClassName(Header(parseInfo, 'class')) == Header(parseInfo, 'class')):
                paramAccessStr = CppPath(Description(parameter)) #a rename in the same structure (#2588), or a path from the top structure in it (#2813)

            paramStrPure = parameter['cplusplusName'] #without 'cSolver.'
            if (paramStrPure.find('.') != -1): #for linked class; mainly solver
                paramStrPure = parameter['pythonName']

            functionStr = paramStrPure #Get/Set function name follows old name, not new parameter
            
            if IDPNS:
                paramStrPure = paramAccessStr.split('.')[-1]

            c = functionStr[0]
            functionStr = c.upper()+functionStr[1:]
            refChar = '&' #use only '&' in read access, if it is no pointer; 
            if typeStr[len(typeStr)-1] == '*':
                refChar = ''

            accessWritten = False

            typeWithRangeCheck = IsTypeWithRangeCheck(origType) and not IsDirectScalar(parameter)
            typeWithGetSetFunction = IsTypeWithSetGetFunction(origType) or IDPNS
            
            getFunction = [] #return type, function decl, impl
            setFunction = [] #return type, function decl, impl
                
            typeCastStr = tm.Render(parameter['type'], 'cppExchange', 'structures')
            if (((typeCastStr.find('std::vector') != -1 or typeCastStr.find('std::array') != -1) and not IsDirectScalar(parameter) and 
                 typeCastStr.find('std::ofstream') == -1 and typeCastStr.find('ExuFile::BinaryFileSettings') == -1) or 
                typeWithRangeCheck or typeWithGetSetFunction or
                (not IsLinked(parameter)  and parameter['cplusplusName'].find('.') != -1)): #then it must get a set/get function!
                accessWritten = True
                
                paramSetStr = paramStrPure + 'Init'
                if typeWithRangeCheck:
                    paramSetStr  = 'EXUstd::GetSafely'+origType+'('+paramSetStr+',"'+paramStrPure+'")'
                
                #print(paramAccessStr + ':' + typeStr + ' gets a setter function')
                s+='  //! AUTO: Set function (needed in pybind) for: ' + Str2Doxygen(ParameterDescription(parameter)) + '\n'
                setFunction.append('void ')
                getReturnStr = typeCastStr
                
                #a parent class that declares the access functions virtual: they override it (#2967)
                strOverride = 'override ' if functionStr in overriddenPyAccess.get(Header(parseInfo, 'parentClass'), []) else ''
                if not typeWithGetSetFunction:
                    setFunction.append('PySet' + functionStr + '(const ' + typeCastStr + refChar + ' ' + paramStrPure + 'Init) ' + strOverride)
                    setFunction.append('{ '+paramAccessStr + ' = ' + paramSetStr + '; }\n')
                else:
                    paramInitStr = paramAccessStr+ '= '+'(const ' + typeStr+ '&)' + paramStrPure + 'Init'
                    #in this case, we need special typecast
                    if (typeStr == 'Matrix3D' or 
                        typeStr == 'Matrix6D'): #in linux casting from std::array<std::array<Real,...>> gives segmentation fault (overrides strangely)
                        
                        typeCastStr = 'py::object'
                        matDim = 3
                        if typeStr == 'Matrix6D':
                            matDim = 6
                        paramInitStr = 'EPyUtils::FromPython<Real, '+str(matDim)+', '+str(matDim)+'>('+paramStrPure+'Init, '+ paramStrPure+')'

                    setFunction.append('PySet' + functionStr + '(const ' + typeCastStr + refChar + ' ' + paramStrPure + 'Init) ')
                    setFunction.append('{ ' + lineBreakIDP + deprecationWarning + paramInitStr+'; '+lineBreakIDP+'}\n')
                        
                    if typeStr == 'Matrix3D' or typeStr == 'Matrix6D': #Matrix type (Matrix3D, ...)
                        getReturnStr = 'py::array_t<Real>' #this makes a numpy array instead of list of lists!
                        typeCastStr = 'EPyUtils::ToPython'

                
                s+= '  '+setFunction[0] + setFunction[1] + setFunction[2]*(1-IDPNS) + ';\n'*IDPNS #spaces/linebreaks included
                s+='  //! AUTO: Read (Copy) access to: ' + Str2Doxygen(ParameterDescription(parameter)) + '\n'

                getFunction.append(getReturnStr + ' ')
                getFunction.append('PyGet' + functionStr + '() const ' + strOverride)
                getFunction.append('{ '+lineBreakIDP+deprecationWarning+'return ' + typeCastStr + '('+ paramAccessStr + '); '+lineBreakIDP+'}\n')
                s+= '  '+getFunction[0] + getFunction[1] + getFunction[2]*(1-IDPNS)+';\n'*IDPNS #spaces/linebreaks included

            if accessWritten:
                s+= '\n'
            
            if IDPNS:
                implementationGetSetStr += '\n'
                cn = Header(parseInfo, 'class')
                implementationGetSetStr += 'inline ' + setFunction[0] + cn + '::'+setFunction[1] + setFunction[2]
                implementationGetSetStr += 'inline ' + getFunction[0] + cn + '::'+getFunction[1] + getFunction[2]
                # print('implementationGetSetStr:',implementationGetSetStr)
            
            #++++++++++++++++++++++++++++++++++++++++++++++++++++++
            #read/write dictionary from hierarchical structure
            if HasFlag(parameter, 'P') and not HasFlag(parameter, 'D'):

                if parameter['pythonName'] == 'itemIdentifier':
                    print("ERROR: pythonName may not be called 'itemIdentifier'") #this term needs to be reserved, as this is the key for a value object
                if parameter['pythonName'] == 'structureDescription':
                    print("ERROR: pythonName may not be called 'structureDescription'")  #reserved for the description of the structure itself (#2615)
                #check if substructure (folder)
                if IsStructureParameter(parameter):
                    if not IsDeprecatedParameter(parameter):
                        sDictGet += '    structureDict["' + parameter['pythonName'] + '"] = GetDictionaryWithTypeInfo(data.' + parameter['cplusplusName'] + ');\n'
                        sDictGetPure += '    structureDict["' + parameter['pythonName'] + '"] = GetDictionary(data.' + parameter['cplusplusName'] + ');\n'
                        sDictSet+= '    SetDictionary(data.' + parameter['cplusplusName'] + ', py::cast<py::dict>(d["' + parameter['pythonName']  + '"]));\n'
                else: #parameter
                    cValueStr = parameter['cplusplusName'];
                    #cSetStr = parameter['cplusplusName'];
                    if accessWritten: #means that a conversion is necessary
                        cValueStr = 'PyGet' + functionStr + '()'

                    #convert type:
                    pType = tm.Render(parameter['type'], 'dictType', 'structures')
                    #convert size
                    pSize = Size(parameter)
                    if pSize.find('x') != -1: #e.g., 3x3, also 2x2x2 would be possible
                        v = pSize.split('x')
                        if len(v) != 2:
                            print("ERROR: only 2D arrays allowed")
                            
                        pSize = ''
                        sep = ''
                        for item in v:
                            pSize += sep
                            pSize += item
                            sep = ','
                        #print(pSize)

                    if pSize == '':
                        pSize = '{1}' #dicts always have size
                    else: 
                        pSize = '{'+pSize+'}'
                        
                    descrStr = ParameterDescription(parameter).replace("\\_","_").replace("\\","\\\\").replace('$','')
                    typeCastStr = tm.Render(parameter['type'], 'cppExchange', 'structures')
                    
                    if parameter['type'] != 'KeyPressUserFunction' and not IsDeprecatedParameter(parameter): #this would not work for editing dictionary
                        #get functions:
                        sDictGet += '    d = py::dict(); //reset local dict\n'
                        sDictGet += '    d["itemIdentifier"] = std::string(""); //identifier for item\n'
                        valueStr = 'data.' + cValueStr
                        if IsDirectScalar(parameter) and parameter['type'] in listMemberTypes: #lists, as the attribute
                            valueStr = 'EPyUtils::ToPythonMember(data.' + parameter['cplusplusName'] + ')'
                        sDictGet += '    d["value"] = ' + valueStr + ';\n'
                        sDictGet += '    d["type"] = "' + pType + '";\n'
                        sDictGet += '    d["size"] = std::vector<int>' + pSize + ';\n' #only used for vectors/matrices (e.g. '3') and matrices (e.g. '3x3')
                        sDictGet += '    d["description"] = "' + descrStr + '";\n'
                        sDictGet += '    structureDict["' + parameter['pythonName'] + '"] = d;\n' #keyName used to identify the object
                        sDictGet += '\n'

                        sDictGetPure += '    structureDict["' + parameter['pythonName'] + '"] = '
                        sDictGetPure += valueStr + ';\n'
                        
                        #set functions:
                        if parameter['type'] in convertedMemberTypes: #the same conversion and checks as the attribute
                            sDictSet += ('    EPyUtils::FromPython(d["' + parameter['pythonName'] + '"], data.' + parameter['cplusplusName'] + ', '
                                         + RangeArgument(parameter['type']) + '"' + Header(parseInfo, 'class') + '.' + parameter['pythonName'] + '");\n')
                        else:
                            sDictSet += '    data.' + parameter['cplusplusName'] + ' = py::cast<' + typeCastStr + '>(d["' + parameter['pythonName']  + '"]);\n'
                        
            #++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
    
        else: # linked variable
            if not IsLinked(parameter):
                strVirtual = ''
                strOverride = ''
                if (IsVirtualFunction(parameter)):
                    strVirtual = 'virtual '
                    strOverride = ' override'
                
                typeStr = tm.Render(parameter['type'], 'cppStorage', 'structures')
                functionStr = parameter['cplusplusName']
                argsStr = Args(parameter)
                strConst = ""
                if HasFlag(parameter, 'C'):
                    strConst = " const"
                
                strDef = ''            
                if IsDeclarationOnly(parameter):
                    strDef = ';'
                else:
                    strDef = ' {\n    ' + DefaultCpp(parameter) + '\n  }\n' #defaultValue is the function body
    
                s+='  //! AUTO: ' + Str2Doxygen(Description(parameter)) + '\n'
                s+='  '+strVirtual + typeStr + ' '
                s+=functionStr + '(' + argsStr + ')' + strConst + strOverride + strDef + '\n'
    
        
    sDictGet += '    return structureDict;\n'
    sDictGet += '}\n\n'
    sDictGetPure += '    return structureDict;\n'
    sDictGetPure += '}\n\n'
    sDictSet += '}\n\n'

        
    if ClassHasGetSetDictionary(Header(parseInfo, 'class')):
        sGetSetDictionarys += sDictGet
        sGetSetDictionarys += sDictGetPure
        sGetSetDictionarys += sDictSet
        #s += '  //! AUTO: read access to structure; converting into dictionary\n'
        #s += '  py::dict GetDictionaryWithTypeInfo() const;\n' #don't do that as we do not want to add pybind to settings files!

    #************************************
    #ostream operator:
#    s+=('  friend std::ostream& operator<<(std::ostream& os, const ' + 
#       Header(parseInfo, 'class') + '& object);\n')

    s+='  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)\n'
    #a structure with a parent class overrides its Print (#2967)
    s+='  virtual void Print(std::ostream& os) const' + ' override'*(len(Header(parseInfo, 'parentClass')) != 0) + '\n'
    s+='  {\n'
    s+='    os << "' + Header(parseInfo, 'class') + '" << ":\\n";\n'
    if len(Header(parseInfo, 'parentClass')) != 0:
        s+='    ' + Header(parseInfo, 'parentClass') + '::Print(os);\n'
    s+='    PrintMembers(os, "  ");\n'
    s+='  }\n\n'

    #the members, then the substructures with their members indented below their names (#4244)
    s+='  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name\n'
    s+='  void PrintMembers(std::ostream& os, const STDstring& indent) const\n'
    s+='  {\n'
    printable = []
    for parameter in parameterListSorted:
        if ((IsVariable(parameter)) and (not IsLinked(parameter)) and 
        (parameter['type']!='TemporaryComputationData') and (parameter['type']!='TemporaryComputationDataArray') and 
        (parameter['type'].find('std::ofstream')==-1) and #(parameter['type'].find('ExuFile::BinaryFileSettings')==-1) and 
        (parameter['type'].find('std::vector<Vector2D>')==-1) and (parameter['type'].find('CrossSectionType')==-1) and
        (parameter['type'].find('userFunction')==-1) and (parameter['type'].find('UserFunction')==-1) and
        not IsDeprecatedParameter(parameter)): #only if it is a member variable; some types not printable
            printable.append(parameter)
    for parameter in ([p for p in printable if not IsStructureParameter(p)] + [p for p in printable if IsStructureParameter(p)]):
            paramStr = parameter['cplusplusName']
            typeStr = tm.Render(parameter['type'], 'cppStorage', 'structures')
            refChar = ''
            preStr = ''
            postStr = ''
            if typeStr[len(typeStr)-1] == '*':
                refChar = '*' #print content of object, not the pointer address
            if parameter['type'] == 'OutputVariableType': #special case of enum, which is not printable
                preStr = 'GetOutputVariableTypeString('
                postStr= ')'
            if parameter['type'] == 'StdArray33F': #special case of 3x3 Matrix, which is not printable
                preStr = 'Matrix3DF('
                postStr= ')'

            if parameter['type'] == 'StdArray33F': #special case of 3x3 Matrix, which is not printable
                s += '#ifndef __APPLE__\n' #does not compile currently

            label = parameter['pythonName'] if paramStr.find('.') == -1 else paramStr #the Python name, also where the C++ one differs (#2813)
            if IsStructureParameter(parameter):
                s+='    os << indent << "' + label + ':\\n";\n'
                s+='    (' + refChar + paramStr + ').PrintMembers(os, indent + "  ");\n'
                continue
            if parameter['type'] == 'StdArray22F': #a 2x2 matrix, printed as Python writes it (#3251)
                value = refChar + paramStr
                s+=('    os << indent << "' + label + ' = [[" << ' + value + '[0][0] << ", " << ' + value + '[0][1] << "], [" << '
                    + value + '[1][0] << ", " << ' + value + '[1][1] << "]]\\n";\n')
                continue
            s+='    os << indent << "' + label + ' = " << ' + preStr + refChar + paramStr + postStr + ' << "\\n";\n'

            if parameter['type'] == 'StdArray33F': #special case of 3x3 Matrix, which is not printable
                s += '#endif\n' #does not compile currently
         
    s+='  }\n\n' # end PrintMembers

    if len(Header(parseInfo, 'parentClass')) == 0:
        s+=('  friend std::ostream& operator<<(std::ostream& os, const ' + Header(parseInfo, 'class') + '& object)\n')
        s+= '  {\n'
        s+= '    object.Print(os);\n'
        s+= '    return os;\n'
        s+= '  }\n\n' # end ostream operator
    
    s+='};\n\n\n' #class

    return [s, sGetSetDictionarys, implementationGetSetStr]

#**************************************************************************************
#create string containing the pybind11 headers/modules for a class
def CreatePybindHeaders(parseInfo):
    parameterList = parseInfo['members']
    #print ('Create Pybind11 includes')

    #remove some \ and other texts from strings written into pybind interface
    def CleanPyDocStrings(s):
        s = s.replace('{ODE2}','ODE2')
        s = s.replace('\\hac','')
        s = s.replace('\\','')
        return s
    
    pickleDictTemplate = """        .def(py::pickle(
            [](const {ClassName}& self) {
                return py::make_tuple(EPyUtils::GetDictionary(self));
            },
            [](const py::tuple& t) {
                CHECKandTHROW(t.size() == 1, "{ClassName}: loading data with pickle received invalid data structure!", ExudynValueError);
                {ClassName} self;
                EPyUtils::SetDictionary(self,py::cast<py::dict>(t[0]));
                return self;
            }))
"""

    spaces1 = '    '            #first level
    spaces2 = spaces1+'    '    #second level

    s = spaces1 + '//++++++++++++++++++++++++++++++++\n' #create empty string
    #************************************
    #class definition:
    parentClass = ''
    pythonClass = Header(parseInfo, 'class')
    if Header(parseInfo, 'pythonClass') != '':
        pythonClass = Header(parseInfo, 'pythonClass')
        #print('pythonClass=', pythonClass, ', cClass=', Header(parseInfo, 'class'))
        
        
#    if len(Header(parseInfo, 'parentClass')) != 0: #derived class does not work in pybind, if parent class is not defined!
#        parentClass = ', ' + Header(parseInfo, 'parentClass')
    s += spaces1 + 'py::class_<' + Header(parseInfo, 'class') + parentClass + '>(m, "' + pythonClass + '"'
    if addDocuClass:
        s += ', "'+pythonClass+' class"'
    s += ') // AUTO: \n'
    s += spaces2 + '.def(py::init<>())\n'

    #create sorted parameter list; distinguish between structures (cFlags have 'S') and values: adds 0/1 before name for sorting ...
    parameterListSorted=sorted(parameterList, 
                               key=lambda d: str(int(not IsStructureParameter(d)))+d['pythonName'].upper())
    if not sortStructures:
        parameterListSorted = parameterList 

    #************************************
    #member variables access:
    for parameter in parameterListSorted:
        if (IsVariable(parameter)) and (HasFlag(parameter, 'P')): #only if it is a member variable
            ISP = bool(IsStructureParameter(parameter))
            IDP = bool(IsDeprecatedParameter(parameter))

            typeCastStr = tm.Render(parameter['type'], 'cppExchange', 'structures')
            linkedClassStr = ''
            if (len(Header(parseInfo, 'linkedClass')) != 0):
                linkedClassStr = Header(parseInfo, 'linkedClass') + '.'

            if IsDirectScalar(parameter):
                memberStr = '&' + Header(parseInfo, 'class') + '::' + linkedClassStr + parameter['cplusplusName']
                s += (spaces2 + '.def_property("' + parameter['pythonName'] + '", EPyUtils::MemberGetter(' + memberStr + '), EPyUtils::MemberSetter('
                      + memberStr + ', ' + RangeArgument(parameter['type']) + '"' + Header(parseInfo, 'class') + '.' + parameter['pythonName'] + '")')
                if addDocuMember:
                    s += ', "' + CleanPyDocStrings(Description(parameter)) + '"'
                s += ')\n'
            elif ((typeCastStr.find('std::vector') == -1) and (typeCastStr.find('std::array') == -1) and 
            (not IsLinked(parameter)) and (parameter['cplusplusName'].find('.') == -1)
            and not IsTypeWithRangeCheck(parameter['type']) 
            and not (IsTypeWithSetGetFunction(parameter['type']) or (IDP and not ISP))): #then it has a set/get function! e.g. Int2, Int3, Float2, Float3, .... are array structures ==> must be converted
                s += spaces2 + '.def_readwrite("' + parameter['pythonName'] + '", &' + Header(parseInfo, 'class') + '::' + linkedClassStr + parameter['cplusplusName']
                if addDocuMember:
                    #s += ', "member: ' + parameter['pythonName'] + '"'
                    s += ', "' + CleanPyDocStrings(Description(parameter)) + '"'
                s += ')\n' #extend this to incorporate 'read only' and other flags
            else:
                sReturnValueProperty = '' #for structures that should also have write access
                #not needed: done automatically as reference access for such structures with get/set function
                # if IsLinked(parameter):
                #     sReturnValueProperty += ', py::return_value_policy::reference'
                #access with setter/getter functions and conversions to std::vector
                #functionName = parameter['cplusplusName']
                functionName = parameter['pythonName'] #for linked variables, this is easier to work with linking e.g. to cSolver
                functionName = functionName[0].upper()+functionName[1:]
                s += spaces2 + '.def_property("' + parameter['pythonName'] + '", '
                s += '&' + Header(parseInfo, 'class') + '::PyGet' + functionName + ', '
                if parameter['type'] != 'KeyPressUserFunction' or IsDeprecatedParameter(parameter):
                    s += '&' + Header(parseInfo, 'class') + '::PySet' + functionName + sReturnValueProperty 
                else:
                    #this is quite brute force, and needs to be adjusted in case ...
                    ind12 = ' '*12
                    s += '\n'+ind12+'[](VSettingsInteractive &self, py::object func) {\n'
                    #func.is_none() could be used to detect None as well
                    s += ind12+'  if (py::isinstance<py::int_>(func) && func.cast<int>() == 0) {\n'
                    s += ind12+'    self.PySetKeyPressUserFunction(nullptr); // Resets the function\n' #self.backlink->interactive.keyPressUserFunction
                    s += ind12+'    } else {\n'+ind12+'    self.PySetKeyPressUserFunction(func.cast<std::function<bool(int, int, int)>>());\n'
                    s += ind12+'  }\n'+ind12+'}'
                s += ')\n'
                #    .def_property("name", &Pet::getName, &Pet::setName)
                
    #s += '\n'
    s += spaces2 + '// AUTO: access functions for ' + Header(parseInfo, 'class') + '\n'
            
    for parameter in parameterListSorted:
        if (IsFunction(parameter)) and (HasFlag(parameter, 'P')): #only if it is a member function
            s += spaces2 + '.def("' + parameter['pythonName']
            s += '", &' + Header(parseInfo, 'class') + '::' + parameter['pythonName']
            if parameter['type'] != 'void': #check return_value_policy if not void
                if HasFlag(parameter, 'V'): #pass by value (copy)
                    s += ', py::return_value_policy::copy'
                else:
                    s += ', py::return_value_policy::reference' #extend this to incorporate 'read only' and other flags
            s += ', "' + RemoveLatexCommands(ParameterDescription(parameter)) + '"'
            if (HasFlag(parameter, 'G')): #add py::arg() in order that type completion shows args in python
                argStr = Args(parameter)
                if (argStr != ''):
                    argSplit = argStr.split(',') #split into list of args
                    for item in argSplit:
                        argName = item.split(' ')[-1] #last word in args is the name of the argument, e.g. in const MainSystem& mainSystem ==> mainSystem
                        defaultVal = ''

                        if item.find('=') != -1: #check if there is a default value
                            itemSplit = item.split('=')
                            argName = itemSplit[0].split(' ')[-1] #in left structure, there must be the argument name
                            #print(itemSplit)
                            defaultVal = ' = ' + itemSplit[1]
                        s += ', py::arg("' + argName + '")' + defaultVal
            s+=')\n' 
    
    s += spaces2 + '.def("__repr__", [](const ' + Header(parseInfo, 'class') + ' &item) { STDstring s = EXUstd::ToString(item); while (s.size() && s.back() == \'\\n\') { s.pop_back(); } return s; } ) //!< AUTO: add representation for object based on ostream operator\n'
    
    if Header(parseInfo, 'addDictionaryAccess') == 'True':
        s += spaces2 + '.def("GetDictionaryWithTypeInfo", [](const ' + Header(parseInfo, 'class') + ' &item) { return EPyUtils::GetDictionaryWithTypeInfo(item); }) //!< AUTO: add read as dictionary with type information access\n'
    if ClassHasGetSetDictionary(Header(parseInfo, 'class')):
        s += spaces2 + '.def("GetDictionary", [](const ' + Header(parseInfo, 'class') + ' &item) { return EPyUtils::GetDictionary(item); }) //!< AUTO: add read for dictionary access\n'
        s += spaces2 + '.def("SetDictionary", [](' + Header(parseInfo, 'class') + ' &item, const py::dict& d) { return EPyUtils::SetDictionary(item, d); }) //!< AUTO: add write from dictionary access\n'
        s += pickleDictTemplate.replace('{ClassName}', Header(parseInfo, 'class'))
#		.def("GetDictionary", [](const VisualizationSettings &item) { return EPyUtils::GetDictionaryWithTypeInfo(item); }) //!< AUTO: add representation for object based on ostream operator

    s += spaces2 + '; // AUTO: end of class definition!!!\n'
    s += '\n'

    s += spaces1 + '//++++++++++++++++++++++++++++++++\n' #end of pybind11 definition


    return s


def main():
    print('******************************')
    print('Autogenerate system structures')

    #create Python/pybind11 file
    directoryString = paths.autogeneratedDir
    #Pybind_modules.h with a capital P, which is how the file is tracked and how
    #src/Pymodules/Pybind_modules.cpp includes it. The lowercase spelling that stood here was
    #the same file on Windows and a DIFFERENT one on linux, where the header was therefore
    #never regenerated (#2647)
    pybindFile = directoryString+'Pybind_modules.h'
    getSetFile = directoryString+'DictionariesGetSet.h'
    stubFile  = paths.generatedDir+'stubSystemStructures.pyi'
    
    writeFilesDict = {} #this will be written finally, ignoring header section!


    writeFilesDict = {} #this will be written finally, ignoring header section!

    WriteFileDict(writeFilesDict, fileName=pybindFile, text=''+
                  '// AUTO:  ++++++++++++++++++++++\n'+
                  '// AUTO:  pybind11 module includes; generated by Johannes Gerstmayr\n'+
                  '// AUTO:  last modified = '+ GetDateStr() + '\n'+
                  '// AUTO:  ++++++++++++++++++++++\n\n', fileMode='w')
    

    


    WriteFileDict(writeFilesDict, fileName=getSetFile, text=''+
                  '// AUTO:  ++++++++++++++++++++++\n'+
                  '// AUTO:  Helper file for dictionaries get/set for system structures; generated by Johannes Gerstmayr\n'+
                  '// AUTO:  Generated by Johannes Gerstmayr\n'+
                  '// AUTO:  Used for SimulationSettings and VisualizationSettings\n'+
                  '// AUTO:  last modified = '+ GetDateStr() + '\n'+
                  '// AUTO:  ++++++++++++++++++++++\n\n'+
                  #++++++++++++++++++++
                  '  #ifndef DICTIONARIESGETSET__H\n'+
                  '  #define DICTIONARIESGETSET__H\n\n'+
                  #++++++++++++++++++++
                  '  #include "Linalg/BasicLinalg.h"\n'+
                  '  #include "Main/CSystem.h"\n'+
                  '  #include "Autogenerated/SimulationSettings.h"\n'+
                  '  #include "Autogenerated/VisualizationSettings.h"\n\n'+
                  '  #include <pybind11/pybind11.h>\n'+
                  '  #include <pybind11/stl.h>\n'+
                  '  #include <pybind11/stl_bind.h>\n'+
                  '  namespace py = pybind11;\n\n'+
                  '  #include <functional>\n  #include <map>\n\n'+
                  '  namespace EPyUtils {\n //add namespace for access to dictionaries\n' + forwardSettingsHelper
                  , fileMode='w')

    totalNumberOfLines = 0
    fileListHeaderOnce = [] #store all opened files, which get a "#endif " at the end for the #ifdef ... at the beginning
    globalImplementationGetSetStr = '' #implementation part added at end of each structure (visualization, etc.)

    for parseInfo in StructureDefinitions():
        [fileStr, getSetDict, implementationGetSetStr] = StructureCppHeader(parseInfo)
        globalImplementationGetSetStr += implementationGetSetStr
        strFileMode = 'w'

        if Header(parseInfo, 'appendToFile') == 'True':
            strFileMode = 'a'
        else:
            fileListHeaderOnce += [directoryString+Header(parseInfo, 'writeFile')]

        if not HasTopClass(Header(parseInfo, 'class')) and globalImplementationGetSetStr != '':
            fileStr += '\n\n//! implementation:\n'+globalImplementationGetSetStr
            globalImplementationGetSetStr = ''

        WriteFileDict(writeFilesDict, fileName=directoryString+Header(parseInfo, 'writeFile'), 
                      text=fileStr, fileMode=strFileMode)

        #++++++++++++++++++++++++++++++
        #write Python/pybind11 includes
        pybindStr = ''
        if Header(parseInfo, 'writePybindIncludes') == 'True':
            pybindStr = CreatePybindHeaders(parseInfo)
            WriteFileDict(writeFilesDict, fileName=pybindFile, text=pybindStr, fileMode='a')
            WriteFileDict(writeFilesDict, fileName=getSetFile, text=getSetDict, fileMode='a')

        totalNumberOfLines += CountLines(fileStr)+CountLines(pybindStr)+CountLines(getSetDict)

    for fileName in fileListHeaderOnce:
        WriteFileDict(writeFilesDict, fileName=fileName, 
                      text="\n#endif //#ifdef include once...\n", fileMode='a')

    WriteFileDict(writeFilesDict, fileName=getSetFile, text='} //namespace EPyUtils \n\n'+'\n#endif //#ifdef include once...\n',
                       fileMode='a')

    print('total number of lines generated =',totalNumberOfLines)

    totalNumberOfFilesChanged = 0

    #++++++++++++++++++++++++++++++++++++++++
    #now write files and check changes
    for fileName, text in writeFilesDict.items():
        totalNumberOfFilesChanged += int(WriteTextIfDifferent(fileName, text, True) )

    print('total number of files changed =', totalNumberOfFilesChanged)

    return 0


def WriteFileDict(writeFilesDict, fileName, text, fileMode='a'):
    if fileMode=='w' or (fileName not in writeFilesDict):
        writeFilesDict[fileName] = text
    else:
        writeFilesDict[fileName] += text



if __name__ == '__main__':
    sys.exit(main())
