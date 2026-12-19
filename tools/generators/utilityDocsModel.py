#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN maintainer tool
#
# Details:  The reader of the docstrings (and @docmeta/@extends decorators) of the utility modules
#           of python/exudyn/, and the text helpers shared by mainSystemExtensionDocsEmitter.py
#           and utilityDocsEmitter.py. Moved out of src/pythonGenerator/utilitiesDocuGenerator.py
#           ; reads docstrings instead of #** comments
#
# Usage:    import utilityDocsModel
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2020-06-09 (created as utilitiesDocuGenerator.py), 2026-09-14 (utilityDocsModel.py)
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import ast
import io
import re
import os
import sys

toolsDirectory = os.path.dirname(os.path.abspath(__file__))
if toolsDirectory not in sys.path:
    sys.path.insert(0, toolsDirectory)

import copy #for deep copies

import generatorPaths as paths                                                  # noqa: E402
from docstringText import FirstSentenceEnd                                      # noqa: E402
from autoGenerateHelper import RemoveIndentation, MarkdownLabelName, \
          DocStringGoogleFromPlainText                                          # noqa: E402

ADD_DOCSTRINGS = True

maxWarningsMutableArgs = 200 #warnings in case of list or dict default args (mutable args)
from autoGenerateHelper import MarkdownLabel, MarkdownHeading, LatexText2Markdown, \
                               KeywordExamplesMarkdown                             # noqa: E402
#list of functions for which mutable args have been checked:
mutableArgsFunctionsChecked = [
    'GenerateStraightLineANCFCable','GenerateStraightLineANCFCable2D','PointsAndSlopes2ANCFCable2D','GenerateCircularArcANCFCable2D', 'GenerateStraightBeam', #beams
    #FEM:
    'CreateReevingCurve', 'AddObjectFFRF','CMSObjectComputeNorm', 'AddObjectFFRFreducedOrderWithUserFunctions',
    'AddObjectFFRFreducedOrder', 'AddElasticSupportAtNode', 'CreateLinearFEMObjectGenericODE2', 
    'CreateNonlinearFEMObjectGenericODE2NGsolve', 'ComputeHurtyCraigBamptonModes',  
    #graphics:
    'Sphere','Line','Lines','Circle','Text','Cuboid','BrickXYZ','Brick','Cylinder','RigidLink','SolidOfRevolution',
    'Arrow','Basis','Frame','Quad','CheckerBoard','SolidExtrusion','FromPointsAndTrigs','FromSTLfileASCII',
    'FromSTLfile','Brick','Torus','Tube',
    #graphicsDataUtilities:
    'CirclePointsAndSegments', 'GraphicsDataRectangle', 'GraphicsDataOrthoCubeLines', 'AddEdgesAndSmoothenNormals',
    'BallBearingRings','InvoluteGear','ToothedRack',
    # 'GraphicsDataFromPointsAndTrigs', 
    # 'GraphicsDataLine', 'GraphicsDataCircle', 'GraphicsDataText', 'GraphicsDataRectangle', #4 x problems fixed using list()
    # 'GraphicsDataOrthoCubeLines', 'GraphicsDataOrthoCube', 'GraphicsDataOrthoCubePoint', 'GraphicsDataCube', #4 x problems fixed using list()
    # 'GraphicsDataSphere', 'GraphicsDataCylinder', 'GraphicsDataRigidLink', 'GraphicsDataFromSTLfileTxt', #4 x problems fixed using list()
    # 'GraphicsDataCheckerBoard', 'GraphicsDataArrow', 'GraphicsDataBasis', 'GraphicsDataFrame', #ok
    # 'GraphicsDataFromSTLfile', 'GraphicsDataSolidExtrusion', 'AddEdgesAndSmoothenNormals', #4 x problems fixed using list()
    # 'GraphicsDataSolidOfRevolution', 'GraphicsDataQuad', #2 x problems fixed using list()
    #interactive:
    'SolutionViewer',#'__init__',
    #kinematicTree:
    'ForwardDynamicsCRB', 'ComputeMassMatrixAndForceTerms', 'AddExternalForces',
    #mainSystemExtensions:
    'MainSystemCreateGround','MainSystemCreateMassPoint','MainSystemCreateRigidBody','MainSystemCreateSpringDamper','MainSystemCreateCartesianSpringDamper',
    'MainSystemCreateRigidBodySpringDamper', 'MainSystemCreateTorsionalSpringDamper', 'MainSystemCreateRevoluteJoint', 'MainSystemCreateHelicalJoint', 'MainSystemCreatePrismaticJoint',
    'MainSystemCreateSphericalJoint', 'MainSystemCreateGenericJoint', 'MainSystemCreateDistanceConstraint',
    'MainSystemCreateDistanceConstraint', 'MainSystemCreateRollingDiscPenalty', 'MainSystemCreateRollingDisc', 'MainSystemCreateKinematicTree',
    'MainSystemCreateForce','MainSystemCreateTorque','MainSystemCreateCoordinateConstraint',
    'MainSystemCreateSphereSphereContact','MainSystemCreateSphereQuadContact','MainSystemCreateSphereTriangleContact',
    'MainSystemCreateSphereCylinderContact','MainSystemCreateCylinderCylinderContact','MainSystemCreateCylinderTriangleContact',
    'MainSystemCreateConeConeContact','MainSystemCreateConeTriangleContact','MainSystemCreateConvexConvexContact','MainSystemCreatePrimitiveConvexContact',
    'MainSystemCreateFFRFReducedOrderObject',
    #plot:
    'PlotSensor', 'DataArrayFromSensorList',
    #processing:
    'ProcessParameterList', 'ParameterVariation', 'GeneticOptimization', 'Minimize', 
    #rigidBodyUtilities:
    'GetRigidBodyNode', 'AddRigidBody', #fixed problem with copy
    #robotics:
    'CreateRedundantCoordinateMBS', 'Jacobian',  'AddLidar', 'CalculateAllMeasures',
    #signal:
    'GetInterpolatedSignalValue', #checked timeArray
    #solver:
    'ComputeODE2Eigenvalues',
    #utilities:
    'ShowOnlyObjects', 'CreateDistanceSensorGeometry',
    #for several classes!:
    '__init__',
                               ]
#RaiseIssue('default args','changed several default args to None in order to remove potential problems with mutable args: interactive.InteractiveDialog(), interactive.SolutionViewer(), ...','CHANGE')

localListFunctionNames = [] #string list for highlighting
localListClassNames = [] #string list for highlighting

writeRST = True
addExampleReferences = True #costs lot of time
fileDir = paths.pythonPackageDir
filesParsed=[
             'advancedUtilities.py',
             'analysis/nonlinear.py',
             'analysis/modal.py',
             'analysis/linear.py',
             'analysis/comfort.py',
             'analysis/rotordynamics.py',
             'artificialIntelligence.py',
             'basicUtilities.py',
             'beams.py',
             'curves.py',
             'surfaces.py',
             'demos.py',
             'FEM/', #a package: one page per module (PackagePages), the methods of the mixins on the page of their module
             'geometry/', #a package: one page per module
             'graphics.py',
             'graphicsDataUtilities.py',
             'misc/GUI.py', 
             'misc/settingsUtilities.py',
             'symbolics/advancedSolvers.py',
             'symbolics/codeExport.py',
             'symbolics/systemModel.py',
             'symbolics/systemExport.py',
             'symbolics/solvers.py',
             'symbolics/userItems.py',
             'symbolics/utilities.py',
             'interactive.py',
             'kinematicTree.py',
             'lieGroupBasics.py', #Stefan Holzinger
             'machines.py',
             'materials.py',
             'misc/mainSystemExtensions.py', 
             'particles.py',
             'physics.py',
             'plot.py',
             'processing.py',
             'rigidBodyUtilities.py',
             'robotics/roboticsCore.py',
             'robotics/rosInterface.py',
             'robotics/models.py',
             'robotics/mobile.py',
             'robotics/motion.py',
             'robotics/navigation.py',
             'robotics/special.py',
             'robotics/utilities.py',
             'robotics/urdfImport.py',
             'shells.py',
             'signalProcessing.py',
             'solver.py',
             'symbolics/kinematics.py',
             'systemUtilities.py',
             'utilities.py',
             #'lieGroupIntegration.py', #Stefan Holzinger
             ]

#the module of a package in filesParsed whose classes go on the page of the package itself
packageCoreModules = {'FEM/': 'FEMcore', 'geometry/': 'geometryCore'}

docuTags = ['classFunction','class','function','input','output','author','date','notes','example','status','belongsTo']
headerTags = ['Details','Author','AI-use','Date','Copyright','References','Notes','Example']


#function = basic/brief notes on function
#additionally, there are the following dictionary items:
#  functionName (string), 
#  argumentsList (list of strings), 
#  defaultArgumentsList (list of strings in same order as argumentsList)

def SpecialAppend(prevList, name):
    name = name.replace('\\_','_')
    if name not in prevList and name not in ['__init__', '__add__', '__iadd__', '__sub__', '__len__', '__repr__', '__getitem__', '__iter__']:
        prevList.append(name)

    return prevList

def EscapeUnderscoresOutsideMath(s):
    """Escape the underscores LaTeX would read as a subscript, and ONLY those (#2543).

    A docstring is Markdown with $...$ math (CODING_STYLE section 8), so an underscore inside $...$
    is a subscript and must stay; everywhere else it is part of a Python name - deltaL_t,
    plt.tight_layout, offsetUserFunction_t - and LaTeX answers "Missing $ inserted". The parameter
    NAME in front of a description was escaped and the description itself was not, which is how
    132 errors reached a document nobody could build.

    An underscore that already carries a backslash is left alone, so this can run over text that
    has been through ToLatex()."""
    parts = s.split('$')
    for (index, part) in enumerate(parts):
        if index % 2 == 0:                       #outside $...$; odd indices are the math spans
            parts[index] = re.sub(r'(?<!\\)_', r'\\_', part)

    return '$'.join(parts)


#convert string into latex format, reagrind _ and {}
def ToLatex(s, replaceCurlyBracket=True): #replace _ and other symbols to fit into latex code
    if replaceCurlyBracket:
        s = s.replace('{','\\{')
        s = s.replace('}','\\}')
        s = s.replace('_','\\_')

    # s = s.replace('[','\\[')
    # s = s.replace(']','\\]')
    s = s.replace('&','\\&')
    return s


def TagString2TypeAndString(tag, tagStr):
    tagType = None
    if tagStr.startswith(':'):
        if tagStr[1:].count(':') == 0:
            print('WARNING: TagString2TypeAndString: invalid tagType with one ":"')
        tagType = tagStr[1:].split(':')[0]
        tagStr = tagStr[(len(tagType)+2):]
    
    return (tagType,tagStr)

#split string with commas, but do not consider commas inside brackets or strings
#return a list of strings
def SplitStringWithCommas(s):
    strList = []
    bracket0 = 0 #( brackets
    bracket1 = 0 #[ brackets
    bracket2 = 0 #" counter (0/1)
    bracket3 = 0 #' counter (0/1)
    bracket4 = 0 #{ brackets

    currentString = ''
    for c in s:
        if c == ',' and (bracket0+bracket1+bracket2+bracket3+bracket4) == 0:
            strList += [currentString]
            #print("add string:",currentString)
            currentString= ''
        else:
            currentString += c
        if c == '(':
            bracket0 += 1
        if c == ')':
            bracket0 -= 1
        if c == '[':
            bracket1 += 1
        if c == ']':
            bracket1 -= 1
        if c == '"':
            bracket2 = 1-bracket2
        if c == "'":
            bracket3 = 1-bracket3
        if c == '{':
            bracket4 += 1
        if c == '}':
            bracket4 -= 1

    strList += [currentString.replace('{','\\{').replace('}','\\}')]
    return strList


countMutableArgs = 0
#*****************************************************
#extract function arguments for function line without leading 'def '
def GetFunctionArguments(functionLine, infoText):
    global countMutableArgs
    argumentsList = []
    defaultArgumentsList = []
    
    s = functionLine.strip()
    functionName = s.split('(')[0]
    #the arguments end at the parenthesis that closes the first one; what follows up to the ':' is the return
    #annotation, '-> exudyn.ObjectIndex' - cutting a fixed last character took its 'x' instead of ')' (#2909)
    depth = 0
    closing = len(s) - 1
    for (index, character) in enumerate(s):
        if character == '(':
            depth += 1
        elif character == ')':
            depth -= 1
            if depth == 0:
                closing = index
                break
    returnAnnotation = s[closing+1:].strip()
    returnAnnotation = returnAnnotation[:-1].strip() if returnAnnotation.endswith(':') else returnAnnotation
    returnAnnotation = returnAnnotation[2:].strip() if returnAnnotation.startswith('->') else ''
    s = s[len(functionName)+1:closing]
    #argList = s.split(',') #does not work for default values with lists x=[1,2]
    argList = SplitStringWithCommas(s)
    for val in argList:
        val1 = val.split('=')
        argumentsList+=[val1[0].strip()]
        defaultArg = ''
        if len(val1) == 2:
            defaultArg = val1[1].strip()
            if (defaultArg.strip() != '' 
                and (defaultArg.strip() == '[]' or defaultArg.strip()[0]+defaultArg.strip()[-1] == '[]')
                and countMutableArgs < maxWarningsMutableArgs 
                and (functionName not in mutableArgsFunctionsChecked) ):
                countMutableArgs += 1
                print('potential risk ['+str(countMutableArgs)+'] with mutable function argument [] found in function:',functionName,'('+infoText+')')
                if countMutableArgs == maxWarningsMutableArgs:
                    print('  ... further WARNINGS suppressed')
        defaultArgumentsList+=[defaultArg]
        
    return [functionName,argumentsList,defaultArgumentsList,returnAnnotation]

#*****************************************************
#parse the comment header of a module (Details, Author, ...)
def _ParseModuleHeader(fileName):
    file=open(fileName,'r',encoding='utf8') 
    fileLines = file.readlines()
    file.close()

    nLines = len(fileLines)
    lineCnt = 0
    #parse header, consisting of continuous comments:
    isHeader = True #as long as comments are there, parse header
    headerDict =  {}
    tagMode = False #set true, if tag is read with subsequent lines
    headerString = ''
    currentTag = ''
    while lineCnt < nLines and isHeader:
        lineString = ToLatex(fileLines[lineCnt], replaceCurlyBracket=False) #allow latex code in header!
        if lineString[0] != '#':
            isHeader = False
            if tagMode:
                headerDict['currentTag'] = headerString
        else:
            #parse header
            tag = lineString[1:].split(':')[0].strip()
            if tag in headerTags:
                #print('tag=',tag)
                if tagMode:
                    headerDict[currentTag] = headerString
                findDS = lineString.find(':')
                headerString = lineString[findDS+1:]
                tagMode = True
                currentTag = tag
            elif (tagMode and len(lineString)>=2 and 
                  (lineString[1]==' ' or lineString[1]=='\t')):
                headerString += lineString[1:]
                #headerString += '\n'
            elif tagMode:
                headerDict[currentTag] = headerString
                tagMode = False
                
            
        lineCnt+=1 #search for identifier
    return headerDict


#*****************************************************
#the reader of the Google-style docstrings: it hands the emitters the
#dictionaries the former #** comment parser produced.
#Documented are the module-level functions and classes, and the functions of those classes, that
#have a docstring and are not marked @docmeta(public=False); author, date and status come from
#@docmeta, belongsTo from @extends.
docstringSections = {'Args': 'input', 'Returns': 'output', 'Note': 'notes', 'Example': 'example'}

def _TagValue(lines):
    """a tag value as the #** parser produced it for a tag whose text starts on the next line"""
    return '\n' + ''.join(line + '\n' for line in lines)

_citeKeys = r'[A-Za-z]+\d{4}[a-z]?(?:,\s*[A-Za-z]+\d{4}[a-z]?)*'

def Markdown2Latex(s):
    """the Markdown of the docstrings in the LaTeX flavour the emitters convert to
    .tex and RST: `code`, [Key] citations, [text](#label) references (an abbreviation if the
    label has no ':'), **bold**, *italics*, and _ escaped outside $math$ and code"""
    parts = re.split(r'(\$[^$]*\$|`[^`]*`)', s)
    for i, part in enumerate(parts):
        if part.startswith('$'):
            continue
        if part.startswith('`'):
            parts[i] = '\\texttt{' + part[1:-1].replace('_', '\\_') + '}'
            continue
        part = part.replace('%', '\\%')
        part = re.sub(r'\[Section\]\(#([^)]*)\)', r'\\refSection{\1}', part)
        part = re.sub(r'\[([^\]]*)s\]\(#\1\)', r'\\acp{\1}', part)
        part = re.sub(r'\[([^\]]*)\]\(#\1\)', r'\\ac{\1}', part)
        part = re.sub(r'\[(' + _citeKeys + r')\](?!\()', r'\\cite{\1}', part)
        part = re.sub(r'\*\*([A-Za-z][A-Za-z ]*[A-Za-z])\*\*', r'{\\bf \1}', part)
        part = re.sub(r'(?<![*\w])\*([A-Za-z]+)\*(?![*\w])', r'{\\it \1}', part)
        parts[i] = part
    return ''.join(parts)

def _DocstringItem(node, summaryTag, fileLines, fileName):
    """dictionary of one documented function or class; None if it is not documented"""
    docstring = ast.get_docstring(node, clean=False)
    if docstring is None:
        return None
    item = {}
    for decorator in node.decorator_list:
        if not isinstance(decorator, ast.Call) or not isinstance(decorator.func, ast.Name):
            continue
        if decorator.func.id == 'docmeta':
            for keyword in decorator.keywords:
                value = ast.literal_eval(keyword.value)
                if keyword.arg == 'public':
                    if not value:
                        return None
                elif value is not None:
                    item[keyword.arg] = ' ' + Markdown2Latex(value) + '\n'
        elif decorator.func.id == 'extends':
            target = decorator.args[0]
            item['belongsTo'] = target.attr if isinstance(target, ast.Attribute) else target.id

    bodyLine = fileLines[node.body[0].lineno - 1]
    indent = bodyLine[:len(bodyLine) - len(bodyLine.lstrip())]
    docLines = docstring.split('\n')
    current = summaryTag
    values = {summaryTag: [docLines[0].strip()] if docLines[0].strip() != '' else []}
    for line in docLines[1:]:
        if line.strip() == '':
            continue
        if line.rstrip()[len(indent):-1] in docstringSections and line.rstrip() == indent + line.strip():
            current = docstringSections[line.strip()[:-1]]
            values[current] = []
            continue
        prefix = indent if current == summaryTag else indent + '    '
        if not line.startswith(prefix):
            raise ValueError(fileName + ':' + str(node.lineno) + ': docstring line not indented as its '
                             + 'section requires: ' + repr(line))
        values[current].append(line[len(prefix):])
    for tag, lines in values.items():
        if tag != 'example':
            lines = [Markdown2Latex(line) for line in lines]
        if tag == summaryTag and len(lines) != 0: #the summary was written on the tag line
            item[tag] = ' ' + lines[0] + '\n' + _TagValue(lines[1:])[1:]
        else:
            item[tag] = _TagValue(lines)

    definitionLine = fileLines[node.lineno - 1].strip()
    if isinstance(node, ast.ClassDef):
        item['className'] = definitionLine[6:-1]
    else:
        functionLine = definitionLine[4:]
        lineIndex = node.lineno - 1
        while functionLine.strip()[-1] != ':':
            lineIndex += 1
            functionLine += fileLines[lineIndex] + '\n'
        [functionName, argumentsList, defaultArgumentsList, returnAnnotation] = GetFunctionArguments(functionLine, fileName)
        item['functionName'] = functionName
        item['returnAnnotation'] = returnAnnotation
        item['lineNumber'] = node.lineno - 1
        item['argumentsList'] = argumentsList
        item['defaultArgumentsList'] = defaultArgumentsList
    return item

def _IsInternal(name):
    """a name starting with an underscore, not a special method such as __init__: internal, not documented (#3224)"""
    return name.startswith('_') and not (name.startswith('__') and name.endswith('__'))

def _ClassFunctions(node, fileLines, fileName):
    """the documented functions of a class"""
    return [f for f in (_DocstringItem(n, 'classFunction', fileLines, fileName)
                        for n in node.body if isinstance(n, ast.FunctionDef) and not _IsInternal(n.name))
            if f is not None]

def _ParseDocstrings(fileName, mixins=None):
    """[functionList, classList] from the docstrings of a file, without the internal functions, classes and methods;
    the functions of the internal mixin classes (_...Mixin) of a package go into the dict mixins, if given"""
    source = io.open(fileName, 'r', encoding='utf8').read()
    fileLines = source.split('\n')
    functionList = []
    classList = []
    for node in ast.parse(source).body:
        if isinstance(node, ast.ClassDef) and mixins is not None and _IsInternal(node.name) and node.name.endswith('Mixin'):
            mixins[node.name] = _ClassFunctions(node, fileLines, fileName)
            continue
        if isinstance(node, (ast.FunctionDef, ast.ClassDef)) and _IsInternal(node.name):
            continue
        if isinstance(node, ast.FunctionDef):
            item = _DocstringItem(node, 'function', fileLines, fileName)
            if item is not None:
                functionList.append(item)
        elif isinstance(node, ast.ClassDef):
            item = _DocstringItem(node, 'class', fileLines, fileName)
            if item is not None:
                item['functionList'] = _ClassFunctions(node, fileLines, fileName)
                classList.append(item)
    return [functionList, classList]

def _PackageModules(packageDirectory):
    """the modules of a package in the order of the imports of its __init__.py: from .x import * and from . import y"""
    source = io.open(os.path.join(packageDirectory, '__init__.py'), 'r', encoding='utf8').read()
    modules = []
    for node in ast.parse(source).body:
        if isinstance(node, ast.ImportFrom) and node.level == 1:
            if node.module is not None and [a.name for a in node.names] == ['*']:
                modules.append(node.module)
            elif node.module is None:
                modules += [a.name for a in node.names]
    return modules

def _ParsePackage(packageDirectory):
    """[functionList, classList, headerDict] of a package: the header of its __init__.py, the functions and classes of
    its modules; a class composed of mixins (class X(_AMixin, _BMixin)) gets the functions of the mixins after its own
    and is named without them, so that the labels stay those of a single module"""
    packageName = os.path.basename(os.path.normpath(packageDirectory))
    functionList, classList, mixins = [], [], {}
    for module in _PackageModules(packageDirectory):
        moduleMixins = {}
        [functions, classes] = _ParseDocstrings(os.path.join(packageDirectory, module + '.py'), moduleMixins)
        for item in (functions + classes + [f for c in classes for f in c['functionList']]
                     + [f for m in moduleMixins.values() for f in m]):
            item['sourceFile'] = packageName + '/' + module + '.py'
        mixins.update(moduleMixins)
        functionList += functions
        classList += classes
    for item in classList:
        if '(' not in item['className']:
            continue
        name, bases = item['className'][:-1].split('(', 1)
        bases = [b.strip() for b in bases.split(',')]
        if all(b in mixins for b in bases):
            item['className'] = name
            for b in bases:
                item['functionList'] += mixins[b]
    return [functionList, classList, _ParseModuleHeader(os.path.join(packageDirectory, '__init__.py'))]

def FirstSentence(text):
    """the first sentence of a text of a module header, for a list of the modules"""
    text = ' '.join(text.split())
    end = FirstSentenceEnd(text)
    return text if end < 0 else text[:end + 1]

def PackagePages(packageDirectory, coreModule):
    """the pages of a package, one per module of its __init__.py: [dict(module, functionList, classList, header,
    mixinClasses)]; the first page is the package itself, with the header of __init__.py and the functions and classes
    of coreModule (a class composed of mixins there with its own methods only); every other page has the functions
    and classes of its module and in mixinClasses [(className, functionList)] the methods its mixins give to a class
    of the package"""
    packageName = os.path.basename(os.path.normpath(packageDirectory))
    parsed, mixins = [], {}
    for module in _PackageModules(packageDirectory):
        moduleMixins = {}
        fileName = os.path.join(packageDirectory, module + '.py')
        [functions, classes] = _ParseDocstrings(fileName, moduleMixins)
        for item in (functions + classes + [f for c in classes for f in c['functionList']]
                     + [f for m in moduleMixins.values() for f in m]):
            item['sourceFile'] = packageName + '/' + module + '.py'
        for name in moduleMixins:
            mixins[name] = module
        parsed.append(dict(module=module, functionList=functions, classList=classes,
                           header=_ParseModuleHeader(fileName), mixins=moduleMixins, mixinClasses=[]))
    pages = {page['module']: page for page in parsed}
    for page in parsed:
        for item in page['classList']:
            if '(' not in item['className']:
                continue
            name, bases = item['className'][:-1].split('(', 1)
            bases = [b.strip() for b in bases.split(',')]
            if all(b in mixins for b in bases):
                item['className'] = name
                for b in bases:
                    other = pages[mixins[b]]
                    other['mixinClasses'].append((name, other['mixins'][b]))
    core = pages[coreModule]
    core['module'] = ''
    core['header'] = _ParseModuleHeader(os.path.join(packageDirectory, '__init__.py'))
    return [core] + [page for page in parsed if page is not core]

def ParsePythonFile(fileName):
    """[functionList, classList, headerDict] of a utility module, from its docstrings and its comment header;
    a name ending with '/' is a package (_ParsePackage)"""
    if fileName.endswith('/'):
        return _ParsePackage(fileName)
    [functionList, classList] = _ParseDocstrings(fileName)
    return [functionList, classList, _ParseModuleHeader(fileName)]

def Tags2Markdown(itemDict, tags, argumentNotes={}):
    """the documented tags of a function or of a class, as Markdown;
    an example is a fenced code block, everything else a bullet; argumentNotes: {argument: the Markdown note of
    a deprecated argument}, which opens its description and replaces one that only says 'deprecated name of ...'"""
    text = ''
    for tag in tags:
        if tag not in itemDict or tag in ['belongsTo']:
            continue
        name = {'function': 'function description', 'class': 'class description',
                'classFunction': 'class function description'}.get(tag, tag)
        content = RemoveIndentation(itemDict[tag].strip())

        if tag == 'example':
            code = RemoveIndentation(itemDict[tag].strip(chr(10)).replace(chr(92) + '_', '_'),
                                     '  ', removeAllSpaces=False, removeIndentation=True)
            text += chr(10) + '*example*:' + chr(10) * 2 + '```python' + chr(10) \
                + code.rstrip() + chr(10) + '```' + chr(10) * 2
            continue

        if tag == 'output':
            (tagType, content) = TagString2TypeAndString(tag, content)
            if tagType is not None:
                content = '(type: ' + tagType + ')' + content

        if tag == 'input':
            arguments = ArgumentEntries(content)
            if arguments is not None:
                #one argument per line, its name as code: the Args: block of the docstring is a list
                #and was joined into one paragraph, which made a function of ten arguments one wall
                #of text (maintainer, 2026-09-26, #2665)
                text += '- **' + name + '**:' + chr(10)
                for (argument, description) in arguments:
                    description = LatexText2Markdown(description).replace(chr(10), ' ').strip()
                    if argument in argumentNotes:
                        description = argumentNotes[argument] + ('' if description.lower().startswith('deprecated name of')
                                                                 else '. ' + description)
                    text += '  - `' + argument + '`: ' + description + chr(10)
                continue

        text += '- **' + name + '**: ' + LatexText2Markdown(content).replace(chr(10), ' ') + chr(10)
    return text


#an argument of an Args: block, as the docstring writes it and Markdown2Latex left it: a name, a
#colon, and the description, which may go on over the lines that follow it
_argumentLine = re.compile(r'^([A-Za-z_][A-Za-z0-9_]*(?:\\_[A-Za-z0-9_]*)*)\s*:\s(.*)$')


def ArgumentEntries(content):
    """[(argument, description)] of an input tag that lists its arguments, or None

    None means the tag is prose and is written as it always was - an input that does not begin with
    an argument, or has none at all, is left alone rather than guessed at (#2665)."""
    entries = []
    for line in content.split(chr(10)):
        match = _argumentLine.match(line.strip())
        if match is not None:
            entries.append([match.group(1).replace(chr(92) + '_', '_'), match.group(2).strip()])
        elif len(entries) != 0 and line.strip() != '':
            entries[-1][1] += ' ' + line.strip()          #a description that went on to the next line
        elif line.strip() != '':
            return None                                  #prose before the first argument
    return [tuple(entry) for entry in entries] if len(entries) != 0 else None


def FunctionDescription2Markdown(functionDict, moduleNamePython, pythonFileName,
                                isClassFunction=False, className='', headingLevel=3,
                                labelModule=''):
    """The documentation of one function or class method, as Markdown.

    Written from the parsed dictionary rather than from the LaTeX, so that it says what it means:
    a heading with the signature, the source link, and one section per documented tag."""
    functionName = functionDict['functionName'].replace(chr(92) + '_', '_')

    lineNumber = ''
    if functionDict['lineNumber'] != 0:
        lineNumber = '#L' + str(functionDict['lineNumber'] + 1)
    url = paths.githubSourceURL + 'exudyn/' + functionDict.get('sourceFile', pythonFileName) + lineNumber

    arguments = []
    for (index, argument) in enumerate(functionDict['argumentsList']):
        argument = argument.strip().replace(chr(92) + '_', '_')
        if argument == '':
            continue
        default = functionDict['defaultArgumentsList'][index]
        arguments += [argument + (' = ' + default if len(default) != 0 else '')]
    signature = functionName + '(' + ', '.join(arguments) + ')'
    if functionDict.get('returnAnnotation', ''):
        signature += ' -> ' + functionDict['returnAnnotation']

    #the MainSystem extensions are documented under the class they are added to, not under the
    #module they live in, and their labels say so
    label = 'sec:' + (labelModule if labelModule != '' else moduleNamePython) + ':' \
        + (className + ':' if isClassFunction else '') + functionName
    text = '\n' + MarkdownLabel(label) + '\n'
    text += MarkdownHeading(('Class function: ' if isClassFunction else 'Function: ')
                            + functionName, headingLevel) + '\n\n'
    text += '[`' + signature + '`](' + url + ')\n\n'

    #a deprecated function or argument says so first, from its declaration in the code (#3860)
    import deprecationModel                                                     # noqa: PLC0415
    notes = deprecationModel.LibraryNotes().get(('python/exudyn/' + functionDict.get('sourceFile', pythonFileName),
                                                 functionDict['lineNumber'] + 1), {'function': None, 'arguments': {}})
    if notes['function'] is not None:
        text += '- ' + deprecationModel.EntryNote(notes['function'], markdown=True) + '\n'
        functionDict = dict(functionDict)
        for tag in ['function', 'classFunction']: #the hand-written DEPRECATED of the docstring is said by the note
            if tag in functionDict:
                functionDict[tag] = re.sub(r'^(\s*)DEPRECATED\s*[:;]\s*', r'\1', functionDict[tag])
    argumentNotes = {argument: deprecationModel.EntryNote(entry, markdown=True)
                     for (argument, entry) in notes['arguments'].items()}

    text += Tags2Markdown(functionDict, docuTags, argumentNotes)
    return text + '\n'


def ModuleNames(fileName):
    """(moduleName, moduleNameDocu, moduleNamePython) of a file in filesParsed; 'FEM/' is the package FEM"""
    moduleName = fileName[:-1] if fileName.endswith('/') else fileName[:-3]
    moduleNameDocu = moduleName.replace('robotics/roboticsCore','robotics').replace('/','.')
    
    moduleNamePython = moduleName.split('/')[-1]
    return (moduleName, moduleNameDocu, moduleNamePython)
