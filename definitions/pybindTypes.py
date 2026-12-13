#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN definition file
#
# Details:  The declaration types of the hand-written Python interface (definitions/pybind*.py):
#           PybindInterface records the declaration calls in order, and
#           tools/generators/pybindEmitter.py replays them into pybind_manual_classes.h, the stub
#           fragments and the documentation. Also the stub type
#           names and C++ templates the declarations share.
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2018-05-18 (created in autoGeneratePyBindings.py), 2026-09-14 (moved to definitions/)
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

#the declaration calls; each writes C++ binding code, stub text and documentation (see
#DeclarationWriter in src/pythonGenerator/autoGenerateHelper.py)
declarationCalls = ['AddDocu', 'AddDocuCodeBlock', 'AddDocuNotebook', 'AddDocuList', 'AddEnumValue', 'CreateNewRSTfile',
                    'DefDataAccess', 'DefFinishTable', 'DefOperator', 'DefStartClass',
                    'DefStartTable', 'DefPyFinishClass', 'DefPyFunctionAccess', 'DefPyStartClass',
                    'DefStartEnumClass']

#the calls which only steer where the output goes
steeringCalls = {
    'CppCode': 'append C++ binding code written literally',

    'StubCode': 'append stub text written literally',
    'ResetMarkdown': 'drop the documentation text written so far',
    'BeginCppWrittenByHand': 'until EndCppWrittenByHand, the C++ binding exists by hand in C++: document only',
    'EndCppWrittenByHand': '',
    'BeginNoStub': 'until EndNoStub, no stub text is kept (pybind11 provides enough type information)',
    'EndNoStub': '',
    'EndStubSection': 'close the stub text of one class; the sections are written in reverse order',
    'CppFinishClass': 'finish the pybind class definition only, without the documentation side',
    'ExtensionMarkdown': 'append a generated Markdown file (MainSystem extensions, written by mainSystemExtensionDocsEmitter.py)',
    'CSubmodulesHere': 'replay the submodules of cSubmodules here: their documentation as sections of this page (#2958)',
    }


class PybindInterface:
    """records the declaration calls of one interface file, in order"""
    def __init__(self):
        self.calls = []  #list of (name, args, kwargs)

    def __getattr__(self, name):
        if name not in declarationCalls and name not in steeringCalls:
            raise AttributeError('PybindInterface: unknown declaration call ' + name)
        def Record(*args, **kwargs):
            self.calls.append((name, args, kwargs))
        return Record


#the submodules of compiled functions with a Python module each, exudyn.cMath, ... (#2958, #2960, #4060): (name, definition
#file); the file holds 'pb' (the page) and 'module' (the functions), whose C++ bindings go into the compiled submodule
#exudyn._<name> and whose stubs into python/exudyn/<name>.pyi
cSubmodules = [('cMath', 'pybindCMath'), ('cUtilities', 'pybindCUtilities'), ('cFEM', 'pybindCFEM')]
#the submodules documented on a page of their own, after the module page; the others are sections of the module page
cSubmodulePages = ['cFEM']

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#itemDict = 'dict'               #stub type for item classes (in fact convertable to dict)
itemDict = 'Any'                #stub type for item classes (in fact convertable to dict)
returnedArray = 'List[float]'   #stub type for for returned numpy array
listOrArray = 'List[float]'     #stub type for input as list or numpy array
vector2D = '[float,float]'#stub type for Vector3D
vector3D = '[float,float,float]'#stub type for Vector3D
vector6D = '[float,float,float,float,float,float]'#stub type for Vector6D

matrix3D = 'NDArray[Shape2D[3,3], float]'#stub type for Matrix3D
matrix6D = 'NDArray[Shape2D[6,6], float]'#stub type for Matrix6D

sparseMatrixType = 'Any'#currently Any, but will be adapted
matrixContainerType = 'Any'#currently Any, but will be adapted

#for objects with trivial or implemented copy constructor:
pickleDictTemplate = """        .def(py::pickle(
            [](const {ClassName}& self) {
                return py::make_tuple(self.GetDictionary());
            },
            [](const py::tuple& t) {
                CHECKandTHROW(t.size() == 1, "{ClassName}: loading data with pickle received invalid data structure!");
                {ClassName} self;
                self.SetDictionary(py::cast<py::dict>(t[0]));
                return self;
            }))
"""
#for objects which cannot be copied:
pickleDictTemplateNew = """        .def(py::pickle(
            [](const {ClassName}& self) {
                return py::make_tuple(self.GetDictionary());
            },
            [](const py::tuple& t) {
                CHECKandTHROW(t.size() == 1, "{ClassName}: loading data with pickle received invalid data structure!");
                {ClassName}* self = new {ClassName}();
                self->SetDictionary(py::cast<py::dict>(t[0]));
                return self;
            }))
"""


#enumExportValues = '.export_values()' #don't do that for enum class => would be visible at global scope
enumExportValues = '' #since 1.6.98

#| and & of the values of an enumeration of bits give an int, as in C++ (#3037); after the values, because .def returns
#a class_; pybind11 gives a scoped enum (enum class) no | even with py::arithmetic
def EnumBitOperators():
    indent = '\n' + 2*chr(9) #two tabs, as the generated code is indented
    return indent.join('.def("' + operator + '", [](const py::object& a, const py::object& b) { return py::int_(a) '
                       + symbol + ' py::int_(b); }, py::is_operator())'
                       for (operator, symbol) in [('__or__', '|'), ('__ror__', '|'), ('__and__', '&'), ('__rand__', '&')])

mainViewID = '0' #just used to avoid using value 0 for main view
