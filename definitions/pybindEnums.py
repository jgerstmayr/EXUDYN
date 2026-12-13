#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN definition file
#
# Details:  the enumeration types of the exudyn module (OutputVariableType, ConfigurationType, ...);
#           their stubs go into stubEnums.pyi, their documentation after the data structures.
#           The calls are recorded by PybindInterface (pybindTypes.py) and replayed by
#           tools/generators/pybindEmitter.py into pybind_manual_classes.h, the stub fragments and
#           the Python-C++ interface documentation.
#
#           DESCRIPTIONS: read definitions/README.md, section "Writing a
#           description", before writing or changing one - what the text may
#           contain, and how it is checked.
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2018-05-18 (created in autoGeneratePyBindings.py), 2026-09-14 (moved to definitions/)
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from pybindTypes import *

pb = PybindInterface()
from outputVariableTypes import outputVariableTypes
from enumTypes import enumTypes

pb.AddDocu(text='This section defines a couple of structures (C++: enum aka enumeration type), which are used to select, e.g., a configuration type or a variable type. In the background, these types are integer numbers, but for safety, the types should be used as type variables. See this examples:\n\n', 
            section='Type definitions', sectionLevel=1,sectionLabel='sec:cinterface:typedef')

#sLenum = '\section{}\n \n\n'
pb.AddDocuNotebook('python/Notebooks/reference/generalInformation.ipynb', part='enums')

pb.CppCode('\n//        pybinding to enum classes:\n')


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#+++++++++++++++++++++++++++++++++++++++++++++++++++
pyClass = 'OutputVariableType'

descriptionStr = 'The enumeration type  ' + pyClass + ' is used for selecting output values, e.g., for GetObjectOutput(...) or for selecting variables for contour plot.\n\n'
descriptionStr += r"""Available output variables and the interpreation of the output variable can be found at the object definitions. 
 The OutputVariableType does not provide information about the size of the output variable, which can be either scalar or a list (vector). For vector output quantities, the contour plot option offers an additional parameter for selection of the component of the OutputVariableType. The components are usually out of \{0,1,2\}, representing \{x,y,z\} components (e.g., of displacements, velocities, ...), or \{0,1,2,3,4,5\} representing \{xx,yy,zz,yz,xz,xy\} components (e.g., of strain or stress). In order to compute a norm, chose component=-1, which will result in the quadratic norm for other vectors and to a norm specified for stresses (if no norm is defined for an outputVariable, it does not compute anything)
"""

def DefOutputVariableType():
    pb.DefStartEnumClass(className = pyClass, arithmetic=True,
                            description=descriptionStr, 
                            subSection=True, labelName='sec:'+pyClass)
    pb.DefStartTable(pyClass)

    #the enum, its bit positions, the two C++ helper functions and this Python/documentation
    #table all come from definitions/outputVariableTypes.py - nothing is left to keep
    #synchronized by hand
    for outputVariable in outputVariableTypes:
        pb.AddEnumValue(pyClass, outputVariable.name, outputVariable.description)

    pb.CppCode('		'+enumExportValues+EnumBitOperators()+';\n\n')
    pb.DefFinishTable()

#the other enums: their values, the C++ enums and string functions all come from
#definitions/enumTypes.py
def DefEnum(enum):
    cClass = enum.Namespace() if enum.Namespace() != '' else enum.pythonName
    if enum.Namespace() != '':
        pb.DefStartEnumClass(className=enum.pythonName, description=enum.description,
                             subSection=True, labelName='sec:'+enum.pythonName, cClass=enum.cppName, arithmetic=enum.bits)
    else:
        pb.DefStartEnumClass(className=enum.pythonName, description=enum.description,
                             subSection=True, labelName='sec:'+enum.pythonName, arithmetic=enum.bits)
    pb.DefStartTable(enum.pythonName)
    for value in enum.values:
        if value.python:
            pb.AddEnumValue(cClass, value.name, value.Text(), markdownDescription=value.Text(markdown=True))
    pb.CppCode('		'+enumExportValues+(EnumBitOperators() if enum.bits else '')+';\n\n')
    pb.DefFinishTable()

#the enums in alphabetical order, as the reader looks for them in the table of contents; the C++ only enums
#(without description) are not exposed
enumDefinitions = [('OutputVariableType', DefOutputVariableType)] + [(enum.pythonName, lambda enum=enum: DefEnum(enum))
                                                                     for enum in enumTypes if enum.description is not None]
for (name, Definition) in sorted(enumDefinitions, key=lambda entry: entry[0].lower()):
    Definition()

