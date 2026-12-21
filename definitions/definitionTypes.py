#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# Shared vocabulary and constructors for the Exudyn definition files.
#
# Details:  HAND-WRITTEN and reviewed. This is the SINGLE definition of the flag letters, the
#           destinations, the closed-set header values and the member constructors.
#
#           Why hand-written: the flag letters used to have no central definition at all - the
#           old generator tested them as bare literals (parameter['cFlags'].find('I') and
#           friends, 16 such sites in pythonAutoGenerateObjects.py), and the step-31 emitter carried
#           its own copy of the table. Two independent transcriptions of the same vocabulary can
#           drift with nothing to notice. So the table lives here, once;
#           tools/generators/definitionLoader.py imports it and owns no table of its own, and a
#           flag, type or closed-set value that is missing here is a NameError when the
#           definitions are imported. Drift becomes an error instead of a silent difference.
#
#           Why constants and not strings: a flag spelled as a bare letter is a value that
#           nothing checks, and a mistyped letter changed the build silently. As a name it is a
#           NameError at import, and an editor can complete it.
#
#           Layout: three blocks, by where the vocabulary is USED -
#             SHARED      types, default values and sentinels used by items AND structures
#             ITEMS       destinations, item flags, closed header sets, item constructors and
#                         the function library resolution
#             STRUCTURES  structure flags, Deprecated, structure constructors
#           A name used by only one kind of definition lives in that block; one-off types are
#           listed most-used first.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-09-13 (created)
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++


#==================================================================================================
# SHARED - used by item AND structure definitions
#==================================================================================================

#--------------------------------------------------------------------- default values
#A default value is a real Python value: True, False, 0., 0, 1.5 - not the string '0.'. Three
#renderings are needed and they differ, so they are computed rather than stored:
#
#   C++        the literal written into the generated header      true   0.   -1.f
#   Python     the value written into itemInterface.py            True   0.   -1.
#   document   the readable form for the reference tables         True   0.   -1.
#
#CppFloatLiteral() is the C++ side for numbers. It has to reproduce the spelling the definitions
#used, because the generated set is compared byte for byte: an integral float is written with a
#trailing dot and no zero (0., 1., -1.), exponent form is used exactly where Python's repr() uses
#it (with the + and any leading exponent zeros stripped, so 1e+38 and 1e-08 become 1e38 and 1e-8),
#and the f suffix comes from the DECLARED TYPE, never from the value - which is possible because
#every default carrying a suffix sits on a float type.
#
#Values that are neither a number nor a bool - a C++ constructor call or a named C++ constant -
#are a CppValue, which carries all three renderings explicitly. They cannot be derived: the
#Python form of Float4({-1.f,-1.f,-1.f,-1.f}) is [-1.,-1.,-1.,-1.], which no rule produces from
#the C++ text.


class CppValue:
    """A default value that is not a plain Python number or bool: it knows its three renderings."""

    def __init__(self, cpp, python, document=None):
        self.cpp = cpp
        self.python = python
        self.document = document if document is not None else python

    def ToCpp(self):
        return self.cpp

    def ToPython(self):
        return self.python

    def ToDocument(self):
        return self.document

    def __repr__(self):
        return 'CppValue(' + repr(self.cpp) + ')'

    def __eq__(self, other):
        return isinstance(other, CppValue) and self.cpp == other.cpp

    def __hash__(self):
        return hash(self.cpp)


#the C++ types whose literals carry an f suffix; the suffix is a property of the type, not of the
#value, which is why it is never stored with the number
floatTypeNames = set(['float', 'UFloat', 'PFloat', 'Float2', 'Float3', 'Float4', 'StdArray22F', 'StdArray33F'])


def CppFloatLiteral(value, typeName=''):
    """The C++ spelling of a Python float: 0. / 1. / -1., exponent form only where repr() uses it,
    and the f suffix taken from the declared type."""
    suffix = 'f' if str(typeName) in floatTypeNames else ''
    if value == int(value) and abs(value) < 1e16:
        return str(int(value)) + '.' + suffix

    text = repr(float(value))
    if 'e' in text:
        mantissa, exponent = text.split('e')
        sign = '-' if exponent.startswith('-') else ''
        text = mantissa + 'e' + sign + str(int(exponent.lstrip('+-')))

    return text + suffix


def CppLiteral(value, typeName=''):
    """The C++ literal for any default value."""
    if isinstance(value, CppValue):
        return value.ToCpp()
    if isinstance(value, bool):
        return 'true' if value else 'false'
    if isinstance(value, float):
        return CppFloatLiteral(value, typeName)
    if isinstance(value, int):
        return str(value)

    return str(value)


#------------------------------------------------ the Python and the document rendering (#2682)
#A default value has THREE renderings: the C++ literal above, the Python value that the generated
#itemInterface and the stubs need, and what a documentation table shows. A CppValue carries all
#three; a plain number, flag or string IS its own Python value; and a default written as C++
#SOURCE TEXT is translated by the tables below, dispatching on the SPELLING and on the declared
#TYPE.
#
#Nothing is guessed from a substring of the text. That was DefaultValue2Python and the
#isDefaultValue half of Str2Latex - two converters that disagreed - whose unconditional strip of
#the letter "f" turned HomogeneousTransformationList() into HomogeneousTransormationList() and whose blind
#"(" -> "[" put `Matrix[]`, `PyMatrixContainer[]` and `[ invalid [-1], ... ]` on the reference
#pages. A spelling that no rule covers raises UnknownDefaultValue instead of reaching a generated
#file wrong, and the message says which table to extend.

#the types whose default value is a literal string and not a C++ expression: the generator used to
#skip them by name, "don't do this for file names, because 'f' is erased!"
stringTypeNames = set(['String', 'FileName'])

#Name() - an empty container - as (Python, document). "None" means that the generated interface
#passes nothing and the C++ side builds the empty container itself
emptyContainerValues = {
    'Vector':               ('[]', '[]'),
    'ArrayIndex':           ('[]', '[]'),
    'ArrayFloat':           ('[]', '[]'),
    'Matrix':               ('[]', '[]'),
    'MatrixI':              ('[]', '[]'),
    'IndexMap':             ('{}', '{}'),
    'ResizableVector':      ('[]', '[]'),
    'ResizableMatrix':      ('[]', '[]'),
    'JointTypeList':        ('[]', '[]'),
    'StringList':           ('[]', '[]'),
    'PyMatrixContainer':    ('None', '[]'),
    'Vector2DList':         ('None', '[]'),
    'Vector3DList':         ('None', '[]'),
    'Vector6DList':         ('None', '[]'),
    'Matrix3DList':         ('None', '[]'),
    'HomogeneousTransformationList': ('None', '[]'),
    'InertiaList':          ('None', '[]'),
    'BeamSection':          ('exudyn.BeamSection()', 'BeamSection()'),
    'BeamSectionGeometry':  ('exudyn.BeamSectionGeometry()', 'BeamSectionGeometry()'),
    'SuperElementMarkerInterface': ('None', 'None'), #C++ only, not in the interface (#3450)
    'CMarkerSuperElementRigid': ('None', 'None'), #C++ only, the pose of MarkerSuperElementInterface
}

#an expression that is neither an empty container nor a braced initializer, as (Python, document)
namedDefaultValues = {
    'EXUmath::unitMatrix3D': ('IIDiagMatrix(rowsColumns=3,value=1)', '[[1,0,0], [0,1,0], [0,0,1]]'),
    'EXUmath::zeroMatrix3D': ('IIDiagMatrix(rowsColumns=3,value=0)', '[[0,0,0], [0,0,0], [0,0,0]]'),
    'Matrix6D(6,6,0.)': ('IIDiagMatrix(rowsColumns=6,value=0.)', 'np.zeros((6,6))'),
    #the one rotation matrix, whose own description says "in python use e.g.: [[1,0,0],[0,1,0],[0,0,1]]"
    'EXUmath::Matrix3DFToStdArray33(Matrix3DF(3,3,{1.f,0.f,0.f, 0.f,1.f,0.f, 0.f,0.f,1.f}))':
        ('[[1.,0.,0.], [0.,1.,0.], [0.,0.,1.]]', '[[1.,0.,0.], [0.,1.,0.], [0.,0.,1.]]'),
    #0 rather than the enum, so that an unset type gives a readable error and not an unreadable one
    'OutputVariableType::_None': ('0', 'OutputVariableType::_None'),
    'Marker::Position': ('exudyn.MarkerType.Position', 'MarkerType.Position'),
    'Marker::_None': ('exudyn.MarkerType._None', 'MarkerType._None'),
    'ContactImpactModel::Linear': ('exudyn.ContactImpactModel.Linear', 'ContactImpactModel.Linear'),
    'JournalBearingModel::Short': ('exudyn.JournalBearingModel.Short', 'JournalBearingModel.Short'),
    'JournalBearingFilm::ZeroPressure': ('exudyn.JournalBearingFilm.ZeroPressure', 'JournalBearingFilm.ZeroPressure'),
    'ContactPrimitiveType::Sphere': ('exudyn.ContactPrimitiveType.Sphere', 'ContactPrimitiveType.Sphere'),
    'DistributedLoadType::Acceleration': ('exudyn.DistributedLoadType.Acceleration', 'DistributedLoadType.Acceleration'),
    'MarkerRotationMode::Alternative': ('exudyn.MarkerRotationMode.Alternative', 'MarkerRotationMode.Alternative'),
    'PressureMode::Reference': ('exudyn.PressureMode.Reference', 'PressureMode.Reference'),
    #a C++ pointer member; it is not in the Python interface, and the page says what the C++ says
    'nullptr': ('nullptr', 'nullptr'),
}

#a name that appears INSIDE a braced initializer, as (Python, document)
innerDefaultValues = {
    'EXUstd::InvalidIndex': ('exudyn.InvalidIndex()', 'invalid (-1)'),
}

#the digits a float literal can end with, before its C++ "f"
_numberEnd = '0123456789.'


def _IsIdentifier(text):
    return text.isidentifier()


def _WithoutFloatSuffixes(text):
    """0.05f -> 0.05, {1.f,0.f} -> {1.,0.}: the f of a float literal belongs to the C++ TYPE and
    never to the value. A letter that belongs to a word is left alone, which is the whole
    difference to the str.replace('f', '') this replaces - it turned HomogeneousTransformationList() into
    HomogeneousTransormationList() and images/frame into images/rame."""
    characters = list(text)
    kept = []
    for (index, character) in enumerate(characters):
        following = characters[index + 1] if index + 1 < len(characters) else ''
        if (character in 'fF'
                and index > 0 and characters[index - 1] in _numberEnd
                and not (following.isalnum() or following == '_')):
            continue                                     #a float suffix: it goes
        kept.append(character)
    return ''.join(kept)


def _EmptyContainerName(text):
    """the name of Name(), or None"""
    if not text.endswith('()'):
        return None
    name = text[:-2]
    return name if _IsIdentifier(name) else None


def _BracedInitializer(text):
    """(name, inner) of Name({...}), or None"""
    if not text.endswith('})') or '({' not in text:
        return None
    name = text[:text.index('({')]
    return (name, text[len(name) + 2:-2]) if _IsIdentifier(name) else None


def _IsEnumValue(text):
    """Type::Value, which is legible as it is written"""
    parts = text.split('::')
    return len(parts) == 2 and all(_IsIdentifier(part) for part in parts)


def _IsNumber(text):
    """a number that a definition file wrote as a string, '1.' or '0.1f'"""
    try:
        float(text.rstrip('fF'))
    except ValueError:
        return False
    return True


class UnknownDefaultValue(Exception):
    """A default value written as C++ source text that no rule in definitionTypes covers."""


def _BracedRenderings(name, inner):
    """(Python, document) of Name({...}): the braces become a list, the f suffixes go, and a name
    inside is translated by innerDefaultValues. The inner spacing is the author's and is kept."""
    renderings = []
    for index in (0, 1):
        text = inner
        for (innerName, pair) in innerDefaultValues.items():
            text = text.replace(innerName, pair[index])
        renderings.append('[' + _WithoutFloatSuffixes(text) + ']')
    return (renderings[0], renderings[1])


def _SourceTextRenderings(text, typeName):
    """(Python, document) of a default value written as C++ source text."""
    if text in namedDefaultValues:
        return namedDefaultValues[text]

    name = _EmptyContainerName(text)
    if name is not None:
        if name not in emptyContainerValues:
            raise UnknownDefaultValue(
                'the empty container "' + name + '()" has no Python and no document rendering; add '
                'it to emptyContainerValues in definitions/definitionTypes.py')
        return emptyContainerValues[name]

    braced = _BracedInitializer(text)
    if braced is not None:
        return _BracedRenderings(braced[0], braced[1])

    if _IsEnumValue(text):
        return (text, text)                      #an enum value is legible as it is written

    raise UnknownDefaultValue(
        'the default value "' + text + '" (type ' + str(typeName) + ') is C++ source text that no '
        'rule covers; give the parameter a real Python value, or a CppValue that carries all three '
        'renderings, or add the expression to namedDefaultValues in definitions/definitionTypes.py')


def _Renderings(value, typeName):
    """(Python, document) for any default value."""
    if isinstance(value, CppValue):
        return (value.ToPython(), value.ToDocument())
    if isinstance(value, bool):
        return ('True', 'True') if value else ('False', 'False')
    if isinstance(value, float):
        text = CppFloatLiteral(value)            #the f suffix is the C++ type's, never Python's
        return (text, text)
    if isinstance(value, int):
        return (str(value), str(value))
    if value is Required or value is NoDefaultValue or value is None:
        return (str(value), str(value))

    if str(typeName) in stringTypeNames:
        return (str(value), str(value))          #a file name is a string, and the f stays in it

    text = str(value).strip()                    #a default written with a stray space is the same
    if text == '':                               #default; the space used to reach the signature
        return (text, text)
    if _IsNumber(text):                          #a number that a definition file wrote as a string
        return (_WithoutFloatSuffixes(text), _WithoutFloatSuffixes(text))

    return _SourceTextRenderings(text, typeName)


def PythonLiteral(value, typeName=''):
    """The Python value of any default value: what the generated interface and the stubs write."""
    return _Renderings(value, typeName)[0]


def DocumentLiteral(value, typeName=''):
    """What a documentation table shows as the default value."""
    return _Renderings(value, typeName)[1]


class _Required:
    """The value of a field that has to be given. It is the DEFAULT of every required argument, so
    a forgotten field is an error naming the class and the member, instead of an empty string that
    quietly reaches the generated code."""

    def __repr__(self):
        return 'REQUIRED'


Required = _Required()


class _NoDefaultValue:
    """Stated explicitly where a parameter genuinely has no default value - 319 of them, mostly
    substructures and strings. Being a value rather than an empty string, it cannot be confused
    with a default somebody forgot to write."""

    def __repr__(self):
        return 'NoDefaultValue'


NoDefaultValue = _NoDefaultValue()

#--------------------------------------------------------------------- types
#A type that NAMES A STRUCTURE defined in these files gets no constant: it refers to
#the definition itself, which definitionValidator.py checks exists. That is a stronger check than
#a constant (which only verifies spelling) and it removed 45 single-use names.
#
#A type is a str SUBCLASS carrying its constraints, so it compares and hashes exactly like
#the plain name the generators look up (tools/generators/typeModel.py)
#- nothing downstream has to change - while minimum, greaterThan and size travel with it.
#Calling a base type applies a constraint and yields the constrained type:
#
#   TReal                  -> Real          TIndex                -> Index
#   TReal(minimum=0)       -> UReal         TIndex(minimum=0)     -> UInt
#   TReal(greaterThan=0)   -> PReal         TIndex(greaterThan=0) -> PInt
#   TVectorND(3)           -> Vector3D      TIndex(ItemNode)      -> NodeIndex
#   TMatrixND(3, 3)        -> Matrix3D      TArrayIndex(ItemMarker, size=2)
#
#Both range predicates are needed and stay distinct: >= 0 and > 0 are both in use, and the
#generators select CheckForValidUReal vs CheckForValidPReal on exactly that difference.
#Only sizes for which a C++ type exists are accepted, so TVectorND(5) fails at import time
#instead of reaching the compiler; the same call also states the shape, which is why members
#no longer carry a separate size= - it was never checked anyway, see the generator's own note
#"future: also add size check ..." at pythonAutoGenerateObjects.py:904.


class TypeSpec(str):
    """A type name plus the constraints that belong to it."""

    def __new__(cls, name, minimum=None, greaterThan=None, size=None, itemKind=None,
                constrained=None):
        self = str.__new__(cls, name)
        self.minimum = minimum
        self.greaterThan = greaterThan
        self.size = size
        self.itemKind = itemKind
        self.constrainedForms = constrained or {}

        return self

    def __call__(self, itemKind=None, minimum=None, greaterThan=None, size=None):
        if minimum is not None and greaterThan is not None:
            raise ValueError(str(self) + ": give minimum or greaterThan, not both")

        key = itemKind
        if minimum is not None:
            key = "minimum"
        elif greaterThan is not None:
            key = "greaterThan"
        if key is not None and key not in self.constrainedForms:
            raise ValueError(str(self) + " has no " + repr(key) + " form; available: "
                             + ", ".join(sorted(self.constrainedForms)))
        name = self.constrainedForms[key] if key is not None else str(self)

        return TypeSpec(name, minimum=minimum, greaterThan=greaterThan, size=size,
                        itemKind=itemKind, constrained=self.constrainedForms)


#--------------------------------------------------------------------- item kinds
#which index family a type belongs to; an ObjectIndex converts to Index in Python but not
#to a NodeIndex, which is what stops the most common class of user mistake
ItemNode             = 'Node'
ItemObject           = 'Object'
ItemMarker           = 'Marker'
ItemLoad             = 'Load'
ItemSensor           = 'Sensor'
ItemMaterial         = 'Material'   #the materials (#3522)

#--------------------------------------------------------------------- scalars with ranges
TReal                = TypeSpec('Real', constrained={'greaterThan': 'PReal', 'minimum': 'UReal'})
Tfloat               = TypeSpec('float', constrained={'greaterThan': 'PFloat', 'minimum': 'UFloat'})
TIndex               = TypeSpec('Index', constrained={'Load': 'LoadIndex', 'Marker': 'MarkerIndex', 'Node': 'NodeIndex', 'Object': 'ObjectIndex', 'Sensor': 'SensorIndex', 'Material': 'MaterialIndex', 'greaterThan': 'PInt', 'minimum': 'UInt'})
TArrayIndex          = TypeSpec('ArrayIndex', constrained={'Marker': 'ArrayMarkerIndex', 'Node': 'ArrayNodeIndex', 'Object': 'ArrayObjectIndex', 'Sensor': 'ArraySensorIndex', 'Material': 'ArrayMaterialIndex'})

#--------------------------------------------------------------------- shapes
#the sizes for which a C++ type actually exists; anything else is a typo
vectorSizes          = {2: 'Vector2D', 3: 'Vector3D', 4: 'Vector4D',
                        6: 'Vector6D', 7: 'Vector7D', 9: 'Vector9D'}
matrixSizes          = {(2, 2): 'Matrix2D', (3, 3): 'Matrix3D', (6, 6): 'Matrix6D'}
indexTupleSizes      = {2: 'Index2', 4: 'Index4'}
nodeIndexTupleSizes  = {2: 'NodeIndex2', 3: 'NodeIndex3', 4: 'NodeIndex4'}


def _sized(table, key, what):
    if key not in table:
        raise ValueError(what + " " + repr(key) + " has no C++ type; available: "
                         + ", ".join([repr(k) for k in sorted(table)]))

    return table[key]


def TVectorND(n):
    """A fixed-size vector; only sizes with a C++ type are allowed - see vectorSizes above.
    Any other size raises, so a Vector5D fails here rather than in the compiler."""

    return TypeSpec(_sized(vectorSizes, n, "vector size"), size=n)


def TMatrixND(rows, columns):
    """A fixed-size matrix; only shapes with a C++ type are allowed - see matrixSizes above.
    Any other shape raises."""

    return TypeSpec(_sized(matrixSizes, (rows, columns), "matrix shape"),
                    size=(rows, columns))


def TIndexND(n, itemKind=None):
    """A fixed-size tuple of indices: Index2/Index4, or NodeIndex2/3/4 for node numbers."""
    table = nodeIndexTupleSizes if itemKind == ItemNode else indexTupleSizes

    return TypeSpec(_sized(table, n, "index tuple size"), size=n, itemKind=itemKind)


#--------------------------------------------------------------------- one-off types used by both
#types with no family - user-function signatures, containers, EXUDYN structs; most-used first
Tbool                              = TypeSpec('bool')
Tvoid                              = TypeSpec('void')
TString                            = TypeSpec('String')
TFloat4                            = TypeSpec('Float4')
TNumpyVector                       = TypeSpec('NumpyVector')
TNumpyMatrix                       = TypeSpec('NumpyMatrix')
TPyObject                          = TypeSpec('PyObject')      #any Python object: GetSystemJacobian gives a numpy array or a scipy matrix (#1529)
TOutputVariableType                = TypeSpec('OutputVariableType')
TContactImpactModel                = TypeSpec('ContactImpactModel')    #exu.ContactImpactModel or the int 0, 1, 2 (#3327)
TJournalBearingModel               = TypeSpec('JournalBearingModel')   #exu.JournalBearingModel or the int 0, 1 (#3335)
TJournalBearingFilm                = TypeSpec('JournalBearingFilm')    #exu.JournalBearingFilm or the int 0, 1 (#4114)
TContactPrimitiveType              = TypeSpec('ContactPrimitiveType')  #exu.ContactPrimitiveType or the int 0 to 3 (#3364)
TDistributedLoadType               = TypeSpec('DistributedLoadType')   #exu.DistributedLoadType or the int 0 to 3 (#3600)
TMarkerRotationMode                = TypeSpec('MarkerRotationMode')    #exu.MarkerRotationMode or the int 0 to 2 (#3613)
TPressureMode                      = TypeSpec('PressureMode')          #exu.PressureMode or the int 0 to 2 (#3976)
TMarkerType                        = TypeSpec('MarkerType')    #exu.MarkerType or the int of a combination by |, as Marker::Type (#3103)
TResizableVector                   = TypeSpec('ResizableVector')



#--------------------------------------------------------------------- the types of a user function
#A user function is written in a definition file as an ordinary Python function - a real def, with
#real annotations and a real docstring - and passed to the ItemParameter it belongs to
#(#2664). These names exist so that such a file stays ordinary Python:
#importable, readable in an editor, and not a string that has to be escaped.
#
#They are NOT re-implementations. The real MainSystem is in the compiled module; this is a name for
#an annotation, and what the documentation prints is the annotation as it is WRITTEN, read from the
#source with ast. The SIZE of an argument is not part of its type: it belongs in the argument's line
#of the docstring, as a formula, where it renders (maintainer, 2026-09-25).
import numpy as np                                                    # noqa: E402

Real = float
Index = int
Bool = bool


class MainSystem:
    """the MainSystem a user function is called with; the class itself is in the compiled module"""


class BodyGraphicsData:
    """the list of graphics dictionaries a graphics user function returns"""


class MatrixContainer:
    """a dense or sparse matrix, as the C++ interface exchanges it"""


class ConnectorMarkerList:
    """the list of exudyn.ConnectorMarker that the markerAccessUserFunction and the postNewtonStepUserFunction of ObjectConnectorUser get, one per marker (#2975)"""


class PostNewtonResult:
    """the tuple a postNewtonStepUserFunction of ObjectConnectorUser returns: (dataCoordinates, discontinuousError) or
    (dataCoordinates, discontinuousError, recommendedStepSize) (#3102)"""


#the array types. A user function receives and returns numpy arrays; these names say the SIZE where
#the size is fixed, because that is what the argument table of a user function has always said and
#what the C++ signature needs (StdVector3D and StdVector are not the same argument). A size that is
#not fixed is a formula in the argument's description instead.
Vector = np.ndarray
Vector2D = np.ndarray
Vector3D = np.ndarray
Vector6D = np.ndarray
Matrix3D = np.ndarray
Matrix6D = np.ndarray
NumpyMatrix = np.ndarray
Array = np.ndarray


class HT:
    """exudyn.HT, the frame of a marker in the user functions of ObjectConnectorUser and ObjectJointUser (#3183)"""


class Twist:
    """exudyn.Twist, the velocities of a marker in the forceUserFunction of ObjectConnectorUser (#3183)"""


class ConfigurationType:
    """exudyn.ConfigurationType"""


class OutputVariableType:
    """exudyn.OutputVariableType"""


#numpy is imported for np.ndarray in an annotation; it is the package's only mandatory dependency
_ndarray = np.ndarray


#%%************************************************************************************************
def _member(kind, fields):
    """Common body: check the required fields, record which constructor was used, and default
    cplusplusName to pythonName - which is what the old format meant by leaving that column
    empty."""
    fields = dict(fields)
    fields['kind'] = kind
    for name, value in sorted(fields.items()):
        if isinstance(value, _Required):
            raise ValueError(kind + ' ' + repr(fields.get('pythonName', '?')) + ': '
                             + name + ' is required and was not given')
    if not fields.get('cplusplusName', ''):
        fields['cplusplusName'] = fields.get('pythonName', '')

    return fields


#==================================================================================================
# ITEMS - nodes, objects, markers, loads, sensors
#==================================================================================================

#--------------------------------------------------------------------- destinations (items)
#combine with +, e.g. DestComp+DestParam
DestMain             = 'M'   #Main object
DestComp             = 'C'   #computational object
DestVisu             = 'V'   #visualization object
DestParam            = 'P'   #parameter structure

#--------------------------------------------------------------------- flags (items)
CFReadOnly           = 'R'   #read only; functions are always read only
CFConst              = 'C'   #const member function
CFMutable            = 'U'   #mutable: may be modified in const functions (temporary vectors)
CFNoInterface        = 'n'   #EXCLUDED from the Python dictionary interface. Inverted on
                             #purpose: 947 of 985 parameters are in the interface and 38
                             #are not - all of them temporaries or computed state - so
                             #stating the exception is shorter and says more. The letter
                             #is not one of the old format's; definitionLoader.py translates.
                             #NOTE: this flag is meaningless on a function. The generator
                             #reads the interface flag only inside a block guarded by
                             #lineType 'V' (pythonAutoGenerateObjects.py:1123), so the 'I'
                             #that 1755 of 1850 function rows carried never had an effect.
CFMustBeGiven        = 'Q'   #the default is only a placeholder outside the parameter's range
                             #(InvalidIndex for UInt, 0 for PReal, ...): Add<Kind> raises if it
                             #is not replaced; the validator requires the flag exactly there

#--------------------------------------------------------------------- default values (items)
DVInvalidIndex = CppValue('EXUstd::InvalidIndex', 'exudyn.InvalidIndex()',
                         'invalid (-1)')
DVDefaultColor = CppValue('Float4({-1.f,-1.f,-1.f,-1.f})', '[-1.,-1.,-1.,-1.]')
DVZeroVector3D = CppValue('Vector3D({0.,0.,0.})', '[0.,0.,0.]')

#--------------------------------------------------------------------- parent classes (items)
#CLOSED SETS. A new parent class cannot be introduced by editing a definition file: it needs
#hand-written C++ as well. So a free string here would buy nothing and hide a typo.
ParentClassCObject                  = 'CObject'
ParentClassCObjectBody              = 'CObjectBody'
ParentClassCObjectConnector         = 'CObjectConnector'
ParentClassCObjectConstraint        = 'CObjectConstraint'
ParentClassCObjectSuperElement      = 'CObjectSuperElement'
ParentClassCObjectANCFCable2DBase   = 'CObjectANCFCable2DBase'
ParentClassCNodeODE1                = 'CNodeODE1'
ParentClassCNodeODE2                = 'CNodeODE2'
ParentClassCNodeAE                  = 'CNodeAE'
ParentClassCNodeData                = 'CNodeData'
ParentClassCNodeRigidBody           = 'CNodeRigidBody'
ParentClassCMarker                  = 'CMarker'
ParentClassCLoad                    = 'CLoad'
ParentClassCSensor                  = 'CSensor'

MainParentClassMainObject           = 'MainObject'
MainParentClassMainObjectBody       = 'MainObjectBody'
MainParentClassMainObjectConnector  = 'MainObjectConnector'
MainParentClassMainNode             = 'MainNode'
MainParentClassMainMarker           = 'MainMarker'
MainParentClassMainLoad             = 'MainLoad'
MainParentClassMainSensor           = 'MainSensor'

VisuParentClassVisualizationObject             = 'VisualizationObject'
VisuParentClassVisualizationObjectSuperElement = 'VisualizationObjectSuperElement'
VisuParentClassVisualizationNode               = 'VisualizationNode'
VisuParentClassVisualizationMarker             = 'VisualizationMarker'
VisuParentClassVisualizationLoad               = 'VisualizationLoad'
VisuParentClassVisualizationSensor             = 'VisualizationSensor'

#--------------------------------------------------------------------- class and object types
#CLOSED SETS as well; classType additionally selects the itemDefs file a definition belongs in.
ClassTypeNode        = 'Node'
ClassTypeObject      = 'Object'
ClassTypeMarker      = 'Marker'
ClassTypeLoad        = 'Load'
ClassTypeSensor      = 'Sensor'

ObjectTypeObject        = 'Object'
ObjectTypeBody          = 'Body'
ObjectTypeConnector     = 'Connector'
ObjectTypeContact       = 'Contact'     #a connector acting where shapes touch: a group of its own in the documentation (#3344)
ObjectTypeConstraint    = 'Constraint'
ObjectTypeJoint         = 'Joint'
ObjectTypeFiniteElement = 'FiniteElement'
ObjectTypeSuperElement  = 'SuperElement'

#--------------------------------------------------------------------- one-off types used only by items
TBool                              = TypeSpec('Bool')
TCObjectType                       = TypeSpec('CObjectType')
TVector                            = TypeSpec('Vector')
TPyMatrixContainer                 = TypeSpec('PyMatrixContainer')
TResizableMatrix                   = TypeSpec('ResizableMatrix')
TSensorType                        = TypeSpec('SensorType')
TBodyGraphicsData                  = TypeSpec('BodyGraphicsData')
TVector3DList                      = TypeSpec('Vector3DList')
TVector6DList                      = TypeSpec('Vector6DList')
TLinkedDataVector                  = TypeSpec('LinkedDataVector')
TLoadType                          = TypeSpec('LoadType')
TMatrix3DList                      = TypeSpec('Matrix3DList')
TNumpyMatrixI                      = TypeSpec('NumpyMatrixI')
THomogeneousTransformationList              = TypeSpec('HomogeneousTransformationList')
TBeamSection                       = TypeSpec('BeamSection')
TBeamSectionGeometry               = TypeSpec('BeamSectionGeometry')
THomogeneousTransformation         = TypeSpec('HomogeneousTransformation')
THomogeneousTransformationList     = TypeSpec('HomogeneousTransformationList')
TAccessFunctionType                = TypeSpec('AccessFunctionType')
TBodyGraphicsDataList              = TypeSpec('BodyGraphicsDataList')
TCNodeGroup                        = TypeSpec('CNodeGroup')
TJointTypeList                     = TypeSpec('JointTypeList')
TStringList                        = TypeSpec('StringList')    #a list of str in Python, std::vector<STDstring> in C++
TSuperElementMarkerInterface       = TypeSpec('SuperElementMarkerInterface') #the interface of the superelement markers, C++ only (#3450)
TCMarkerSuperElementRigid          = TypeSpec('CMarkerSuperElementRigid') #the pose of MarkerSuperElementInterface, C++ only
TCurve                             = TypeSpec('EGeometry::Curve') #the curve of the curve markers, C++ only
TSurface                           = TypeSpec('EGeometry::Surface') #the surface of the surface markers, C++ only
TSTDstring                         = TypeSpec('STDstring')

#--------------------------------------------------------------------- user-function signatures
#the C++ std::function each PyFunction... type stands for; the generators render the stored
#member (PythonUserFunctionBase< ... >), the Python interface and the docs from it. Names must
#start with 'PyFunction'. The user functions of the ITEMS are not listed: each is a def in its
#definition file, and ItemDefinition adds 'PyFunction<Item><Parameter>' with the std::function of the
#def's annotations (UserFunctionSignature, #2664); what stays here is the MainSystem's
userFunctionSignatures = {'KeyPressUserFunction': 'std::function<bool(int, int, int)>', #renderer key press (VisualizationSettings.interactive)
                          #for MainSystem => see other MainSystemUserFunctions
                          'PyFunctionBoolMbsScalar': 'std::function<bool(const MainSystem&,Real)>',#PreStepUserFunction, PostStepUserFunction
                          'PyFunctionVector2DMbsScalar': 'std::function<StdVector2D(const MainSystem&,Real)>',#PreStepUserFunction, PostStepUserFunction
                          }


#%%************************************************************************************************
def ItemParameter(type=Required, destination=Required, pythonName=Required,
                  defaultValue=Required, description=Required,
                  cFlags='', size='', args='', cplusplusName='',
                  fromParent=False, deprecated=None, userFunction=None, userFunctionExample=None, partOfHT='',
                  htListOf=None, fromSection=None):
    #fromSection: for a section parameter of a beam or plate, where it comes from in the section the item class takes
    #as sectionData: a member of the section ('massPerLength', 'thickness') or an entry of one of its matrices
    #('stiffnessMatrix[5][5]'); a list of entries that must be equal, e.g. the two bending stiffnesses of an
    #isotropic cable; sectionData is a parameter of the item class only, which fills these parameters
    #htListOf: for a list of HTs (THomogeneousTransformationList), the names of the list of rotations (a
    #TMatrix3DList) and of translations (a TVector3DList) it is composed of: those are stored, the list of HTs
    #reads and writes them; it defaults to None, "not given" (#2798)
    #partOfHT: for the position (a Vector3D) or the rotation (a Matrix3D) of a frame, the name of the
    #HomogeneousTransformation parameter it is part of: C++ stores only the HT, and the part reads and
    #writes its share of it; the HT and its parts default to None, "not given" (#2793)
    #userFunction: for a parameter that IS a user function, the Python def that says what its
    #arguments are called, what they are, and what they mean - see the header of
    #tools/generators/userFunctionModel.py (#2664); such a parameter has no type=: its C++ signature is
    #that of the def, see ItemDefinition
    #userFunctionExample: the Python code shown under the generated block, as text; it is a script
    #and not a function, so it cannot be a def, and it is fenced as python by the emitter
    if userFunction is not None:
        if not isinstance(type, _Required):
            raise ValueError('ItemParameter ' + repr(pythonName) + ': a user function takes its type from its def; '
                             'leave type= out')
        type = TypeSpec('PyFunction') #completed by ItemDefinition, which knows the item
    return _member('ItemParameter', locals())


#the C++ type of each annotation a user function def may carry: the std::function of an item's user
#function is derived from its def (#2664)
annotationToCpp = {'MainSystem': 'const MainSystem&', 'Real': 'Real', 'Index': 'Index', 'Bool': 'bool',
                   'Vector': 'StdVector', 'Vector2D': 'StdVector2D', 'Vector3D': 'StdVector3D', 'Vector6D': 'StdVector6D',
                   'Matrix3D': 'StdMatrix3D', 'Matrix6D': 'StdMatrix6D', 'NumpyMatrix': 'NumpyMatrix',
                   'Array': 'StdArrayIndex', 'ConfigurationType': 'ConfigurationType', 'OutputVariableType': 'OutputVariableType',
                   'BodyGraphicsData': 'py::object', 'MatrixContainer': 'py::object',
                   'ConnectorMarkerList': 'py::object', 'PostNewtonResult': 'py::object', 'None': 'void',
                   'HT': 'HomogeneousTransformation', 'Twist': 'Twist'}
#an argument of a size known only at run time is passed by const reference, not copied (#2996)
annotationToCppArgument = {'Vector': 'const StdVector&', 'HT': 'const HomogeneousTransformation&', 'Twist': 'const Twist&'}


#the user functions whose result is a matrix, by type name: a symbolic user function returns an esym.Matrix for them
#(#3020)
userFunctionMatrixResults = {}

def UserFunctionReturnAnnotation(function):
    """the return annotation of a user function def, as it is written"""
    import ast
    import inspect
    import textwrap
    node = ast.parse(textwrap.dedent(inspect.getsource(function))).body[0]
    return ast.unparse(node.returns) if node.returns is not None else 'None'


def UserFunctionSignature(function):
    """the std::function<...> of a user function def, from its annotations as they are written"""
    import ast
    import inspect
    import textwrap
    node = ast.parse(textwrap.dedent(inspect.getsource(function))).body[0]
    def Cpp(annotation, isArgument):
        name = ast.unparse(annotation) if annotation is not None else 'None'
        if name not in annotationToCpp:
            raise ValueError(function.__name__ + ': the annotation ' + repr(name) + ' has no C++ type - use one of '
                             + ', '.join(annotationToCpp))
        if isArgument and name in annotationToCppArgument:
            return annotationToCppArgument[name]
        return annotationToCpp[name]
    return ('std::function<' + Cpp(node.returns, False) + '('
            + ','.join(Cpp(argument.annotation, True) for argument in node.args.args) + ')>')


#%%************************************************************************************************
def ItemFunction(type=Required, destination=Required, pythonName=Required,
                 description=Required,
                 cFlags='', implementation=None, args='', size='', cplusplusName='',
                 isVirtual=True, isStatic=False):
    return _member('ItemFunction', locals())


#%%************************************************************************************************
def ItemOutputVariable(outputVariable, description, condition=None, components=None):
    """One output variable an item provides. outputVariable is a constant from
    outputVariableTypes.py (OVPosition, OVForceLocal, ...), so a typo is a NameError here rather
    than a key that silently never matches; description is the text shown in the reference
    tables, and may be one of the shared texts in outputVariableDescriptions.py. condition: a C++
    expression of the computational object; the item provides the variable only where it is true,
    e.g. where a user function is given (#2989). components: the components of a vector output,
    a list of (name, description) - the names are the default names of the sensor values for the
    legends (CObject::GetOutputVariableComponentNames, exudyn.types), the descriptions go into
    the table of the page; for OVInfo they are required (#4115). Their number is the constant
    numberOfComponents<variable> of the computational class, which the C++ of the item checks
    its values against with a static_assert (#4137)."""

    if outputVariable.name == 'Info' and not components:
        raise ValueError('ItemOutputVariable(OVInfo): the components (name, description) are required')
    return {'outputVariable': outputVariable, 'description': description, 'condition': condition,
            'components': components}


#%%************************************************************************************************
def ItemFunctionLib(pythonName, type, destination, classType=None, parentClass=None,
                    description=Required, cFlags='', args='', implementation=None,
                    isVirtual=True, isStatic=False):
    """One entry of definitions/itemFunctions.py: the declaration that items sharing this function
    would otherwise each restate, plus the description they share.

    classType is None where the declaration is the same for every item type - UpdateGraphics and
    CheckPreAssembleConsistency - and parentClass is None where it is the same for every parent
    within that item type, which is the usual case. Either is named only where the item type or
    the parent actually changes the declaration."""

    if isinstance(description, _Required):
        raise ValueError('ItemFunctionLib ' + repr(pythonName) + ': description is required'
                         + ' and was not given')

    return {'classType': classType, 'parentClass': parentClass, 'pythonName': pythonName,
            'type': type, 'destination': destination, 'description': description,
            'cFlags': cFlags, 'args': args, 'implementation': implementation,
            'isVirtual': isVirtual, 'isStatic': isStatic}


#%%************************************************************************************************
def ItemFunctionDef(pythonName, implementation=None, description=None,
                    destination=None, cFlags=None, args=None, cplusplusName=''):
    """Use site: this item overrides a function whose declaration is in the library. The entry is
    found from the class this member belongs to - its classType and cParentClass - and the name.

    destination, cFlags and args default to None and are given only where the name alone is
    ambiguous: the const and non-const halves of an accessor pair, two argument lists under one
    name, and the names used for both a computation and a visualization function. A missing one
    is an error listing the alternatives, not a silent pick.

    description is None unless the text is genuinely item-specific; implementation is None for a
    declaration the .cpp defines, '' for an empty body, and a string for a body."""

    return {'kind': 'ItemFunctionRef', 'pythonName': pythonName,
            'implementation': implementation, 'description': description,
            'destination': destination, 'cFlags': cFlags, 'args': args,
            'cplusplusName': cplusplusName}


def _TypeSumImplementation(cppName, types, conditional=()):
    """C++ body returning a bit combination of the enum cppName ('Node::Type', 'Marker::Type' or
    'AccessFunctionType'), validated against definitions/enumTypes.py"""
    import enumTypes
    valueNames = [value.name for enumType in enumTypes.enumTypes if enumType.cppName == cppName
                  for value in enumType.values]
    if not valueNames:
        raise ValueError('no enum ' + repr(cppName) + ' in definitions/enumTypes.py')
    for name in list(types) + [c[0] for c in conditional]:
        if name == '_None' or name not in valueNames:
            raise ValueError(repr(name) + ' is not a value of ' + cppName)
    scope = cppName[:-len('::Type')] if cppName.endswith('::Type') else cppName
    terms = ['(Index)' + scope + '::' + name for name in types]
    #several parameters for one type: the type once, if one of them is not zero (#2131)
    conditionalNames = list(dict.fromkeys(c[0] for c in conditional))
    terms += ['(' + ' || '.join('parameters.' + parameter + ' != 0' for (n, parameter) in conditional if n == name) + ')*(Index)'
              + scope + '::' + name for name in conditionalNames]
    if not terms:
        return 'return ' + scope + '::_None;'
    if len(terms) == 1 and not conditional:
        return 'return ' + scope + '::' + types[0] + ';'
    return 'return (' + cppName + ')(' + ' + '.join(terms) + ');'


def ItemRequestedTypes(kind, types, conditional=(), description=None):
    """Use site: the node or marker types an object (or load) requires, as a declared list instead
    of C++ written into the definition. kind is 'Node' or 'Marker'; types are
    value names of Node::Type / Marker::Type in definitions/enumTypes.py, combined as bits; an empty
    list is _None (no single type can be required). conditional holds (typeName, parameterName)
    pairs: the type is added when that parameter is not zero, or one of the parameters of that type -
    the only condition the tree needs (ObjectContactSphereTriangle: Orientation with friction, rolling or drilling).
    Expands to GetRequested<kind>Type from definitions/itemFunctions.py with a generated body."""
    if kind not in ('Node', 'Marker'):
        raise ValueError('ItemRequestedTypes: kind must be Node or Marker, not ' + repr(kind))
    member = ItemFunctionDef('GetRequested' + kind + 'Type',
                             implementation=_TypeSumImplementation(kind + '::Type', types, conditional),
                             description=description)
    member['requestedTypes'] = list(types)
    member['conditionalTypes'] = [tuple(c) for c in conditional]
    return member


def ItemConnectorInterface(markers, constraint=False, jacobian=True, markerDataPath=False, velocityDerivative=False):
    """Use site: the connector computes on the connector interface (#2745) with the L2 chain of its kind of markers -
    markers is 'Position', 'Rigid' or 'Coordinate'. Declares the overrides of CObjectConnector that call the chain
    (ComputeODE2LHSConnector, ComputeJacobianODE2Connector), or for a constraint those of CObjectConstraint
    (equations, C_q, reaction forces), as a list to unpack into the members: *ItemConnectorInterface('Position').
    jacobian=False: the connector keeps the Jacobian of the path of the marker data; jacobian='numerical': its Jacobian is
    the local numerical differentiation of its force by the kinematics of the markers, chained as the automatic one
    (#3201), for a connector whose force is not written for automatic differentiation ('Rigid' and 'Coordinate');
    the chains of 'Rigid' and 'Position' markers contain dv/dq and domega/dq of the markers that provide them (#4319);
    velocityDerivative=True: the connector requests them of every marker - friction, rolling, coordinate markers -, and
    is differentiated by the system where a marker does not provide them. A constraint computes on the
    interface while it is active and at position level; for the inactive one - lambda = 0 - its functions of the path of
    the marker data are declared here, unless markerDataPath=True: the constraint has its own, because it also works at
    velocity level (ObjectConnectorCoordinate)."""
    if markers not in ('Position', 'Rigid', 'Coordinate'):
        raise ValueError('ItemConnectorInterface: markers must be Position, Rigid or Coordinate, not ' + repr(markers))
    system = 'const CSystemData& systemData, TemporaryComputationData& temp, '
    if constraint:
        return [
            ItemFunction(type=TBool, destination=DestComp, cFlags=CFConst, pythonName='ComputeAlgebraicEquationsConnector',
                args=system + 'bool velocityLevel, Vector& localAE',
                implementation='if (!OnConnectorInterface()) { return false; } ConstraintEquations' + markers
                    + 'Markers(systemData, temp, *this, velocityLevel, localAE); return true;',
                description='the equations on the connector interface of ' + markers.lower() + ' markers'),
            ItemFunction(type=TBool, destination=DestComp, cFlags=CFConst, pythonName='ComputeJacobianAEConnector',
                args=system + 'ResizableMatrix& jacobianAE_ODE2',
                implementation='if (!OnConnectorInterface()) { return false; } ConstraintJacobian' + markers
                    + 'Markers(systemData, temp, *this, jacobianAE_ODE2); return true;',
                description='C_q by automatic differentiation of the equations (#2745)'),
            ItemFunction(type=TBool, destination=DestComp, cFlags=CFConst, pythonName='ComputeReactionForcesConnector',
                args=system + 'const Vector& reactionForces, Vector& localODE2',
                implementation='if (!OnConnectorInterface()) { return false; } ConstraintReactionForces' + markers
                    + 'Markers(systemData, temp, *this, reactionForces, localODE2); return true;',
                description='C_q^T lambda per marker, without forming C_q (#2745)'),
            ] + ([] if markerDataPath else [
            ItemFunctionDef('ComputeAlgebraicEquations',
                args='Vector& algebraicEquations, const MarkerDataStructure& markerData, Real t, bool velocityLevel = false',
                implementation='CHECKandTHROW(!IsActive(), "ComputeAlgebraicEquations: an active constraint computes on the connector interface"); '
                    'algebraicEquations.CopyFrom(markerData.GetLagrangeMultipliers());',
                description='the equations of the inactive constraint, lambda = 0; the active one computes on the connector interface (#2745)'),
            ItemFunctionDef('ComputeJacobianAE',
                implementation='CHECKandTHROW(!IsActive(), "ComputeJacobianAE: an active constraint computes on the connector interface"); '
                    'jacobian_AE.SetScalarMatrix(GetAlgebraicEquationsSize(), 1.);',
                description='the Jacobian of the inactive constraint, d(lambda)/d(lambda); the active one computes on the connector interface (#2745)'),
            ])
    members = [
        ItemFunction(type=TBool, destination=DestComp, cFlags=CFConst, pythonName='ComputeODE2LHSConnector',
            args=system + 'Vector& localODE2Lhs',
            implementation='ConnectorODE2LHS' + markers + 'Markers(systemData, temp, *this, localODE2Lhs); return true;',
            description='the right-hand side on the connector interface of ' + markers.lower() + ' markers'),
        ]
    if jacobian == 'numerical' and markers == 'Position':
        raise ValueError("ItemConnectorInterface: jacobian='numerical' is implemented for Rigid and Coordinate markers")
    if velocityDerivative and jacobian != 'numerical':
        raise ValueError("ItemConnectorInterface: velocityDerivative needs jacobian='numerical'")
    if jacobian:
        members.append(ItemFunction(type=TBool, destination=DestComp, cFlags=CFConst, pythonName='ComputeJacobianODE2Connector',
            args=system + 'Real factorODE2, Real factorODE2_t, bool jacobianDerivativeNonZero',
            implementation='ConnectorJacobianODE2' + markers + ('MarkersNumerical' if jacobian == 'numerical' else 'Markers')
                + '(systemData, temp, *this, factorODE2, factorODE2_t, jacobianDerivativeNonZero); return true;',
            description=('the Jacobian by local numerical differentiation of the force by the marker kinematics (#3201)'
                         if jacobian == 'numerical' else 'the Jacobian by automatic differentiation of the force (#2745)')))
    if velocityDerivative:
        members.append(ItemFunction(type=TBool, destination=DestComp, cFlags=CFConst, pythonName='RequestsVelocityDerivative',
            implementation='return true;',
            description='its Jacobian needs dv/dq and domega/dq of every marker; else CSystem differentiates it (#3201)'))
    return members


def ItemTypes(kind, types, description, implementation=None):
    """Use site: the type bits of a node or marker (GetType), as a declared list (revision plan step
    83c); kind is 'Node' or 'Marker', types are value names of Node::Type / Marker::Type; implementation: the C++ of
    an item whose types depend on its parameters, types then the most it has (MarkerBodyUser, #3065)"""
    if kind not in ('Node', 'Marker'):
        raise ValueError('ItemTypes: kind must be Node or Marker, not ' + repr(kind))
    member = ItemFunction(type=kind + '::Type', destination=DestComp, cFlags=CFConst,
                          pythonName='GetType',
                          implementation=implementation if implementation is not None
                              else _TypeSumImplementation(kind + '::Type', types),
                          description=description)
    member['itemTypes'] = list(types)
    return member


#the access function of each access type a body provides for markers and loads (#2744)
accessFunctionOfType = {'TranslationalVelocity_qt': 'GetPositionJacobian',
                        'AngularVelocity_qt': 'GetRotationJacobian',
                        'JacobianTtimesVector_q': 'GetJacobianTransposedTimesVectorDerivative',
                        'DisplacementMassIntegral_q': 'GetMassWeightedPositionJacobian'}
#the access functions a hand-written parent class provides to its objects; the definition validator (rule 7)
#checks this table against the C++ headers
parentClassAccessFunctions = {'CObjectANCFCable2DBase': ['GetPositionJacobian', 'GetRotationJacobian',
                                                         'GetMassWeightedPositionJacobian']}
#the order in which GetAccessFunctionTypes adds the types
_accessFunctionTypeOrder = ['TranslationalVelocity_qt', 'AngularVelocity_qt', 'JacobianTtimesVector_q',
                            'DisplacementMassIntegral_q', 'SuperElement', 'KinematicTree', 'OwnMarkersOnly']


def ItemAccessFunctionTypes(ownMarkers=None, ownMarkerTypes=(), description=None):
    """Use site: the access functions an object provides for markers and loads (GetAccessFunctionTypes). The types
    of the body markers are NOT declared: ItemDefinition derives them from the access functions the object provides
    (accessFunctionOfType: GetPositionJacobian means TranslationalVelocity_qt, ...), so that the two cannot drift
    (#2744). ownMarkers='SuperElement' or 'KinematicTree': the object also serves markers of its own, which need
    the ownMarkerTypes (a MarkerSuperElementRigid the position and the rotation); an object that serves only its own
    markers - it provides none of the access functions - adds OwnMarkersOnly, with which CSystem::CheckSystemIntegrity
    refuses the general body markers (#2734)"""
    if ownMarkers not in (None, 'SuperElement', 'KinematicTree'):
        raise ValueError('ItemAccessFunctionTypes: ownMarkers must be None, SuperElement or KinematicTree')
    member = ItemFunctionDef('GetAccessFunctionTypes', description=description) #implementation: ItemDefinition
    member['deriveAccess'] = True
    member['ownMarkers'] = ownMarkers
    member['ownMarkerTypes'] = list(ownMarkerTypes)
    return member


def _DeriveAccessFunctionTypes(member, members, parentClass):
    """GetAccessFunctionTypes of an object from the access functions it provides (#2744)"""
    provided = set(m['pythonName'] for m in members if 'Function' in m['kind'])
    provided.update(parentClassAccessFunctions.get(parentClass, []))
    bodyTypes = [accessType for (accessType, function) in accessFunctionOfType.items() if function in provided]
    types = set(bodyTypes + member['ownMarkerTypes'])
    if member['ownMarkers'] is not None:
        types.add(member['ownMarkers'])
    declared = [name for name in _accessFunctionTypeOrder if name in types]
    #the mass integral alone serves MarkerBodyMass, no marker at a local position (#3531)
    ownMarkersOnly = member['ownMarkers'] is not None and all(t == 'DisplacementMassIntegral_q' for t in bodyTypes)
    member['implementation'] = _TypeSumImplementation('AccessFunctionType', declared + (['OwnMarkersOnly'] if ownMarkersOnly else []))
    member['accessFunctionTypes'] = declared
    member['bodyAccessFunctionTypes'] = bodyTypes
    member['bodyMarkers'] = not ownMarkersOnly


_functionLibrary = None


def _Library():
    """Loaded on first use, so definitionTypes.py and itemFunctions.py do not import each other."""
    global _functionLibrary
    if _functionLibrary is None:
        import itemFunctions
        _functionLibrary = itemFunctions.itemFunctionLibrary

    return _functionLibrary


def _ResolveFunctionReference(reference, className, classType, parentClass):
    candidates = [e for e in _Library()
                  if e['pythonName'] == reference['pythonName']
                  and (e['classType'] is None or e['classType'] == classType)
                  and (e['parentClass'] is None or e['parentClass'] == parentClass)]
    for field in ('destination', 'cFlags', 'args'):
        if reference[field] is not None:
            candidates = [e for e in candidates if e[field] == reference[field]]

    where = className + '.' + reference['pythonName']
    if not candidates:
        raise ValueError(where + ': no entry in definitions/itemFunctions.py for classType '
                         + repr(classType) + ' and parent class ' + repr(parentClass)
                         + ' - add one, or write the function out with ItemFunction(...)')
    if len(candidates) > 1:
        raise ValueError(where + ': ' + str(len(candidates)) + ' library entries match; say which'
                         + ' with destination=, cFlags= or args=. Alternatives: '
                         + '; '.join(repr(e['type']) + ' destination='
                                     + repr(e['destination']) + ' cFlags=' + repr(e['cFlags'])
                                     + ' args=' + repr(e['args']) for e in candidates))

    entry = candidates[0]
    member = dict(entry)
    member.pop('classType')
    member.pop('parentClass')
    member['kind'] = 'ItemFunction'
    member['implementation'] = reference['implementation']
    if reference['description'] is not None:
        member['description'] = reference['description']
    member['cplusplusName'] = reference['cplusplusName'] or reference['pythonName']
    for key in ('requestedTypes', 'conditionalTypes', 'deriveAccess', 'ownMarkers', 'ownMarkerTypes'): #declared lists
        if key in reference:
            member[key] = reference[key]

    return member


#%%************************************************************************************************
def ItemKindDefinition(kind, overallDescription, detailedDescription='', drawing='', drawingSettings=[]):
    """Use site: what all items of one kind have in common - the page of the kind in the reference
    manual (#2725). kind is the name of that page: 'Nodes', 'Objects (Body)', ..., 'Sensors';
    overallDescription is the paragraph under its heading, detailedDescription the general section
    that every item of the kind refers to - a page of its own, 'General info for all nodes', the
    first entry of the kind (#2739); drawing is how every item of the kind is drawn, and drawingSettings the visualization
    settings that this drawing reads, as 'nodes.defaultSize' - an item names only those beyond them (#2840)"""
    return {'kind': kind, 'overallDescription': overallDescription,
            'detailedDescription': detailedDescription, 'drawing': drawing, 'drawingSettings': list(drawingSettings)}


#==================================================================================================
# MATERIALS - the material types and the laws of their groups (#3522)
#==================================================================================================
#A material type (MaterialSolidBasic, ...) is named by its solid law; a law (LawDampingRayleigh, ...) is the content of
#one group of a material type, its parameter damping, ... . Both are Python classes of exudyn.itemInterface and pages of
#the reference manual; the C++ side (src/System/CMaterial.h, MainMaterial.h) is written by hand, and the test model
#materialItemsTest.py compares the two
ClassTypeMaterial    = 'Material'   #a material type, the type name its class name without 'Material'
ClassTypeLaw         = 'Law'        #a law of a group, the type name its class name without 'Law'

def MaterialParameter(pythonName, type, defaultValue, description, group='', userFunction=None, userFunctionExample=''):
    """a parameter of a material type or a law; group: the parameter holds a law of this group (damping, ...), its
    type is the class of the default law and its default that law with its defaults; userFunction: the Python def of a
    parameter that is a user function, as for ItemParameter - its type is then set by MaterialDefinition"""
    if userFunction is not None:
        type = TypeSpec('PyFunction') #completed by MaterialDefinition, which knows the class
    return {'kind': 'MaterialParameter', 'pythonName': pythonName, 'type': type, 'defaultValue': defaultValue,
            'description': description, 'group': group, 'userFunction': userFunction,
            'userFunctionExample': userFunctionExample}


def MaterialDefinition(className, members, overallDescription, active, detailedDescription='', group=''):
    """a material type or a law (#3522); active = ('any' or 'all', [parameter names]): the rule when the solid law of
    a material type, or the law, is active - any or all of these parameters non-zero (docs/dev/internals/materials.md, M8); group: the
    group a law belongs to, empty for a material type"""
    for (prefix, classType) in [('Material', ClassTypeMaterial), ('Law', ClassTypeLaw)]:
        if className.startswith(prefix):
            break
    else:
        raise ValueError(className + ': a material type starts with Material, a law with Law')
    if (classType == ClassTypeLaw) != (group != ''):
        raise ValueError(className + ': a law names its group, a material type has none')
    names = [member['pythonName'] for member in members]
    if active[0] not in ('any', 'all') or not set(active[1]) <= set(names):
        raise ValueError(className + ': active is (any|all, [names of its parameters])')
    #a user function's type is its own, PyFunction<Class><Parameter>, with the std::function of its def, as of an item
    for member in members:
        if member.get('userFunction') is not None:
            name = 'PyFunction' + className + member['pythonName'][0].upper() + member['pythonName'][1:]
            member['type'] = TypeSpec(name)
            userFunctionSignatures[name] = UserFunctionSignature(member['userFunction'])
            userFunctionMatrixResults[name] = False
    return {'className': className, 'classType': classType, 'typeName': className[len(prefix):], 'members': members,
            'overallDescription': overallDescription, 'detailedDescription': detailedDescription,
            'active': active, 'group': group}


#%%************************************************************************************************
def ItemDefinition(className, members, **header):
    #a member written as ItemFunctionDef(...) is expanded here, where the class this member
    #belongs to is known - the library entry is found from its classType and cParentClass
    members = [_ResolveFunctionReference(m, className, header.get('classType', ''),
                                         header.get('cParentClass', ''))
               if m.get('kind') == 'ItemFunctionRef' else m
               for m in members]
    header['className'] = className
    header['members'] = members
    #a deprecated item (deprecated=Deprecated(since, expires, advice=...)) says so first in its description (#3693)
    deprecated = header.get('deprecated')
    if deprecated is not None:
        if not deprecated.advice:
            raise ValueError(className + ': a deprecated item needs advice=, what to use instead')
        header['overallDescription'] = (deprecated.Note(markdown=True) + '. ' + header.get('overallDescription', ''))
    for member in members:
        if member.get('deriveAccess', False):
            _DeriveAccessFunctionTypes(member, members, header.get('cParentClass', ''))
    #a user function's type is its own, PyFunction<Item><Parameter>, with the std::function of its def (#2664)
    for member in members:
        if member.get('userFunction') is not None:
            name = 'PyFunction' + className + member['pythonName'][0].upper() + member['pythonName'][1:]
            member['type'] = TypeSpec(name)
            userFunctionSignatures[name] = UserFunctionSignature(member['userFunction'])
            userFunctionMatrixResults[name] = UserFunctionReturnAnnotation(member['userFunction']) in ['MatrixContainer', 'NumpyMatrix']

    return header


#==================================================================================================
# STRUCTURES - settings, solver and system structures
#==================================================================================================

#--------------------------------------------------------------------- flags (structures)
SFNoDictType         = 'D'   #no dictionary with type info - NOTE: the legend gives D twice, also
                             #as "definition only"; the generator decides by context
#NOTE: there is no SFSubstructure constant. 'substructure' is DERIVED - it means exactly
#      'the type names one of the structures defined in these files', which held for all 71
#      of them, so declaring it as well was a second statement of the same fact.
SFReturnCopy         = 'V'   #return value policy: copy
SFPybindArgs         = 'G'   #add args for pybind
SFConst              = 'C'   #const function
SFNoPybind           = 'N'   #not in the Python interface (pybind11, stubs, dictionaries, docs); members
                             #without it are in the interface - the generators read that as 'P'
SFDeprecated         = 'X'   #deprecated; the description links to the relocated value

def DeprecationNote(since, expires, advice='', markdown=False):
    """the one text that marks a deprecated name where the reader meets it - the table row of a parameter or a
    setting, the reference of a function, a docstring: 'DEPRECATED (since 1.12.244, removed in 2031): advice',
    DEPRECATED in bold in Markdown; the caller puts it first (#3860)"""
    note = ('**DEPRECATED**' if markdown else 'DEPRECATED') + ' (since ' + str(since) + ', removed in ' + str(expires) + ')'
    return note + (': ' + advice if advice else '')


class Deprecated:
    """When a member was deprecated and when it is to be removed. This used to be stored in
    defaultValue as the string 'version;EXP=year' - a deprecated member has no default value, so
    the field was free - and the generator that reads it says "workaround" in its own comment
    (pythonAutoGenerateSystemStructures.py:149). Two facts in one string, parsed by splitting on
    a semicolon, are now two fields.

    advice: only for an item parameter that STAYS a parameter but is deprecated - there is no new name to forward
    to (rotationMarker0/1 of the joints, #2804): what to do instead, for the warning, the page and exudev scripts. Without
    advice, a deprecated item parameter is a rename and its description is the new name (#2589)."""

    def __init__(self, since, expires, advice=None):
        self.since = since
        self.expires = expires
        self.advice = advice

    def Note(self, advice=None, markdown=False):
        """the DeprecationNote of this deprecation; advice: its own advice if None"""
        return DeprecationNote(self.since, self.expires, self.advice if advice is None else advice, markdown)

    def ToCpp(self):
        """the single string the old format stored"""
        return str(self.since) + ';EXP=' + str(self.expires)

    def __repr__(self):
        return ('Deprecated(' + repr(self.since) + ', ' + repr(self.expires)
                + ('' if self.advice is None else ', advice=' + repr(self.advice)) + ')')


#--------------------------------------------------------------------- one-off types used only by structures
TFloat2                            = TypeSpec('Float2')
TFloat3                            = TypeSpec('Float3')
TMatrixI                           = TypeSpec('MatrixI')       #a matrix of integers, a list of lists in Python (#3237)
TIndexMap                          = TypeSpec('IndexMap')      #integers to integers, a dict in Python (#3633)
TResizableVectorParallel           = TypeSpec('ResizableVectorParallel')
TFileName                          = TypeSpec('FileName')
TInt                               = TypeSpec('Int')
TGeneralMatrixEXUdense             = TypeSpec('GeneralMatrixEXUdense')
TGeneralMatrixEigenSparse          = TypeSpec('GeneralMatrixEigenSparse')
TLinearSolverType                  = TypeSpec('LinearSolverType')
TKeyPressUserFunction              = TypeSpec('KeyPressUserFunction')
TStdArray33F                       = TypeSpec('StdArray33F')
TStdArray22F                       = TypeSpec('StdArray22F')     #a 2x2 float matrix, [[a, b], [c, d]] in Python (#3251)
TArrayFloat                        = TypeSpec('ArrayFloat')
TCSolverExplicitTimeInt            = TypeSpec('CSolverExplicitTimeInt')
TCSolverImplicitSecondOrderTimeIntUserFunction = TypeSpec('CSolverImplicitSecondOrderTimeIntUserFunction')
TCSolverStatic                     = TypeSpec('CSolverStatic')
TCSolverKinematic                  = TypeSpec('CSolverKinematic')
TCrossSectionType                  = TypeSpec('CrossSectionType')
TDynamicSolverType                 = TypeSpec('DynamicSolverType')
TItemType                          = TypeSpec('ItemType')
TTemporaryComputationData          = TypeSpec('TemporaryComputationData')
TTemporaryComputationDataArray     = TypeSpec('TemporaryComputationDataArray')
TVector2DList                      = TypeSpec('Vector2DList')


#%%************************************************************************************************
def StructureParameter(type=Required, pythonName=Required, defaultValue=Required,
                       description=Required,
                       cFlags='', size='', args='', cplusplusName='',
                       isLinked=False, fromParent=False, deprecated=None,
                       memberDefaults=None):
    """one member of a structure

    memberDefaults is only for a member whose type is another structure, and only where THIS
    instance starts from other values than the structure's own defaults: {subMemberName: value},
    each value written exactly as that sub-member's defaultValue would be. It is what makes
    raytracer.material1 a green matt material and openGL.light2 a disabled one, instead of a C++
    constructor somewhere setting them afterwards.
    """
    return _member('StructureParameter', locals())


#%%************************************************************************************************
def StructureFunction(type=Required, pythonName=Required, description=Required,
                      cFlags='', implementation=None, args='', size='', cplusplusName='',
                      isVirtual=True, isLinked=False):
    return _member('StructureFunction', locals())


#%%************************************************************************************************
def StructureDefinition(className, members, **header):
    header['className'] = className
    header['members'] = members

    return header
