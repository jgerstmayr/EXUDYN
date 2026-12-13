#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN definition file
#
# Details:  the section data of structural elements: BeamSection, BeamSectionGeometry and PlateSection.
#           The C++ classes are written by hand (src/Main/StructuralElementsDataStructures.h, the Python
#           side in src/Pymodules/PyStructuralElements.h); the calls are recorded by PybindInterface
#           (pybindTypes.py) and replayed by tools/generators/pybindEmitter.py into pybind_manual_classes.h,
#           the stub fragments and the Python-C++ interface documentation.
#
#           DESCRIPTIONS: read definitions/README.md, section "Writing a
#           description", before writing or changing one - what the text may
#           contain, and how it is checked.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-25
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from pybindTypes import *

pb = PybindInterface()

pb.CreateNewRSTfile('StructuralElements')

pb.AddDocu(text="""
The section data of the structural elements: the mechanical data of a beam section (BeamSection), which
ObjectANCFBeam and ObjectBeamGeometricallyExact take as sectionData, the geometry of a beam section for drawing
(BeamSectionGeometry), the sectionGeometry of their visualization, and the data of a plate section (PlateSection).
Each class is created empty, with the members zero, or with the members as keyword arguments, e.g.
exu.BeamSection(stiffnessMatrix=C, massPerLength=0.5); GetDictionary and SetDictionary convert it from and to a dict,
it can be pickled and copied, and its representation is the call that creates it.
""", section='Structural element data', sectionLevel=1, sectionLabel='sec:cinterface:structuralElements')


def Members(classStr, cClass, members, getSet='method'):
    """bind and document the members [(name, dataType, description), ...] of a class: getSet='method' binds
    PyGet<Name>/PySet<Name> of the class, otherwise the C++ text of getter and setter is given per member"""
    for member in members:
        (name, dataType, description) = member[:3]
        if len(member) > 3:
            (getter, setter) = member[3]
        else:
            Name = name[0].upper() + name[1:]
            (getter, setter) = ('&' + cClass + '::PyGet' + Name, '&' + cClass + '::PySet' + Name)
        pb.CppCode('        .def_property("' + name + '", ' + getter + ', ' + setter + ')\n')
        pb.DefDataAccess(name, description, dataType=dataType)


def DictionaryAndPickle(classStr, pyClassStr, getDictionary, setDictionary):
    """GetDictionary, SetDictionary, pickling, copying and the representation of a class"""
    pb.DefPyFunctionAccess(cClass=classStr, pyName='GetDictionary', cName=getDictionary, isLambdaFunction=True,
                           description='the members in a dict, with numpy arrays for the vectors and matrices',
                           returnType='dict')
    pb.DefPyFunctionAccess(cClass=classStr, pyName='SetDictionary', cName=setDictionary, isLambdaFunction=True,
                           argList=['d'], argTypes=['dict'],
                           description='set the members given in the dict d; the others stay; an unknown key raises a ValueError',
                           returnType='None')
    pb.CppCode('        .def(py::pickle(\n'
               '            [](const ' + classStr + '& self) { return py::make_tuple((' + getDictionary + ')(self)); },\n'
               '            [](const py::tuple& t) {\n'
               '                CHECKandTHROW(t.size() == 1, "' + pyClassStr + ': loading data with pickle received invalid data structure!", ExudynValueError);\n'
               '                ' + classStr + ' self;\n'
               '                (' + setDictionary + ')(self, py::cast<py::dict>(t[0]));\n'
               '                return self; }))\n')
    pb.CppCode('        .def("__copy__", [](const ' + classStr + '& self) { return ' + classStr + '(self); })\n')
    pb.CppCode('        .def("__deepcopy__", [](const ' + classStr + '& self, py::dict) { return ' + classStr + '(self); }, py::arg("memo"))\n')
    pb.CppCode('        .def("__repr__", [](const ' + classStr + '& self) { return PyStructuralElements::Representation((' + getDictionary + ')(self), "' + pyClassStr + '"); })\n')


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#BeamSection
classStr = 'PyBeamSection'
pyClassStr = 'BeamSection'

pb.DefPyStartClass(classStr, pyClassStr, r"""The mechanical data of a 2D or 3D beam section, in the local coordinates of the
section: $X$ along the beam axis, the neutral fiber of bending, and $Y$, $Z$ in the cross section. ObjectANCFBeam and
ObjectBeamGeometricallyExact take it as sectionData; an entry a beam cannot represent, e.g. an off-diagonal entry for
ObjectANCFBeam, raises an error when the beam is created.""", subSection=True, labelName='sec:BeamSection')

pb.DefStartTable(pyClassStr)

pb.CppCode('        .def(py::init<const py::object&, const py::object&, const py::object&, const py::object&>(), '
           'py::arg("stiffnessMatrix") = py::none(), py::arg("dampingMatrix") = py::none(), '
           'py::arg("massPerLength") = py::none(), py::arg("inertia") = py::none())\n')
pb.AddDocuList(['BeamSection(stiffnessMatrix=None, dampingMatrix=None, massPerLength=None, inertia=None): the members given, the others zero'])
pb.StubCode('    def __init__(self, stiffnessMatrix: ArrayLike | None = None, dampingMatrix: ArrayLike | None = None, '
            'massPerLength: float | None = None, inertia: ArrayLike | None = None) -> None: ...\n')

Members(classStr, classStr, [
    ('stiffnessMatrix', 'ArrayLike', r"""$\LU{c}{\Cm} \in \Rcal^{6 \times 6}\,$ [SI:Nm$^2$, Nm and N (mixed)] the sectional stiffness matrix, $\vp{\LU{c}{\nv}}{\LU{c}{\mv}} = \LU{c}{\Cm} \vp{\LU{c}{\teps}}{\LU{c}{\tkappa}}$ with the sectional normal force $\LU{c}{\nv}$, the torque $\LU{c}{\mv}$, the strain $\LU{c}{\teps}$ and the curvature $\LU{c}{\tkappa}$, all in the section frame $c$; a list of lists or a numpy array"""),
    ('dampingMatrix', 'ArrayLike', r"""$\LU{c}{\Dm} \in \Rcal^{6 \times 6}\,$ [SI:Nsm$^2$, Nsm and Ns (mixed)] the sectional damping matrix, $\vp{\LU{c}{\nv}}{\LU{c}{\mv}} = \LU{c}{\Dm} \vp{\LU{c}{\tepsDot}}{\LU{c}{\tkappaDot}}$; a simple model, usually not derived from the material, which adjusts the damping of a model to the observed damping; a list of lists or a numpy array"""),
    ('massPerLength', 'float', r'$\rho A\,$ [SI:kg/m] the mass per unit length of the beam'),
    ('inertia', 'ArrayLike', r"""$\LU{c}{\Jm} \in \Rcal^{3 \times 3}\,$ [SI:kg$\,$m] the sectional inertia per unit length, of shear-deformable beams; a list of lists or a numpy array"""),
    ])

DictionaryAndPickle(classStr, pyClassStr, '[](const PyBeamSection& self) { return self.GetDictionary(); }',
                    '[](PyBeamSection& self, const py::dict& d) { self.SetDictionary(d); }')

pb.DefPyFinishClass(pyClassStr)


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#BeamSectionGeometry
classStr = 'BeamSectionGeometry'
pyClassStr = 'BeamSectionGeometry'

pb.DefPyStartClass(classStr, pyClassStr, r"""The geometry of a 2D or 3D beam section for the visualization of the
beams: a polygon, a circle or ellipse, or a circular tube, drawn along the beam axis; ObjectANCFBeam and
ObjectBeamGeometricallyExact take it as sectionGeometry of their visualization.""", subSection=True, labelName='sec:BeamSectionGeometry')

pb.DefStartTable(pyClassStr)

pb.CppCode('        .def(py::init(&PyStructuralElements::CreateBeamSectionGeometry), '
           'py::arg("crossSectionType") = py::none(), py::arg("crossSectionRadiusY") = py::none(), '
           'py::arg("crossSectionRadiusZ") = py::none(), py::arg("innerRadius") = py::none(), py::arg("polygonalPoints") = py::none())\n')
pb.AddDocuList(['BeamSectionGeometry(crossSectionType=None, crossSectionRadiusY=None, crossSectionRadiusZ=None, innerRadius=None, polygonalPoints=None): the members given, the others as the default'])
pb.StubCode('    def __init__(self, crossSectionType: CrossSectionType | None = None, crossSectionRadiusY: float | None = None, '
            'crossSectionRadiusZ: float | None = None, innerRadius: float | None = None, '
            'polygonalPoints: Vector2DList | List[ArrayLike] | None = None) -> None: ...\n')

def RealMember(name):
    """getter and setter of a non-negative Real member of BeamSectionGeometry"""
    return ('[](const BeamSectionGeometry& self) { return self.' + name + '; }',
            '[](BeamSectionGeometry& self, const py::object& value) { PyStructuralElements::SetReal(self.' + name + ', value, "BeamSectionGeometry.' + name + '"); }')

Members(classStr, classStr, [
    ('crossSectionType', 'CrossSectionType', r'the type of the section: Polygon (by polygonalPoints, the default), Circular (the radii crossSectionRadiusY and crossSectionRadiusZ) or Tube (the outer radius crossSectionRadiusY and innerRadius)',
     ('[](const BeamSectionGeometry& self) { return self.crossSectionType; }', '&PyStructuralElements::SetCrossSectionType')),
    ('crossSectionRadiusY', 'float', r'$c_Y\,$ [SI:m] the $Y$ radius of a circular section, the outer radius of a tube', RealMember('crossSectionRadiusY')),
    ('crossSectionRadiusZ', 'float', r'$c_Z\,$ [SI:m] the $Z$ radius of a circular section; 0 for a circle of radius $c_Y$', RealMember('crossSectionRadiusZ')),
    ('innerRadius', 'float', r'$r_i\,$ [SI:m] the inner radius of a tube, smaller than crossSectionRadiusY', RealMember('innerRadius')),
    ('polygonalPoints', 'Vector2DList', r"""$\pv_{pg}\,$ [SI:(m,m)] the ($Y$, $Z$) points of a polygonal section in the section coordinates, in the positive direction of rotation; a Vector2DList or a list of 2D points""",
     ('&PyStructuralElements::GetPolygonalPoints', '&PyStructuralElements::SetPolygonalPoints')),
    ])

DictionaryAndPickle(classStr, pyClassStr, '[](const BeamSectionGeometry& self) { return PyStructuralElements::GetDictionary(self); }',
                    '[](BeamSectionGeometry& self, const py::dict& d) { PyStructuralElements::SetDictionary(self, d); }')

pb.DefPyFinishClass(pyClassStr)


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#PlateSection
classStr = 'PyPlateSection'
pyClassStr = 'PlateSection'

pb.DefPyStartClass(classStr, pyClassStr, r"""The data of a plate section, as ObjectANCFThinPlate takes it: the thickness, the
density, the stiffness coefficients of the membrane strains and of the curvatures, integrated over the thickness, and
the damping factors.""", subSection=True, labelName='sec:PlateSection')

pb.DefStartTable(pyClassStr)

plateArguments = ['thickness', 'density', 'strainCoefficients', 'curvatureCoefficients', 'massProportionalDamping',
                  'stiffnessProportionalDamping', 'bendingStiffnessProportionalDamping']
pb.CppCode('        .def(py::init<' + ', '.join(['const py::object&']*len(plateArguments)) + '>(), '
           + ', '.join(['py::arg("' + name + '") = py::none()' for name in plateArguments]) + ')\n')
pb.AddDocuList(['PlateSection(' + ', '.join([name + '=None' for name in plateArguments]) + '): the members given, the others as the default'])
pb.StubCode('    def __init__(self, thickness: ArrayLike | float | None = None, density: float | None = None, '
            'strainCoefficients: Matrix3DList | List[ArrayLike] | None = None, curvatureCoefficients: Matrix3DList | List[ArrayLike] | None = None, '
            'massProportionalDamping: float | None = None, stiffnessProportionalDamping: float | None = None, '
            'bendingStiffnessProportionalDamping: float | None = None) -> None: ...\n')

def PlateRealMember(name, nonNegative=False):
    """getter and setter of a Real member of PlateSection"""
    check = 'EPyUtils::RangeCheck::nonNegative, ' if nonNegative else ''
    return ('[](const PyPlateSection& self) { return self.' + name + '; }',
            '[](PyPlateSection& self, const py::object& value) { EPyUtils::FromPython(value, self.' + name + ', ' + check + '"PlateSection.' + name + '"); }')

Members(classStr, classStr, [
    ('thickness', 'ArrayLike', r"""$h$ [SI:m] the thickness: one value for a constant thickness, or 4 values at the nodes, or 12 values with the gradients along the slopes of the nodes, as the thickness of ObjectANCFThinPlate"""),
    ('density', 'float', r'$\rho$ [SI:kg/m$^3$] the density, possibly averaged over the thickness', PlateRealMember('density', True)),
    ('strainCoefficients', 'List[ArrayLike]', r"""$\Dm_\varepsilon$ [SI:N/m] the stiffness coefficients of the in-plane normal and shear strains, integrated over the thickness, a list of 3 x 3 matrices, as strainCoefficients of ObjectANCFThinPlate"""),
    ('curvatureCoefficients', 'List[ArrayLike]', r"""$\Dm_\kappa$ [SI:Nm] the stiffness coefficients of the curvatures, integrated over the thickness, a list of 3 x 3 matrices, as curvatureCoefficients of ObjectANCFThinPlate"""),
    ('massProportionalDamping', 'float', r'$\alpha$ [SI:1/s] the mass-proportional damping', PlateRealMember('massProportionalDamping')),
    ('stiffnessProportionalDamping', 'float', r'$\beta_\varepsilon$ [SI:s] the stiffness-proportional damping of the membrane', PlateRealMember('stiffnessProportionalDamping')),
    ('bendingStiffnessProportionalDamping', 'float', r'$\beta_\kappa$ [SI:s] the stiffness-proportional damping of the bending; negative (the default): that of the membrane, 0 switches it off', PlateRealMember('bendingStiffnessProportionalDamping')),
    ])

DictionaryAndPickle(classStr, pyClassStr, '[](const PyPlateSection& self) { return self.GetDictionary(); }',
                    '[](PyPlateSection& self, const py::dict& d) { self.SetDictionary(d); }')

pb.DefPyFinishClass(pyClassStr)
