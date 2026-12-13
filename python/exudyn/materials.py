#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  Helpers of the material items: a database of standard materials with typical values at room temperature,
#           for examples and first models, not for design (the values vary with the grade, the treatment and the
#           temperature); the sections of beams and plates from a material and a section geometry
#
# Authors:  Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-25
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from enum import Enum
import numpy as np
import exudyn
from exudyn.cMath import pi, sqrt
from exudyn.itemInterface import MaterialSolidBasic, LawThermalExpansion, LawThermalConduction, LawThermalCapacity

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'MaterialName', 'standardMaterialData', 'StandardMaterial',
    'RectangularSection', 'CircularSection', 'TubeSection', 'BeamSectionFromMaterial', 'PlaneStressMatrix',
    'PlateSectionFromMaterial',
    ]

class MaterialName(Enum):
    """the standard materials of StandardMaterial; their data are in standardMaterialData"""
    Steel = 'Steel'                     #: structural steel
    StainlessSteel = 'StainlessSteel'   #: austenitic stainless steel
    CastIron = 'CastIron'               #: grey cast iron
    Aluminium = 'Aluminium'             #: aluminium alloy
    Titanium = 'Titanium'               #: Ti-6Al-4V
    Copper = 'Copper'                   #: pure copper
    Glass = 'Glass'                     #: soda-lime glass
    Concrete = 'Concrete'               #: normal concrete
    ABS = 'ABS'                         #: acrylonitrile butadiene styrene, unfilled
    PLA = 'PLA'                         #: polylactide, unfilled
    PMMA = 'PMMA'                       #: polymethyl methacrylate (acrylic glass)
    Rubber = 'Rubber'                   #: soft natural rubber, Shore A about 40; linear only for small strains

#the groups of one row of standardMaterialData: the solid law, the thermal expansion with the reference temperature
#of 20 degrees Celsius, the conduction and the capacity
def _Row(density, youngsModulus, poissonsRatio, expansionCoefficient, conductivity, specificHeat):
    return {'solid': {'density': density, 'youngsModulus': youngsModulus, 'poissonsRatio': poissonsRatio},
            'thermalExpansion': {'coefficient': expansionCoefficient, 'referenceTemperature': 293.15},
            'thermalConduction': {'conductivity': conductivity},
            'thermalCapacity': {'specificHeat': specificHeat}}

#: the data of the standard materials, one row per material and one dict per group: 'solid' with the density (kg/m^3),
#: Young's modulus (Pa) and Poisson's ratio; 'thermalExpansion' with the coefficient (1/K) and the reference
#: temperature 293.15 K; 'thermalConduction' with the conductivity (W/(m K)), 'thermalCapacity' with the specific heat
#: (J/(kg K)); nominal values at room temperature. The plastics creep and depend on the temperature, and printed parts
#: on the direction; Rubber is linear only for small strains (MaterialSolidNeoHooke for large ones), and its Poisson's
#: ratio of 0.49 needs meanDilatation in the solid elements against locking
standardMaterialData = {
    #name:                 density, Young's modulus, Poisson's ratio, expansion, conductivity, specific heat
    'Steel':          _Row(7850., 210e9, 0.30, 12e-6,   50.,   470.),
    'StainlessSteel': _Row(8000., 193e9, 0.29, 17e-6,   16.,   500.),
    'CastIron':       _Row(7200., 110e9, 0.26, 11e-6,   50.,   460.),
    'Aluminium':      _Row(2700., 70e9,  0.33, 23e-6,   160.,  900.),
    'Titanium':       _Row(4430., 114e9, 0.34, 8.6e-6,  6.7,   526.),
    'Copper':         _Row(8960., 120e9, 0.34, 16.5e-6, 400.,  385.),
    'Glass':          _Row(2500., 72e9,  0.22, 9e-6,    1.0,   840.),
    'Concrete':       _Row(2400., 30e9,  0.20, 10e-6,   1.7,   880.),
    'ABS':            _Row(1050., 2.3e9, 0.35, 90e-6,   0.17,  1400.),
    'PLA':            _Row(1240., 3.5e9, 0.36, 68e-6,   0.13,  1800.),
    'PMMA':           _Row(1190., 3.2e9, 0.37, 70e-6,   0.19,  1460.),
    'Rubber':         _Row(1100., 1e6,   0.49, 220e-6,  0.15,  1900.),
    }

#the groups a selection may name: the physics and the groups of each physics
_groupsOfPhysics = {'mechanical': ['solid'], 'thermal': ['thermalExpansion', 'thermalConduction', 'thermalCapacity']}
#the law of each group but the solid law
_lawOfGroup = {'thermalExpansion': LawThermalExpansion, 'thermalConduction': LawThermalConduction,
               'thermalCapacity': LawThermalCapacity}

def StandardMaterial(materialName, groups=None, name=None):
    """a material item of a standard material: a MaterialSolidBasic with the density and the selected groups of the
    database standardMaterialData, the other groups at their defaults (inactive)

    Args:
        materialName: a MaterialName, or its name as a string, e.g. 'Steel'
        groups: None for every group the database has for the material; or a list of physics ('mechanical',
            'thermal') and groups ('solid', 'thermalExpansion', 'thermalConduction', 'thermalCapacity'); a selected group
            without data for the material raises
        name: the name of the material item; None gives the name of the material

    Returns:
        a MaterialSolidBasic, to be added with mbs.AddMaterial(...)

    Example:
        steel = mbs.AddMaterial(StandardMaterial(MaterialName.Steel))
        housing = StandardMaterial('ABS', groups=['solid'], name='housing')
    """
    if isinstance(materialName, MaterialName):
        key = materialName.value
    elif isinstance(materialName, str) and materialName in standardMaterialData:
        key = materialName
    else:
        raise ValueError('StandardMaterial: unknown material ' + repr(materialName) + '; available: '
                         + ', '.join(standardMaterialData))
    data = standardMaterialData[key]
    if groups is None:
        selected = list(data)
    else:
        if isinstance(groups, str):
            raise ValueError("StandardMaterial: groups must be a list, e.g. ['solid'], not a string")
        allGroups = [group for physicsGroups in _groupsOfPhysics.values() for group in physicsGroups]
        selected = []
        for group in groups:
            if group in _groupsOfPhysics:
                selected += _groupsOfPhysics[group]
            elif group in allGroups:
                selected += [group]
            else:
                raise ValueError('StandardMaterial: unknown group ' + repr(group) + '; available: '
                                 + ', '.join(list(_groupsOfPhysics) + allGroups))
        for group in selected:
            if group not in data:
                raise ValueError('StandardMaterial: the database has no data of the group ' + repr(group)
                                 + ' for the material ' + key)
    solid = data['solid']
    parameters = {'name': key if name is None else name, 'density': solid['density']} #the density belongs to every material
    if 'solid' in selected:
        parameters.update(youngsModulus=solid['youngsModulus'], poissonsRatio=solid['poissonsRatio'])
    for group in selected:
        if group in _lawOfGroup:
            parameters[group] = _lawOfGroup[group](**data[group])
    return MaterialSolidBasic(**parameters)


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#sections: where material and geometry meet

def RectangularSection(width, height):
    """the BeamSectionGeometry of a rectangle centred at the axis: width along the local y-axis, height along z

    Args:
        width: the size in y
        height: the size in z

    Returns:
        an exudyn.BeamSectionGeometry with the four corners as polygonalPoints
    """
    if not (width > 0 and height > 0):
        raise ValueError('RectangularSection: width and height must be positive')
    (b, h) = (0.5*width, 0.5*height)
    return exudyn.BeamSectionGeometry(polygonalPoints=[[-b, -h], [b, -h], [b, h], [-b, h]])

def CircularSection(radius, radiusZ=None):
    """the BeamSectionGeometry of a circle, or an ellipse with radius along y and radiusZ along z

    Args:
        radius: the radius, along y for an ellipse
        radiusZ: None for a circle, else the radius along z

    Returns:
        an exudyn.BeamSectionGeometry of crossSectionType Circular
    """
    if not radius > 0 or (radiusZ is not None and not radiusZ > 0):
        raise ValueError('CircularSection: the radii must be positive')
    return exudyn.BeamSectionGeometry(crossSectionType=exudyn.CrossSectionType.Circular, crossSectionRadiusY=radius,
                                      crossSectionRadiusZ=0. if radiusZ is None else radiusZ)

def TubeSection(outerRadius, innerRadius):
    """the BeamSectionGeometry of a circular tube

    Args:
        outerRadius: the outer radius
        innerRadius: the inner radius, smaller than outerRadius

    Returns:
        an exudyn.BeamSectionGeometry of crossSectionType Tube
    """
    if not (0 <= innerRadius < outerRadius):
        raise ValueError('TubeSection: the radii must be 0 <= innerRadius < outerRadius')
    return exudyn.BeamSectionGeometry(crossSectionType=exudyn.CrossSectionType.Tube, crossSectionRadiusY=outerRadius,
                                      innerRadius=innerRadius)

def _SectionProperties(geometry, poissonsRatio):
    """the area A, the second moments Iy (of z^2) and Iz (of y^2), the torsion constant J and the shear correction
    factor k of a BeamSectionGeometry"""
    nu = poissonsRatio
    kindName = str(geometry.crossSectionType).split('.')[-1]
    if kindName in ['Circular', 'Tube']:
        rY = geometry.crossSectionRadiusY
        rZ = rY if (kindName == 'Tube' or geometry.crossSectionRadiusZ == 0.) else geometry.crossSectionRadiusZ
        if not rY > 0:
            raise ValueError('BeamSectionFromMaterial: the section has no radius')
        rI = geometry.innerRadius if kindName == 'Tube' else 0.
        if not (0 <= rI < rY):
            raise ValueError('BeamSectionFromMaterial: the inner radius of the tube must be smaller than the outer one')
        A = pi*(rY*rZ - rI*rI)
        Iy = pi/4*(rY*rZ**3 - rI**4)
        Iz = pi/4*(rZ*rY**3 - rI**4)
        J = pi*rY**3*rZ**3/(rY*rY + rZ*rZ) - pi/2*rI**4  #the ellipse (Saint-Venant), the tube exact
        m = rI/rY
        k = 6*(1 + nu)*(1 + m*m)**2/((7 + 6*nu)*(1 + m*m)**2 + (20 + 12*nu)*m*m) #Cowper, also the circle for m = 0
        return (A, Iy, Iz, J, k)
    points = [list(p) for p in geometry.polygonalPoints]
    if len(points) < 3:
        raise ValueError('BeamSectionFromMaterial: a polygonal section needs at least 3 polygonalPoints')
    (A, Sy, Sz, Iyy, Izz, Iyz) = (0., 0., 0., 0., 0., 0.)
    for i in range(len(points)):
        (y0, z0) = points[i]
        (y1, z1) = points[(i + 1) % len(points)]
        c = y0*z1 - y1*z0
        A += c/2
        Sy += (y0 + y1)*c/6     #the integral of y
        Sz += (z0 + z1)*c/6     #the integral of z
        Iyy += (y0*y0 + y0*y1 + y1*y1)*c/12     #the integral of y^2
        Izz += (z0*z0 + z0*z1 + z1*z1)*c/12     #the integral of z^2
        Iyz += (y0*z1 + 2*y0*z0 + 2*y1*z1 + y1*z0)*c/24
    if A < 0: #clockwise points
        (A, Sy, Sz, Iyy, Izz, Iyz) = (-A, -Sy, -Sz, -Iyy, -Izz, -Iyz)
    if A == 0:
        raise ValueError('BeamSectionFromMaterial: the polygon has no area')
    size = (Iyy + Izz)/A #a squared length
    if abs(Sy/A) > 1e-10*sqrt(size) or abs(Sz/A) > 1e-10*sqrt(size):
        raise ValueError('BeamSectionFromMaterial: the centroid of the polygon (' + str(Sy/A) + ', ' + str(Sz/A)
                         + ') is not at the axis; shift the polygonalPoints so that it is')
    if abs(Iyz) > 1e-10*(Iyy + Izz):
        raise ValueError('BeamSectionFromMaterial: the axes y, z of the section are not its principal axes (the '
                         + 'product moment is ' + str(Iyz) + '); rotate the polygonalPoints so that they are')
    (Iy, Iz) = (Izz, Iyy) #Iy of z^2 (bending about y), Iz of y^2
    ys = [p[0] for p in points]
    zs = [p[1] for p in points]
    (width, height) = (max(ys) - min(ys), max(zs) - min(zs))
    if len(points) == 4 and abs(A - width*height) <= 1e-12*A: #a rectangle along the axes
        (a, b) = (max(width, height), min(width, height))
        J = a*b**3*(1/3 - 0.21*b/a*(1 - (b/a)**4/12))   #Saint-Venant, to 0.5 percent
        k = 10*(1 + nu)/(12 + 11*nu)                    #Cowper
    else:
        J = A**4/(4*pi*pi*(Iy + Iz))    #Saint-Venant's approximation of a compact section, exact for the ellipse
        k = 5/6
    return (A, Iy, Iz, J, k)

def BeamSectionFromMaterial(material, sectionGeometry):
    """the BeamSection of a homogeneous, linear elastic beam: the material and the geometry of the section give the
    stiffness, damping and inertia of ObjectANCFBeam, ObjectBeamGeometricallyExact and, through their sectionData, of
    the cables and 2D beams; the stiffness matrix is diag(EA, kGA, kGA, GJ, EI_y, EI_z), the inertia per length
    diag(rho(I_y + I_z), rho I_y, rho I_z), with I_y the integral of z^2 and I_z that of y^2

    Args:
        material: a linear elastic material, MaterialSolidBasic(...) or its dict: density, youngsModulus,
            poissonsRatio, and its damping, LawDampingRayleigh, whose beta gives the damping matrix beta C (alpha is
            mass-proportional and belongs to the object)
        sectionGeometry: an exudyn.BeamSectionGeometry, e.g. RectangularSection(...), CircularSection(...),
            TubeSection(...); a polygon with its centroid at the axis and y, z as principal axes; its torsion constant
            exact for circles and tubes, to 0.5 percent for rectangles, else the approximation of Saint-Venant A^4/(4 pi^2 I_p)

    Returns:
        an exudyn.BeamSection

    Example:
        steel = MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3)
        section = BeamSectionFromMaterial(steel, RectangularSection(0.01, 0.002))
        cable = ObjectANCFCable2D(sectionData=section, nodeNumbers=[n0, n1], length=0.1)
    """
    values = _MaterialValues(material, 'BeamSectionFromMaterial')
    (E, nu, rho) = (values['youngsModulus'], values['poissonsRatio'], values['density'])
    G = E/(2*(1 + nu))
    (A, Iy, Iz, J, k) = _SectionProperties(sectionGeometry, nu)
    C = np.diag([E*A, k*G*A, k*G*A, G*J, E*Iy, E*Iz])
    return exudyn.BeamSection(stiffnessMatrix=C, dampingMatrix=values['beta']*C, massPerLength=rho*A,
                              inertia=np.diag([rho*(Iy + Iz), rho*Iy, rho*Iz]))

def PlaneStressMatrix(youngsModulus, poissonsRatio):
    """the 3 x 3 plane-stress material matrix E/(1-nu^2) [[1, nu, 0], [nu, 1, 0], [0, 0, (1-nu)/2]] of the strains
    (eps_xx, eps_yy, gamma_xy) of an isotropic plate

    Args:
        youngsModulus: Young's modulus E
        poissonsRatio: Poisson's ratio nu

    Returns:
        a 3 x 3 numpy array
    """
    nu = poissonsRatio
    return youngsModulus/(1 - nu*nu)*np.array([[1., nu, 0.], [nu, 1., 0.], [0., 0., (1 - nu)/2]])

def PlateSectionFromMaterial(material, thickness):
    """the PlateSection of a homogeneous, isotropic plate of constant thickness h: the strain coefficients D_b h, the
    curvature coefficients D_b h^3/12 with the plane-stress matrix D_b of PlaneStressMatrix, the density, and the
    damping of the material: alpha mass-proportional, beta stiffness-proportional for the membrane and the bending

    Args:
        material: a linear elastic material, MaterialSolidBasic(...) or its dict, with its damping LawDampingRayleigh
        thickness: the thickness h

    Returns:
        an exudyn.PlateSection, for ObjectANCFThinPlate(sectionData=...) or ShellMesh(plateSection=...)
    """
    if not thickness > 0:
        raise ValueError('PlateSectionFromMaterial: the thickness must be positive')
    values = _MaterialValues(material, 'PlateSectionFromMaterial')
    Db = PlaneStressMatrix(values['youngsModulus'], values['poissonsRatio'])
    h = thickness
    return exudyn.PlateSection(thickness=h, density=values['density'], strainCoefficients=[Db*h],
                               curvatureCoefficients=[Db*h**3/12], massProportionalDamping=values['alpha'],
                               stiffnessProportionalDamping=values['beta'], bendingStiffnessProportionalDamping=values['beta'])

def _MaterialValues(material, functionName):
    """density, youngsModulus, poissonsRatio and the Rayleigh alpha, beta of a MaterialSolidBasic, its dict or the
    handle of an added material"""
    try:
        if isinstance(material, exudyn.MaterialIndex):
            values = material.GetItemDict() #dict(handle) has the typeName, not the materialType
        else:
            values = material if isinstance(material, dict) else dict(material)
    except (TypeError, ValueError):
        raise ValueError(functionName + ': the material must be a material item such as MaterialSolidBasic(...) or its dict, but is ' + str(material)) from None
    if values.get('materialType', 'SolidBasic') != 'SolidBasic':
        raise ValueError(functionName + ': this function needs a linear elastic material, MaterialSolidBasic, but got Material'
                         + str(values['materialType']))
    missing = [key for key in ['density', 'youngsModulus', 'poissonsRatio'] if key not in values]
    if missing:
        raise ValueError(functionName + ': the material has no ' + ', '.join(missing))
    damping = values.get('damping', {})
    damping = damping if isinstance(damping, dict) else dict(damping)
    return {'density': values['density'], 'youngsModulus': values['youngsModulus'], 'poissonsRatio': values['poissonsRatio'],
            'alpha': damping.get('alpha', 0.), 'beta': damping.get('beta', 0.)}
