#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The material arguments of exudyn.FEM: ImportMeshFromNGsolve, ComputePostProcessingModes (also with
#           backend='ngsolve') and CreateNonlinearFEMObjectGenericODE2NGsolve take a material item, its
#           dict or, for the regions of an NGsolve mesh or the element sets, {name: material}, with the same results as the old arguments
#           (density, youngsModulus, poissonsRatio, materials, the deprecated KirchhoffMaterial, each use counted); a
#           material that is not linear elastic and two ways at once raise a ValueError. The nonlinear object of second
#           order elements has the linearized stiffness of ImportMeshFromNGsolve; an unknown keyword argument of
#           ImportMeshFromNGsolve and GetNodesOfNGsolveBoundary are deprecated and counted. The eigenfrequencies of the
#           NGsolve mesh are checked against those of
#           the same box as a block mesh of FEMmodel, within 20 percent, since another version of NGsolve gives
#           another mesh; the result is the sum of the first two eigenfrequencies of the block mesh in kHz plus the
#           number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-25
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

#uses deprecated names on purpose: it compares the deprecated KirchhoffMaterial with the material items
import exudyn as exu
from exudyn.itemInterface import MaterialSolidBasic, MaterialSolidNeoHooke
from exudyn.FEM import FEMmodel, KirchhoffMaterial
import numpy as np
import ngsolve as ngs
import netgen.occ as occ

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('FEMmaterialArgumentsTest: FAILED: ' + message)
        failed += 1

def Raises(function, message):
    try:
        function()
    except ValueError:
        return
    Check(False, message + ' raises no ValueError')

def Equal(A, B):
    """the largest difference of two SciPy sparse or NumPy matrices relative to the largest entry of B"""
    return abs(A - B).max()/abs(B).max() < 1e-14

steel = {'density': 7850, 'youngsModulus': 2.1e11, 'poissonsRatio': 0.3}
aluminium = {'density': 2700, 'youngsModulus': 7e10, 'poissonsRatio': 0.33}

def Mesh(twoMaterials):
    """a box of steel, 1 x 0.2 x 0.1, with a box of aluminium of the same section glued at x = 1"""
    box0 = occ.Box(occ.Pnt(0, 0, 0), occ.Pnt(1, 0.2, 0.1))
    box0.mat('steel')
    if not twoMaterials:
        return ngs.Mesh(occ.OCCGeometry(box0).GenerateMesh(maxh=0.2))
    box1 = occ.Box(occ.Pnt(1, 0, 0), occ.Pnt(1.6, 0.2, 0.1))
    box1.mat('aluminium')
    return ngs.Mesh(occ.OCCGeometry(occ.Glue([box0, box1])).GenerateMesh(maxh=0.2))

#one material: the item, its dict and the old arguments
mesh = Mesh(False)
femOld = FEMmodel()
femOld.ImportMeshFromNGsolve(mesh, **steel)
for material in [MaterialSolidBasic(**steel), dict(MaterialSolidBasic(**steel))]:
    fem = FEMmodel()
    fem.ImportMeshFromNGsolve(mesh, material=material)
    Check(Equal(fem.massMatrix, femOld.massMatrix) and Equal(fem.stiffnessMatrix, femOld.stiffnessMatrix),
          'ImportMeshFromNGsolve with one material')

#regions: {name: material} and the old materials
mesh2 = Mesh(True)
femOld2 = FEMmodel()
[bfM, bfK, fesOld2] = femOld2.ImportMeshFromNGsolve(mesh2, materials={'steel': steel, 'aluminium': aluminium})
fem2 = FEMmodel()
[bfM, bfK, fes2] = fem2.ImportMeshFromNGsolve(mesh2, material={'steel': MaterialSolidBasic(**steel),
                                                                'aluminium': dict(MaterialSolidBasic(**aluminium))})
Check(Equal(fem2.massMatrix, femOld2.massMatrix) and Equal(fem2.stiffnessMatrix, femOld2.stiffnessMatrix),
      'ImportMeshFromNGsolve with a material per region')

#one way only, and only linear elastic materials
Raises(lambda: FEMmodel().ImportMeshFromNGsolve(mesh, density=7850, material=MaterialSolidBasic(**steel)), 'material and density')
Raises(lambda: FEMmodel().ImportMeshFromNGsolve(mesh, material=MaterialSolidNeoHooke(density=7850, youngsModulus=2.1e11,
                                                                                          poissonsRatio=0.3)), 'a hyperelastic material')

#the stress modes: the material item against KirchhoffMaterial, in Python and with NGsolve
fem.ComputeEigenmodes(4, excludeRigidBodyModes=6, useSparseSolver=False)
f = fem.GetEigenFrequenciesHz()[:2]
exu.Print('the first eigenfrequencies in Hz:', f)
#the same box as a block mesh: the values of the result, independent of the version of NGsolve
femBlock = FEMmodel()
femBlock.CreateBlockMesh(size=[1, 0.2, 0.1], divisions=[5, 2, 1])
femBlock.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(**steel))
femBlock.ComputeEigenmodes(4, excludeRigidBodyModes=6, useSparseSolver=False)
fBlock = femBlock.GetEigenFrequenciesHz()[:2]
exu.Print('the first eigenfrequencies of the block mesh in Hz:', fBlock)
Check(np.max(np.abs(f - fBlock)/fBlock) < 0.2, 'the eigenfrequencies of the NGsolve mesh against the block mesh')
def KirchhoffMaterialUses():
    return exu.diagnostics.deprecation.counts.get('library.FEM.ngsolveInterface.KirchhoffMaterial', 0)
used = KirchhoffMaterialUses()
fem.ComputePostProcessingModes(material=KirchhoffMaterial(steel['youngsModulus'], steel['poissonsRatio'], steel['density']))
modesOld = fem.postProcessingModes['matrix']
fem.ComputePostProcessingModes(material=MaterialSolidBasic(**steel))
Check(Equal(fem.postProcessingModes['matrix'], modesOld), 'ComputePostProcessingModes with a material item')

fem2.ComputeEigenmodes(4, excludeRigidBodyModes=6, useSparseSolver=False)
fem2.ComputePostProcessingModes(material=KirchhoffMaterial(materials={'steel': steel, 'aluminium': aluminium}, fes=fes2), backend='ngsolve')
modesOld = fem2.postProcessingModes['matrix']
fem2.ComputePostProcessingModes(material={'steel': MaterialSolidBasic(**steel), 'aluminium': MaterialSolidBasic(**aluminium)}, backend='ngsolve')
Check(Equal(fem2.postProcessingModes['matrix'], modesOld), "ComputePostProcessingModes(backend='ngsolve') with a material per region")
fem2.ComputePostProcessingModes(backend='ngsolve')
Check(Equal(fem2.postProcessingModes['matrix'], modesOld), "ComputePostProcessingModes(backend='ngsolve') with the materials stored by the import")
Check(KirchhoffMaterialUses() == used + 2, 'each KirchhoffMaterial() is counted')
#the native backend: a material per element set (the regions of the import) as the materials stored; a dict that does
#not cover all elements or is no material raises, instead of the zero stresses of a material without stiffness (#4269)
fem2.ComputePostProcessingModes()
modesStored = fem2.postProcessingModes['matrix']
fem2.ComputePostProcessingModes(material={'steel': MaterialSolidBasic(**steel), 'aluminium': MaterialSolidBasic(**aluminium)})
Check(Equal(fem2.postProcessingModes['matrix'], modesStored), 'ComputePostProcessingModes with a material per element set')
Raises(lambda: fem2.ComputePostProcessingModes(material={'steel': MaterialSolidBasic(**steel)}), 'a material for a part of the elements')
Raises(lambda: fem2.ComputePostProcessingModes(material={'E': 2.1e11}), 'a dict of unknown material parameters')

#the nonlinear NGsolve object: a material number of mbs against the old arguments
def LinearizedStiffness(**arguments):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    if 'material' in arguments:
        arguments['material'] = mbs.AddMaterial(arguments['material'])
    FEMmodel().CreateNonlinearFEMObjectGenericODE2NGsolve(mbs, Mesh(False), **arguments)
    mbs.Assemble()
    return mbs.ComputeLinearizedSystem(useSparseMatrices=True)[1]
Check(Equal(LinearizedStiffness(material=MaterialSolidBasic(**steel)), LinearizedStiffness(**steel)),
      'CreateNonlinearFEMObjectGenericODE2NGsolve with a material number')
#second order elements: the mesh made second order once, the linearized stiffness that of ImportMeshFromNGsolve
femOrder2 = FEMmodel()
femOrder2.ImportMeshFromNGsolve(Mesh(False), material=MaterialSolidBasic(**steel), meshOrder=2)
K2 = LinearizedStiffness(material=MaterialSolidBasic(**steel), meshOrder=2)
Check(K2.shape == femOrder2.stiffnessMatrix.shape
      and abs(K2 - femOrder2.stiffnessMatrix).max()/abs(femOrder2.stiffnessMatrix).max() < 1e-10,
      'CreateNonlinearFEMObjectGenericODE2NGsolve with meshOrder=2')

#deprecated: the keyword arguments that ImportMeshFromNGsolve does not know, GetNodesOfNGsolveBoundary
def Uses(name):
    return exu.diagnostics.deprecation.counts.get('library.FEMmodel.' + name, 0)
used = Uses('ImportMeshFromNGsolve.kwargs')
FEMmodel().ImportMeshFromNGsolve(Mesh(False), material=MaterialSolidBasic(**steel), meshorder=2)
Check(Uses('ImportMeshFromNGsolve.kwargs') == used + 1, 'an unknown keyword argument of ImportMeshFromNGsolve is counted')
meshBoundaries = Mesh(False)
femBoundaries = FEMmodel()
femBoundaries.ImportMeshFromNGsolve(meshBoundaries, material=MaterialSolidBasic(**steel))
name = meshBoundaries.GetBoundaries()[0]
used = Uses('GetNodesOfNGsolveBoundary')
Check(sorted(femBoundaries.GetNodesOfNGsolveBoundary(meshBoundaries, name)) == list(np.sort(femBoundaries.GetNodeSet(name)))
      and Uses('GetNodesOfNGsolveBoundary') == used + 1, 'GetNodesOfNGsolveBoundary gives the node set, counted')

exu.Print('failed checks:', failed)
u = np.sum(fBlock)/1000 + failed
exu.Print('solution of FEMmaterialArgumentsTest=', u)
exu.sys['testResult'] = u
