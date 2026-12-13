#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The export of a FEMmodel to the input files of other programs: an Abaqus input file of the mesh, its sets
#           and materials (the mixin _MeshExportMixin of FEMmodel).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-08
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from exudyn.basicUtilities import CreateDirectoryForFile
import numpy as np

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = []

#the Abaqus element types of the element types of the FEMmodel, in the same node order
_abaqusExportTypes = {'Tet4': 'C3D4', 'Tet10': 'C3D10', 'Hex8': 'C3D8', 'Hex20': 'C3D20', 'Wedge6': 'C3D6',
                      'Wedge15': 'C3D15', 'Pyramid5': 'C3D5'}

def _AbaqusName(name):
    """a name for Abaqus: the characters other than letters, digits, '_' and '-' replaced by '_'"""
    return ''.join(c if (c.isalnum() or c in '_-') else '_' for c in str(name))

def _AbaqusLines(numbers, perLine=16):
    """the comma separated lines of a list of integers, perLine per line (Abaqus reads at most 16 per line)"""
    numbers = [str(int(n)) for n in numbers]
    return [', '.join(numbers[i:i + perLine]) for i in range(0, len(numbers), perLine)]


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class _MeshExportMixin:
    """the export of the mesh to the input files of other programs; a part of FEMmodel, which holds the data"""

    def ExportToAbaqusInputFile(self, fileName, partName='Part-1', numberOfFrequencies=0, matrixOutput=False):
        """write the mesh as an Abaqus input file, to compute or check it in Abaqus: the part partName with the nodes
        (labels 1, 2, ...), one *Element block per block and element type of elements (element labels 1, 2, ... in the
        order of GetSolidElements, of all blocks), the node sets as *Nset, the element sets as *Elset, the surface sets
        as *Surface of type ELEMENT (the faces 0, 1, ... as S1, S2, ...), the materials of SetMaterial as *Material with
        *Density and *Elastic and a *Solid Section per material; an assembly with one instance partName-1 without
        transformation; optionally a step of the eigenfrequencies and a step that writes the mass and stiffness
        matrices, which ImportFromAbaqusInputFile, ReadMassMatrixFromAbaqus and ReadStiffnessMatrixFromAbaqus read back

        Args:
            fileName: the file name incl. path, e.g. 'block.inp'
            partName: the name of the part; the instance is partName-1
            numberOfFrequencies: if > 0, a step *Frequency (Lanczos) of this number of eigenfrequencies, without
                boundary conditions: the first six are those of the rigid body motion
            matrixOutput: if True, a step *Matrix Generate with *Matrix Output, format=MATRIX INPUT of the mass and
                the stiffness matrix, written by Abaqus as jobName_MASS1.mtx and jobName_STIF1.mtx

        Returns:
            the number of lines written

        Example:
            fem = FEMmodel()
            fem.CreateBlockMesh(size=[1, 0.1, 0.1], divisions=[10, 1, 1], elementType='Hex8')
            fem.SetMaterial(MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3))
            fem.ExportToAbaqusInputFile('beam.inp', numberOfFrequencies=10)

        Note:
            the element types Tet4, Tet10, Hex8, Hex20, Wedge6, Wedge15 and Pyramid5 as C3D4, C3D10, C3D8, C3D20,
            C3D6, C3D15 and C3D5; the names of sets and of materials keep the letters, digits, '_' and '-' (others
            become '_'); the weights of node sets are not written; units are those of the FEMmodel (SI)
        """
        name = 'FEMmodel.ExportToAbaqusInputFile'
        positions = np.array(self.nodes.get('Position', np.zeros((0, 3))), dtype=float)
        if len(positions) == 0:
            raise ValueError(name + ': the FEMmodel has no nodes')
        lines = ['*Heading', '** ' + _AbaqusName(partName) + ': written by Exudyn, FEMmodel.ExportToAbaqusInputFile',
                 '*Preprint, echo=NO, model=NO, history=NO, contact=NO', '**', '*Part, name=' + _AbaqusName(partName),
                 '*Node']
        lines += ['%d, %s, %s, %s' % (i + 1, repr(float(p[0])), repr(float(p[1])), repr(float(p[2])))
                  for (i, p) in enumerate(positions)]
        nElements = 0
        for (k, block) in enumerate(self.elements):
            for (elementType, elements) in block.items():
                if elementType == 'Name':
                    continue
                if elementType not in _abaqusExportTypes:
                    raise ValueError(name + ": the element type '" + str(elementType) + "' has no Abaqus type; available: "
                                     + ', '.join(_abaqusExportTypes))
                elements = np.array(elements, dtype=int).reshape(len(elements), -1)
                lines.append('*Element, type=' + _abaqusExportTypes[elementType])
                for (e, element) in enumerate(elements):
                    labels = [nElements + e + 1] + list(element + 1)
                    lines += [line + (',' if j < (len(labels) - 1)//16 else '')
                              for (j, line) in enumerate(_AbaqusLines(labels))] #a row continued after 16 values
                nElements += len(elements)
        if nElements == 0:
            raise ValueError(name + ': the FEMmodel has no elements')
        for entry in self.nodeSets:
            lines.append('*Nset, nset=' + _AbaqusName(entry['Name']))
            lines += _AbaqusLines(np.array(entry['NodeNumbers'], dtype=int) + 1)
        for entry in self.elementSets:
            lines.append('*Elset, elset=' + _AbaqusName(entry['Name']))
            lines += _AbaqusLines(np.array(entry['ElementNumbers'], dtype=int) + 1)
        for entry in self.surfaceSets:
            setName = _AbaqusName(entry['Name'])
            faces = np.array(entry['Faces'], dtype=int).reshape(-1, 2)
            for face in np.unique(faces[:, 1]):
                lines.append('*Elset, elset=_' + setName + '_S' + str(face + 1) + ', internal')
                lines += _AbaqusLines(faces[faces[:, 1] == face, 0] + 1)
            lines.append('*Surface, type=ELEMENT, name=' + setName)
            lines += ['_' + setName + '_S' + str(face + 1) + ', S' + str(face + 1) for face in np.unique(faces[:, 1])]
        materials = []
        for (k, entry) in enumerate(self.metaData.get('materials', [])):
            material = entry['material']
            materialName = 'Material-' + str(k + 1) + ('' if entry['elementSet'] == '' else '-' + _AbaqusName(entry['elementSet']))
            if entry['elementSet'] == '':
                lines += ['*Elset, elset=_allElements, internal, generate', '1, ' + str(nElements) + ', 1']
                setName = '_allElements'
            else:
                setName = _AbaqusName(entry['elementSet'])
            lines += ['** Section: ' + materialName, '*Solid Section, elset=' + setName + ', material=' + materialName, ',']
            materials.append((materialName, material))
        lines += ['*End Part', '**', '*Assembly, name=Assembly', '*Instance, name=' + _AbaqusName(partName) + '-1, part='
                  + _AbaqusName(partName), '*End Instance', '*End Assembly', '**']
        for (materialName, material) in materials:
            if not all(key in material for key in ['density', 'youngsModulus', 'poissonsRatio']):
                raise ValueError(name + ': the material ' + materialName + ' needs density, youngsModulus and '
                                 'poissonsRatio (MaterialSolidBasic)')
            lines += ['*Material, name=' + materialName, '*Density', repr(float(material['density'])) + ',', '*Elastic',
                      repr(float(material['youngsModulus'])) + ', ' + repr(float(material['poissonsRatio']))]
        if numberOfFrequencies > 0:
            lines += ['**', '*Step, name=frequencies, perturbation', '*Frequency, eigensolver=Lanczos',
                      str(int(numberOfFrequencies)) + ', , , , ,', '*End Step']
        if matrixOutput:
            lines += ['**', '*Step, name=matrices', '*Matrix Generate, stiffness, mass',
                      '*Matrix Output, stiffness, mass, format=MATRIX INPUT', '*End Step']
        CreateDirectoryForFile(fileName)
        with open(fileName, 'w') as file:
            file.write('\n'.join(lines) + '\n')
        return len(lines)
