#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ReadMatrixFromAnsysMMF, the reader of the Matrix Market files that Ansys exports (*EXPORT, MMF): the
#           header line decides whether the off-diagonal entries are mirrored. Small files written by the test - a
#           general (non-symmetric) matrix with all its entries, a symmetric one with its lower triangle as Ansys writes
#           it, a skew-symmetric one and a file without header line, read as symmetric - against the dense matrices
#           and, with scipy, against scipy.io.mmread; a dense (array) file is refused. The result is the sum of the
#           absolute values of the read matrices and the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-13
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import ReadMatrixFromAnsysMMF
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('ansysMatrixMarketTest: FAILED: ' + message)
        failed += 1

def WriteFile(name, header, entries, size=3):
    """a Matrix Market file in the output folder: the header line (None: none), a comment, the size line and the
    entries (row, column, value), 1-based"""
    fileName = OutputFilePath('solution/testFEM/ansysMatrixMarketTest' + name + '.txt')
    CreateDirectoryForFile(fileName)
    with open(fileName, 'w') as file:
        if header is not None:
            file.write('%%MatrixMarket matrix ' + header + ' \n')
        file.write('%============================================================\n% Creator: the test\n%\n')
        file.write(str(size) + ' ' + str(size) + ' ' + str(len(entries)) + '\n')
        for (i, j, value) in entries:
            file.write(str(i) + ' ' + str(j) + ' ' + repr(float(value)) + '\n')
    return fileName

def Dense(triplets, size=3):
    """the dense matrix of the triplets of ReadMatrixFromAnsysMMF"""
    A = np.zeros((size, size))
    for (i, j, value) in triplets:
        A[int(i), int(j)] += value
    return A

#a general matrix: all its entries, nothing mirrored
general = np.array([[4., 1., 0.], [-2., 5., 3.], [0., 7., 6.]])
entriesGeneral = [(i + 1, j + 1, general[i, j]) for i in range(3) for j in range(3) if general[i, j] != 0]
#a symmetric matrix: the lower triangle, as Ansys writes it
symmetric = np.array([[4., -1., 2.], [-1., 5., 0.5], [2., 0.5, 6.]])
entriesLower = [(i + 1, j + 1, symmetric[i, j]) for j in range(3) for i in range(j, 3)]
#a skew-symmetric matrix: the strict lower triangle
skew = np.array([[0., -3., 1.], [3., 0., -2.], [-1., 2., 0.]])
entriesSkew = [(i + 1, j + 1, skew[i, j]) for j in range(3) for i in range(j + 1, 3)]

files = {'General': (WriteFile('General', 'coordinate real general', entriesGeneral), general),
         'Symmetric': (WriteFile('Symmetric', 'coordinate real symmetric', entriesLower), symmetric),
         'Skew': (WriteFile('Skew', 'coordinate real skew-symmetric', entriesSkew), skew),
         'NoHeader': (WriteFile('NoHeader', None, entriesLower), symmetric)} #read as symmetric, as Ansys writes it
result = 0.
for (name, (fileName, expected)) in files.items():
    read = Dense(ReadMatrixFromAnsysMMF(fileName))
    Check(np.max(np.abs(read - expected)) == 0, 'the ' + name + ' matrix')
    result += np.sum(np.abs(read))

try: #the comparison with scipy, an optional package
    import scipy.io
    for name in ['General', 'Symmetric', 'Skew']:
        (fileName, expected) = files[name]
        Check(np.max(np.abs(Dense(ReadMatrixFromAnsysMMF(fileName)) - scipy.io.mmread(fileName).toarray())) == 0,
              'the ' + name + ' matrix against scipy.io.mmread')
except ImportError:
    exu.Print('ansysMatrixMarketTest: scipy is not installed, the comparison with scipy.io.mmread is skipped')

#a dense file (the array format) is refused
denseFile = OutputFilePath('solution/testFEM/ansysMatrixMarketTestArray.txt')
with open(denseFile, 'w') as file:
    file.write('%%MatrixMarket matrix array real general\n2 2\n1.\n0.\n0.\n1.\n')
try:
    ReadMatrixFromAnsysMMF(denseFile)
    Check(False, 'the array format is refused')
except ValueError as e:
    exu.Print('ansysMatrixMarketTest: refused as expected:', e)

u = result + failed
exu.Print('solution of ansysMatrixMarketTest=', u)
exu.sys['testResult'] = u
