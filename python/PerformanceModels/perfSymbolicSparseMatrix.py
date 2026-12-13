#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Performance test of SparseMatrix of exudyn.symbolics.utilities (#3199): a band matrix of 20 and of 100 rows
#           whose entries depend on the variables, its product A v against the dense exudyn.symbolic.Matrix - the
#           numbers of operations and the times of building the functions, of their evaluation and of the one-pass
#           derivative. The result is the sum of the values and derivatives of the sparse and the dense products, which
#           are equal; the times are printed.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-29
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.symbolics.utilities import SparseMatrix
import numpy as np
import time

esym = exu.symbolic

def Band(n, q, p):
    """the triplets of a band matrix whose entries depend on q and p"""
    return [(i, j, (2. if i == j else -1.)*p*(1 + 0.1*q[i]*q[j])) for i in range(n) for j in [i - 1, i, i + 1] if 0 <= j < n]

def Time(function, *arguments, repetitions=2000):
    """the time of one call in microseconds"""
    start = time.perf_counter()
    for k in range(repetitions):
        function(*arguments)
    return 1e6*(time.perf_counter() - start)/repetitions

result = 0.
for n in [20, 100]:
    start = time.perf_counter()
    variables = esym.VariableSet()
    (q, p) = (variables.Add('q', np.zeros(n)), variables.Add('p', 1.))
    A = SparseMatrix(n, n, Band(n, q, p))
    dense = A.ToDense()
    results = {'sparse': A @ q, 'dense': dense @ q}
    functions = {kind: esym.Function(results[kind], variables, kind) for kind in results}
    buildTime = time.perf_counter() - start
    (x, pValue) = (np.linspace(0.1, 1., n), 1.3)
    for kind in functions:
        result += float(np.sum(functions[kind].Evaluate(x, pValue))) + float(np.sum(functions[kind].EvaluateJacobian('q', x, pValue)))
    exu.Print(n, 'rows,', A.nnz, 'entries: operations', esym.GetStatistics(results['sparse'])['tableOperations'], 'against',
              esym.GetStatistics(results['dense'])['tableOperations'], '; built in %.3f s' % buildTime,
              '; evaluation %.1f against %.1f us, Jacobian %.1f against %.1f us' % (
                  Time(functions['sparse'].Evaluate, x, pValue), Time(functions['dense'].Evaluate, x, pValue),
                  Time(functions['sparse'].EvaluateJacobian, 'q', x, pValue), Time(functions['dense'].EvaluateJacobian, 'q', x, pValue)))

exu.Print('solution of perfSymbolicSparseMatrix=', result)
exu.sys['testResult'] = result
