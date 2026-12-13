#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The list types Vector2DList, Vector3DList, Vector6DList, Matrix3DList and Matrix6DList as Python sequences
#           (#3512): a for loop and list() run over the items and stop at the end, an index out of range raises
#           IndexError, and a list is built from a list of its own type as an independent copy. It simulates nothing.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-14
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu

import numpy as np

testError = 0
def Check(condition, message):
    global testError
    if not condition:
        exu.Print('vectorListsTest: FAILED: ' + message)
        testError += 1

u = 0.
for (listType, size, isMatrix) in [(exu.Vector2DList, 2, False), (exu.Vector3DList, 3, False), (exu.Vector6DList, 6, False),
                                   (exu.Matrix3DList, 3, True), (exu.Matrix6DList, 6, True)]:
    name = listType.__name__
    if isMatrix:
        items = [np.arange(size*size).reshape(size, size) + 10.*i for i in range(3)]
    else:
        items = [np.arange(size) + 10.*i for i in range(3)]
    data = listType(items)

    #iteration ends at the last item
    iterated = [item for item in data]
    Check(len(iterated) == 3, name + ': for loop over ' + str(len(iterated)) + ' items')
    Check(all(np.array_equal(a, b) for (a, b) in zip(iterated, items)), name + ': items of the for loop')
    Check(len(list(data)) == 3, name + ': list()')
    Check(len([item for item in listType()]) == 0, name + ': for loop over an empty list')

    #an index out of range
    for index in [3, 100, -1]:
        try:
            data[index]
            Check(False, name + ': index ' + str(index) + ' did not raise')
        except IndexError:
            pass

    #a copy of a list of the same type
    copied = listType(data)
    Check(len(copied) == 3 and all(np.array_equal(a, b) for (a, b) in zip(copied, items)), name + ': copy')
    copied[0] = items[2]
    Check(np.array_equal(data[0], items[0]), name + ': the copy is independent')

    u += sum(float(np.sum(item)) for item in iterated)

exu.Print('sum of the items:', u)
u = u + testError
exu.Print('solution of vectorListsTest=', u)
exu.sys['testResult'] = u
