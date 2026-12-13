#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  exudyn.cMath: the math functions the C++ code of Exudyn computes with (sin, cos, ..., EM::Sin in
#           C++), which give the same bits on every platform, for a float or a numpy array. The functions are
#           compiled (the submodule exudyn._cMath, declared in definitions/pybindCMath.py, which also writes
#           their documentation and cMath.pyi); this module takes them and the limits of Exudyn's Real and adds pi and norm. Documented in the
#           Python-C++ interface, page Exudyn module functions.
#
# Authors:  Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-10-10
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import math as _math

import numpy as _np

from exudyn import _compiledModule

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'sin', 'cos', 'tan', 'asin', 'acos', 'atan', 'atan2', 'exp', 'log', 'pow', 'sinh', 'cosh', 'tanh', 'cbrt',
    'sqrt', 'pi', 'maxFloat', 'epsFloat', 'norm',
    ]

_cMath = _compiledModule._cMath

sin = _cMath.sin
cos = _cMath.cos
tan = _cMath.tan
asin = _cMath.asin
acos = _cMath.acos
atan = _cMath.atan
atan2 = _cMath.atan2
exp = _cMath.exp
log = _cMath.log
pow = _cMath.pow
sinh = _cMath.sinh
cosh = _cMath.cosh
tanh = _cMath.tanh
cbrt = _cMath.cbrt
sqrt = _cMath.sqrt

pi = _math.pi
maxFloat = _cMath.maxFloat #the largest number of Exudyn's Real; -maxFloat the lowest
epsFloat = _cMath.epsFloat #the machine epsilon of Exudyn's Real


def norm(x):
    """the Euclidean norm of a vector, or the Frobenius norm of a matrix: the square root of the sum of the squares, which
    math.fsum adds without rounding before the end; the same bits on every platform, while numpy.linalg.norm sums in an
    order that depends on the BLAS library and the CPU"""
    return _np.float64(_math.sqrt(_math.fsum(v*v for v in _np.asarray(x, dtype=float).ravel().tolist())))
