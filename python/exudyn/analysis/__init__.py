#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The package of the analysis methods: procedures that analyse what a model does in general, rather than
#           compute one motion; one module per kind of analysis, whose public functions are also available here
#           (from exudyn.analysis import HarmonicBalance): nonlinear, modal, linear, comfort and rotordynamics;
#           modal, linear and rotordynamics need SciPy. The matrices of one system at one state are the mbs.Compute...
#           functions of exudyn.solver.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-06
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from exudyn.analysis import nonlinear
from exudyn.analysis.nonlinear import *                                   # noqa: F403 - the names of its __all__
from exudyn.analysis import comfort
from exudyn.analysis.comfort import *                                     # noqa: F403 - the names of its __all__

#the modules that need SciPy are imported at the first use of one of their names, so that the package imports without
#SciPy and stays cheap; their public names, as in their __all__ (checked by python/testing/test_analysisPackage.py)
_scipyModules = {
    'modal': ['ComputeMAC', 'ComputeModalMasses', 'CheckMassOrthogonality', 'ComputeModalDampingMatrix', 'TrackModes',
              'PairModes'],
    'linear': ['ComputeLinearStateSpace', 'ComputeFrequencyResponse', 'ComputePSDResponse'],
    'rotordynamics': ['ComputeSteadyMotion', 'ComputeCampbellDiagram', 'ComputeCampbellDiagramFromMatrices',
                      'ComputeCriticalSpeeds', 'ComputeStabilityThreshold', 'ComputeUnbalanceResponse'],
    }

__all__ = list(nonlinear.__all__) + list(comfort.__all__) + [name for names in _scipyModules.values() for name in names]

def __getattr__(name):
    import importlib
    for (module, names) in _scipyModules.items():
        if name == module or name in names:
            imported = importlib.import_module('exudyn.analysis.' + module)
            return imported if name == module else getattr(imported, name)
    raise AttributeError("module 'exudyn.analysis' has no attribute '" + name + "'")
