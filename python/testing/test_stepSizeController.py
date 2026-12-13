#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The step size controller of exudyn.symbolics.advancedSolvers, the Python counterpart of the
#           StepSizeController of the C++ solvers: an error estimate that is nan or infinite - a step beyond the
#           stability limit - rejects the step with a tenth of its size, instead of accepting it (#3640).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-22 (created)
# Copyright:This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import math
import pytest
import exudyn as exu
from exudyn.symbolics.advancedSolvers import _ErrorStepSize


def Controller():
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.automaticStepSize = True
    simulationSettings.timeIntegration.numberOfSteps = 10
    simulationSettings.timeIntegration.endTime = 1.
    simulationSettings.timeIntegration.minimumStepSize = 1e-6
    return _ErrorStepSize(simulationSettings, order=3)


@pytest.mark.parametrize('error', [math.nan, math.inf])
def test_nonFiniteErrorRejects(error):
    controller = Controller()
    h = controller.h
    assert controller.Control(error) is False
    assert controller.h == pytest.approx(0.1*h)
    assert controller.rejectedByError == 1


def test_smallErrorAccepts():
    controller = Controller()
    assert controller.Control(0.01) is True
    assert math.isfinite(controller.hNext) and controller.hNext > 0
