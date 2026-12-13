#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The behaviour record of the Python/C++ parameter conversion (parameterConversionRecord.py):
#           every probe value through every parameter of every item and setting, against
#           parameterConversionReference.txt. It records behaviour, not a user model, so it is a pytest and runs in
#           parallel with the others; only the regular module can judge it, since exudynCPPfast has no range checks
#           and legitimately reports other outcomes for invalid input (#2470).
#
# Usage:    pytest python/testing/test_parameterConversion.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-28
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import runpy
import pytest
import exudyn as exu

recordFile = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'parameterConversionRecord.py')


@pytest.mark.skipif(os.environ.get('EXUDYN_MODULE', '') == 'fast', reason='only the regular module has the range checks')
def testTheParameterConversionMatchesTheRecord():
    """#3798: the outcome of every probe value equals the recorded one"""
    runpy.run_path(recordFile, run_name='parameterConversionRecord')
    assert exu.sys['testResult'] == 0, 'parameter outcomes differ from parameterConversionReference.txt, see the output'
