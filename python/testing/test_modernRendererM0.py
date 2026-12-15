#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The self-test of the modern renderer's first step (M0): sokol_gfx set up in the
#           context of the legacy renderer, the hand-over between the legacy drawing and a sokol
#           pass in one frame, a second window drawn with the same context. The test runs the
#           self-test in a child process: it creates GL contexts and must not share the
#           interpreter with the other tests. Skipped when the module is built without the
#           modern renderer (exudev build --modern-renderer) or without a display.
#
# Usage:    pytest python/testing/test_modernRendererM0.py -s
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-14
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import json
import os
import subprocess
import sys

import pytest

import exudyn

childScript = r"""
import json, sys
import exudyn as exu
if not exu.special.renderer.hasModernRenderer:
    print('NO_MODERN_RENDERER'); sys.exit(0)
print(json.dumps(exu.special.renderer.ModernRendererSelfTest()))
"""


def RunSelfTest():
    """run the self-test in a child process; the dict it returns, or None if the build has no modern renderer"""
    environment = dict(os.environ)
    environment['EXUDYN_SUPPRESS_UI_WINDOW_OPEN'] = '1'
    completed = subprocess.run([sys.executable, '-c', childScript], capture_output=True, text=True,
                               timeout=120, env=environment)
    assert completed.returncode == 0, 'the self-test process failed:\n' + completed.stdout + completed.stderr
    lastLine = completed.stdout.strip().splitlines()[-1]
    if lastLine == 'NO_MODERN_RENDERER':
        return None
    return json.loads(lastLine)


def test_modernRendererSelfTest():
    if not exudyn.special.renderer.hasModernRenderer:
        pytest.skip('this build has no modern renderer (exudev build --modern-renderer)')
    if sys.platform.startswith('linux') and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        pytest.skip('no display')
    result = RunSelfTest()
    assert result is not None
    print('\nmodern renderer self-test:')
    for key, value in result.items():
        print('  ' + key + ': ' + value)
    if result['context'].startswith('glfwInit failed') or result['context'].startswith('not available'):
        pytest.skip(result['context'])
    assert result['sequence'] == 'ok', result['sequence']
    assert result['glErrors'] == '0', result['glErrors']
    assert result['sokolLog'].startswith('panics=0 errors=0'), result['sokolLog']
    if sys.platform in ('win32', 'linux') or result['context'].startswith('Metal'):
        assert result['secondWindow'] == 'ok', result['secondWindow']


def test_selfTestRaisesWithoutModernRenderer():
    if exudyn.special.renderer.hasModernRenderer:
        pytest.skip('this build has the modern renderer')
    with pytest.raises(Exception, match='no modern renderer'):
        exudyn.special.renderer.ModernRendererSelfTest()
