#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  What the SolutionViewer shows next, without its window: the rounded values of the
#           logarithmic sliders, the step buttons, the play range, the modes Loop, Once and Back and
#           forth, the step of a typed time, and the files of the recorded images.
#
#           NO WINDOW IS OPENED HERE; the dialog itself is checked by hand.
#
# Usage:    pytest python/testing/test_solutionViewer.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-22
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np

import exudyn.interactive as interactive
from exudyn.interactive import _SolutionPlayer, _SliderValues, _RecordedImageFiles


def Played(player, frames):
    """the steps shown while playing, the first one included; stops early when Once ends"""
    player.StartPlaying()
    steps = [player.step]
    for _ in range(frames):
        if not player.Advance():
            break
        steps.append(player.step)
    return steps


def testTheSlidersHaveRoundedLogarithmicValues():
    periods = interactive._solutionViewerPeriods
    assert periods[0] == 0.005 and periods[-1] == 60.
    assert 0.04 in periods, 'the default, 25 images per second'
    assert interactive._solutionViewerIncrements[:10] == list(range(1, 11))
    assert interactive._solutionViewerIncrements[-1] == 1000
    assert all(b > a for (a, b) in zip(interactive._solutionViewerIncrements, interactive._solutionViewerIncrements[1:]))
    assert all(b > a for (a, b) in zip(periods, periods[1:]))


def testAValueOfTheScriptIsAddedToTheSlider():
    assert _SliderValues([1, 2, 5, 10], 5) == [[1, 2, 5, 10], 2]
    assert _SliderValues([1, 2, 5, 10], 3) == [[1, 2, 3, 5, 10], 2]
    assert _SliderValues([1, 2, 5, 10], 2000) == [[1, 2, 5, 10, 2000], 4]
    (values, index) = _SliderValues(interactive._solutionViewerPeriods, 0.04 + 1e-15)
    assert values == interactive._solutionViewerPeriods and values[index] == 0.04


def testLoopStartsAgainAtTheStartOfTheRange():
    player = _SolutionPlayer(np.arange(10) * 0.1, increment=3)
    assert Played(player, 5) == [0, 3, 6, 9, 0, 3]
    player.SetRange(2, 6)
    player.step = 0                                   #outside the range: playing starts at its start
    assert Played(player, 4) == [2, 5, 2, 5, 2]


def testOncePlaysTheRangeAndStops():
    player = _SolutionPlayer(np.arange(10) * 0.1, increment=2, mode=1)
    assert Played(player, 20) == [0, 2, 4, 6, 8]
    assert player.step == 8, 'the last image stays'
    assert Played(player, 20) == [0, 2, 4, 6, 8], 'played again from the start'
    player.SetRange(3, 7)
    player.step = 5                                   #within the range: from where it is
    assert Played(player, 20) == [5, 7]


def testBackAndForthTurnsAtBothEnds():
    player = _SolutionPlayer(np.arange(5) * 0.1, increment=1, mode=2)
    assert Played(player, 10) == [0, 1, 2, 3, 4, 3, 2, 1, 0, 1, 2]
    player = _SolutionPlayer(np.arange(10) * 0.1, increment=4, mode=2)
    assert Played(player, 6) == [0, 4, 8, 4, 0, 4, 8]
    player.SetRange(5, 5)                             #a range of one step
    assert Played(player, 3) == [5, 5, 5, 5]


def testTheStepButtonsReachEveryStep():
    player = _SolutionPlayer(np.arange(10) * 0.1, increment=5)
    player.SetRange(2, 6)
    player.step = 6
    player.StepBy(1)
    assert player.step == 7, 'one step, also outside the range, not the increment'
    player.StepBy(-100)
    assert player.step == 0
    player.StepBy(100)
    assert player.step == 9


def testTheRangeAndTheTimes():
    player = _SolutionPlayer([0., 0.1, 0.2, 0.3, 0.4])
    player.SetRange(4, 1)
    assert (player.rangeStart, player.rangeEnd) == (1, 4), 'swapped'
    player.SetRange(-3, 99)
    assert (player.rangeStart, player.rangeEnd) == (0, 4), 'clamped'
    assert player.StepOfTime(0.26) == 3
    assert player.StepOfTime(-5.) == 0 and player.StepOfTime(1e3) == 4


def testTheRecordedImagesAreFoundByTheirPattern(tmp_path):
    for name in ['frame00000.png', 'frame00001.png', 'frame00002.png', 'frame0003.png', 'frameX0004.png',
                 'frame00005.tga', 'animation.mp4']:
        (tmp_path / name).write_bytes(b'')
    files = _RecordedImageFiles(str(tmp_path), 'frame%05d.png')
    assert [file.replace('\\', '/').split('/')[-1] for file in files] == \
        ['frame00000.png', 'frame00001.png', 'frame00002.png']
    assert len(_RecordedImageFiles(str(tmp_path), 'frame%d.png')) == 4
    assert _RecordedImageFiles(str(tmp_path / 'missing'), 'frame%05d.png') == []
