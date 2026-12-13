#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The end of the first sentence of a description, which the generators take for the summary
#           of a module in the list of modules and of a docstring in the stubs (#4093): a period after
#           an abbreviation such as 'St.' or 'e.g.', in an ellipsis, as a dot product or before a digit
#           does not end it. These tests read a GENERATOR module, not the installed package.
#
# Usage:    pytest python/testing/test_firstSentence.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-12
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import sys

root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
generatorsDirectory = os.path.join(root, 'tools', 'generators')
if generatorsDirectory not in sys.path:
    sys.path.insert(0, generatorsDirectory)

from docstringText import FirstSentenceEnd, SplitSummaryDescription                 # noqa: E402


def First(text):
    end = FirstSentenceEnd(text)
    return text if end < 0 else text[:end + 1]


def testAbbreviationsDoNotEndTheSentence():
    assert First('Exact for St. Venant-Kirchhoff. More.') == 'Exact for St. Venant-Kirchhoff.'
    assert First('Tools, e.g. for beams, i.e. ANCF. Second.') == 'Tools, e.g. for beams, i.e. ANCF.'
    assert First('Lists, matrices, etc. are copied. Second.') == 'Lists, matrices, etc. are copied.'
    assert First('See Fig. 3 and Eq. 4 by J. Gerstmayr. Next.') == 'See Fig. 3 and Eq. 4 by J. Gerstmayr.'


def testEllipsisDotProductAndDigits():
    assert First('Angles pi/2, -pi/2, ... rotX is 0. Next.') == 'Angles pi/2, -pi/2, ... rotX is 0.'
    assert First('Newton on (r - p) . r_u = 0. Next.') == 'Newton on (r - p) . r_u = 0.'
    assert First('Step 1. 2 more. Next.') == 'Step 1. 2 more.'


def testSentencesStillEnd():
    assert First('Remainder of x / y. For example mod(5.1, 3).') == 'Remainder of x / y.'
    assert First('No period at all') == 'No period at all'
    assert SplitSummaryDescription('Matrix with nr. of rows. The rest.') == ('Matrix with nr. of rows.', 'The rest.')
