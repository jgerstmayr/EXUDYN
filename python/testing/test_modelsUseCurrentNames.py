#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The models users read as examples use the current names: tools/checkUserScripts.py (exudev scripts) finds
#           no deprecated or removed name in TestModels, Examples, MiniExamples and PerformanceModels, except in the
#           models that test deprecated names and say so in a line "uses deprecated names on purpose".
#
# Usage:    pytest python/testing/test_modelsUseCurrentNames.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-29
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import io
import os
import re
import subprocess
import sys

root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
folders = ['TestModels', 'Examples', 'MiniExamples', 'PerformanceModels']
onPurpose = 'uses deprecated names on purpose'


def testTheModelsUseTheCurrentNames():
    """#3795: a deprecated or removed name in a model is an error unless the model tests it on purpose"""
    command = [sys.executable, os.path.join(root, 'tools', 'checkUserScripts.py')] + [os.path.join(root, 'python', f) for f in folders]
    output = subprocess.run(command, capture_output=True, text=True, encoding='utf-8', errors='replace', cwd=root).stdout
    findings = []
    for line in output.splitlines():
        match = re.match(r'^(python[/\\][^:]+\.py):\d+: (.*)$', line)
        if match is None or not re.search(r'deprecated|is removed|removed in', match.group(2)):
            continue
        text = io.open(os.path.join(root, match.group(1)), encoding='utf-8', errors='replace').read()
        if onPurpose not in text:
            findings.append(line)
    assert findings == [], 'deprecated names in models:\n' + '\n'.join(findings)
