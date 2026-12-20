#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN maintainer tool
#
# Details:  The issues over time, as one matplotlib figure of two plots side by side (#2752): left
#           the total, the closed and the open issues; right the bugs and fixes, total and open. The
#           title names the version of version.txt. An issue counts as raised on dateRaised and as
#           closed on dateResolved; the few resolved issues of the early years that carry no
#           dateResolved count as closed on dateRaised.
#
# Usage:    exudev issue plot                 #opens the figure
#           exudev issue plot --save FILE     #writes it to FILE instead: pdf (the usual), svg (inserted
#                                             #into Word as vector graphics), emf (through Inkscape), png
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-09-29
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import datetime
import os
import shutil
import subprocess
import tempfile


def _Date(text):
    """'2026-09-29' or '2026-09-29 21:27' as a date; None if empty"""
    text = str(text).strip()
    if text == '':
        return None
    return datetime.datetime.strptime(text[:10], '%Y-%m-%d').date()


def Counts(issues):
    """per day on which anything changed: the cumulative counts, as a dict of lists
    (dates, total, closed, open, bugs, openBugs, fixes, openFixes)"""
    events = {}                                     #date -> list of (type, +1 raised / -1 closed)
    for issue in issues:
        raised = _Date(issue['dateRaised'])
        if raised is None:
            continue
        events.setdefault(raised, []).append((issue['type'], 1))
        if issue['status'] != 'RAISED':
            closed = _Date(issue['dateResolved']) or raised
            events.setdefault(closed, []).append((issue['type'], -1))

    counts = dict((key, []) for key in ['dates', 'total', 'closed', 'open', 'bugs', 'openBugs', 'fixes', 'openFixes'])
    state = dict((key, 0) for key in counts if key != 'dates')
    for date in sorted(events):
        for (issueType, change) in events[date]:
            if change > 0:
                state['total'] += 1
                state['bugs'] += issueType == 'BUG'
                state['fixes'] += issueType == 'FIX'
            else:
                state['closed'] += 1
            state['openBugs'] += change*(issueType == 'BUG')
            state['openFixes'] += change*(issueType == 'FIX')
        state['open'] = state['total'] - state['closed']
        counts['dates'].append(date)
        for key in state:
            counts[key].append(state[key])
    return counts


fontScale = 1.4                                     #fonts 40% larger than the matplotlib default


def RepositoryVersion():
    """the version of version.txt in the repository root, e.g. '1.14.520.dev1'; '' if not found"""
    fileName = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'version.txt')
    if not os.path.isfile(fileName):
        return ''
    with open(fileName, 'r', encoding='utf-8') as file:
        return file.read().strip()


def _InkscapeExecutable():
    """the Inkscape executable on the path or in its usual Windows folder; None if not installed"""
    found = shutil.which('inkscape')
    if found:
        return found
    for folder in [os.environ.get('ProgramFiles', ''), os.environ.get('ProgramFiles(x86)', '')]:
        candidate = os.path.join(folder, 'Inkscape', 'bin', 'inkscape.exe')
        if folder and os.path.isfile(candidate):
            return candidate
    return None


def _SaveFigure(figure, fileName):
    """write the figure in the format of the extension of fileName; matplotlib writes pdf, svg, png,
    ...; emf, which every Word version inserts as vector graphics, is converted from svg by Inkscape"""
    if os.path.splitext(fileName)[1].lower() != '.emf':
        figure.savefig(fileName)
        return
    inkscape = _InkscapeExecutable()
    if inkscape is None:
        raise SystemExit('issuePlot: writing emf needs Inkscape, which is not installed; save as svg '
                         '(Word 2016 and later insert it as vector graphics) or as pdf')
    with tempfile.TemporaryDirectory() as folder:
        svgFile = os.path.join(folder, 'issues.svg')
        figure.savefig(svgFile)
        subprocess.run([inkscape, svgFile, '--export-type=emf', '--export-filename=' + os.path.abspath(fileName)],
                       check=True, capture_output=True)


def Plot(issues, fileName=None, version=None):
    """the figure, two plots side by side: the issues left, the bugs and fixes right; shown, or written
    to fileName (format by its extension, see _SaveFigure); version for the title, by default the one
    of version.txt"""
    import matplotlib
    if fileName:
        matplotlib.use('Agg')                       #no window when the figure only goes to a file
    import matplotlib.pyplot as plt

    if version is None:
        version = RepositoryVersion()
    counts = Counts(issues)
    dates = counts['dates']
    baseSize = matplotlib.rcParams['font.size']
    with matplotlib.rc_context({'font.size': baseSize*fontScale}):
        figure, (left, right) = plt.subplots(1, 2, figsize=(16, 7), sharex=True)
        for (key, label, color) in [('total', 'total issues', 'black'), ('closed', 'closed issues', 'tab:green'),
                                    ('open', 'open issues', 'tab:blue')]:
            left.step(dates, counts[key], where='post', color=color, linewidth=2, label=label)
        for (key, label, color, style) in [('bugs', 'total bugs', 'tab:red', '--'), ('openBugs', 'open bugs', 'tab:red', '-'),
                                           ('fixes', 'total fixes', 'tab:orange', '--'),
                                           ('openFixes', 'open fixes', 'tab:orange', '-')]:
            right.step(dates, counts[key], where='post', color=color, linestyle=style, linewidth=2, label=label)
        left.set_ylabel('issues')
        right.set_ylabel('bugs and fixes')
        left.set_title('issues: ' + str(counts['total'][-1]) + ' raised, ' + str(counts['open'][-1]) + ' open')
        right.set_title('bugs and fixes, open: ' + str(counts['openBugs'][-1]) + ' bugs, '
                        + str(counts['openFixes'][-1]) + ' fixes')
        for axes in [left, right]:
            axes.set_xlabel('date')
            axes.grid(True, alpha=0.3)
            axes.legend(loc='upper left')
            axes.tick_params(axis='x', labelrotation=30)
        figure.suptitle('Exudyn issues over time' + (', version ' + version if version else ''))
        figure.tight_layout()
        if fileName:
            _SaveFigure(figure, fileName)
            plt.close(figure)
        else:
            plt.show()
    return counts
