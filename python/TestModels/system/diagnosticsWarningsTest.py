#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The warnings of exudyn.diagnostics: a warning from Python by exudyn.diagnostics.Warn and one of the C++
#           core (mbs.DeleteNode of a node that an object uses) are counted by their class, stored with the line of
#           the script, printed for the first maxPrintedEvents of each class, counted but not printed with
#           exudyn.config.suppressWarnings, and stored up to maxReportedRecords.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-25
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import io, contextlib, inspect
diag = exu.diagnostics
warnings = diag.warnings

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('diagnosticsWarningsTest: FAILED:', text)

printedText = [''] #the text printed by the last call of Printed
def Printed(function):
    """the number of warnings that function prints"""
    printToConsole = exu.config.printToConsole
    exu.config.printToConsole = True
    output = io.StringIO()
    with contextlib.redirect_stdout(output):
        function()
    exu.config.printToConsole = printToConsole
    printedText[0] = output.getvalue()
    return output.getvalue().count('Python WARNING')

diag.Reset()
Check(warnings.reportLevel == 2 and warnings.maxPrintedEvents == 10 and warnings.maxReportedRecords == 1000,
      'the defaults of the category warnings')

#12 warnings of one class: all counted and stored, the first 10 printed
warnLine = [0] #the line of the call of Warn
def Repeated():
    for i in range(12):
        warnLine[0] = inspect.currentframe().f_lineno + 1
        diag.Warn('test.repeated', 'warning ' + str(i))
nPrinted = Printed(Repeated)
Check(nPrinted == 10, 'the first 10 printed: ' + str(nPrinted))
#the header has the file and line, the key only the note after the last printed warning
Check('(test.repeated)' not in printedText[0] and ('line ' + str(warnLine[0]) + ']: ' + chr(10) + 'warning 0') in printedText[0]
      and "(further 'test.repeated' warnings are only counted" in printedText[0], 'the printed text: ' + printedText[0][:200])
nRepeated = warnings.counts.get('test.repeated', 0)
Check(nRepeated == 12, 'counted: ' + str(warnings.counts))
records = warnings.GetRecords()
Check(len(records) == 12 and records[3]['message'] == 'warning 3', 'the records')
Check(records[0]['item'].endswith(':' + str(warnLine[0])), 'the place of the warning: ' + records[0]['item'])

#a warning of the C++ core: a node deleted that an object uses
SC = exu.SystemContainer()
mbs = SC.AddSystem()
node = mbs.AddNode(NodePoint(referenceCoordinates=[0, 0, 0]))
mbs.AddObject(MassPoint(mass=1, nodeNumber=node))
nPrinted = Printed(lambda: mbs.DeleteNode(node))
Check(warnings.counts.get('system.deleteNodeUsed', 0) == 1 and nPrinted == 1, 'the C++ warning: ' + str(warnings.counts))

#suppressed: counted, not printed
exu.config.suppressWarnings = True
nPrinted = Printed(lambda: diag.Warn('test.suppressed', 'not printed'))
exu.config.suppressWarnings = False
Check(nPrinted == 0 and warnings.counts.get('test.suppressed', 0) == 1, 'suppressed but counted')

#the records up to maxReportedRecords, then counted only; reportLevel 0 counts only
diag.Reset()
warnings.maxReportedRecords = 5
warnings.reportLevel = 1
for i in range(8):
    diag.Warn('test.records', 'record ' + str(i))
Check(len(warnings.GetRecords()) == 5 and warnings.droppedRecords == 3 and warnings.numberOfEvents == 8, 'maxReportedRecords')
warnings.reportLevel = 0
nPrinted = Printed(lambda: diag.Warn('test.countOnly', 'counted only'))
Check(nPrinted == 0 and len(warnings.GetRecords()) == 5 and warnings.counts.get('test.countOnly', 0) == 1, 'reportLevel 0')
Check('warnings: test.countOnly: 1, test.records: 8' in diag.Summary(asText=True), 'the summary: ' + diag.Summary(asText=True))

#an event name is required
try:
    diag.Warn('', 'no class')
    Check(False, 'Warn without an event name')
except ValueError:
    pass

#the defaults again, for the models run after this one
warnings.reportLevel = 2
warnings.maxReportedRecords = 1000
diag.Reset()

exu.Print('diagnosticsWarningsTest: errors', errors, ', warnings of one class', nRepeated)
exu.sys['testResult'] = errors + nRepeated
