#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN maintainer tool - the exudev driver, see tools/exudev/README.md
#
# Details:  The whole command-line surface: every option, every spelling, every help text, in one
#           file. It replaces the sixteen batch files of tools/buildAndGenerate/ (#2503),
#           which could not print a --help, could not reject a wrong
#           option and could not pass on an option they did not know.
#
#           Usage:    exudev <command> [options]           (Windows: exudev.bat in the root)
#                     python tools/exudev <command> ...    (everywhere else)
#
#           QUIET IS THE DEFAULT and --verbose turns the tools' output back on (maintainer
#           2026-09-18). -n/--dry-run prints the commands instead of running them - that is the
#           answer to "how does this actually work", and it does not need this file to be read.
#
#           THE DRIVER NEVER IMPORTS EXUDYN: it is the thing that selects the environment, so it
#           has to run in any interpreter. Standard library only, Python 3.8 syntax.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-09-18 (created)
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import commands                          #noqa: E402 - the path above has to be set first
import runner                            #noqa: E402


epilogText = """examples:
  exudev build                      build and install for Python 3.13 (no docs, no tests)
  exudev build --env venvExuP313    ... into a named environment, whatever Python it has
  exudev build --fast               ... including the fast module exudynCPPfast
  exudev build --fastmath           ... including exudynCPPfastmath (fast floating point, results differ)
  exudev build --no-modern-renderer ... without the modern renderer (sokol_gfx): the OpenGL renderer alone
  exudev build --modern-gl   ... the modern renderer on OpenGL instead of Direct3D 11 (Windows)
  exudev build --complete           clean, regenerate, docs, all versions, all tests
  exudev test --py all              the test suite in every environment
  exudev test --fast                the test suite against the fast module
  exudev perf --fast                the performance tests against the fast module
  exudev perf --mini                the performance run of the MiniExamples (--full: ~2 s each)
  exudev perf --history-add LOG     adds a performance log to performanceHistory.json, writes the report
  exudev perf --history-report      writes performanceHistory.md and its plots from performanceHistory.json
  exudev pytest                     the pytest files of python/testing, 8 processes
  exudev pytest --graphics          the graphics tests only; --record writes their references anew
  exudev env                        which environment has which python, exudyn and numpy
  exudev issue list --open          the open issues; "issue raise/resolve/remark" write
  exudev -n release                 print everything a release would run, and do nothing

every command takes --help, -n/--dry-run and -v/--verbose; quiet is the default.
"""


#%%******************************************************************************************************
def GlobalParser():
    """The options every subcommand shares. They are defined once and attached as a parent, so they
    appear in every subcommand's --help as well."""
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('-n', '--dry-run', action='store_true',
                        help='print the commands that would run, and exit')
    parser.add_argument('-v', '--verbose', action='store_true',
                        help='show the output of the tools (quiet is the default)')
    parser.add_argument('--no-conda', action='store_true',
                        help='run in the current environment instead of "conda run -n ..."')

    return parser


#%%******************************************************************************************************
def VersionParser():
    """--py / --env, for the commands that work per Python version."""
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--py', metavar='VERSIONS',
                        help='Python version(s): 313, P313, 3.13, "all", or a list like 311,313')
    parser.add_argument('--env', metavar='NAME',
                        help='conda environment to use (default: ' + runner.generatorEnvironment
                             + ' for generation and documentation, venvP3xx for the version matrix);'
                             ' for "build" the environment is asked which Python it has')

    return parser


#%%******************************************************************************************************
def EnvironmentParser():
    """--env alone, for the commands that run one tool in one environment: they have no version
    matrix, so a --py there is refused by the parser instead of being ignored (#3809)."""
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--env', metavar='NAME',
                        help='conda environment to use (default: ' + runner.generatorEnvironment + ')')

    return parser


#%%******************************************************************************************************
def FastParser():
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--fast', action='store_true',
                        help='the fast module exudynCPPfast (no range checks, AVX2); opt-in')

    return parser


#%%******************************************************************************************************
def BuildParser(subParsers, parents):
    parser = subParsers.add_parser('build', parents=parents,
        help='build the wheel and install it (no docs and no tests unless --complete)',
        description='Build the wheel with "pip wheel . -w dist --no-deps" and install exactly that '
                    'wheel by path. By default nothing else happens: no clean, no regeneration, no '
                    'documentation and no tests - that is what --complete is for.')
    parser.add_argument('--complete', action='store_true',
                        help='the whole path: clean, regenerate, docs, all versions, all tests')
    parser.add_argument('--clean', action='store_true',
                        help='remove the build directories first (implied by --complete)')
    parser.add_argument('--no-install', action='store_true',
                        help='build the wheel but do not install it')
    parser.add_argument('--parallel', action='store_true',
                        help='compile the sources in parallel - this is ALREADY the default')
    parser.add_argument('--no-parallel', action='store_true',
                        help='compile serially (EXUDYN_COMPILE_PARALLEL=0); the worker count itself '
                             'is not configurable, setup.py uses every core')
    parser.add_argument('--unittests', action='store_true',
                        help='compile the C++ unit tests into the module')
    parser.add_argument('--minimal', action='store_true',
                        help='the minimal source subset (EXUDYN_MINIMAL_CPP_FILES)')
    parser.add_argument('--no-glfw', action='store_true',
                        help='build without the OpenGL/GLFW renderer')
    parser.add_argument('--fastmath', action='store_true',
                        help='also the module exudynCPPfastmath: the fast module with fast floating point and the '
                             'math functions of the C++ library; faster, but its results differ and must be checked; '
                             'loaded with EXUDYN_MODULE=fastmath')
    parser.add_argument('--modern-renderer', action='store_true',
                        help='compile the modern renderer (sokol_gfx), the default of setup.py')
    parser.add_argument('--no-modern-renderer', action='store_true',
                        help='compile without the modern renderer (EXUDYN_MODERN_RENDERER=0): the OpenGL renderer alone')
    parser.add_argument('--modern-gl', action='store_true',
                        help='the modern renderer on its OpenGL backend (EXUDYN_MODERN_GL=1), instead of Direct3D 11 (Windows) '
                             'or Metal (macOS)')
    parser.add_argument('--no-clean', action='store_true', help='--complete: keep the build directories')
    parser.add_argument('--no-docs', action='store_true', help='--complete: skip the documentation')
    parser.add_argument('--no-tests', action='store_true', help='--complete: skip all tests')
    parser.set_defaults(function=commands.Build)


#%%******************************************************************************************************
#%%******************************************************************************************************
def IssueParser(subParsers, globalParser):
    """exudev issue <verb>: the issue tracker, which was driven by importing its module from its
    own directory One driver for the build, the tests, the
    documentation and the tracker (maintainer 2026-09-21).

    Every verb that WRITES is a step with an action, so "exudev -n issue resolve 42 ..." prints
    what it would do and changes nothing - which matters here, because resolving an issue bumps
    the version of the package."""
    issue = subParsers.add_parser('issue', parents=[globalParser],
        help='the issue tracker: raise, extend, remark, resolve, close, show, list, plot, html, serve, bump',
        description='The issue tracker of tools/issueTracker/. It also owns the version: the micro '
                    'number is the count of closed issues, so "resolve" and "close" rewrite '
                    'version.txt, versionCpp.cpp, the version line of README.rst and the tracker '
                    'pages. Runs in the current interpreter; no conda environment is involved.')
    verbs = issue.add_subparsers(dest='issueVerb', metavar='<verb>')
    issue.set_defaults(function=commands.Issue)

    author = argparse.ArgumentParser(add_help=False)
    author.add_argument('--author', default='JG', metavar='NAME',
                        help='who does this (default JG); Claude passes Claude-JG')

    raiseIssue = verbs.add_parser('raise', parents=[globalParser, author],
        help='raise a new issue (the proposed issues first)',
        description='The type is checked against the one list of types. The proposed issues of '
                    'tools/issueTracker/issues/proposed/ are raised before it, in their order (#3083).')
    raiseIssue.add_argument('title', help='the issue in one line')
    raiseIssue.add_argument('description', help='what it is about, in prose')
    raiseIssue.add_argument('--type', required=True, metavar='TYPE',
                            help='BUG, FIX, CHANGE, EXTENSION, IMPROVEMENT, TESTING, DOCU, '
                                 'EXAMPLE, CHECK, IDEA')
    raiseIssue.add_argument('--effort', metavar='E', help='LOW, MEDIUM, HIGH, HUGE')
    raiseIssue.add_argument('--priority', metavar='P', help='LOW, NORMAL, HIGH')
    raiseIssue.add_argument('--file', metavar='PATH', help='the file it is about')
    raiseIssue.add_argument('--line', metavar='N', help='the line it is about')

    propose = verbs.add_parser('propose', parents=[globalParser],
        help='propose an issue without a number, for contributors',
        description='Writes the proposal as a file into tools/issueTracker/issues/proposed/, named by date, author '
                    'and title: no number, no version change, and no conflict when two contributions are merged. '
                    'The maintainer raises the proposals with "add-proposed" or the next "raise" (#3083).')
    propose.add_argument('title', help='the issue in one line')
    propose.add_argument('description', help='what it is about, in prose')
    propose.add_argument('--author', required=True, metavar='NAME', help='who proposes it')
    propose.add_argument('--type', required=True, metavar='TYPE',
                         help='BUG, FIX, CHANGE, EXTENSION, IMPROVEMENT, TESTING, DOCU, EXAMPLE, CHECK, IDEA')
    propose.add_argument('--effort', default='', metavar='E', help='LOW, MEDIUM, HIGH, HUGE')
    propose.add_argument('--priority', default='', metavar='P', help='LOW, NORMAL, HIGH')
    propose.add_argument('--file', default='', metavar='PATH', help='the file it is about')
    propose.add_argument('--line', default='', metavar='N', help='the line it is about')

    proposeResolution = verbs.add_parser('propose-resolution', parents=[globalParser],
        help='propose the resolution of an issue, for contributors',
        description='Writes the resolution into tools/issueTracker/issues/proposed/resolutions/: of an open issue by its '
                    'number, or of a proposed issue by its file name. No version changes; the maintainer applies it '
                    'after the merge with "apply-proposed", with the date of the merge and the contributor as author (#3083).')
    proposeResolution.add_argument('issue', help='the number of an open issue, or the file name of a proposed issue')
    proposeResolution.add_argument('notes', help='the release notes, published')
    proposeResolution.add_argument('--author', required=True, metavar='NAME', help='who did the work')

    verbs.add_parser('apply-proposed', parents=[globalParser],
        help='raise the proposed issues and resolve the proposed resolutions (the maintainer, after a merge)',
        description='add-proposed, then each proposed resolution in ascending issue number with the date of now and '
                    'its proposer as author; each BUMPS THE MICRO VERSION (#3083).')

    verbs.add_parser('add-proposed', parents=[globalParser],
        help='raise the proposed issues, in their order (the maintainer)',
        description='Raises every proposal of tools/issueTracker/issues/proposed/ in the order of the file names - '
                    'the proposer as author, the date of the proposal in the description - and removes its file '
                    '(#3083). "raise" does this first anyway.')

    extend = verbs.add_parser('extend', parents=[globalParser, author],
        help='append to the description of an open issue',
        description='For what the first analysis turns up: it is appended with the date and the '
                    'author, never overwritten, and a closed issue is refused.')
    extend.add_argument('number', type=int)
    extend.add_argument('text')

    remark = verbs.add_parser('remark', parents=[globalParser, author],
        help='write the working remarks of an open issue',
        description='"duplicate of #2134", "part A solved, B open", "check whether this still '
                    'happens": what is worth knowing while the issue is open. It is CLEARED when '
                    'the issue closes and is never published.')
    remark.add_argument('number', type=int)
    remark.add_argument('text')
    remark.add_argument('--replace', action='store_true',
                        help='replace the remarks instead of appending to them')

    defer = verbs.add_parser('defer', parents=[globalParser, author],
        help='let an open issue wait on purpose until a date',
        description='Sets deferredUntil and the deadline and writes the reason into the working remarks; '
                    '"list --open" and "triage" leave the issue out until the date, and the plan step it '
                    'belongs to may be closed meanwhile (#3024).')
    defer.add_argument('number', type=int)
    defer.add_argument('date', help='YYYY-MM-DD')
    defer.add_argument('reason', help='why it waits')

    resolve = verbs.add_parser('resolve', parents=[globalParser, author],
        help='resolve an issue (BUMPS THE VERSION)',
        description='The note is the release note of this issue and is published.')
    resolve.add_argument('number', type=int)
    resolve.add_argument('notes', help='the release note: what was done')

    close = verbs.add_parser('close', parents=[globalParser, author], aliases=['abandon'],
        help='close an issue WITHOUT resolving it',
        description="CLOSED means everything except RESOLVED: obsolete, won't fix, duplicate of "
                    '#n, superseded, no longer applies, not reproducible, abandoned. The reason '
                    'names which of them and is mandatory - it is the only record of the '
                    'decision. A closed issue counts for the version like a resolved one and '
                    'appears in the release notes as neither resolved nor open.')
    close.add_argument('number', type=int)
    close.add_argument('reason', help='WHY - "duplicate of #2134", "superseded by #2500", ...')

    show = verbs.add_parser('show', parents=[globalParser], help='one issue, field by field')
    show.add_argument('number', type=int)

    listIssues = verbs.add_parser('list', parents=[globalParser],
        help='the issues, newest first, with filters',
        description='The list a triage pass works from: "--open --type FIX --effort LOW".')
    listIssues.add_argument('--open', action='store_true', help='only the open ones')
    listIssues.add_argument('--type', metavar='TYPE')
    listIssues.add_argument('--effort', metavar='E')
    listIssues.add_argument('--priority', metavar='P')
    listIssues.add_argument('--limit', type=int, default=40, metavar='N',
                            help='how many to print (default 40; 0 for all)')

    modify = verbs.add_parser('modify', parents=[globalParser],
        help='set one field of an issue',
        description='The enum fields are checked here as well as when an issue is raised. '
                    'A CLOSED issue is refused without --force, and status, number and the two '
                    'dates are refused always: the tracker writes those.')
    modify.add_argument('number', type=int)
    modify.add_argument('field')
    modify.add_argument('value')
    modify.add_argument('--force', action='store_true',
                        help='also change a CLOSED issue - it has been published, and its text '
                             'stands in the release notes of a released version')

    plot = verbs.add_parser('plot', parents=[globalParser],
        help='the issues over time as a matplotlib figure',
        description='Two plots side by side, one step per day: total, closed and open issues left, bugs '
                    'and fixes (total and open) right; the title names the version (#2752).')
    plot.add_argument('--save', metavar='FILE', help='write the figure to FILE instead of showing it: pdf, svg '
                      '(vector graphics in Word 2016 and later), emf (needs Inkscape) or png')

    verbs.add_parser('html', parents=[globalParser],
        help='write the HTML overview of the issues, trackerlog.html',
        description='tools/issueTracker/trackerlog.html - every issue in one table, the open ones first - is '
                    'ignored by git and written by each verb that changes an issue; this writes it alone, '
                    'e.g. after a fresh checkout (#2885). Changes no tracked file.')

    verbs.add_parser('triage', parents=[globalParser],
        help='the open issues by type and effort',
        description='The table a triage pass works from: how many open issues of each type are '
                    'LOW, MEDIUM, HIGH, HUGE - and how many are not classified yet.')

    serve = verbs.add_parser('serve', parents=[globalParser, author],
        help='a local web page over the issues (Ctrl+C to stop)',
        description='What a backlog pass actually is - look, decide, write, look again - which a '
                    'command line does badly. Standard library only: http.server and one HTML '
                    'page, on the loopback interface, writing through the same tracker functions '
                    'as the verbs above.')
    serve.add_argument('--port', type=int, default=8099, metavar='N', help='default 8099')
    serve.add_argument('--no-browser', action='store_true', dest='noBrowser',
                       help='do not open a browser window; print the address only')

    bump = verbs.add_parser('bump', parents=[globalParser],
        help='start a new RELEASE: 1.11 -> 1.12, or 1.11 -> 2.0',
        description='The deliberate maintainer action: it appends one release to '
                    'tools/issueTracker/releases.json - the version, the count of closed issues '
                    'it begins at, and its name - and rewrites the version files. The micro '
                    'version restarts at 0. A MAJOR bump works; '
                    'before it, the major number was written as 1 in the tracker.')
    bumpWhat = bump.add_mutually_exclusive_group(required=True)
    bumpWhat.add_argument('--minor', action='store_true', help='1.11 -> 1.12')
    bumpWhat.add_argument('--major', action='store_true', help='1.11 -> 2.0')
    bumpWhat.add_argument('--to', metavar='VERSION', dest='to',
                          help='an explicit release, e.g. 2.0; it must come after the current one')
    bump.add_argument('--name', metavar='NAME',
                      help='the release name (jazz legends, alphabetically); releases.json plans '
                           'the next minor ones, so this is needed for a major release')

    mode = verbs.add_parser('mode', parents=[globalParser],
        help='switch between release and development build mode',
        description='Fact 26: the .dev1 suffix decides the version string, which modules setup.py '
                    'builds (168.9 s against 58.1 s on Windows/cp313) and whether a plain '
                    '"pip install exudyn" would take the version. This was a hand edit of '
                    'issueTracker.py.')
    group = mode.add_mutually_exclusive_group(required=True)
    group.add_argument('--release', action='store_true', help="versionDev = '' - 1.11.223")
    group.add_argument('--dev', action='store_true', help="versionDev = '.dev1' - 1.11.223.dev1")

    return issue


#%%******************************************************************************************************
def BuildParsers():
    globalParser = GlobalParser()
    versionParser = VersionParser()
    environmentParser = EnvironmentParser()
    fastParser = FastParser()

    parser = argparse.ArgumentParser(
        prog='exudev',
        description='The Exudyn maintainer driver: build, test and document the repository. '
                    'Every command has its own --help.',
        epilog=epilogText,
        formatter_class=argparse.RawDescriptionHelpFormatter)

    #the same switches on the top level, so that "exudev -n build" works as well as "exudev build -n"
    parser.add_argument('-n', '--dry-run', dest='dryRunGlobal', action='store_true',
                        help='print the commands that would run, and exit')
    parser.add_argument('-v', '--verbose', dest='verboseGlobal', action='store_true',
                        help='show the output of the tools (quiet is the default)')
    parser.add_argument('--no-conda', dest='noCondaGlobal', action='store_true',
                        help='run in the current environment instead of "conda run -n ..."')

    subParsers = parser.add_subparsers(dest='command', metavar='<command>')

    generate = subParsers.add_parser('generate', parents=[globalParser, environmentParser],
        help='regenerate the generated files (and optionally run the checking tools)',
        description='Run tools/regenerate.py, which drives the code generators and reports drift '
                    'against the commit.')
    generate.add_argument('--check', action='store_true',
                          help='exit non-zero when generated files differ (use before a release)')
    generate.add_argument('--no-run', action='store_true',
                          help='do not run the generators, only check the tree for drift')
    generate.add_argument('--all-checks', action='store_true',
                          help='also run checkAll, checkExtras, checkPython, checkPython --stubs, '
                               'pydoclint and gen_sources, each with --check')
    generate.set_defaults(function=commands.Generate)

    BuildParser(subParsers, [globalParser, versionParser, fastParser])

    minimal = subParsers.add_parser('minimal', parents=[globalParser, environmentParser],
        help='check that the minimal build links (in a scratch copy, nothing installed)',
        description='Build the wheel of the "minimal" list of sources.json (setup.py --minimal) in a '
                    'copy of the sources in tmp/minimalBuild, so that build/ and dist/ stay as they '
                    'are, and install nothing. The list is kept by hand: a source missing from it '
                    'fails at the link. About 90 s; part of "exudev release".')
    minimal.set_defaults(function=commands.Minimal)

    test = subParsers.add_parser('test', parents=[globalParser, versionParser, fastParser],
        help='run the test suite (runTestSuite.py)',
        description='Run python/testing/runTestSuite.py. "--exit-code" is always passed, because '
                    'without it the suite returns 0 no matter how many models failed.')
    test.add_argument('--subset', action='store_true',
                      help='the pull-request subset only (the suite calls this option --fast, which '
                           'here means the fast MODULE - hence the different name)')
    test.add_argument('--parallel', nargs='?', type=int, const=0, metavar='N',
                      help='every model in its own interpreter; N processes, default all cores')
    test.add_argument('--overwrite-log', action='store_true',
                      help='overwrite an existing log instead of diverting it to python/logs/tmp/')
    test.add_argument('--local', action='store_true',
                      help='also copy the log next to the runner (the suite\'s -local)')
    test.add_argument('extra', nargs=argparse.REMAINDER,
                      help="after '--': arguments passed to runTestSuite.py verbatim")
    test.set_defaults(function=commands.Test)

    examples = subParsers.add_parser('examples', parents=[globalParser, versionParser],
        help='run the Examples set (runTestExamples.py; slow)',
        description='Run python/testing/runTestExamples.py. The default environment is venvP312, '
                    'unchanged from the batch script this replaces, so that "a clean examples run" '
                    'keeps meaning what it always meant.')
    examples.add_argument('--serial', action='store_true', help='one interpreter, in process')
    examples.add_argument('--parallel', nargs='?', type=int, const=0, metavar='N',
                          help='N processes, default all cores')
    examples.add_argument('--timeout', type=float, metavar='SECONDS',
                          help='seconds per example (default 60)')
    examples.add_argument('--overwrite-log', action='store_true', help='overwrite an existing log')
    examples.add_argument('extra', nargs=argparse.REMAINDER,
                          help="after '--': arguments passed to runTestExamples.py verbatim")
    examples.set_defaults(function=commands.Examples)

    performance = subParsers.add_parser('perf', parents=[globalParser, versionParser, fastParser],
        help='run the performance tests (runPerformanceTests.py)')
    performance.add_argument('--machine-id', metavar='ID',
                             help='EXUDYN_MACHINE_ID: the subfolder of python/logs/performance/')
    performance.add_argument('--overwrite-log', action='store_true', help='overwrite an existing log')
    performance.add_argument('--mini', action='store_true',
                             help='the performance run of the MiniExamples (runMiniExamplePerformance.py) '
                                  'instead of runPerformanceTests.py')
    performance.add_argument('--full', action='store_true', help='--mini: the full run, ~2 s per example')
    performance.add_argument('--processes', type=int, metavar='N', help='--mini: N processes; 1 for timings '
                             'that are compared')
    performance.add_argument('--only', metavar='NAME,...', help='--mini: only these items')
    performance.add_argument('--compare', nargs=2, metavar=('LOG1', 'LOG2'),
                             help='--mini: compare two logs instead of running')
    performance.add_argument('--history-add', nargs='+', metavar='LOG',
                             help='add these performance logs to python/logs/performance/performanceHistory.json '
                                  'instead of running, and write the report (#3079); a path relative to that '
                                  'directory and wildcards are accepted, e.g. "performanceLog_V1.13.5*"')
    performance.add_argument('--history-report', action='store_true',
                             help='write performanceHistory.md and its plots from performanceHistory.json (#3079)')
    performance.add_argument('extra', nargs=argparse.REMAINDER,
                             help="after '--': arguments passed to the runner verbatim")
    performance.set_defaults(function=commands.Performance)

    pytest = subParsers.add_parser('pytest', parents=[globalParser],
        help='run the pytest files of python/testing (graphics, dialogs, settings, tools)',
        description='pytest over python/testing/ in the development environment (venvExuP313, the one '
                    'that has pytest and pytest-xdist), in 8 processes. The test models are run by '
                    '"exudev test"; these are the tests that are not models - test_testModels.py, which runs the '
                    'test models and mini examples once more, only with --models.')
    pytest.add_argument('--env', metavar='NAME', help='conda environment (default venvExuP313)')
    pytest.add_argument('--processes', type=int, metavar='N', help='processes, default 8; 1 runs in one')
    pytest.add_argument('-k', dest='keyword', metavar='EXPRESSION', help='only the tests matching it (pytest -k)')
    pytest.add_argument('--graphics', action='store_true',
                        help='the graphics tests only: regression, MiniExamples, markers, ZoomAll, GraphicsData')
    pytest.add_argument('--models', action='store_true',
                        help='also test_testModels.py: the test models and mini examples through pytest, which "exudev test" runs anyway')
    pytest.add_argument('--gate', action='store_true',
                        help='the commit gate: -m "not slow and not optionalPackage"')
    pytest.add_argument('--record', action='store_true',
                        help='write the graphics references anew (EXUDYN_RECORD_GRAPHICS_REFERENCES=1) and '
                             'list the files that changed; review the diff before committing')
    pytest.add_argument('extra', nargs=argparse.REMAINDER,
                        help="after '--': arguments passed to pytest verbatim")
    pytest.set_defaults(function=commands.Pytest)

    docs = subParsers.add_parser('docs', parents=[globalParser, environmentParser],
        help='build the html documentation with sphinx',
        description='sphinx-build -b html . _build -E, from the repository root. With --pdf it '
                    'also builds the printable documentation, a release artifact; --check checks it '
                    'as well, which is the gate of a change to docs/, definitions/ or conf.py.')
    docs.add_argument('--keep-cache', action='store_true',
                      help='incremental build (drop -E); faster, but stale pages are possible')
    docs.add_argument('--no-strict', action='store_true',
                      help='do not turn warnings into errors; the default is -W --keep-going, '
                           'which is what the GitLab docs job runs')
    docs.add_argument('--pdf', action='store_true',
                      help='also build the pdf documentation into dist/ (needs a LaTeX '
                           'installation; everything except the example and test model listings)')
    docs.add_argument('--check', action='store_true',
                      help='with --pdf (which it implies): check the LaTeX log against tools/pdfLogBaseline.json and '
                           'fail on a new finding - an error, a missing file or character, an undefined reference, a '
                           'float or box too large for its page, a line much too wide (tools/checkPdfLog.py, #2856)')
    docs.add_argument('--open', action='store_true', help='open _build/index.html afterwards')
    docs.set_defaults(function=commands.Docs)

    scripts = subParsers.add_parser('scripts', parents=[globalParser, environmentParser],
        help='check user scripts for what changed in Exudyn (static; never runs them)',
        description='Parses every .py file under the given folders that imports exudyn and reports, '
                    'per file and line, what an earlier Exudyn let it do and this one does not: names '
                    'that a star import no longer provides, removed names and settings, deprecated '
                    'functions and settings with their replacement, submodules used without their '
                    'import, and files written beside the script instead of into a directory. '
                    'Nothing is run and, without --fix, nothing is changed (#2712, #2718).')
    scripts.add_argument('paths', nargs='+', help='folders (searched recursively) or .py files')
    scripts.add_argument('--check', action='store_true', help='fail if anything was found')
    scripts.add_argument('--fix', action='store_true', help='rewrite the scripts IN PLACE where it can - renamed settings '
                         'and arguments, missing imports, removed and deprecated names and functions -, then report what '
                         'is left (#2938); keep a copy or commit first')
    scripts.add_argument('--run', action='store_true', help='also run each script, in a copy of its folder, without '
                         'windows and with a timeout; a script that names a path outside its folder is not run (#2713)')
    scripts.add_argument('--timeout', type=float, default=120, help='seconds a script may run with --run (default 120)')
    scripts.set_defaults(function=commands.Scripts)

    notebooks = subParsers.add_parser('notebooks', parents=[globalParser, environmentParser],
        help='run the notebooks of python/Notebooks and store their outputs',
        description='Runs the notebooks (all, or the ones named) with tools/runNotebooks.py, without a '
                    'window, and stores their outputs - text, plots, images of ShowImage - in them; the '
                    'documentation shows these outputs. The environment needs exudyn and what the '
                    'notebooks import (matplotlib; networkx and ngsolve for two tutorials), e.g. '
                    '--env venvP313. --check runs nothing and lists the notebooks whose code changed '
                    'after their outputs were stored (#2831).')
    notebooks.add_argument('names', nargs='*', help='notebook names without .ipynb, e.g. tutorialRigidBody')
    notebooks.add_argument('--check', action='store_true',
                           help='only list the notebooks whose outputs are older than their code')
    notebooks.set_defaults(function=commands.Notebooks)

    figures = subParsers.add_parser('figures', parents=[globalParser, environmentParser],
        help='compile the TikZ flow charts of the documentation that changed (needs LaTeX)',
        description='Compiles every chart in docs/figures/tikz/ whose source changed into '
                    'docs/figures/<name>.pdf and .svg, with pdflatex and pdftocairo (#2812).')
    figures.add_argument('--all', action='store_true', help='compile every chart')
    figures.set_defaults(function=commands.Figures)

    linux = subParsers.add_parser('linux', parents=[globalParser, versionParser, fastParser],
        help='build the linux wheels through WSL',
        description='The manylinux wheels are built in the docker image quay.io/pypa/'
                    'manylinux_2_28_x86_64 through WSL; this is the path release wheels come from.')
    linux.add_argument('--manylinux', action='store_true',
                       help='manylinux wheels in docker (the default)')
    linux.add_argument('--wsl-conda', action='store_true',
                       help='build in the WSL conda environments instead (not manylinux)')
    linux.set_defaults(function=commands.Linux)

    release = subParsers.add_parser('release', parents=[globalParser, versionParser],
        help='the full release path, with the guards a release needs',
        description='"build --complete" over every Python version, with the bracket a release '
                    'needs: it refuses a development version, checks that the issue store and the '
                    'published pages are consistent and that the working tree is clean, uses '
                    '"generate --check" so that a release cannot silently regenerate, builds the '
                    'linux wheels, writes dist/RELEASE_NOTES.md from CHANGELOG.md and - with '
                    '--tag - tags HEAD. It never bumps the version (that is "issue bump") and '
                    'never pushes.')
    release.add_argument('--dev', action='store_true',
                         help='allow a release build from a .dev version')
    release.add_argument('--no-linux', action='store_true', help='skip the linux wheels')
    release.add_argument('--tag', action='store_true',
                         help='create the annotated tag v<version> at HEAD afterwards; it is '
                              'never pushed')
    release.add_argument('--allow-dirty', action='store_true', dest='allow_dirty',
                         help='build although the working tree has uncommitted changes (the '
                              'wheels then belong to no commit)')
    release.add_argument('--no-docs', action='store_true', help='skip the documentation')
    release.set_defaults(function=commands.Release)

    clean = subParsers.add_parser('clean', parents=[globalParser],
        help='remove the build directories, caches and eggs',
        description='The build directories and eggs of this platform, the caches of pytest, ruff '
                    'and mypy, the LaTeX build _buildpdf and a solution/ in the root (#3122). '
                    'dist/, the linux build directories and the Visual Studio output are kept '
                    'unless asked for - removing the linux directories used to break the linux '
                    'build. Never removed: _build (the HTML documentation), build/ itself and tmp/.')
    clean.add_argument('--dist', action='store_true', help='also delete the wheels in dist/')
    clean.add_argument('--linux', action='store_true', help='also delete build/*linux*')
    clean.add_argument('--vs', action='store_true',
                       help='also delete bin/ and msvc/x64/, the Visual Studio output (a full '
                            'rebuild in Visual Studio afterwards)')
    clean.add_argument('--all', action='store_true', help='--dist, --linux and --vs together')
    clean.set_defaults(function=commands.Clean)

    IssueParser(subParsers, globalParser)

    environments = subParsers.add_parser('env', parents=[globalParser, versionParser],
        help='show python, exudyn and numpy in each environment',
        description='The diagnostic for "it passes here and fails there": a stale exudyn install, '
                    'or a different numpy, changes test results (see issues #2501 and #2502).')
    environments.set_defaults(function=commands.Environments)

    return parser


#%%******************************************************************************************************
def Main():
    #the output of the tools passes through, and a character the code page of a redirected stream cannot
    #encode (a linker message of MSVC) is replaced instead of stopping the driver (#4149)
    for stream in [sys.stdout, sys.stderr]:
        if hasattr(stream, 'reconfigure'):
            stream.reconfigure(errors='replace')

    parser = BuildParsers()
    options = parser.parse_args()

    if not getattr(options, 'command', None):
        parser.print_help()
        return 0

    #a switch given before the command counts just as much as one given after it
    options.dryRun  = options.dry_run or options.dryRunGlobal
    options.verbose = options.verbose or options.verboseGlobal
    options.noConda = options.no_conda or options.noCondaGlobal

    steps = options.function(options)
    if not steps:
        print('exudev: nothing to do')
        return 0

    startTime = time.time()
    returnCode = runner.RunSteps(steps, options)

    #only a compile of THIS run that wrote something is worth pointing to; a failing test or an
    #empty file from an earlier build is not where the cause is (#2913)
    if returnCode != 0 and options.command in ['build', 'release'] and not options.verbose:
        outputFile = os.path.join(runner.RepositoryRoot(), 'setuppy.output.txt')
        if (os.path.isfile(outputFile) and os.path.getsize(outputFile) > 0
                and os.path.getmtime(outputFile) >= startTime):
            print('compiler output: ' + outputFile + '   (re-run with --verbose to see it live)')

    return returnCode


#%%******************************************************************************************************
if __name__ == '__main__':
    try:
        sys.exit(Main())
    except KeyboardInterrupt:
        print('')
        print('exudev: interrupted')
        sys.exit(130)
