#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  driver of the re-check of the Exudyn paper's performance section (#3503):
#           runs the ported scripts one after the other (never in parallel), each in its own process,
#           and collects their JSON files with the paper's numbers (paperResults.json) into one JSON
#
# Usage:    python runAll.py --dryRun                    show the command lines and the estimated time
#           python runAll.py                             the primary series (measured: primary series 44 min, secondary 20 min), ~55-60 min
#           python runAll.py --series secondary          the other C++ module and no load balancing, ~25 min
#           python runAll.py --quick                     smoke test of every job (1 thread, smallest sizes)
#           python runAll.py --jobs partsSmall,beltDrive --threads 1,8 --repeat 1
#           python runAll.py --module fast               the primary series with the fast module for every model
#           at its end it prints the command of paperReport.py, which writes the report of the run
#
# Study:    the performance section of
#           J. Gerstmayr, Exudyn - a C++-based Python package for flexible multibody systems, Multibody System
#           Dynamics 60, 533-561 (2024), https://doi.org/10.1007/s11044-023-09937-1
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2026-11-14
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import sys, os, json, time, subprocess, argparse, datetime, glob

scriptDir = os.path.dirname(os.path.abspath(__file__))
baseDir = os.path.join(scriptDir, 'solution', 'paperPerformance') #results and run directories
resultsDir = os.path.join(baseDir, 'results')
runDir = os.path.join(baseDir, 'run')

threadsDefault = '1,2,4,8,12,16,24,32' #a processor with 16 cores and 32 logical processors (24, 32 use SMT)

#job: name -> (script, arguments, repetitions, estimated minutes per repetition on a Ryzen 9 9950X for threadsDefault, series)
#the estimates are the paper's i9 times divided by 2 (2.5-3 for belt drive and robots), measured: primary series 44 min, secondary 20 min
jobs = [
    #primary: as in the paper - MSD and robots with the fast module (paper: sys.exudynFast=True), the others with the regular one
    ('msd',          'paperParameterVariation.py', ['--case','msd','--sizes','1,2,5,10,20,50,100,200,500,1000,2000','--fast'], 3, 4.3, 'primary'),
    ('msd10000',     'paperParameterVariation.py', ['--case','msd','--sizes','10000','--stepFactor','0.1','--fast'],           3, 1.0, 'primary'),
    ('robots',       'paperParameterVariation.py', ['--case','robots','--fast'],                                              2, 5.8, 'primary'),
    ('robotsKT',     'paperParameterVariation.py', ['--case','robotsKT','--fast'],                                            3, 0.4, 'primary'),
    ('partsSmall',   'paperPARTS.py',              ['--size','small'],                                                        3, 0.3, 'primary'),
    ('partsLarge',   'paperPARTS.py',              ['--size','large'],                                                        3, 0.3, 'primary'),
    ('beltDrive',    'paperBeltDrive.py',          [],                                                                        2, 2.9, 'primary'),
    ('enginePrepare','paperPistonEngine.py',       ['--prepare','--ngThreads','16'],                                          1, 1.5, 'primary'),
    ('engine',       'paperPistonEngine.py',       [],                                                                        2, 2.6, 'primary'),
    ('particles',    'paperParticlesSilo.py',      ['--particles','100000','--tEnd','0.1'],                                   2, 5.5, 'primary'),
    #secondary: the other module, and useLoadBalancing=0 as the nearest thing to the paper's micro-threading
    ('msdRegular',      'paperParameterVariation.py', ['--case','msd','--sizes','1,2,5,10,20,50,100,200,500,1000,2000'],    1, 5.0, 'secondary'),
    ('robotsRegular',   'paperParameterVariation.py', ['--case','robots'],                                                  1, 7.0, 'secondary'),
    ('robotsKTRegular', 'paperParameterVariation.py', ['--case','robotsKT'],                                                1, 0.5, 'secondary'),
    ('msdNoLB',         'paperParameterVariation.py', ['--case','msd','--sizes','1,2,5,10,20,50,100,200,500,1000,2000','--fast','--loadBalancing','0'], 1, 4.3, 'secondary'),
    ('robotsNoLB',      'paperParameterVariation.py', ['--case','robots','--fast','--loadBalancing','0'],                   1, 5.8, 'secondary'),
    ('partsFast',       'paperPARTS.py',              ['--size','small,large','--fast'],                                   1, 0.5, 'secondary'),
    ('beltDriveFast',   'paperBeltDrive.py',          ['--fast'],                                                          1, 2.3, 'secondary'),
    #optional: the paper's largest particle run (supercomputer size) is not part of any series; measured: primary series 44 min, secondary 20 min
]

parser = argparse.ArgumentParser(description='run the re-check of the Exudyn paper performance tests')
parser.add_argument('--series', type=str, default='primary', help='primary, secondary or all')
parser.add_argument('--jobs', type=str, default='', help='comma separated job names (overrides --series)')
parser.add_argument('--threads', type=str, default=threadsDefault, help='threads list passed to every job')
parser.add_argument('--repeat', type=int, default=0, help='repetitions per run; 0: the job default')
parser.add_argument('--quick', action='store_true', help='smoke test: every job with --quick and 1 thread')
parser.add_argument('--dryRun', action='store_true', help='only print the command lines and the estimate')
parser.add_argument('--label', type=str, default='', help='label of this series (default: date and time)')
parser.add_argument('--python', type=str, default=sys.executable, help='Python interpreter for the jobs')
parser.add_argument('--module', type=str, default='paper', choices=['paper', 'fast', 'regular'], help='C++ module: paper (fast for the mass-spring-dampers and '
                    'robots, regular for the others), fast or regular for every job')
parser.add_argument('--maxIdleLoad', type=float, default=10., help='warn if the CPU load before a job exceeds this percentage')
args = parser.parse_args()

label = args.label if args.label else datetime.datetime.now().strftime('%Y%m%d_%H%M')
if args.quick:
    label = 'quick_' + label
selected = [j for j in jobs if (j[0] in args.jobs.split(',') if args.jobs else (args.series == 'all' or j[5] == args.series))]
threads = '1' if args.quick else args.threads

def CPULoad():
    try:
        import psutil
        return psutil.cpu_percent(interval=1.0)
    except Exception:
        return None

commands = []
total = 0.
for (name, script, jobArgs, rep, minutes, series) in selected:
    repeat = args.repeat if args.repeat > 0 else rep
    out = os.path.join(resultsDir, label, name + '.json')
    if args.module == 'fast' and '--fast' not in jobArgs:
        jobArgs = jobArgs + ['--fast']
    elif args.module == 'regular':
        jobArgs = [a for a in jobArgs if a != '--fast']
    cmd = [args.python, os.path.join(scriptDir, script)] + jobArgs + ['--out', out]
    if '--prepare' not in jobArgs:
        cmd += ['--threads', threads, '--repeat', str(1 if args.quick else repeat)]
    if args.quick:
        cmd += ['--quick']
    if not args.quick:
        total += minutes * (1 if '--prepare' in jobArgs else repeat)
    commands.append((name, cmd, out))

print('series:', args.jobs if args.jobs else args.series, '| label:', label, '| threads:', threads, '| module:', args.module)
for (name, cmd, out) in commands:
    print('  {:16s} {}'.format(name, ' '.join(os.path.relpath(c, baseDir) if os.path.isabs(c) and c.startswith(baseDir) else c for c in cmd)))
if not args.quick:
    print('estimated run time: {:.0f} min (for the default threads list; measured: primary series 44 min, secondary 20 min)'.format(total))
if args.dryRun:
    sys.exit(0)

os.makedirs(os.path.join(resultsDir, label), exist_ok=True)
logDir = os.path.join(resultsDir, label, 'logs')
os.makedirs(logDir, exist_ok=True)

env = dict(os.environ)
env['EXUDYN_SUPPRESS_UI_WINDOW_OPEN'] = '1' #no window may open
env.pop('EXUDYN_MODULE', None)               #the module is chosen per job by --fast

summary = {'label': label, 'series': args.jobs if args.jobs else args.series, 'threads': threads, 'jobs': []}
tStart = time.time()
for (name, cmd, out) in commands:
    load = CPULoad()
    if load is not None and load > args.maxIdleLoad:
        print('WARNING: CPU load {:.0f}% before job {} - the machine is not idle, timings will be too large'.format(load, name), flush=True)
    env['EXUDYN_OUTPUTDIRECTORY'] = os.path.join(runDir, label, name)
    os.makedirs(env['EXUDYN_OUTPUTDIRECTORY'], exist_ok=True)
    print('[{:6.1f} min] start {}'.format((time.time()-tStart)/60, name), flush=True)
    t0 = time.time()
    with open(os.path.join(logDir, name + '.log'), 'w') as log:
        rc = subprocess.call(cmd, stdout=log, stderr=subprocess.STDOUT, env=env, cwd=scriptDir)
    dt = time.time()-t0
    print('[{:6.1f} min] end   {} (exit code {}, {:.1f} s)'.format((time.time()-tStart)/60, name, rc, dt), flush=True)
    entry = {'job': name, 'command': cmd, 'exitCode': rc, 'jobTime': dt, 'cpuLoadBefore': load}
    if os.path.exists(out):
        with open(out) as f:
            entry['result'] = json.load(f)
    summary['jobs'].append(entry)

paperFile = os.path.join(scriptDir, 'paperResults.json')
if os.path.exists(paperFile):
    with open(paperFile) as f:
        summary['paper'] = json.load(f)
summary['totalTime'] = time.time()-tStart
allFile = os.path.join(resultsDir, 'allResults_' + label + '.json')
with open(allFile, 'w') as f:
    json.dump(summary, f, indent=1, default=str)
print('all results collected in', allFile)
print('total time {:.1f} min'.format(summary['totalTime']/60))
print('the report of this run (a smoke run goes to solution/paperPerformance/reports, a full run to docs/manual/performanceReports):')
print('  ' + ' '.join('"' + c + '"' if ' ' in c else c for c in [args.python, os.path.join(scriptDir, 'paperReport.py'), allFile]))
