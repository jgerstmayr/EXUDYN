#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  the report of a run of the performance tests of the Exudyn paper on one processor and platform:
#           a brief Markdown page with the machine, per model the time on 1 thread, the best time, its number
#           of threads and the speedup, the speedup per number of threads and, for the mass-spring-dampers and
#           the robots, the speedup by the size of the model; the paper's numbers as a reference column.
#           The file name is made of the processor, the platform (Windows, Linux, WSL, macOS) and the C++
#           module if all models used the same one, so that the reports of different machines sit side by
#           side in docs/manual/performanceReports.
#
# Usage:    python paperReport.py solution/paperPerformance/results/allResults_<label>.json [more results]
#                                 [--out <directory or file.md>] [--note "<text>"]
#           python paperReport.py measuredResults.json      the report of a summary of plotPerformance.py
#           runAll.py prints this command at its end; a smoke run (--quick) is reported into
#           solution/paperPerformance/reports, never into the documentation
#
# Study:    the performance section of
#           J. Gerstmayr, Exudyn - a C++-based Python package for flexible multibody systems, Multibody System
#           Dynamics 60, 533-561 (2024), https://doi.org/10.1007/s11044-023-09937-1
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import sys, os, re, json, argparse
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plotPerformance import Summarize, Speedups

scriptDir = os.path.dirname(os.path.abspath(__file__))
scratchReportsDir = os.path.join(scriptDir, 'solution', 'paperPerformance', 'reports')

#the model of an experiment, with its size
titles = {'MassSpringDampers': '{} mass-spring-dampers', 'Robots (redundant coordinates)': '{} robots, redundant coordinates',
          'Robots (KinematicTree)': '{} robots, KinematicTree', 'PARTS': 'PARTS, {}', 'BeltDrive': 'belt drive, {} elements',
          'PistonEngine': '18-piston engine, mesh size {}', 'ParticlesSilo': '{} particles'}
#the jobs with a table of the speedup by size: (job, what the size counts)
bySize = [('msd', 'masses'), ('robots', 'robots'), ('robotsKT', 'robots')]

def DocsReportsDir():
    """docs/manual/performanceReports of the repository holding this script, or None outside a repository"""
    d = scriptDir
    while os.path.dirname(d) != d:
        if os.path.exists(os.path.join(d, 'docs', 'manual', 'performanceErrors.md')):
            return os.path.join(d, 'docs', 'manual', 'performanceReports')
        d = os.path.dirname(d)
    return None

def PlatformName(platformString):
    """Windows, WSL, Linux or macOS of platform.platform()"""
    s = platformString.lower()
    if s.startswith('windows'):
        return 'Windows'
    if s.startswith('macos') or s.startswith('darwin'):
        return 'macOS'
    if 'microsoft' in s or 'wsl' in s:
        return 'WSL'
    return 'Linux' if s.startswith('linux') else platformString.split('-')[0]

def CPUShortName(cpu):
    """'AMD Ryzen 9 9950X 16-Core Processor' -> 'AMD Ryzen 9 9950X', 'Intel(R) Core(TM) i9-7940X CPU @ 3.10GHz' -> 'Intel Core i9-7940X'"""
    cpu = re.sub(r'\((R|TM|tm|r)\)', '', cpu)
    cpu = re.sub(r'@.*$', '', cpu)
    cpu = re.sub(r'\b(\d+-Core|CPU|Processor|with Radeon.*)\b', '', cpu)
    return ' '.join(cpu.split())

def ModuleSet(jobs):
    modules = {j['fastModule'] for j in jobs.values()}
    return 'fast' if modules == {True} else ('regular' if modules == {False} else 'mixed')

def ReportFileName(summary):
    m = summary['machine']
    name = re.sub(r'[^A-Za-z0-9]+', '-', CPUShortName(m.get('cpu') or 'unknownCPU')).strip('-')
    name += '_' + PlatformName(m.get('platform') or '')
    moduleSet = ModuleSet(summary['jobs'])
    return name + ('' if moduleSet == 'mixed' else '_' + moduleSet) + '.md'

def SortedSizes(sizes):
    return sorted(sizes, key=lambda s: (0, float(s)) if re.fullmatch(r'[0-9.]+', s) else (1, s))

def Rows(summary):
    """(job, size, title) of the main tables: the largest size of a job with numerical sizes, every size otherwise"""
    rows = []
    for (job, j) in summary['jobs'].items():
        sizes = SortedSizes(j['times'].keys())
        numerical = all(re.fullmatch(r'[0-9.]+', s) for s in sizes)
        for size in (sizes[-1:] if numerical else sizes):
            title = titles.get(j['experiment'], j['experiment'] + ', {}').format(size)
            if not j.get('loadBalancing', 1):
                title += ', no load balancing'
            rows.append((job, size, title))
    return rows

def Best(times, threads=None):
    """(time on 1 thread, best time, its threads, speedup) of {threads (str): time}, only of the given threads"""
    t = {int(k): v for (k, v) in times.items() if threads is None or int(k) in threads}
    nBest = min(t, key=lambda n: t[n])
    return (t.get(1), t[nBest], nBest, t[1]/t[nBest] if 1 in t else None)

def F(x):
    return '-' if x is None else '{:.3g}'.format(x)

def Report(summary, note=''):
    m = summary['machine']
    jobs = summary['jobs']
    threads = sorted({int(t) for j in jobs.values() for d in j['times'].values() for t in d} - {1})
    moduleSet = ModuleSet(jobs)
    version = (m.get('exudyn') or '').split(';')[0]
    cores = m.get('physicalCores')
    lines = ['# Performance report: {}, {}'.format(CPUShortName(m.get('cpu') or 'unknown processor'), PlatformName(m.get('platform') or '')), '']
    if any(j.get('quick') for j in jobs.values()):
        lines += ['**A smoke run (`--quick`): the models are reduced, the times say nothing about the performance.**', '']
    if note:
        lines += [note, '']
    lines += ['The performance tests of the Exudyn paper, see {ref}`sec-overview-basics-performancepaper`.', '',
              '| | |', '|---|---|',
              '| processor | {}, {} cores, {} logical processors |'.format(m.get('cpu'), cores if cores else 'n/a', m.get('logicalProcessors')),
              '| platform | {} (`{}`) |'.format(PlatformName(m.get('platform') or ''), m.get('platform')),
              '| Python | {} |'.format(m.get('python')),
              '| Exudyn | {} |'.format(version),
              '| C++ module | {} |'.format({'fast': 'fast (exudynCPPfast) for all models', 'regular': 'regular (exudynCPP) for all models',
                                          'mixed': 'regular or fast, per model below'}[moduleSet]),
              '| date of the run | {} |'.format((m.get('date') or '')[:10]), '',
              'The times are the solver\'s `timer.total` in seconds, the minimum over the repetitions; the speedup is the '
              'time on 1 thread divided by the time on n threads. The paper: Exudyn 1.6 on an Intel i9-7940X, for the '
              'particles a node with 2 Xeon 8358, its times scaled to the steps of this run and its best speedup '
              'among the numbers of threads of this run.', '',
              '## Time and best speedup', '',
              '| model | job | module | 1 thread | best | threads | speedup | paper: 1 thread | paper: speedup |',
              '|---|---|---|---|---|---|---|---|---|']
    rows = Rows(summary)
    for (job, size, title) in rows:
        j = jobs[job]
        (t1, tBest, nBest, speedup) = Best(j['times'][size])
        paper = j.get('paper', {}).get(size)
        (p1, pSpeedup, pThreads) = (None, None, None)
        if paper and '1' in paper:
            (p1, _, pThreads, pSpeedup) = Best(paper, [1] + threads) #the threads of this run
        lines.append('| {} | `{}` | {} | {} | {} | {} | {} | {} | {} |'.format(
            title, job, 'fast' if j['fastModule'] else 'regular', F(t1), F(tBest), nBest,
            '{:.2f}'.format(speedup) if speedup else '-', F(p1),
            '{:.2f} ({})'.format(pSpeedup, pThreads) if pSpeedup else '-'))
    lines += ModelLines(summary, rows)
    if threads:
        lines += ['', '## Speedup over the number of threads', '', 'The best of each model in bold.', '',
                  '| model | job | ' + ' | '.join(str(t) for t in threads) + ' |', '|---|---' + '|---' * len(threads) + '|']
        for (job, size, title) in rows:
            lines.append('| {} | `{}` | '.format(title, job) + SpeedupCells(jobs[job]['times'][size], threads) + ' |')
        lines += ['', '## Speedup by the size of the model', '',
                  'From which size the threads pay off: the speedup against 1 thread, the best of each size in bold.']
        for (job, counts) in bySize:
            if job not in jobs:
                continue
            j = jobs[job]
            lines += ['', '{}, {} module:'.format(titles.get(j['experiment'], j['experiment'] + ', {}').format('').strip(),
                                                  'fast' if j['fastModule'] else 'regular'), '',
                      '| {} | 1 thread | '.format(counts) + ' | '.join(str(t) for t in threads) + ' |',
                      '|---|---' + '|---' * len(threads) + '|']
            for size in SortedSizes(j['times'].keys()):
                lines.append('| {} | {} | '.format(size, F(j['times'][size].get('1'))) + SpeedupCells(j['times'][size], threads) + ' |')
    return '\n'.join(lines) + '\n'

def ModelLines(summary, rows):
    """the table of the models: steps, end time, bodies, coordinates and solver; empty for results without them"""
    cells = []
    for (job, size, title) in rows:
        m = summary['jobs'][job].get('models', {}).get(size)
        if m:
            bodies = str(m['bodies'])
            if re.fullmatch(r'[0-9]+', size) and m['bodies'] and m['bodies'] != int(size) and m['bodies'] % int(size) == 0:
                bodies = '{} x {}'.format(m['bodies']//int(size), size) #e.g. 6 links of each robot
            cells.append('| {} | {} | {:g} | {} | {} / {} | {} |'.format(title, m['steps'], m['tEnd'], bodies,
                                                                         m['nODE2'], m['nAE'], m['solver']))
    if not cells:
        return []
    return ['', '## The models', '', '| model | steps | tEnd [s] | bodies | ODE2 / AE coordinates | solver |',
            '|---|---|---|---|---|---|'] + cells

def SpeedupCells(times, threads):
    if '1' not in times:
        return ' | '.join('-' for t in threads)
    speedups = dict(Speedups(times))
    best = max(speedups.values())
    cells = []
    for t in threads:
        s = speedups.get(t)
        cells.append('-' if s is None else ('**{:.2f}**' if s == best and t != 1 else '{:.2f}').format(s))
    return ' | '.join(cells)

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='the Markdown report of a run of the performance tests of the Exudyn paper')
    parser.add_argument('results', nargs='+', help='allResults_<label>.json of runAll.py, result files of single scripts, '
                        'or one summary (measuredResults.json)')
    parser.add_argument('--out', type=str, default='', help='directory (the file name is made of processor and platform) '
                        'or .md file; default: docs/manual/performanceReports of the repository')
    parser.add_argument('--note', type=str, default='', help='a sentence placed under the title')
    args = parser.parse_args()

    first = json.load(open(args.results[0]))
    if isinstance(first.get('jobs'), dict): #a summary of plotPerformance.py
        summary = first
    else:
        summary = Summarize(args.results)
    if not summary['jobs']:
        sys.exit('no results in ' + ', '.join(args.results))
    quick = any(j.get('quick') for j in summary['jobs'].values())
    out = args.out
    if out == '':
        out = scratchReportsDir if quick else (DocsReportsDir() or scratchReportsDir)
    if not out.endswith('.md'):
        out = os.path.join(out, ReportFileName(summary))
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    with open(out, 'w', encoding='utf-8', newline='\n') as f:
        f.write(Report(summary, args.note))
    print('report written to', out)
