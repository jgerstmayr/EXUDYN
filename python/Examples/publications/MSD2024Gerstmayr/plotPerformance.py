#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  plots of the re-run performance tests of the Exudyn paper (#3503, #3505): the speedup over the number
#           of threads of the eight models against the paper, and the speedup of the mass-spring-damper chains
#           over their size. The measured times are summarized in measuredResults.json (the minimum over the
#           repetitions per model, size and number of threads, with the paper's times scaled to the same steps);
#           with the files of runAll.py as arguments, the summary is written again from a new run.
#
# Usage:    python plotPerformance.py                      the plots from measuredResults.json
#           python plotPerformance.py <allResults_*.json> [<single result .json> ...] [--figures <directory>]
#                                                          the summary of a new run, then the plots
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

import sys, os, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from compareResults import PaperTable, BestTimes

scriptDir = os.path.dirname(os.path.abspath(__file__))
summaryFile = os.path.join(scriptDir, 'measuredResults.json')

def Summarize(fileNames):
    """the summary of the result files of runAll.py (allResults_*.json) and of single scripts (named by the file)"""
    paper = json.load(open(os.path.join(scriptDir, 'paperResults.json')))
    summary = {'machine': None, 'jobs': {}}
    for fileName in fileNames:
        data = json.load(open(fileName))
        if 'jobs' in data:
            jobs = [(job['job'], job.get('result')) for job in data['jobs']]
        else:
            jobs = [(os.path.splitext(os.path.basename(fileName))[0], data)]
        for (name, res) in jobs:
            if not res or not res.get('runs'):
                continue
            machine = res['machine']
            if summary['machine'] is None:
                summary['machine'] = {key: machine.get(key) for key in ['date', 'cpu', 'physicalCores', 'logicalProcessors',
                                                                        'platform', 'python', 'exudyn']}
            best = BestTimes(res)
            (p, pName) = PaperTable(name, res, paper)
            summary['jobs'][name] = {'experiment': res['experiment'], 'fastModule': machine.get('exudynFastModule'),
                                     'loadBalancing': res['arguments'].get('loadBalancing', 1), 'quick': bool(res.get('quick')),
                                     'times': {str(s): {str(t): v for ((s2, t), v) in sorted(best.items()) if s2 == s}
                                               for s in sorted({k[0] for k in best}, key=str)},
                                     'paper': ({str(s): {str(t): d[s] for t, d in sorted(p.items()) if s in d}
                                                for s in sorted({s for d in p.values() for s in d}, key=str)} if p else {}),
                                     'paperName': pName,
                                     'models': {str(s): m for (s, m) in ModelData(res).items()}}
    return summary

def ModelData(res):
    """{size: the steps, end time, solver, bodies and coordinates of the model}, of the first run of each size"""
    models = {}
    for r in res['runs']:
        if r['size'] not in models and 'solver' in r: #results of runs before the solver was recorded have none
            sy = r['system']
            models[r['size']] = {'steps': r.get('numberOfSteps'), 'tEnd': r.get('tEnd'),
                                 'solver': r.get('solver'), 'bodies': sy.get('nBodies'),
                                 'nODE2': sy.get('nODE2'), 'nAE': sy.get('nAE')}
    return models

def Speedups(times):
    """{threads: speedup} of {threads (str): time}"""
    t1 = times['1']
    return sorted((int(t), t1/v) for (t, v) in times.items())

#the eight models of the paper: (job, size, title)
panels = [('msd', '2000', '2000 mass-spring-dampers'), ('msd10000', '10000', '10000 mass-spring-dampers'),
          ('robots', '500', '500 robots, redundant coordinates'), ('robotsKT', '500', '500 robots, KinematicTree'),
          ('partsLarge', 'large', 'PARTS, 576 bodies'), ('beltDrive', '480', 'belt drive, 480 elements'),
          ('engine', '0.01', '18-piston engine'), ('particles', '100000', '100000 particles')]

colorNow = '#1f5fbf'     #the present measurement
colorPaper = '#7f7f7f'   #the paper
colorOther = '#d9822b'   #a variant of the present measurement

def VersionLabel(summary):
    """'Exudyn <version>' of the measured run, from the version string of its machine"""
    return 'Exudyn ' + summary['machine']['exudyn'].split(';')[0]

def PlotSpeedups(summary, figureDir):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    jobs = summary['jobs']
    version = VersionLabel(summary)
    fig, axes = plt.subplots(2, 4, figsize=(13, 6.2), sharex=True)
    for (ax, (job, size, title)) in zip(axes.flat, panels):
        if job not in jobs:
            ax.set_visible(False)
            continue
        now = Speedups(jobs[job]['times'][size])
        ax.plot([t for t, s in now], [s for t, s in now], '-o', color=colorNow, lw=2, ms=4, label=version + ', Ryzen 9 9950X')
        if size in jobs[job]['paper']:
            old = [(t, sp) for (t, sp) in Speedups(jobs[job]['paper'][size]) if t <= 32] #LEO5 also ran 40-64 threads
            label = 'paper, Xeon 8358 (LEO5)' if job == 'particles' else 'paper, Exudyn 1.6, i9-7940X'
            ax.plot([t for t, s in old], [s for t, s in old], '--s', color=colorPaper, lw=1.5, ms=4, label=label)
        if job == 'engine' and 'engineNoPrecompute' in jobs:
            other = Speedups(jobs['engineNoPrecompute']['times'][size])
            ax.plot([t for t, s in other], [s for t, s in other], ':^', color=colorOther, lw=1.5, ms=4,
                    label=version + ', precomputeMarkerModes=False')
            ax.legend(handles=ax.lines[2:], fontsize=7, loc='lower right', frameon=False)
        ax.set_title(title, fontsize=10)
        ax.set_xticks([1, 8, 16, 24, 32])
        ax.set_xlim(0, 33)
        ax.grid(True, color='#e0e0e0', lw=0.6)
        ax.set_ylim(bottom=0)
        for spine in ['top', 'right']:
            ax.spines[spine].set_visible(False)
    for ax in axes[1]:
        ax.set_xlabel('number of threads')
    for ax in axes[:, 0]:
        ax.set_ylabel('speedup against 1 thread')
    handles = [axes[0, 0].lines[0], axes[0, 0].lines[1]]
    fig.legend(handles, [version + ', Ryzen 9 9950X (16 cores)', 'paper: Exudyn 1.6, i9-7940X (14 cores); particles: Xeon 8358'],
               loc='upper center', ncol=2, frameon=False, fontsize=9)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(os.path.join(figureDir, 'performancePaperSpeedups.png'), dpi=110)
    plt.close(fig)

    #the mass-spring-damper chains over their size: where multithreading starts to pay
    sizes = ['10', '50', '100', '500', '2000', '10000']
    blues = ['#c6dbef', '#9ecae1', '#6baed6', '#3182bd', '#08519c', '#08306b']
    fig, ax = plt.subplots(figsize=(7.5, 4.2))
    for (size, color) in zip(sizes, blues):
        job = 'msd10000' if size == '10000' else 'msd'
        if job in jobs and size in jobs[job]['times']:
            sp = Speedups(jobs[job]['times'][size])
            ax.plot([t for t, s in sp], [s for t, s in sp], '-o', color=color, lw=2, ms=4, label=size + ' masses')
    ax.axhline(1, color='#404040', lw=0.8)
    ax.set_xticks([1, 2, 4, 8, 12, 16, 24, 32])
    ax.set_xlabel('number of threads')
    ax.set_ylabel('speedup against 1 thread')
    ax.set_title('mass-spring-damper chains, fast module', fontsize=10)
    ax.grid(True, color='#e0e0e0', lw=0.6)
    for spine in ['top', 'right']:
        ax.spines[spine].set_visible(False)
    ax.legend(fontsize=8, frameon=False, loc='center left', bbox_to_anchor=(1.0, 0.5))
    fig.tight_layout()
    fig.savefig(os.path.join(figureDir, 'performancePaperMassSpringDampers.png'), dpi=110)
    plt.close(fig)

if __name__ == '__main__':
    arguments = sys.argv[1:]
    figureDir = os.path.join(scriptDir, 'solution')
    if '--figures' in arguments:
        i = arguments.index('--figures')
        figureDir = arguments[i+1]
        arguments = arguments[:i] + arguments[i+2:]
    if arguments:
        summary = Summarize(arguments)
        json.dump(summary, open(summaryFile, 'w'), indent=1)
        print('summary written to', summaryFile)
    summary = json.load(open(summaryFile))
    os.makedirs(figureDir, exist_ok=True)
    PlotSpeedups(summary, figureDir)
    print('figures written to', figureDir)
