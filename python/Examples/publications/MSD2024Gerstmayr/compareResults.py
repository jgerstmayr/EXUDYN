#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  tables of a series collected by runAll.py next to the paper's numbers:
#           per job the minimum of timerTotal over the repetitions, per size and thread count, the speedup
#           against 1 thread, and the paper's time and speedup where the same size and thread count exist
# Usage:    python compareResults.py solution/paperPerformance/results/allResults_<label>.json [> compare_<label>.md]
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

import sys, json

def PaperTable(job, res, paper):
    """the paper's {threads: {size: time}} for this job, scaled to the steps of the run, or None"""
    script = res.get('script', '')
    a = dict(res.get('arguments', {}))
    r0 = res['runs'][0] #the values the run used (quick mode overrides the arguments)
    for key in ['stepFactor', 'tEnd']:
        if key in r0: a[key] = r0[key]
    if 'size' in r0 and script == 'paperParticlesSilo': a['particles'] = r0['size']
    if 'size' in r0 and script == 'paperPistonEngine': a['meshSize'] = r0['size']
    if script in ('paperMassSpringDampers', 'paperRobots', 'paperRobotsKT'):
        case = {'paperMassSpringDampers': 'MassSpringDampers', 'paperRobots': 'Robots', 'paperRobotsKT': 'RobotsKT'}[script]
        mt = 'MicroThreading' if not a.get('loadBalancing', 1) else 'NGsolve'
        sf = a.get('stepFactor', 1.)
        return {int(t): {int(s): v*sf for s, v in d.items()} for t, d in paper.get(case+'_'+mt, {}).items()}, case+'_'+mt
    if script == 'paperPARTS':
        out = {}
        for size in ['small', 'large']:
            for t, v in paper.get('PARTS_'+size+'_NGsolve', {}).items():
                out.setdefault(int(t), {})[size] = v*a.get('stepFactor', 1.)
        return out, 'PARTS_NGsolve'
    if script == 'paperBeltDrive':
        f = a.get('tEnd', 0.5)/0.5
        return {int(t): {480: v*f} for t, v in paper.get('BeltDrive', {}).items()}, 'BeltDrive'
    if script == 'paperPistonEngine':
        f = a.get('tEnd', 0.05)/0.05
        return {int(t): {a.get('meshSize', 0.01): v*f} for t, v in paper.get('PistonEngine', {}).items()}, 'PistonEngine'
    if script == 'paperParticlesSilo':
        steps = int(round(a.get('tEnd', 0.1)/1e-4))
        key = 'tCPUstep%d' % steps
        if a.get('particles') == 100000 and steps in [1000, 2000]:
            return {int(t): {100000: d[key]} for t, d in paper.get('ParticlesSilo', {}).items()}, 'ParticlesSilo LEO5 ' + key
    return None, ''

def BestTimes(res):
    """{(size, threads): minimum timerTotal over the repetitions}"""
    best = {}
    for r in res['runs']:
        key = (r['size'], r['threads'])
        best[key] = min(best.get(key, 1e30), r['timerTotal'])
    return best

if __name__ == '__main__':
    data = json.load(open(sys.argv[1]))
    paper = data.get('paper', {})
    for job in data['jobs']:
        res = job.get('result')
        if not res or not res.get('runs'):
            print('### {} - no results (exit code {})\n'.format(job['job'], job['exitCode']))
            continue
        best = BestTimes(res)
        sizes = sorted({k[0] for k in best}, key=lambda x: (isinstance(x, str), x))
        threads = sorted({k[1] for k in best})
        p, pname = PaperTable(job['job'], res, paper)
        m = res.get('machine', {})
        print('### {} ({}; {}; fast module {})\n'.format(job['job'], res.get('experiment'), m.get('exudyn'), m.get('exudynFastModule')))
        print('minimum timerTotal over the repetitions in s; speedup against 1 thread in parentheses' +
              ('; paper ({}, scaled to the steps of this run) below'.format(pname) if p else '') + '\n')
        print('| size | ' + ' | '.join(str(t) for t in threads) + ' |')
        print('|---' * (len(threads)+1) + '|')
        for s in sizes:
            t1 = best.get((s, threads[0]))
            cells = []
            for t in threads:
                v = best.get((s, t))
                cells.append('-' if v is None else '{:.4g} ({:.2f})'.format(v, t1/v if t1 else 0))
            print('| {} | '.format(s) + ' | '.join(cells) + ' |')
            if p:
                p1 = p.get(1, {}).get(s)
                cells = []
                for t in threads:
                    v = p.get(t, {}).get(s)
                    cells.append('-' if v is None else '{:.4g} ({:.2f})'.format(v, p1/v if p1 else 0))
                print('| paper | ' + ' | '.join(cells) + ' |')
        print()
