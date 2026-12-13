#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN maintainer tool
#
# Details:  The timing of FEMredesign.md L4 and L8: the surface extraction of a solid mesh and the sparse factorization
#           of its stiffness matrix, on Tet10 block meshes of about 50k, 200k and 500k coordinates. A clamped block
#           (the nodes at x = 0 removed) gives the symmetric positive definite K and M of the static modes and of the
#           shift-invert eigensolve of the Hurty-Craig-Bampton modes. Timed:
#             surface:  FEMmodel.VolumeToSurfaceElements, the triangleMesh of CreateSolidFEM (FEM.mesh._SolidElementsSurface)
#                       and GetSolidSurfacePatches, in Python on one surface extraction;
#             superlu:  scipy's SuperLU (FEM/linearAlgebra._Factorize, backend 'native', ordered by the minimum
#                       degree of A^T + A): factorization, 12 solves (the static modes of two interfaces), the
#                       shift-invert eigensolve (eigsh, 20 modes, sigma 0);
#             ngsolve:  the sparse Cholesky of NGsolve (backend 'ngsolve'), the same;
#             pardiso:  exudyn.solver.SparseFactorization, PARDISO with METIS as symmetric positive definite matrix
#                       (backend='pardiso' of exudyn.FEM), the same;
#             EigenSparse, PardisoMKL, PardisoMKLmetis (iparm[1] = 2): Exudyn's solvers (EigenSparseSymmetric is
#                       not available for the static solver), through a linear static solve of the block as
#                       ObjectSolidFEM with linearKinematics, clamped by stiff springs, as Exudyn has no Python access
#                       to its factorization: the factorization and the solve (newtonIncrement) are the sub-timers of
#                       the static solver.
#           Each case runs in its own process, stopped after --timeout seconds or above --memoryLimit GB; the peak
#           memory (working set) of each case is reported. PARDISO needs mkl_rt: set EXUDYN_MKL_LIBRARY.
#
# Usage:    python tools/benchmarks/femFactorizationTiming.py [--sizes 50000 200000 500000] [--cases ...]
#           [--timeout 600] [--memoryLimit 16] [--output FILE.json]
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-09 (created)
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import argparse
import json
import os
import subprocess
import sys
import time

allCases = ['surface', 'superlu', 'ngsolve', 'pardiso', 'EigenSparse', 'PardisoMKL', 'PardisoMKLmetis']
numberOfRightHandSides = 12     #the static modes of two interfaces
numberOfEigenModes = 20


def Divisions(targetCoordinates):
    """the divisions [2k, k, k] of a Tet10 block 2 x 1 x 1 whose (4k+1)(2k+1)^2 nodes have about targetCoordinates/3"""
    k = 1
    while 3*(4*(k+1)+1)*(2*(k+1)+1)**2 <= targetCoordinates:
        k += 1
    if abs(3*(4*(k+1)+1)*(2*(k+1)+1)**2 - targetCoordinates) < abs(3*(4*k+1)*(2*k+1)**2 - targetCoordinates):
        k += 1
    return [2*k, k, k]


def Mesh(divisions):
    """the FEMmodel of the block and its clamped K and M (CSR), the time of the mesh and of the matrices"""
    import numpy as np
    from exudyn.FEM import FEMmodel
    from exudyn.itemInterface import MaterialSolidBasic
    t0 = time.perf_counter()
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[2, 1, 1], divisions=divisions, elementType='Tet10')
    t1 = time.perf_counter()
    fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3))
    t2 = time.perf_counter()
    clamped = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
    free = np.ones(fem.NumberOfCoordinates(), dtype=bool)
    free[np.ravel([[3*n, 3*n+1, 3*n+2] for n in clamped])] = False
    K = fem.stiffnessMatrix.tocsr()[free][:, free].tocsr()
    M = fem.massMatrix.tocsr()[free][:, free].tocsr()
    return (fem, K, M, {'mesh': t1 - t0, 'matrices': t2 - t1, 'coordinates': fem.NumberOfCoordinates(),
                        'freeCoordinates': int(K.shape[0]), 'nonzerosK': int(K.nnz)})


def RightHandSides(n):
    import numpy as np
    return np.random.default_rng(1).standard_normal((n, numberOfRightHandSides))


def RunSurface(fem, K, M, result):
    from exudyn.FEM.mesh import _SolidElementsSurface
    elements = fem.elements[0]['Tet10']
    t0 = time.perf_counter()
    fem.VolumeToSurfaceElements()
    t1 = time.perf_counter()
    surface = _SolidElementsSurface('Tet10', elements, fem.GetNodePositionsAsArray())
    t2 = time.perf_counter()
    patches = fem.GetSolidSurfacePatches()
    t3 = time.perf_counter()
    result.update({'VolumeToSurfaceElements': t1 - t0, '_SolidElementsSurface': t2 - t1, 'GetSolidSurfacePatches': t3 - t2,
                   'elements': len(elements), 'surfaceTrigs': len(surface), 'patches': len(patches)})


def RunScipyOrNGsolve(backend, K, M, result):
    """the factorization, the solves and the shift-invert eigensolve with FEM/linearAlgebra, as the HCB modes do"""
    import numpy as np
    from scipy.sparse.linalg import eigsh, LinearOperator
    from exudyn.FEM.linearAlgebra import _Factorize
    n = K.shape[0]
    B = RightHandSides(n)
    t0 = time.perf_counter()
    solve = _Factorize(K, symmetric=True, backend=backend, positiveDefinite=True)
    t1 = time.perf_counter()
    X = solve(B)
    t2 = time.perf_counter()
    result.update({'factorization': t1 - t0, 'solve' + str(numberOfRightHandSides): t2 - t1,
                   'residual': float(np.max(np.abs(K @ X - B))/np.max(np.abs(B)))})
    counter = [0]
    def Apply(x):
        counter[0] += 1
        return solve(x)
    t3 = time.perf_counter()
    values = eigsh(K, k=numberOfEigenModes, M=M, sigma=0., which='LM', OPinv=LinearOperator((n, n), matvec=Apply),
                   v0=np.ones(n), return_eigenvectors=False)
    t4 = time.perf_counter()
    result.update({'eigensolveWithoutFactorization': t4 - t3, 'eigensolveSolves': counter[0],
                   'eigensolve': t4 - t3 + t1 - t0, 'firstFrequencyHz': float(np.sqrt(np.min(values))/(2*np.pi))})


def RunExudyn(solverName, fem, result):
    """a linear static solve of the clamped block, an ObjectSolidFEM with linearKinematics under gravity, with the
    linear solver solverName; the sub-timers of the static solver give the factorization"""
    import numpy as np
    import exudyn as exu
    from exudyn.itemInterface import (MaterialSolidBasic, NodePointGround, MarkerNodeCoordinate, MarkerBodyMass,
                                      CoordinateSpringDamper, LoadMassProportional)
    from exudyn.FEM.nonlinear import CreateSolidFEM
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3))
    t0 = time.perf_counter()
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, material, linearKinematics=True)
    mMass = mbs.AddMarker(MarkerBodyMass(bodyNumber=oMesh))
    mbs.AddLoad(LoadMassProportional(markerNumber=mMass, loadVector=[0, 0, -9.81]))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
        for c in range(3):
            mNode = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[k], coordinate=c))
            mbs.AddObject(CoordinateSpringDamper(markerNumbers=[mGround, mNode],
                                                 stiffness=1e13))
    mbs.Assemble()
    t1 = time.perf_counter()
    settings = exu.SimulationSettings()
    settings.linearSolver.solverType = getattr(exu.LinearSolverType, solverName.replace('metis', ''))
    if solverName == 'PardisoMKLmetis':
        settings.linearSolver.pardiso.parameters = {1: 2}   #the nested dissection of METIS instead of minimum degree
    settings.staticSolver.verboseMode = 0
    settings.solution.file.write = False
    settings.show.computationTime = True
    t2 = time.perf_counter()
    mbs.SolveStatic(settings)
    t3 = time.perf_counter()
    timer = mbs.sys['staticSolver'].timer
    timers = {}
    for name in dir(timer):
        try:
            value = getattr(timer, name)
        except Exception:
            continue
        if not name.startswith('_') and isinstance(value, float) and value != 0.:
            timers[name] = value
    result.update({'build': t1 - t0, 'staticSolve': t3 - t2, 'timers': timers,
                   'coordinatesExudyn': len(mbs.systemData.GetODE2Coordinates())})
    if 'factorization' in timers:
        result['factorization'] = timers['factorization']


def RunCase(case, targetCoordinates, output):
    """one case in this process; writes its result as JSON to output"""
    import psutil
    divisions = Divisions(targetCoordinates)
    (fem, K, M, result) = Mesh(divisions)
    result.update({'case': case, 'target': targetCoordinates, 'divisions': divisions})
    if case == 'surface':
        RunSurface(fem, K, M, result)
    elif case in ('superlu', 'ngsolve', 'pardiso'):
        RunScipyOrNGsolve({'superlu': 'native'}.get(case, case), K, M, result)
    else:
        RunExudyn(case, fem, result)
    memory = psutil.Process().memory_info()
    result['peakMemoryGB'] = memory.peak_wset/1e9 if hasattr(memory, 'peak_wset') else None #Windows only
    with open(output, 'w') as file:
        json.dump(result, file)


def RunInProcess(case, size, timeout, memoryLimit):
    """the case in a process of its own, stopped after timeout seconds or above memoryLimit GB"""
    import psutil
    import tempfile
    output = os.path.join(tempfile.gettempdir(), 'femFactorizationTiming_' + case + '_' + str(size) + '.json')
    if os.path.exists(output):
        os.remove(output)
    process = subprocess.Popen([sys.executable, os.path.abspath(__file__), '--run', case, str(size), output])
    watched = psutil.Process(process.pid)
    start = time.time()
    peak = 0.
    stopped = ''
    while process.poll() is None:
        try:
            peak = max(peak, watched.memory_info().rss/1e9)
        except psutil.Error:
            pass
        if peak > memoryLimit:
            stopped = 'memory above ' + str(memoryLimit) + ' GB'
        elif time.time() - start > timeout:
            stopped = 'more than ' + str(timeout) + ' s'
        if stopped:
            process.kill()
            process.wait()
            break
        time.sleep(0.2)
    if not stopped and process.returncode == 0 and os.path.exists(output):
        with open(output) as file:
            result = json.load(file)
    else:
        result = {'case': case, 'target': size, 'stopped': stopped or ('exit code ' + str(process.returncode))}
    result['wallTime'] = time.time() - start
    result['peakMemoryWatchedGB'] = peak
    return result


def main():
    parser = argparse.ArgumentParser(description='the timing of the surface extraction and the sparse factorization')
    parser.add_argument('--sizes', type=int, nargs='+', default=[50000, 200000, 500000])
    parser.add_argument('--cases', nargs='+', default=allCases, choices=allCases)
    parser.add_argument('--timeout', type=float, default=600)
    parser.add_argument('--memoryLimit', type=float, default=16)
    parser.add_argument('--output', default='')
    parser.add_argument('--run', nargs=3, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.run:
        RunCase(args.run[0], int(args.run[1]), args.run[2])
        return
    import exudyn as exu
    print('Exudyn', exu.__version__, ', PARDISO:', exu.special.solver.PardisoInfo()['available'], flush=True)
    results = []
    for size in args.sizes:
        for case in args.cases:
            result = RunInProcess(case, size, args.timeout, args.memoryLimit)
            results.append(result)
            print(json.dumps(result), flush=True)
    if args.output:
        with open(args.output, 'w') as file:
            json.dump(results, file, indent=1)


if __name__ == '__main__':
    main()
