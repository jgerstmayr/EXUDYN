# Analysis: modal properties, spectra, durability, assembly, design of experiments, FE postprocessing

A design note for the analysis methods that `exudyn.analysis` does not have yet, and for the postprocessing of the
stresses of flexible bodies. All Python, numpy only (scipy optional, failing clearly at the point of use); the package
and its conventions (dict returns, names beside the existing ones) are those of
`docs/dev/internals/analysisPackage.md`.

*Sources: A4-A13 of ExudynFeatureSpecs_AnalysisAndObjects_revised.md; the maintainer's list of 2026-12-21 (the
CHECK of the FE postprocessing).*

## 1. Done since 1.14 (not repeated here)

`exudyn.analysis`: `linear` (`ComputeLinearStateSpace`, `ComputeFrequencyResponse` with the Bode plot,
`ComputePSDResponse`), `comfort` (`ISO2631Weighting`, `ComputeISO2631Comfort`), `modal` (`ComputeMAC`,
`ComputeModalMasses`, `CheckMassOrthogonality`, `ComputeModalDampingMatrix`, `TrackModes`, `PairModes`),
`rotordynamics` (`ComputeSteadyMotion`, `ComputeCampbellDiagram`, `ComputeCampbellDiagramFromMatrices`,
`ComputeCriticalSpeeds`, `ComputeStabilityThreshold`, `ComputeUnbalanceResponse`), `nonlinear` (bifurcation diagrams,
Lyapunov exponents, continuation, periodic solutions, harmonic balance, Hopf points). The kinematic solver and the
inverse dynamics (`SolveKinematic`, `ComputeActuatorLoads`, RG13.13, RG13.14). `signalProcessing.ComputeFFT`,
`FilterSignal`, `plot.PlotFFT`.

## 2. What remains

| # | feature | module | size | candidate |
|---|---|---|---|---|
| A4 | `ComputeModalProperties`: mode shapes with constraints, mass normalization, damping ratios of complex modes (sorted), participation factors, effective masses, modal energy per item | `analysis.modal` | small | 1.15 |
| A7 | `ComputeOperatingDeflectionShape`; complex vectors in `interactive.AnimateModes` ($\mathrm{Re}(\hat\qv e^{j\omega t})$) | `analysis.linear`, `interactive` | small | 1.15 |
| A8 | `ComputePSD`, `ComputeCSD`, `EstimateTransferFunction` (Welch, H1/H2, coherence) | `signalProcessing` | small | 1.15 |
| A11 | `RainflowCount` (ASTM E1049), `ComputeFatigueDamage` (Palmgren-Miner, S-N curve with knee, mean stress corrections), `ComputeDamageEquivalentLoad`, `ComputeStressHistory` (signed von Mises, principal) | `analysis.durability` | small | 1.15 |
| A12a | `SolveAssembly`: consistent initial positions and velocities closest to the given ones (weighted minimum-norm Gauss-Newton), fixed coordinates, written back | `solver` or `analysis` | small-medium | 1.16 |
| A12c | `AnalyzeConstraints`: rank of $\Cv_q$, the redundant equations by item and a minimal set to remove; or `returnRedundantItems=True` in `ComputeSystemDegreeOfFreedom` | `solver` | small | 1.16 |
| A13 | `DesignOfExperiments` (full factorial, Latin hypercube, central composite, Box-Behnken, random) returning the list for `ProcessParameterList`; `FitResponseSurface` (least squares, R², main effects, a Predict function) | `processing` | small | 1.16 |
| A5 | `ComputeSystemCampbellDiagram`: eigenfrequencies of any mbs over a parameter (not only the rotor speed), MAC tracking | `analysis.rotordynamics` | small | 1.16 (check how much `ComputeCampbellDiagram` covers already) |
| A6 | `ComputeFrequencyResponseTimeDomain`: FRF of nonlinear systems from sweep or noise simulations, with coherence | `analysis.linear` (or `nonlinear`) | medium | 1.16 |
| A9 | `ComputeSpectrogram`, `ComputeOrderSpectrum` (angle-domain resampling), `PlotWaterfall` | `signalProcessing`, `plot` | medium | 1.16 |

The interfaces, arguments, returns and tests of each are those of sections 3.1-3.5 of the spec file; they are copied
into the issue of each step when it is raised, not repeated here. Two changes against the spec: the durability
functions go into `analysis.durability`, not a top-level `exudyn.durability`, so that the analysis methods stay in one
package (decision A-1); and A4 uses the existing `analysis.modal` functions (they exist now).

## 3. Postprocessing of flexible bodies: full stresses on the native elements (the CHECK)

**What exists.**

- `ObjectFFRFreducedOrder` with **stress modes** (postprocessing modes, `ComputePostProcessingModes`, the C++
  evaluation `StrainOrStressAt`): the stress is linear in the modal coordinates, $\sigmav = \Psi_\sigma\qv$; drawn as a
  contour (`StressLocal`, `showContour`) and available in `SensorSuperElement`. Exact for the linear reduced body,
  at the nodes of the mesh only.
- `FEM.nonlinear.MeshEvaluator`: the nonlinear stresses of a displacement field at the integration points,
  `IntegrationPointStresses(u)` with $\uv = \Psi\qv$ in postprocessing; `cFEM.MeshNodalOutputs` for nodal outputs.
- `ObjectSolidFEM`: native solid elements with any material, its own contour and outputs.

**What is asked**: the stresses of a superelement on its native elements - nonlinear strain measures, plasticity
check, element-wise values at the integration points, stress at points not in the mode set - after or during a run.

| option | how | for | against |
|---|---|---|---|
| a) postprocessing function | `ComputeReducedBodyStresses(mbs, objectNumber, solution, mesh, ...)`: for each stored step $\uv = \Psi\qv$ (and the rigid-body motion), `MeshEvaluator` gives the integration point stresses; written as a solution file of nodal values for the viewer | no coupling, any stress measure, only the needed steps | not live in the render window |
| b) a separate mbs | a second system with an `ObjectSolidFEM` of the same mesh, its coordinates set per frame from the reduced body ($\Psi\qv$ + frame), never solved; drawn in its own window or overlaid | native contour of `ObjectSolidFEM`, live | two systems to keep in step; the renderer shows one system at a time |
| c) an inactive `ObjectSolidFEM` linked to the reduced body | an option of `ObjectSolidFEM` (`linkedReducedBody`): not in the equations (inactive, no coordinates of its own in the solve); before drawing and for its outputs it takes $\uv = \Psi\qv$ and the frame of the reduced body | one system, native contour and outputs, sensors on it, live | a new link between two objects in C++; the full mesh is evaluated per drawn frame (cost only when shown) |

**Recommendation**: (a) first - small, Python, it answers the question for every result file; then (c) as the way to
see it live, since it keeps one system and makes the native outputs available to sensors (the virtual-body pattern
that MultiContact uses for its particles, [multiContact.md](multiContact.md) section 10). (b) is what a user can do
today by hand, documented as an example. Decision A-2.

## 4. Open decisions

| # | question | recommendation |
|---|---|---|
| A-1 | durability as `exudyn.analysis.durability` (one package) instead of `exudyn.durability` | yes |
| A-2 | the FE postprocessing: (a) the function first, (c) the linked inactive SolidFEM next | yes |
| A-3 | `AnalyzeConstraints` as a new function or an option of `ComputeSystemDegreeOfFreedom` | an option there plus a text report |
| A-4 | `SolveAssembly` in `exudyn.solver` (beside `SolveStatic`) or in `analysis` | `solver`, as `mbs.SolveAssembly` extension; it changes the initial values |
| A-5 | the plan: A4-A13 as steps of RG13 (Advanced solvers) | yes; no new group |
