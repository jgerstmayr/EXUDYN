# exudyn.analysis: what is open

The package `exudyn.analysis` is built (plan step RG13.18): `nonlinear`, `modal`, `linear`, `comfort` and
`rotordynamics`. How it is organized, its conventions and its decisions are in
[internals/analysisPackage.md](../internals/analysisPackage.md); what the functions do, in their docstrings and in the
chapter *System, Solvers and Analysis* of the manual. This note keeps what is not built, the options not proposed,
and the checks still missing.

## 1. The second version of the linear state space

`ComputeLinearStateSpace` linearizes ODE2 coordinates with position-level constraints, dense, as
`ComputeLinearizedSystem`. A second version adds:

- ODE1 coordinates, e.g. of hydraulics and controllers;
- prescribed motions as inputs (base excitation), whose column follows from the constraint;
- the linearization about a steady motion by `ComputeLinearizedMotion`, with velocity-level constraints and
  gyroscopic terms. With it comes `method='linear'` of `ComputeUnbalanceResponse`: the state space at each speed,
  evaluated at $\omega = \Omega$, with the unbalance as a `LoadForceVector` with `bodyFixed=True` and the magnitude
  $m e \Omega^2$ (today the unbalance response is by harmonic balance only);
- sparse frequency responses of large models are served by the modal option, not by a sparse path.

The test planned for it: the slider-crank linearized with two bases of the null space, the frequency responses equal.

## 2. Ride comfort: what is open

The parameters of the frequency weightings were checked 2026-12-09 against the table of the standard as reproduced in
the literature (f5, f6 of Wk 2.37 and 3.35 Hz, of Wj 3.75 and 5.32 Hz; the tables round them to 3.3 and 5.3 Hz), and
`iso2631ComfortTest.py` compares the factors of Wk and Wd with those tabulated at third-octave frequencies. Open: the
quarter-car under a road PSD (`ISO2631Weighting` applied to `ComputePSDResponse`, against `ComputeISO2631Comfort` of a
simulated random road); Wb of BS 6841 and Wm of ISO 2631-2 (buildings) are not included.

## 3. Not proposed

- A second way to treat constraints in the linear state space, such as removing only fixed coordinates in the
  style of `constrainedCoordinates`: the null space covers it.
- Estimating transfer functions from simulated time signals: that is signal processing.
- A symbolic linearization: the differences of the residuals serve every item, and the symbolic system gives exact
  derivatives only where `nonlinear.py` needs them (Hopf points).
- `RoadPSD_ISO8608(roadClass, velocity, frequencies, waviness=2.)`, the temporal PSD of the road height
  $G(f) = G_d(n_0)\,(n/n_0)^{-w} / v$ with $n = f/v$, $n_0 = 0.1$ cycles/m: with the road models of the vehicle
  features, if they come; `ComputePSDResponse` takes any PSD.
