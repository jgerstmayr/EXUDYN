# Exudyn Revision Log 1.15

What was done and found in the steps of [`exudynRevisionPlan1.15.md`](exudynRevisionPlan1.15.md): one entry per
closed step, with the anchor of its number (`<a id="rg17-3"></a>`), a heading `### RG17.3 — title (date, #issue)`, and
what the work turned out to be - the measurements, the surprises, what was decided against. Details that the issue
already holds are not repeated.

The logs of the closed plans, [`exudynRevisionLog2026c.md`](exudynRevisionLog2026c.md),
[`exudynRevisionLog2026b.md`](exudynRevisionLog2026b.md) and [`exudynRevisionLog2026.md`](exudynRevisionLog2026.md), are
not appended to any more. **A closed entry is never edited**; a fact that turns out wrong is corrected in the document
that states it now (`docs/dev/`, the manual), with a dated note here.

<a id="rg17-6"></a>
### RG17.6 — ObjectJointSliding and MarkerBodyBeamShape removed (2026-11-28, #3786)

- Removed: the two item definitions, their C++ (CObjectJointSliding.cpp, CMarkerBodyBeamShape.cpp, the generated
  headers, the pre-assemble checks, the factory includes, the Visual Studio project and sources.json), the two mini
  examples, their generated pages, the entries of the test data (runTestSuiteRefSol, test_itemCompatibility,
  parameterConversionTestReference, descriptionChecks.json, the diagnostics baseline). ObjectJointSliding2D stays.
- The test models: jointCurveTest (b) and markerBeamCurveTest (b) compare with ObjectJointCurve on the curve of the
  elements (elementShape=True) instead of ObjectJointSliding, their results unchanged; markerBeamCurveElementShapeTest
  (c) compares with the values ObjectJointSliding gave on the same model in 1.14.10.dev1 (s = 0.4777184391840922, the
  curve of the elements gives 0.477718439184091, the body positions differ by 1e-15); slidingJointReactionTest runs on
  ObjectJointCurve with elementShape, the result moves by 7e-15; slidingJointRotationTest is removed - the locked
  rotations on the beam curve and their analytic Jacobian are tested by markerBeamCurveTest (f).
- exudev scripts (tools/checkUserScripts.py) reports ObjectJointSliding, SlidingJoint and MarkerBodyBeamShape as removed,
  with the replacement; revisions.md has the section After version 1.14 with the removal.
