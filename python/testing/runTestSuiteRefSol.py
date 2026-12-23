#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This file constains reference solutions for test suite
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2021-02-06
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import sys

#%%+++++++++++++++++++++++++++++++++++++++
#return reference solutions for test examples in dictionary
def TestExamplesReferenceSolution():

    #ALL values below were re-measured on 2026-09-16 (#2466) with the
    #BASELINE-ISA Windows module. Until then the default Windows module was compiled with
    #/arch:AVX2 while Linux had none, so these values were AVX2 values and Linux could not meet
    #them; that is what UnresolvedOnLinux() below is a list of. 85 of the 113 values moved, 33 of
    #them by more than the 5e-14 tolerance - the AVX branches of Use_avx.h sum in a different
    #order. The previous (AVX2) values are in git history, one commit back.
    #2026-10-10 (#2954): the math functions are the portable ones (EXUDYN_PORTABLE_MATH); 49 values here and 4 of the
    #mini examples were recorded again on Windows, 17 of them had moved beyond their tolerance; the values of the
    #C++ library are in git history and listed in the log of revision2026c step RG4.1.3.4
    refSol = {
        #ten small tests that each compute an ERROR against a reference value written into them in
        #2019, so each result IS that error and the reference here is 0; each model states
        #its own tolerance, exu.sys['testTolerance'] = 4e-13, which is what
        #RunAllModelUnitTests compared against
        'ANCFCable2DBendingTest.py': 0.,
        'CartesianSpringDamperTest.py': 0.,
        'CoordinateSpringDamperTest.py': 0.,
        'GraphicsDataTest.py': 0.,
        'MathematicalPendulumTest.py': 0.,
        'RigidPendulumTest.py': 0.,
        'SliderCrank2DTest.py': 0.,
        'SlidingJoint2DTest.py': 0.,
        'SpringDamperMesh.py': 0.,
        'SwitchingConstraintsTest.py': 0.,
        'abaqusImportTest.py': 0.0005885208722206048,               #new 2023-04-20; 5 modes as 8 modes have sensitive "half mode included"
        'allExudynModulesTest.py': 1.0,                               #new 2026-02-03; test all modules (if some major error is contained...)
        'analyticInverseKinematicsTest.py': 27.199999999999996, #2026-11-05: the checks of ArmConfiguration (#3265), before 19.199999999999996; new 2026-11-05: the analytic inverse kinematics of KinematicChain and Robot (#3260)
        'numericalInverseKinematicsTest.py': 22.2, #new 2026-11-05: the Levenberg-Marquardt inverse kinematics of KinematicChain and Robot (#3269)
        'robotCartesianPathsTest.py': 24.036760791972597, #new 2026-11-05: circular, screw and spline paths, keepConfiguration, the jumps in Trajectory (#3272)
        'trajectoryBlendingTest.py': 10.527218840445627, #new 2026-11-05: the blending of the profiles of Trajectory (#3274)
        'trajectoryBlendingCartesianTest.py': 7.984211565491496, #new 2026-11-06: auto blend times, the velocity check, the blending in Cartesian space (#3283)
        'hdf5ExudynTypesTest.py': 31., #new 2026-11-09: #1892
        'rendererControlsTest.py': -0.5, #new 2026-11-10: #3400
        'imagesToVideoTest.py': 6., #new 2026-11-10: #3403
        'flyballGovernorLieGroupTest.py': 4.355437879974056, #new 2026-11-10: #559
        'beamMarkerAccessTest.py':3.671828577676862, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 3.671828577706509; new 2026-11-11: #3406
        'rollingDiscRollingFrictionTest.py': 7.475420024768875, #new 2026-11-11: #926
        'objectFFRFforceVectorTest.py': 12., #2026-11-11: LoadMassProportional (#3404), before 10.; new 2026-11-10: #591
        'itemVisualizationArgumentTest.py': 8., #new 2026-11-09: #2342
        'explicitStepSizeControlTest.py': 25, #new 2026-11-06: the PI controller and the absolute values in the error scale of ODE23 and DOPRI5 (#3245)
        'generalizedAlphaODE1OrderTest.py': 3.3760530260735115, #2026-11-06: modified against full Newton (#3300), before 2.3760530260735115; new 2026-11-06: the order 2 of an ODE1 coordinate coupled to ODE2 coordinates in generalized-alpha (#3258)
        'implicitRungeKuttaLieGroupTest.py': 16.0, #2026-11-08: Radau5 (#3318), before 13.0; 2026-11-06: the stages of Lie group nodes in the implicit Runge-Kutta solvers by Runge-Kutta-Munthe-Kaas (#3290), fewer Newton iterations, before 15.0; new 2026-11-06: Lie group nodes in the implicit Runge-Kutta solvers at small steps, the composition of small rotations (#3288)
        'implicitRungeKuttaErrorEstimateTest.py': 2169, #new 2026-11-06: timeIntegration.errorEstimate, the step size of TrapezoidalGGL controlled (#3287)
        'solverOutputWithinStepTest.py': 5.000036595791131, #new 2026-11-06: the output of the C++ solvers at the multiples of the write periods, interpolated within the step (#3286)
        'urdfRobotHDF5Test.py': 11.896535862956235, #new 2026-11-06: a robot of a URDF file in the repository, its import stored as HDF5: masses from the meshes, corrected inertia, flipped joint, texture (#3285)
        'robotInverseDynamicsTest.py': 15.00353555117933, #2026-12-02: the control starts at the trajectory, also with the start set at the node, one check more (#3842), before 14.003656075147001; 2026-11-08: 0.4 kg of link 5 on link 6 of the TX2-90L (#3371), before 14.00365089397392; 2026-11-08: the masses and inertias of ManipulatorStaubliTX2_90L from its meshes, 117 kg (#3358)
        'robotModelsTest.py': 14.429203673205103, #2026-12-02: the control starts at the trajectory (#3842), before 14.429203529941592; 2026-11-05: the models of exudyn.robotics.models, their configurations and friction (#3277)
        'robotDictionaryTest.py': 9.516713426127156, #2026-11-25: a reduced step starts from the state of the start of the step (#3717), before 9.516713375777167; 2026-11-08: 0.4 kg of link 5 on link 6 of the TX2-90L (#3371), before 9.51611478174561; 2026-11-08: the masses and inertias of ManipulatorStaubliTX2_90L from its meshes, 117 kg (#3358)
        'robotFrictionEndStopsTest.py': 11.670965062986092, #2026-12-04: friction and end stops in one connector per joint (#3884), before 11.67096506298602; 2026-12-04: the end stops push and never pull (#3873), before 11.671115042375213; 2026-12-02: the control starts at the trajectory (#3842), before 11.67109148709094; 2026-11-25: a reduced step starts from the state of the start of the step (#3717), before 11.671115042361928; 2026-11-18: the Jacobian update after a switch of a contact (#3574), before 11.67111504236187;2026-11-08: 0.4 kg of link 5 on link 6 of the TX2-90L (#3371), before 11.67289361036345; 2026-11-08: the masses and inertias of ManipulatorStaubliTX2_90L from its meshes, 117 kg (#3358)
        'raytracerBackFaceTest.py': 0.7, #new 2026-11-05: raytracer.advanced.backFaceColor (#3275)
        'raytracerTransparentPlaneTest.py': 0.17, #new 2026-12-11: no dark pixels on a transparent plane at a skew angle (#4026)
        'raytracerShortLinesTest.py': 182, #new 2026-12-12: polylines in the raytracer without gaps, also of segments shorter than a pixel (#4091)
        'raytracerOverlayInFrontTest.py': 4, #new 2026-12-18: the contour legend in front of a near body, the first image without SetModelView not clipped (#4272, #4273)
        'raytracerUserFunctionErrorTest.py': 7, #new 2026-12-12: an error in a graphicsDataUserFunction reaches RedrawAndGetImage(useRaytracer=True) and GetGraphicsData, no hang (#4092)
        'drawingErrorMainThreadTest.py': 7, #new 2026-12-12: an error in the drawing of an item drawn in the main thread is raised without a window, shown once with one (#4108)
        'raytracerGlossyReflectionTest.py': 4.2, #new 2026-11-13: material.roughness and raytracer.reflectionSamples, blurred reflections (#3473); 4.2: the check of minimumShadowWeight, a low light (#3486)
        'stlFileImportTest.py': 10.398437499999995, #2026-11-05: the file outward as Exudyn, a check of orientTriangles (#3275), before 9.398437499999998; new 2026-11-05: graphics.FromSTLfile without numpy-stl, the mass properties of the mesh (#3264)
        'appendSystemTest.py': 6.274157091191782,                     #new 2026-10-04: SC.AppendSystem of a copy and of the system of another container, deleted once (#2842)
        'ANCFBeamTest.py': 1.01051012996087, #2026-11-25: the exact Jacobian of ObjectANCFBeam (#3213), before 1.0105101312118905; 2026-11-11: the substitution by the rows of the factors (#3441); before 1.0105101312118379; 2026-10-14: the strains in the symmetric basis of the slopes (#2992), +2.4e-5; before 1.010486312300453; 2026-10-13: the frame of the slopes is their symmetric basis (#2228), +2.6e-10; before 1.0104863120355159; 2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before 1.010486312035481;new 2023-04-04, after resolving local kappa bug; 2026-10-02: the rotation of the slope nodes consistent (#2763), -2.6e-10
        'ANCFcable2DuserFunction.py':0.6015588368986331, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.6015588367721794; 2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before 0.6015588367721973;new 2023-12-13
        'ANCFCableBeamDampingTest.py':0.1899356791735552, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.1899356792140981; 2026-11-25: the exact Jacobian of ObjectANCFBeam (#3213), before 0.18993567922190652; 2026-11-23: the inertia of the cross section vectors of ObjectANCFBeam from the second moments of the section (#3665), +1.2e-5; before 0.1899233558939727; 2026-10-14: the strains of ObjectANCFBeam in the symmetric basis (#2992), +1.5e-11; before 0.18992335574301988; 2026-10-13: the symmetric basis of the slopes (#2228), +2.3e-11; before 0.1899233557201726; new 2026-03-25, checking damping between ANCFCable2D and ANCFBeam; 2026-10-02: the rotation of the slope nodes consistent (#2763)
        'ANCFbeltDrive.py':-0.001172315485481856, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before -0.001171599013594704; 2026-11-25: a reduced step starts from the state of the start of the step (#3717), before -0.0011715990135400256; 2026-11-11: the substitution by the rows of the factors (#3441); before -0.0011715990135948151; 2026-11-06: the initial accelerations: the differences of fourth order in another order of summation (#303), before -0.0011715990134787968; 2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before -0.0011715885324992126;new 2026-09-17: the model was retuned (16 elements
                                                                #per section, tEnd=0.1) and the result now comes from the
                                                                #sensor rather than an ODE2 coordinate (#2368)
        'ANCFcontactCircleTest.py':-0.4842699334767686, #2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before -0.4842698420787613
        'ANCFcontactFrictionTest.py':-0.014187561328096003,         #with old ObjectContactFrictionCircleCable2D until : 2022-03-09: -0.014188649931059739,
        'ANCFgeneralContactCircle.py':-0.5816542645008141, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before -0.5816542531620952; 2026-11-11: the substitution by the rows of the factors (#3441); before -0.5816542531639006; 2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before -0.581654253165756;new 2022-07-11 (CState Parallel); #before some update to contact module(iterations decreased!):-0.5816521429557808, #2022-02-01
        'ANCFmovingRigidBodyTest.py':-0.1289309693499072,          #2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before -0.1289309693498482; 2026-11-24: the force on the circle of ObjectContactCircleCable2D (#3685); new 2022-12-25; old solution differs for 1e-10 since several updates -0.12893096921737698,
        'ANCFslidingAndALEjointTest.py':-4.426408498340362,         #2026-11-19: the sliding coordinate of JointSliding2D is no multiplier in the reaction forces (#3603), before -4.426408423264769; 2026-11-17: the static residual with the signs of the time integration (#3562), the same Newton iterates up to round-off, before -4.426408391497691; 2026-11-17: the static solver with -C_q^T lambda, its Jacobian consistent (#3552), before -4.426408394755268; before 2023-05-01 (loads jacobian): -4.426408390697862,         #before 2022-12-25(resolved BUG 1274): -4.426403044189653; with old ObjectContactFrictionCircleCable2D until: 2022-03-09: -4.42640304418963,
        'ballBearingTest.py':0.03675619043407748, #2026-12-21: the connector Jacobians with dv/dq and domega/dq of the markers (#4319), before 0.0367561904313965; 2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.03675601877390584; 2026-11-25: a reduced step starts from the state of the start of the step (#3717), before 0.03675600776165853; 2026-11-18: the projection of the sphere into the plane of the torus along its normal, the balls leave the plane under the axial load (#3595), before 0.037928434966353994; 2026-11-18: the post Newton step of ContactSphereTorus estimates the friction error with the contact force, not with the center of the groove circle (#3547), before 0.03785241400815142; 2026-11-11: the substitution by the rows of the factors (#3441); before 0.037852414010131834; 2026-11-06: the initial accelerations: the differences of fourth order in another order of summation (#303), before 0.037852414007063746; 2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 0.03785241401039906; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 0.037852414003386826; 2026-11-02: the contacts on the connector interface with dv/dq (#3201); before 0.03785241403274696; 2026-10-01: the cage's CartesianSpringDamper on the connector interface (#2745), round-off of the projection; before 0.03785241402944885
        'bricardMechanism.py':4.172189694988242, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 4.172189592784478; 2026-11-29: at the initial state only the loads with a user function are differentiated (#3800), as before #3789; 2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 4.172189592784658; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 4.172189651042737; 2026-10-02: JointGeneric on the connector interface, reaction forces summed in another order (#2745), before 4.172189649306256; #2026-10-02: rigid joints on the connector interface, reaction forces summed in another order (#2745), before 4.172189649306508;
        'carRollingDiscTest.py':-0.2394004880419081, #2026-11-10: the joints with analytic derivatives (#2884), before -0.2394004875461003; 2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before -0.23940048754619528; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before -0.23940048692143728; 2026-11-02: the contacts on the connector interface with dv/dq (#3201); before -0.2394004871711386
        'compareAbaqusAnsysRotorEigenfrequencies.py':0.0004185480476228394,
        'compareFullModifiedNewton.py':0.006069314200116855, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.039080737277342445; 2026-11-06: the solution file at each write period 1e-4 within the steps of 0.02 (#3286); before 0.00020079676000188396
        'complexEigenvaluesTest.py':0.4281639207875235, #2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before 0.42816392078752485;new 2024-05-04 testing ComputeODE2Eigenvalues2 for complex case
        'computeODE2AEeigenvaluesTest.py': 0.3881173295041329, #2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before 0.3881173295041342;
        'computeODE2EigenvaluesTest.py':-2.747979063144612e-11,
        'connectorGravityTest.py': 1014867.2330320379,
        'connectorOutputsVisualizationTest.py':250, #2026-12-21: Pressure and Flow of ObjectJournalBearing (#4340), before 246; 2026-12-13: the outputs compared after the solve, the visualization state is the end state (#4133), +117, before 129; 2026-12-13: Temperature of ObjectJournalBearing (#4118), +1, before 128; 2026-12-13: DisplacementLocal, ForceLocal, Torque and Info of ObjectJournalBearing (#4115), +4, before 124; new 2026-12-12: the output variables of connectors in ConfigurationType.Visualization (#4120)
        'connectorOutputVariablesTest.py':-1.557855069028514, #new 2026-10-01: output variables of connectors and joints (#2735), from python/testing/test_connectorOutputVariables.py
        'connectorRigidBodySpringDamperTest.py':0.18276224743194636, #new 2022-07-11 (CState Parallel); 
        'contactCoordinateTest.py':0.0553131995062827,
        'contactCurveExample.py':0.309446567555113, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.3094465675604919; 2026-11-22: the analytic Jacobian of the contact (#3635), before 0.30944656756039723; 2026-11-22: the integral contact model with its regions in the data node (#3634), before 0.30961432795188126; 2026-11-18: the Jacobian update after a switch of a contact (#3574), before 0.3096143279690792;2026-11-06: the initial accelerations: the differences of fourth order in another order of summation (#303), before 0.30961432796813537; new 2025-05-11
        'contactSphereSphereTest.py':0.4113733606870714, # 2026-11-18: the Jacobian update after a switch of a contact (#3574), before 0.4416615668422053;2026-09-30: step size recommended also where a contact ends (#2109); before 0.5348463502652304;           #new 2025-02-03
        'contactSphereSphereTestEAPM.py': 0.20000219249662216,      #new 2025-02-03
        'ConvexContactTest.py':0.01177159185267812, #2026-12-02: the friction of the convex roll of the pressing force only (#3850), before 0.01176977970056434; 2026-11-25: a reduced step starts from the state of the start of the step (#3717), before 0.011770267407335158; 2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 0.011770267407519278; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 0.011770267735619335; 2026-11-02: the contacts on the connector interface with dv/dq (#3201); before 0.011770267410491468; new 2022-07-11 (CState Parallel); #before 2022-01-25?: 0.05737886603111926,
        'coordinateSpringDamperExt.py':17.498302805512257, #2026-12-04: the limit stops push and never pull (#3873), before 16.84514113668389; 2026-11-29: the limit stops recommend the step to the switch (#1415), before 17.43264255999021; 2026-11-25: a reduced step starts from the state of the start of the step (#3717), before 17.432698710805155; 2026-11-02: #3204: the Jacobian with factor0/factor1, the contacts on the connector interface with dv/dq (#3201); before 17.084935539349033; new 2023-01-23
        'coordinateVectorConstraint.py':-1.0825265797698307,
        'coordinateVectorConstraintGenericODE2.py':-1.0825265797698307,
        'createKinematicTreeTest.py':3.340830142730577,            #2026-10-04: the tree on the placements of its links (#2829), -1.2e-13; before 3.3408301427307276; new 2025-06-14
        'createFFRFReducedOrderObjectTest.py':1.283967709528346, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 1.2839677095544506; new 2026-10-30: flexible pendulum, rigidBodyNodeType and localHTs of the markers (#3164)
        'createFunctionsTest.py':0.04228833965284767, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.042288339698062435; 2026-11-06: the initial accelerations: the differences of fourth order in another order of summation (#303), before 0.042288339697577004; 2026-11-06: the term of the initial velocities in the initial accelerations along the motion, with the part along the Euler parameters (#3289), before 0.04228833970121666; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 0.04228833966560139; new 2025-05-11
        'createRollingDiscPenaltyTest.py':2.112992719992224,       #new 2025-02-27
        'createRollingDiscTest.py':4.009762936276704, #2026-11-06: the initial accelerations with C_q v of the velocity-level constraints (#574), before 4.009716209090303; new 2025-03-05
        'createSphereQuadContact.py':1.1244611181949, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 1.124463022064378; 2026-12-03: the slip regime of the friction below frictionProportionalZone proportional (#3841), before 1.124462990823298; 2026-12-02: no friction of a pulling normal force (#3847), before 1.124458464562307; 2026-11-25: a reduced step starts from the state of the start of the step (#3717), before 1.1243941075318244; 2026-11-18: the Jacobian update after a switch of a contact (#3574), before 1.124394415571958;2026-11-11: the substitution by the rows of the factors (#3441); before 1.1243943015734743; 2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 1.12439429771927; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 1.124394415274499; 2026-11-02: the contacts on the connector interface with dv/dq (#3201); before 1.124394416977545; 2026-09-30: step size recommended also where a contact ends (#2109); before 1.1243776621604573;             #new 2025-06-29
        'createSphereQuadContact2.py':0.1561596196241903, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.15615962352383958; 2026-12-03: the slip regime of the friction below frictionProportionalZone proportional (#3841), before 0.1561596306347076; 2026-12-02: no friction of a pulling normal force (#3847), before 0.1561653093614087; 2026-11-25: a reduced step starts from the state of the start of the step (#3717), before 0.1561657781050763; 2026-11-18: the Jacobian update after a switch of a contact (#3574), before 0.15616582432934;2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 0.15616582432943793; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 0.15616582432918033; 2026-11-02: the contacts on the connector interface with dv/dq (#3201); before 0.1561658243294339; 2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before 0.15616582432943388;new 2025-07-05
        'createSphereTriangleContact.py':4.838942550592523, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 4.838926093309531; 2026-12-03: the slip regime of the friction below frictionProportionalZone proportional (#3841), before 4.83892632585018; 2026-12-02: no friction of a pulling normal force (#3847), before 4.838915354002236; 2026-11-25: a reduced step starts from the state of the start of the step (#3717), before 4.840231879633858; 2026-11-18: the Jacobian update after a switch of a contact (#3574), before 4.840244058529438;2026-11-11: the substitution by the rows of the factors (#3441); before 4.840244058976285; 2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 4.840244059597701; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 4.840244058569561; 2026-11-02: the contacts on the connector interface with dv/dq (#3201); before 4.840244058316264; 2026-09-30: step size recommended also where a contact ends (#2109); before 4.840960219289836;        #new 2026-09-11; tEnd shortened 0.65->0.25 on adding
        'deleteItemsTest.py':-0.9860528006518324,                   #new 2025-05-10
        'distanceSensor.py':1.605282968207992, #2026-11-22: the eliminated coordinates of the clamped cable out of the mass matrix of RK44 (#3639), now as the implicit solver (1.6052829), before 1.7491018054920742; 2026-11-04: RK44 with the clamped coordinates of the cable fixed in its stages (#3240), converged (4 times the steps: 6e-10), before 1.86776431077868
        'driveTrainTest.py':-9.269827527802477e-08, #2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before -9.269855494320467e-08; new 2023-05-20 (mainSystemExtensions); before:-9.269311940229841e-08,
        'explicitLieGroupIntegratorPythonTest.py':149.8473939540758, #2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before 149.84739395407578;
        'explicitLieGroupIntegratorTest.py':0.1619186350154579, #2026-11-06: the PI step size controller and the absolute values in the error scale of DOPRI5 (#3245); before 0.1616401331981908
        'explicitLieGroupMBSTest.py':3.0289873771573648, #2026-11-06: the composition of rotation vectors without the quantization of small angles (#3288); before 3.0289871079241024; 2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before 3.028987107923892;new 2026-09-11; endTime shortened 1->0.1 on adding, step size unchanged
        'fourBarMechanismTest.py':-2.376335780532462, #2026-11-06: the term of the initial velocities in the initial accelerations along the motion, with the part along the Euler parameters (#3289), before -2.376335780518213
        'fourBarMechanismIftomm.py':0.1721664420177657, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.1721665270978221; 2026-11-06: the term of the initial velocities in the initial accelerations along the motion, with the part along the Euler parameters (#3289), before 0.17216652718868367; 2026-10-01: constraints on the connector interface, reaction forces summed in another order (#2745), before 0.17216652717785863
        'generalContactCylinderTest.py':12.246284205770085, #2026-11-06: the composition of rotation vectors without the quantization of small angles (#3288); before 12.246910936384044; 2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before 12.246428561485022;new 2024-03-17 (spurious trig-sphere contact forces)
        'generalContactCylinderTrigsTest.py':5.549717886201918, #2026-11-06: the composition of rotation vectors without the quantization of small angles (#3288); before 5.549717885864959; 2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before 5.549717885864965;2026-10-02: the contact mesh of graphics.Cylinder from 6-node triangles - the same facets on more triangles (#2709), before 5.48690843091258; new 2024-03-17 (internal sphere-sphere contact)
        'generalContactFrictionTests.py':12.017266889040814, #2026-11-06: the composition of rotation vectors without the quantization of small angles (#3288); before 12.025130873085953; changed 2025-05-06 (seems to now be closer to linux; differences with object8); new 2024-03-17: 12.027740342293988 (doubled damping; fixed sphere-sphere and trig-sphere contact); old: 12.464092000879125,        #new 2022-07-11 (CState Parallel); #before 2022-01-25 (changed some velocity computation in GeneralContact): 10.133183086232139, #changed GeneralContact and implicit solver; before 2022-01-18: 10.132106712933348 , 
        'generalContactImplicit1.py':0.7758155654812291, #2026-11-06: the composition of rotation vectors without the quantization of small angles (#3288); before 0.7758155406175806; new 2026-09-11
        'generalContactImplicit2.py':0.5000000383827361,             #2026-10-04: forced friction mode, #1947 (exact 0.5; was 0.5000000537869635)
        'generalContactImplicitFrictionTest.py':31.265037387678355, #2026-12-14: ANCFCable2D-circle friction decided per integration point, model (C') with a small frictionProportionalZone and keepContactWhilePenetrating added (#4207), before 24.840457766238558; new 2026-12-14: GeneralContact with friction, generalized-alpha and TrapezoidalIndex2 against RK44 for sphere-sphere, sphere-triangle, ANCFCable2D-circle contact and spheres on a cable (#4206)
        'generalContactSpheresTest.py':-1.113854772025744,         #new 2022-07-22 (parallel Lie group updates); new 2022-07-11 (CState Parallel); #before 2022-01-25(minor diff, due to round off errors in multithreading; now changed to 1 thread):-1.113854772026123, #changed GeneralContact and implicit solver; before 2022-01-18: -1.0947542400425323, #before 2021-12-02: -1.0947542400427703,
        'genericJointOffsetIndex2Test.py':3.85125799, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 3.85125801; new 2026-12-03: ObjectJointGeneric with offsetUserFunction_t at velocity level, the check of the levels of the constraints at the start of the solvers (#3861)
        'genericJointUserFunctionTest.py':1.192238392767369, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 1.192238398056057; 2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before 1.192238398055981; 2026-11-06: the initial accelerations with the terms by the time of the offset user function (#303), before 1.192238398080757; 2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 1.1922383980810023; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 1.1922383967562484; 2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before 1.192238396756316;
        'genericODE2test.py':0.03604546349908962, #2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before 0.03604546349894506;new 2022-07-11 (CState Parallel); #changed to some analytic Connector jacobians (CartSpringDamper), implicit solver(modified Newton restart, etc.); before 2022-01-18: 0.036045463498793825,
        'geneticOptimizationTest.py':0.2253744528007068,           #2026-11-06: the sensors at each write period 2e-3 within the steps of 0.01 (#3286); before 0.10117518366826603; before 2022-02-20 (accuracy of internal sensors is higher); 0.10117518367051619, #changed to some analytic Connector jacobians (CartSpringDamper), implicit solver(modified Newton restart, etc.); before 2022-01-18: 0.10117518366934351,
        'geometricallyExactBeam2Dtest.py':-2.2115028353798545, #2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before -2.211502835379855;2026-01-09 update due to autodifferentiation
        'geometricallyExactBeamTest.py':1.0128212332805506, #2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before 1.0128212332805504;before 2026-09-29: 1.012820942859896 (full Jacobian, #1550); before 2023-01-29: 1.012822053539261; before 2023-05-05: 1.0128218992948643 (changed Texp function); new 2023-04-06 may still include small errors in implementation
        'gridGeomExactBeam2D.py':-1.582796568533549, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before -1.5827965743262549; new 2024-01-28
        'heavyTop.py':33.42312575172112, #2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 33.42312575172271; 2026-10-02: loads through the marker functions (#2745), before 33.423125751743804;                            #new 2022-07-11 (CState Parallel);
        'hydraulicActuatorSimpleTest.py':7.130439490802496, #2026-12-21: the connector Jacobians with dv/dq and domega/dq of the markers (#4319), before 7.130439490801884; 2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 7.130440021896105; 2026-11-02: the hydraulic actuator and the intrinsic rigid-body spring-damper on the connector interface (#3201), before 7.130440021870288
        'hydraulicActuatorStallTest.py':0.82094, #new 2026-12-21: a hydraulic cylinder stalls against a stop with its valves open, the flow characteristic regularized below transitionPressureDifference (#4325)
        'hydraulicActuatorEndStopsTest.py':14.30526969983847, #new 2026-12-21: a single-acting cylinder lifts and lowers a mass onto its end stops, the outputs Pressure and Flow (#4340, #4341, #4342)
        'jointArgsTest.py':0.004269049159642613, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.004269049505507017; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 0.00426904955009082; 2025-05-10
        'kinematicTreeAndMBStest.py':263.8818720020753, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 263.8821921198248; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 263.88120375754687; the raw value since 2026-09-24: the model used
                                                                 #to multiply it by 1e-7, which hid its tolerance inside the
                                                                 #number; it states exu.sys['testTolerance'] = 5e-7 instead,
                                                                 #which is the same comparison. Until then: 2.6388120463802584e-05
        'kinematicTreeConstraintTest.py':1.813597538032203, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 1.813597538299325; 2026-11-02: the Jacobian of ObjectKinematicTree its own, with d(M q_tt)/dq (#3211), before 1.813597538291927; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 1.8135975384620422
        'symbolicUserFunctionCopyTest.py':0.38643688092501255, #a copy through Get/SetDictionary stays symbolic (#1888)
        'flexiblePendulumBeamComparison.py':-1.5235597679330848, #2026-09-30: consistent mass matrix (#1273); before -1.508742103106691 #three beam elements, one pendulum (#2730)
        'geometricallyExactBeamMarkerTest.py':0.22853106396053818, #2026-09-30: consistent mass matrix (#1273); #body markers on the 3D beam = loads on its nodes (#2730)
        'geometricallyExactBeamJacobianTest.py':4.282489188464191, #analytic against numerical Jacobian of the 3D beam (#1550)
        'geometricallyExactBeamCurvedTest.py':4.561491685469839, #the 45-degree bend, stress-free in its curved reference configuration (#1494)
        'geometricallyExactBeamRightAngleFrame.py':3.3061810770175737, #2026-12-03: the static solver scales the constraint equations for the sparse LU, closer to PardisoMKL (#3863), before 3.306181077208998; 2026-11-17: the static residual with the signs of the time integration (#3562), before 3.306181076847569; 2026-11-17: the static solver with -C_q^T lambda, its Jacobian consistent (#3552), before 3.3061810772089983; 2026-11-11: the substitution by the rows of the factors (#3441); before 3.3061810769580746; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 3.306181715978533; 2026-10-02: JointGeneric on the connector interface, reaction forces summed in another order (#2745), before 3.306181714013268; #lateral buckling of the right-angle frame at 1.088 N (#1499)
        'rightAngleFrame.py':4.371823197994706, #2026-11-17: P = -Force with the sign of the time integration, the Jacobian of the static solver consistent (#3552), before 4.371823197994703; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 4.3718231979938516; 2026-10-02: JointGeneric on the connector interface, reaction forces summed in another order (#2745), before 4.371823197993865; #the same frame driven by displacement, past the buckling point (#2762)
        'energiesFlexibleBodiesTest.py':5.850356733476279, #2026-11-29: shorter (#3798), before 5.850196679460949; 2026-11-23: the inertia of the cross section vectors of ObjectANCFBeam (#3665), -5.6e-10; before 5.850196680023826; 2026-11-13: 0.25 s instead of 1 s, 12 s of test time (#3497), before 5.850170605188874; 2026-11-02: the Jacobian of ObjectKinematicTree its own, with d(M q_tt)/dq (#3211), before 5.850170605200625; 2026-10-14: the strains of ObjectANCFBeam in the symmetric basis (#2992), +2.8e-10; before 5.850170604918973; 2026-10-05: the ANCF thin plate of the working copy 2026 (#2857), round-off; before 5.850170604919896; #elastic energy of beams, plate and kinematic tree in free oscillations (#2202)
        'accessFunctionsTest.py':1.255546526424125, #new 2026-10-02: the access functions of a body at a local position, and what Assemble() refuses (#2744); 2026-10-02: a force at the rim of ObjectRotationalMass1D (#2775)
        'computeItemTest.py':71.26280789927154, #2026-12-21: the connector Jacobians with dv/dq and domega/dq of the markers (#4319), before 71.26280786648161; 2026-11-06: the initial accelerations: the differences of fourth order in another order of summation (#303), before 71.26280786962762; new 2026-10-02: mbs.ComputeItem and NumericalJacobian on a double pendulum (#2779)
        'emptySystemTest.py':124.09765181769477, #new 2026-10-02: a system without coordinates through every solver, dense and sparse (#2790)
        'homogeneousTransformationParameterTest.py':8.981932848350027, #2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before 8.981932849224329; 2026-11-06: the initial accelerations: the differences of fourth order in another order of summation (#303), before 8.981932849460248; 2026-11-06: the term of the initial velocities in the initial accelerations along the motion, with the part along the Euler parameters (#3289), before 8.981932851167217; 2026-11-02: the Jacobian of ObjectKinematicTree its own, with d(M q_tt)/dq (#3211), before 8.981932851056355; 2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 8.981932846823627; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 8.981932745662196; new 2026-10-03: the HT parameters of the items, ObjectGround, Create functions, rigid markers, kinematic tree, robotics (#2793, #2794, #2795, #2798, #2799)
        'simulationSettingsDeprecationTest.py':126, #new 2026-10-03: a renamed simulation setting forwards under its old name with a DeprecationWarning (#2588)
        'simulationSettingsRenamesTest.py':49, #2026-11-01: forODE2connectors has no effect (#3205); new 2026-10-04: every renamed simulation setting forwards both ways to its new place (#2813)
        'newtonRoundOffFloorTest.py':2.9484045645266486, #new 2026-11-29: Newton at the round-off floor of a fine ANCF mesh and of LobattoIIIA4 (#3792)
        'modifiedNewtonInLocalFrameTest.py':3.283619991260314, #2026-12-21: the connector Jacobians with dv/dq and domega/dq of the markers (#4319), before 3.2836199912595916; 2026-12-20: the spinning Hex8 bar of ObjectSolidFEM added (#4297), a rotor blade, a rotor on bearings and the static solver added (#4298) (was 2.681377521099618); new 2026-12-17: modified Newton in the local frame, a rigid chain, a robot and two ANCF cables, the count of Jacobians checked (#4261)
        'implicitRungeKuttaLocalFrameTest.py':11.196073876750203, #2026-12-19: shorter runs in the suite, the cable of 32 elements with RadauIIA3 only (was 5.784790445665653); 2026-12-18: the cable of 32 elements with RadauIIA3 and LobattoIIIC4GGL added (was 3.291368393037037); the cable with automatic step size added (was 0.6256414621497951); Radau5 and LobattoIIIA4 in the local frame, the stage Jacobian kept over the steps, a robot and an ANCF cable (#4266)
        'linearizedSystemLoadsTest.py':3, #new 2026-11-28: the loads in the linearization, a non-symmetric stiffness, a singular mass matrix (#3788, #3789, #3790)
        'settingsNameErrorTest.py':9, #new 2026-11-28: a setting name that a structure does not have names the setting meant (#3787)
        'itemDictionaryKeysTest.py':8, #new 2026-12-12: a key of an item dictionary that the item type does not have is refused with the closest names (#4077)
        'itemDictionaryRoundTripTest.py':42, #new 2026-12-12: mbs.ModifyObject(n, mbs.GetObject(n)) and the same for the other items leave the item as it is, the placeholder of the graphics data keeps it (#4081)
        'itemParameterRenamesTest.py':67, #2026-11-20: MarkerSuperElementRigid.useAlternativeApproach (#3613); new 2026-10-04: every renamed item parameter forwards in the dictionary, Get and SetObjectParameter (#2814)
        'binarySolutionFileTest.py':0.1888874815147666, #new 2026-10-04: the binary solution file as float or double by solution.precision (#2816)
        'solutionFileWithoutCoordinatesTest.py':53, #new 2026-10-10: a model without coordinates writes and reads a solution file with the time only (#2950)
        'sparseSystemMatricesTest.py':0.2334531495931824, #new 2026-10-10: GetSystemJacobian/GetSystemMassMatrix(sparse=True), ComputeLinearizedSystem(useSparseMatrices=True) and sparse eigenvalues against the dense ones (#1529)
        'cUtilitiesTest.py':70.25112145133696, #new 2026-10-11: the kinematics functions of exudyn.cUtilities by what they mean, and what they refuse (#2960)
        'markerNodeCoordinateReferenceTest.py':16.65, #new 2026-10-11: MarkerNodeCoordinate(includeReferenceCoordinate=True), CreateCoordinateConstraint(includeReferenceCoordinates), MarkerNodeCoordinates(includeReferenceCoordinates=False) (#990)
        'coSimulationTest.py':0.07053481177618996, #new 2026-10-11: an implicit and an explicit system coupled in the PreStepUserFunction, against one system (#1912)
        'springDamperVelocityOffsetTest.py':2.287839441611357, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 2.287839441565404; new 2026-10-12: velocityOffset of the coordinate, Cartesian and rigid-body spring-dampers against the exact solution (#829, #1631)
        'userRigidBodyTest.py':13.47575483166925, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 13.475755021376248; 2026-10-17: the step of the derivative of J^T f by the rule of numericalDifferentiation (#2995), before 13.475755021376353; new 2026-10-12: ObjectUserBody as a rigid body on NodeRigidBodyRxyz against ObjectRigidBody, and what it refuses (#2986)
        'userANCFCable2DTest.py':7.745665792419384, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 7.745665792403829; 2026-11-29: shorter (#3798), before 7.797666638067246; new 2026-10-12: the 2D ANCF cable as ObjectUserBody against ObjectANCFCable2D (#2987)
        'userTetrahedronTest.py':264.5322453238412, #new 2026-10-12: the linear tetrahedron as ObjectUserBody, nonlinear patch test against the exact solution (#2988)
        'graphicsDataErrorsTest.py':11, #new 2026-10-13: errors in graphics data name the item and the entry, not-a-number refused (#2304, #2305)
        'solverFailureMessageTest.py':0, #new 2026-10-13: the exception of a failed solve carries the whole message (#1977)
        'sensorUserFunctionItemsTest.py':7.537499976575385, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 7.537499976593686; new 2026-10-13: SensorUserFunction with itemNumbers, the kinetic energy of a group of bodies (#2977)
        'userFunctionTimerTest.py':3, #new 2026-10-13: the solver timer userFunctions, flags only (#2007)
        'symbolicVectorUserFunctionTest.py':0.5094476793074225, #2026-10-16: with a component of a vector argument (#3007), before 0.5094818486008039; with a force of every kind of vector node (#3006), before 0.45054179156603763; new 2026-10-15: a symbolic forceUserFunction with 10 coordinates equals the Python one (#2998)
        'constraintDriftTest.py':9.796469335410229e-06, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 9.796449624399628e-06; new 2026-10-15: the drift of TrapezoidalIndex2 checked, the drift in the current state four ways (#565)
        'systemUtilitiesTest.py':1.670836871567076, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 1.6708368709431474; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 1.670836871616957; new 2026-10-16: SystemEnergy, SystemConstraintDrift and ComputeSystemGraph of exudyn.systemUtilities (#2997)
        'pythonUserFunctionArgumentsTest.py':0.5418115020412166, #new 2026-10-16: numpy arrays as vector arguments of Python user functions, userFunctionListArguments (#3008)
        'symbolicUserFunctionSignaturesTest.py':81.2950272462466, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 81.29502726277549; 2026-12-09: the loadUserFunction of LoadSurfacePressure (#3976), +1, before 80.29502726277549; 2026-12-04: the postNewtonStepUserFunction of ObjectConnectorCoordinateSpringDamperExt (#3874), +1, before 79.29502726277549; 2026-11-26: the contactForceUserFunction of ObjectContactSphereSurface (#3746), +1; the tractionUserFunction of ObjectConnectorInterfaceSpringDamper (#3743), +1; 2026-11-24: the curveCoordinateUserFunction of ObjectJointCurve2D (#3697), +1; 2026-11-24: the postNewtonUserFunction of MaterialSolidUser (#3691), +1; 2026-11-24: the stressUserFunction of MaterialSolidUser (#3688), +1; 2026-11-24: the contactForceUserFunction of ObjectContactCircleCurve (#3674), +1, before 74.29502726277549; 2026-11-23: the contactForceUserFunction of ObjectContactCurveCurve and ObjectContactSphereCurve (#3669), +2; before 71.29502726277549; 2026-11-23: the curveCoordinateUserFunction of ObjectJointCurve (#3653), before 70.29502726277549; 2026-11-19: the loadUserFunction of LoadDistributed (#3600), before 69.29502726277549; 2026-11-14: the 2 signatures of MarkerNodeUser (#3236), before 67.29502726277552; 2026-11-08: the contactForceUserFunction of ObjectContactPrimitiveConvex (#3364), before 66.29502726277552; 2026-11-07: the forceUserFunction of ObjectJournalBearing (#3335), before 65.29502726277552; 2026-11-07: the contactForceUserFunction of ConvexConvex, ConeCone, ConeTriangle (#3331, #3332), before 62.29502726277551; 2026-11-07: the contactForceUserFunction of the two cylinder contacts (#3329), before 60.29502726277551; 2026-11-07: the contactForceUserFunction of two items (#3324), before 58.29502726277551; 2026-11-06: the ODE1 coordinates start from their derivatives at the initial state (#3258), before 58.302161797439574; 2026-11-01: with the postNewtonStepUserFunction of ObjectGenericDAE (#3195), before 57.302161797439574; 2026-11-01: with the recordable postNewtonStepUserFunction of ObjectConnectorUser (#3194), before 56.302161797439574; 2026-11-01: with the 3 signatures of the new user functions of ObjectGenericDAE (#3191), before 53.302161797439574; 2026-10-30: with the 2 signatures of ObjectGenericDAE (#3170), before 51.302161797439574; 2026-10-26: with the forceUserFunction of the marker states of ObjectConnectorUser (#3119), before 50.302161797439574; 2026-10-24: with the 2 signatures of ObjectJointUser and the 4 of MarkerUser (#2976, #3065), before 44.302161797439574; 2026-10-23: with the massIntegralUserFunction of ObjectUserBody (#3063), before 43.302161797439574; 2026-10-17: with the 9 signatures of matrix results and ObjectGenericODE2 with mass matrix and Jacobian (#3020), before 30.255735007657506; new 2026-10-16: the 30 symbolic user function signatures and seven items against their Python versions (#2985); 2026-10-18: 43 with the 4 of NodeUser (#2974)
        'symbolicNumpyCompatibilityTest.py':306.26230077004766, #2026-10-17: with A.T, rows, slices, scalars and np.sin of vectors (#3018), before 242.87935007040414; new 2026-10-17: numpy and symbolic agree where symbolic has the operation and refuse what numpy defines differently (#3015)
        'symbolicSparseMatrixTest.py':0.19711034463698704, #new 2026-10-17: sparse matrix results of symbolic user functions with the pattern fixed when recorded, Python and symbolic, sparse and dense solver (#3022)
        'orientTrianglesTest.py':475.0, #new 2026-10-18: graphics.OrientTriangles and CheckTriangleOrientation, the STL import with orientTriangles (#2281)
        'textureTest.py':103.0, #new 2026-10-18: SC.renderer.AddTexture, textured TriangleList and 6-node triangles, GetGraphicsData texturedTriangles (#2154, #2155, #3029, #3030)
        'textureGraphicsTest.py':3684.0, #new 2026-10-18: textures in the raytracer, graphics.Quad/Cylinder/ProjectTexture/CheckerBoard with a texture, graphics.ImageFromFile (#3031, #3034, #3035, #3036)
        'symbolicExplicitConstraintTest.py':4.4070517618, #new 2026-11-04: SolveExplicit with fixed coordinates eliminated, against SolveDynamic, a coupled mass matrix, the refusal (#3238)
        'symbolicSolverOutputTest.py':186.19805581, #new 2026-11-04: the output of the symbolic solvers at the exact write times, interpolated within the step, through mbs as well (#3241)
        'symbolicTrapezoidalGGLTest.py':184.66013827, #2026-11-29: shorter (#3798), before 818.43141589; 2026-11-04: the velocity error in the estimate and the PI controller (#3243), before 420.43141589; new 2026-11-04: SolveTrapezoidalGGL of exudyn.symbolics.advancedSolvers, order 2 with constant steps on a pendulum and a slider crank, ODE1 coordinates, the automatic step size (#3242)
        'symbolicTrapezoidalGGLStepSizeTest.py':650.639057, #2026-11-04: the chain starts horizontally, before 812.639057; new 2026-11-04: the automatic step size of SolveTrapezoidalGGL on a bouncing ball and a whipping chain (#3243)
        'symbolicImplicitRungeKuttaTest.py':17.70035886, #2026-11-29: shorter (#3798), before 18.74879815; 2026-11-08: Radau5 (#3318), before 17.40285849; 2026-11-05: renamed from symbolicLobatto4Test.py, ODE1 and data coordinates, errorEstimate (#3253), before 16.5816714; 2026-11-04: the error estimate of the order of the method, the slider crank in 12 steps instead of 68 (#3250), before 72.5816714; 2026-11-04: SolveImplicitRungeKutta with LobattoIIIA4, LobattoIIIC4-GGL and Radau3 (#3247), before 73.73288071; 2026-11-04: the variants with the constraints at the end, the automatic step size (#3246), before 4.58157969; new 2026-11-04: SolveLobatto4, IIIC-GGL, IIIA-GGL and IIIC, orders on a pendulum and a slider crank, a stiff spring (#3244)
        'symbolicEulerParametersTest.py':6.24213131, #new 2026-11-04: the user rigid body on Euler parameters, its node equation in SymbolicSystem, SolveExplicit with the projection (#3238)
        'rendererDictionaryTest.py':11, #new 2026-11-05: SC.renderer.GetDictionary and SetDictionary (#2075)
        'rendererMaterialsTest.py':9, #new 2026-11-13: the predefined materials read from the settings, roughness in the dicts (#3490)
        'rendererItemChangesTest.py':1.1932480692, #new 2026-11-04: mbs.Reset, item changes and Assemble under the lock of the system, which the render thread takes too (#3239)
        'scopeLogAxesTest.py':0, #new 2026-12-12: logarithmic axes of the scopes, logX and logY, in the raytracer image (#4099)
        'sensorTraceUserFunctionTest.py':0, #new 2026-12-13: the trace of a listed SensorUserFunction of 3 values, in the raytracer image (#4135) and in GetGraphicsData (#4142, 2026-12-13)
        'realtimeFactorChangeTest.py':0, #new 2026-12-12: realtime.factor changed by a pre-step user function during a real-time run, the wall times against the paced time summed step by step (#4097)
        'sensorComponentNamesTest.py':0, #new 2026-12-12: componentNames of a sensor in the legends of PlotSensor and of a scope, the refused number of names (#4100)
        'scopeTest.py':0, #new 2026-11-04: the scopes of the render window in the raytracer image, the automatic mode, the sensors as rows of 2 or 5 (#3237)
        'zoomToItemTest.py':0.02, #new 2026-10-18: SC.renderer.ZoomToItem, centered and zoomed to an item (#3027)
        'userNodeTest.py':30.45974515397914, #2026-12-21: the connector Jacobians with dv/dq and domega/dq of the markers (#4319), before 30.45974515398002; 2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 30.45974515191901; new 2026-10-18: NodeUser against NodePoint and NodeRigidBodyRxyz, Jacobians given and numerical (#2974)
        'userANCFBeam3DTest.py':-0.0057294228573775445, #new 2026-10-19: fully parametrized ANCF beam on NodeUser and ObjectUserBody, tolerance 1e-9 of its own (#2974)
        'initialConstraintsCheckTest.py':2.937101858808996, #new 2026-10-14: the check of the initial conditions against the constraints, the projection of the initial velocities (#2234)
        'shellMeshSlopesScalingTest.py':0.0005808783959917463, #new 2026-10-14: the slope scaling of ShellMesh on a quarter cylinder and a flat trapezoid (#2226)
        'systemContainerComputeOnlyTest.py':5.0, #2026-11-18: SC.renderer.Start() attaches SC again (#3584), before 4.0; #new 2026-10-14: SystemContainer(attachToRenderer=False), the renderer stays with the container of the model, also for InverseKinematicsNumerical (#2259)
        'ANCFBeamGeometricallyExactComparisonTest.py':5.999425247486304, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 5.999425247486658; 2026-11-23: the inertia of the cross section vectors of ObjectANCFBeam (#3665); before 5.999501744103005; 2026-10-14: the strains of ObjectANCFBeam in the symmetric basis (#2992); before 5.9995017472560175; new 2026-10-13: ObjectANCFBeam against ObjectBeamGeometricallyExact, tip torque on node and element (#2228)
        'ANCFThinPlateDeformationScaleTest.py':3.71658, #new 2026-11-26: the plate drawn with bodies.deformationScaleFactor (#3756)
        'ANCFThinPlateRotationTest.py':0.009394817004517305, #new 2026-10-13: the frame of ObjectANCFThinPlate and NodePointSlope12, torque on element and node (#2228)
        'multithreadingUserFunctionTest.py':0.04949999999999993, #new 2026-10-25: connectors with Python and symbolic user functions with 4 threads against 1 thread (#3093)
        'symbolicItemOutputTest.py':3.420794841458467, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 3.420794832400101; new 2026-10-25: outputs of nodes, bodies, markers, sensors and connectors read by symbolic user functions at every call, against Python and 4 threads, the refusals (#2984)
        'symbolicOptimizeTest.py':212.46417414604238, #new 2026-10-25: exudyn.symbolic.Optimize, the operations per level, the values, the nodes freed, CreateSymbolicUserFunction(optimize) (#3085)
        'symbolicDeepRecordingTest.py':41.235299378685376, #new 2026-10-25: a recording of 200000 operations recorded, measured and deleted, Evaluate and Diff refused above 10000, a deep symbolic user function, SetValue refused while recording (#3090)
        'symbolicUserFunctionThreadsTest.py':860.0074721246586, #new 2026-10-25: symbolic user functions and user bodies in the threads, user functions set during the simulation, a Python postNewtonStepUserFunction, 4 threads against 1 thread (#2978, #3095)
        'symbolicExportTest.py':11450.057870734236, #new 2026-10-25: GetFlatProgramData, GetFlatProgram and ToString in the formats Python, symbolic, numpy and sympy against the recordings (#3087, #3088)
        'symbolicFunctionTest.py':0, #new 2026-10-29: VariableSet as scope of named Reals, Vectors and Matrices, esym.Function of declared inputs: Evaluate, EvaluateJacobian, numpy code, esym.variables, the refusals (#3149)
        'symbolicStatisticsTest.py':0, #new 2026-10-28: esym.GetStatistics and GetStatistics() of expressions and recordings, the counts by hand, a tree of 2^61-1 nodes, Optimize, flatOperations (#3142)
        'symbolicSystemTest.py':3, #new 2026-10-26: SymbolicSystem, 3 kinds of user bodies and a generic ODE2, mass matrix, forces and residual equal to the solver (#3110)
        'symbolicExplicitSolverTest.py':1, #new 2026-10-26: SolveExplicit, explicit Euler, RK44 and velocity Verlet on a SymbolicSystem equal to SolveDynamic, NumpySystem (#3112)
        'symbolicGeneralizedAlphaTest.py':1, #new 2026-10-27: SolveGeneralizedAlpha on a stiff chain of recorded user items against SolveDynamic, generalized-alpha, Newmark, modified Newton (#3126)
        'symbolicMassMatrixDerivativeTest.py':1, #new 2026-11-02: Newton with and without d(M q_tt)/dq on rigid bodies on Tait-Bryan angles, 417 / 614 iterations (#3228)
        'symbolicRigidBodyInertiaTest.py':0, #new 2026-11-02: RigidBodyInertia of expressions, the symbolic inertia of a user rigid body in SymbolicSystem, its derivatives by the parameters (#3159)
        'symbolicParameterJacobianTest.py':0, #new 2026-11-03: the parameters as an input of SymbolicSystem, SetParameterValues without a rebuild, the derivatives by the parameters (#3159)
        'symbolicJointJacobianTest.py':0, #new 2026-11-03: JointJacobianUserFunction, the screw joint by its constraints, the difference of twists (#3235)
        'symbolicUserItemsCreateExamplesTest.py':0, #new 2026-11-03: the examples of the Create functions with the user items of UserItemCreator against the built-in items
        'symbolicVariableScopeTest.py':0, #new 2026-11-02: the scopes of the named symbolic variables, mbs.symbolicVariables and esym.variables, the refusals, Reset, the dictionary, the deprecation flag (#3208)
        'symbolicSystemEquationsTest.py':1, #new 2026-10-28: SymbolicSystem.Equations and GetFlatProgram, the equations of a generic ODE2 system and of a user rigid body with a mass point, connectors and loads as exudyn.symbolic and sympy expressions equal to the system (#3130)
        'symbolicOnePassJacobianTest.py':1, #new 2026-10-28: EvaluateJacobian in one pass over the flat program, every operation with a rule, against the tree and central differences (#3116)
        'symbolicSystemJointsTest.py':1, #new 2026-10-28: SymbolicSystem with the ObjectJointUser of UserItemCreator: constraint equations, reaction forces against central differences, SolveGeneralizedAlpha equal to SolveDynamic (#3141)
        'symbolicSystemODE1Test.py':0, #new 2026-10-28: ObjectGenericODE1 with recorded rhsUserFunction and LoadCoordinate on ODE1 coordinates in SymbolicSystem, ODE1RightHandSide equal to the solver, ODE1Jacobian, SolveGeneralizedAlpha and SolveExplicit equal to SolveDynamic (#3144)
        'symbolicSystemGenericDAETest.py':3.951499319815927, #2026-11-06: the ODE1 coordinates start from their derivatives at the initial state (#3258), before 3.952459921895505; new 2026-11-01: ObjectGenericDAE in SymbolicSystem, SolveGeneralizedAlpha against SolveDynamic, the exact SystemJacobian, the export (#3190)
        'genericDAEUserFunctionsTest.py':8.59069847555063, #new 2026-11-01: massMatrixUserFunction, constraintUserFunction and jacobianUserFunction of ObjectGenericDAE, Python and recorded, against built-in items and SymbolicSystem (#3191)
        'symbolicLookupTableTest.py':11.007450360798327, #2026-11-01: IfThenElse of the utilities (#3203), before 8.007450360798327; new 2026-11-01: esym.LookupTable against numpy.interp, its derivatives, Optimize, the export, a spring by its characteristic curve, SampleTime and Noise (#3192)
        'symbolicScalarExportTest.py':0, #new 2026-11-15: the scalar form of codeExport, Scalarize and WriteScalarProgram in C++ and scalar Python, against recordings and the equations of SymbolicSystem, the pattern of a matrix (#3523)
        'symbolicSystemExportTest.py':0, #new 2026-11-15: SymbolicSystem.Export as numpy and C++, CompileExport, CompiledSystem in SolveExplicit against the SymbolicSystem, a parameter, the driver (#3520)
        'inactiveBodiesTest.py':8.61996198, #new 2026-11-16: activeBody of ObjectRigidBody and ObjectMassPoint, inactive bodies skipped in the mass matrix, implicit and explicit, the system energy, activated by SetObjectParameter (#3527)
        'materialItemsTest.py':14, #2026-11-27: DeleteMaterial refuses a material in use (#3767), before 13; new 2026-11-16: materials as items, AddMaterial, GetMaterial, ModifyMaterial, SetMaterialParameter, DeleteMaterial, pickle, the classes of itemInterface, 13 refused calls (#3522)
        'beamSectionFromMaterialTest.py':-2.1361461771360872, #new 2026-11-26: BeamSectionFromMaterial of a rectangle, circle and tube, PlateSectionFromMaterial, a cantilever on a steel tube (#3740)
        'beamSectionGeneratorsTest.py':-1.4195194819222083, #new 2026-11-25: beamSection of the beam generators, plateSection of ShellMesh, three cantilevers (#3739)
        'beamSectionDataTest.py':-1.488083200153354, #2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before -1.4880832001536726; new 2026-11-25: sectionData of the cables, the 2D beams and the thin plate, the refused combinations, a cable cantilever on a section (#3737)
        'beamSectionClassesTest.py':-0.16604062028033326, #new 2026-11-25: BeamSection, BeamSectionGeometry and PlateSection with keyword arguments, dict, pickle, copy, repr; a cantilever on the section (#3736)
        'beamSectionTubeTest.py':432, #new 2026-11-25: Tube and Circular sections of BeamSectionGeometry drawn, the triangles and radii of the graphics data (#3735)
        'coordinateVectorNumericalJacobianTest.py':0.7921083921832326, #new 2026-11-29: CoordinateVectorConstraint without jacobianUserFunction (central differences) and with sparse triplets, against the analytic Jacobian (#3803)
        'coordinateSpringDamperExtLimitStopStepTest.py':2.5393952763347305, #2026-12-04: the limit stops push and never pull (#3873), before 2.5393927868327086; new 2026-11-29: the recommended step size of the limit stops, an elastic impact against a stiff stop with and without it (#1415)
        'coordinateSpringDamperExtBacklashTest.py':1.0767359517408681, #new 2026-12-04: the backlash of CoordinateSpringDamperExt, the force law across the play, the play about a ramped offset, limit stops and backlash in one connector (#3872)
        'coordinateSpringDamperExtBacklashOscillationTest.py':2.9986096577798262, #new 2026-12-04: a free play, the period 2*b/v0 + 2*pi*sqrt(m/k) with and without the recommended step size (#3872)
        'coordinateSpringDamperExtBacklashGearTest.py':2.006302580621046, #new 2026-12-04: a gear stage with backlash by factor0 = 1/n and a load with stick-slip friction, the hysteresis and the lost motion (#3872)
        'coordinateSpringDamperExtStopsNoPullTest.py':4.005042456633939, #new 2026-12-04: a damped limit stop and a damped flank release at zero force, the rebound velocity against the Kelvin-Voigt contact (#3873)
        'coordinateSpringDamperExtPostNewtonUserFunctionTest.py':6.762964784563945, #new 2026-12-04: custom limit stops by springForceUserFunction and postNewtonStepUserFunction, Python and symbolic, against the built-in ones (#3874)
        'coordinateSpringDamperExtImpactModelTest.py':12.027286825237871, #new 2026-12-04: the impact models of the limit stops and the flanks, the rebound velocity ratio is the restitution coefficient (#3876)
        'createJointAxisFeaturesTest.py':16.7808613651628, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 16.7814048638858; 2026-12-05: a viscous friction alone acts as damping, checked against the damping (#3897), before 18.718413210981804; 2026-12-05: four refusals more, of limits, backlash and dry friction without contact stiffness and of a viscous friction alone (RG9 cleanup), before 14.718413210981803; new 2026-12-04: JointAxisFeatures in CreateRevoluteJoint, CreatePrismaticJoint and CreateGenericJoint against the hand-built items, the refusals (#3877); 2026-12-04: a limit on one side, the universal joint, AddJointAxisFeatures (#3886)
        'jointAxisFeaturesMarkersTest.py':1.797529727802178, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 1.7975239395584628; 2026-12-09: the SuperLU factorization of exudyn.FEM ordered by the minimum degree of A^T + A (#3998), before 1.797523939641772; 2026-12-05: the relative coordinate markers of a kinematic tree (#3901), before 1.5995617822174464; 2026-12-05: a disc over two turns, the joint coordinate and RotationVector of the joint (#3903), before 1.5484633572393685; new 2026-12-04: JointAxisFeatures of joints given by rigid markers, MarkerRelativeRotationCoordinate and MarkerRelativeTranslationCoordinate, on a reduced flexible rotor (#3887)
        'interfaceNodesOnLineTest.py':9.019587434407653, #new 2026-11-29: interface nodes on a line or one node refused by RBE2, RBE3 and MarkerSuperElementRigid, a block hinged on an edge (#3793)
        'interfaceSharedNodesTest.py':2.993167131169858, #new 2026-11-29: RBE3 interfaces that share nodes, the constraints of the static modes, the reduced body against the full mesh; RBE2 refuses them (#3793)
        'interfaceJointFFRFTest.py':22.62705069654294, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 22.627050714327726; 2026-12-07: the stress modes in C++, summed in another order (#3939); 2026-11-29: shorter (#3798), before 22.716333145459025; 2026-11-26: the von Mises stresses of both halves against the one body (#3748), before 10.6895396894277; 2026-11-26: the spring-damper as a layer (#3743), before 10.689601217578726; new 2026-11-26: ObjectJointInterface on the C profile against the one body, the stiff spring-damper, the solid half, a rigid end (#3742)
        'interfaceLayerTest.py':6.062777050633902, #new 2026-11-26: the layer of ObjectConnectorInterfaceSpringDamper against the resultant formulas, a bilinear user law, the nodes as points, InterfaceQuadrature (#3743, #3744)
        'interfaceSpringDamperFFRFTest.py':8.472291579244237, #2026-11-29: shorter (#3798) and the Newton round-off level (#3792), before 8.539792058532857; 2026-11-26: the spring-damper a stiff layer at the nodes of the cut instead of penalties on poses and amplitudes (#3743), before 8.541129890422601; 2026-11-25: the reduced half tied to the solid half (#3734), before 6.531742818785108; new 2026-11-25: two ObjectFFRFreducedOrder tied by ObjectConnectorInterfaceSpringDamper on MarkerSuperElementInterface, a C profile against the one reduced body and the nonlinear ObjectSolidFEM, static and dynamic, its own tolerance 1e-8 (#3733)
        'interfaceElementsTorsionTest.py':5.337311406690143, #2026-11-29: scipy 1.18.1 in the reference environment (#3802), before 5.337311409733212; 2026-11-29: shorter (#3798), before 5.432865943164909; new 2026-11-25: FlexibleIE and PolynomialIE on a C profile cut in two reduced bodies under torsion, its own tolerance 1e-8 (1e-9 before #3802) (#3732)
        'FEMmaterialArgumentsTest.py':2.9763477278706207, #2026-12-14: also the nonlinear object of second order elements, the deprecated unknown keyword arguments and GetNodesOfNGsolveBoundary (#4158), the same value; 2026-11-29: the eigenfrequencies of a block mesh, those of NGsolve checked against them within 20 percent (#3784), before 3.120233931239209; 2026-11-29: shorter (#3798), before 2.119092619221438; new 2026-11-25: the material items in ImportMeshFromNGsolve, the postprocessing modes and CreateNonlinearFEMObjectGenericODE2NGsolve against the old arguments (#3731)
        'solidFEMInterfaceWeightsTest.py':1.00208162836355, #new 2026-11-25: the weights of Tet10 interfaces from the 6-node triangles, block mesh and NGsolve, a cantilever under an RBE3 moment (#3730)
        'solidFEMMassStiffnessTest.py':1.9044362627442486, #2026-11-29: the eigenfrequencies of block meshes, NGsolve only where installed (#3784), before 0.7017871358408011; 2026-11-29: shorter (#3798), before 0.6395952648805404; new 2026-11-25: FEMinterface.ComputeMassAndStiffnessMatrices against NGsolve, Tet4 and Tet10 of two materials, eigenfrequencies and HCB modes (#3729)
        'NGsolveBackendTest.py':3.763503655505989, #new 2026-12-09: backend='native' and 'ngsolve' of ComputeEigenmodes, ComputeHurtyCraigBamptonModes and ComputePostProcessingModes on the same meshes, the ...NGsolve functions as the backend (#3988)
        'geometryTest.py':0.8279481970429889, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.8279482049889354; changed 2026-12-19 by 8e-14 with the shapes in millimeters (#4289); new 2026-12-19: exudyn.geometry on netgen.occ - generated parts, queries, STEP and dict, tessellation, a link as a pendulum on the axis of a named bore (#4279, #4280, #4281, #4282)
        'geometryContactPairsTest.py':52.78240746107115, #changed 2026-12-19 by 5e-15 with the shapes in millimeters (#4289); new 2026-12-19: exudyn.geometry - Assembly, ContactPairs (planar, cylindrical with and without clearance, spherical, conical, shared), Selection.Query of every entity, the script of FaceRoles run on a copy (#4284, #4285)
        'geometryMultibodyTest.py':0.31437942657829643, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.3143794446563318; new 2026-12-19: exudyn.geometry - CreateMultibodyModel of an assembly: bodies of tied parts, ground, one revolute joint of two bearings, spherical joint, densities per part, a double pendulum swinging (#4288)
        'geometryModelDescriptionTest.py':-0.33311501425801504, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before -0.33311501433466634; new 2026-12-20: exudyn.geometry - ModelDescription of an assembly: parts, faces and couplings as JSON and script lines, the model built from it, the scene of the viewer (#4302)
        'geometryFlexibleBodiesTest.py':-0.2718111497725009, #new 2026-12-20: FEMmodel.MeshFromGeometry with the named faces as sets; CreateMultibodyModel with the body types ffrf and fem: cantilevers against the beam theory, a pendulum of a reduced and a finite element body against the rigid one (#4303)
        'sparseFactorizationTest.py':3.721307528200534, #new 2026-12-09: exudyn.solver.SparseFactorization by PARDISO (types 2, -2, 11, the inertia of K - sigma M) and backend='pardiso' of ComputeEigenmodes and ComputeHurtyCraigBamptonModes against scipy; the same with and without MKL (#3998)
        'NGsolveTetrahedraImportTest.py':0, #2026-12-18: the same mesh imported twice (#4267); new 2026-11-16: ImportMeshFromNGsolve stores Tet4/Tet10 in the C3D4/C3D10 order, element sets per material, failed checks (#3528)
        'solidTetrahedronTest.py':0, #new 2026-11-16: ObjectSolidTetrahedron TET4/TET10, patch test, Jacobians, mass, view, free and falling cube; failed checks (#3453)
        'solidElementHex8Test.py':0.10748986556621139, #new 2026-12-08: ObjectSolidElement HEX8, patch test on distorted elements, rigid rotation, Jacobians, mass, history refused; failed checks plus the bending eigenfrequency against TET4 and TET10
        'solidElementHex20Test.py':0.1004801018923741, #2026-12-09: the default rule of HEX20 is 2 x 2 x 2, the result the bending eigenfrequency with enforceFullIntegration, unchanged (#3982); new 2026-12-09: ObjectSolidElement HEX20, patch test on distorted straight-edged elements with 27 and 8 points, rigid rotation, Jacobians, the mass of an affine element, zero-energy modes; failed checks plus the bending eigenfrequency of CreateBlockMesh against TET10
        'solidElementWedgeTest.py':0.20808458612671016, #2026-12-09: WEDGE6 with the full rule of 3 x 2 points by default, the reduced rules (#3973); new 2026-12-09: ObjectSolidElement WEDGE6 and WEDGE15, patch test on distorted straight-edged elements with both rules, rigid rotation, Jacobians, the mass of an affine element, zero-energy modes, the initial stress of 2 points; failed checks plus the bending eigenfrequencies of CreateBlockMesh against TET10 and HEX8
        'solidElementPyramidTest.py':0.11175168062800392, #new 2026-12-09: ObjectSolidElement PYRAMID5, patch test on distorted cells of six pyramids with 8 and 27 points and with HEX8, the stress at the apex, rigid rotation, Jacobians, the mass of an affine element, zero-energy modes; failed checks plus the bending eigenfrequency of CreateBlockMesh against TET10, HEX8 and TET4
        'solidElementReducedIntegrationTest.py':0.10035560482774643, #2026-12-09: enforceFullIntegration instead of reducedIntegration, the default rule of HEX20 its reduced rule, result unchanged (#3982); new 2026-12-09: ObjectSolidElement, the default, full and reduced rules of each type, their zero-energy modes, the refusal of enforceFullIntegration with numberOfIntegrationPoints; failed checks plus the bending eigenfrequency of HEX20 with the default rule (#3973)
        'solidElementOutputsTest.py':29.457943501726792, #new 2026-12-09: ObjectSolidElement, every output for each type and rule against the homogeneous deformation, the initial stress as a field, MeshNodalOutputs per type against the elements, history and StrainPlasticLocal refused (#3975)
        'femModelElementTypesTest.py':0.005060184827540782, #2026-12-14: renamed from femSolidElementTypesTest.py (#4175), result unchanged; new 2026-12-09: a FEMmodel of HEX8, WEDGE6 and PYRAMID5 merged, the elements and faces per type, the matrices, the patch test across the types, the postprocessing modes, CreateSolidFEM as one ObjectSolidFEM of the types (2026-12-12, #4086, result unchanged), the surface sets of HEX20; failed checks plus the static tip deflection (#3984)
        'solidFEMElementTypesTest.py':0.0942242356677523, #new 2026-12-11: ObjectSolidFEM of Hex8, Hex20, Wedge6, Wedge15 and Pyramid5 against one ObjectSolidElement per element: static, dynamic, matrices, energies, outputs, threads, the drawn faces, the refusals; failed checks minus the static tip deflection of Hex20 (#4068)
        'solidFEMMixedMeshTest.py':0.039894472287050814, #new 2026-12-11: one ObjectSolidFEM of a mesh of several types (rows padded with -1) - Hex8+Wedge6+Pyramid5+Tet4 and Hex20+Wedge15+Tet10 with an initial stress, Tet4 plastic - against one ObjectSolidElement or ObjectSolidTetrahedron per element: matrices, static, dynamic, energies, outputs at the points and nodes, threads, the drawn faces, the refusals; failed checks minus the static tip deflection (#4075)
        'solidFEMMixedMeshDataTest.py':0.34999999999999903, #new 2026-12-12: the data per element type of one ObjectSolidFEM of seven types (separate blocks) against one ObjectSolidFEM per type - the initial stress, the outputs at the points and the nodes, the data nodes of plastic tetrahedra, the heat equation with convection faces of each type: identical; the steady conduction through bars of Hex8+Wedge6+Pyramid5 and Hex20+Wedge15 against the linear profile; failed checks plus 1e-3 times the temperature in the middle (#4080)
        'solidFEMMixedMeshCreateTest.py':-0.003400456522417772, #new 2026-12-12: CreateSolidFEM of a mesh of several types as one ObjectSolidFEM (GetSolidElements(padded=True), the node numbers of the FEMmodel) - Tet4+Hex8+Wedge6+Pyramid5 and Tet10+Hex20+Wedge15, plastic tetrahedra, an initial stress - against one ObjectSolidFEM per type: displacements, history, stresses at the points; CreateSolidElementsFromFEM, views of each type; the refusals; failed checks plus the static tip deflection (#4086)
        'solidFEMMixedMeshSolversTest.py':-0.4317479919836306, #new 2026-12-12: a mesh of several types (Hex8+Wedge6+Pyramid5+Tet4, Hex20+Wedge15+Tet10) as one ObjectSolidFEM of CreateSolidFEM against one per type on shared nodes - static, generalized-alpha, RK44 with the lumped mass and its inverse per body (refused for the objects per type), DOPRI5 against the trapezoidal rule, the lumped mass, the deflection against the same cells of one type; failed checks plus the static tip deflection (#4062)
        'femEnrichedBasisTest.py':0.8495726710101492, #new 2026-12-12: the enriched basis of a geometrically nonlinear reduced body (ComputeModalDerivatives, ComputeNonlinearSnapshots, EnrichBasis): a TET10 cantilever at large deflection with the full force projected, the errors of the linear basis, with the modal derivatives and with the snapshots against the full mesh, the columns mass-orthonormal and the existing ones unchanged, the derivatives symmetric and against static solutions, a turned interface, a free body by inertia relief (#4087)
        'femReducedSolidForcesTest.py':0.04483547204163282, #new 2026-12-12: ObjectReducedSolidForces by CreateFFRFReducedOrderObject(hyperReduction=True), stiffnessMatrixReduced zero: a TET10 cantilever, the force against the Python prototype of TrainECSW, the analytic Jacobian against the numerical one, the free vibration against ObjectSolidFEM and the prototype in a forceUserFunction, the energy of the undamped vibration, Neo-Hooke static against the full mesh; failed checks plus the errors of the vibration and the static tip (#4104)
        'femHyperReducedForceTest.py':0.052353245946507206, #2026-12-14: the free vibration removed, femReducedSolidForcesTest runs it with the item and the prototype (#4199), before 0.07761053471575599; new 2026-12-12: the hyper-reduced elastic force (TrainECSW, ProjectedElementForces of the sampled elements, ComputeReducedSVKTensors): a TET10 cantilever at large deflection, the sampled force against the Galerkin force and the full mesh on loads apart from the training, the sampled elements against the tolerance, streamed in blocks, the linear frequencies, the SVK tensors, the free vibration through a forceUserFunction against ObjectSolidFEM (#4089)
        'femMixedMeshImportTest.py':1.0472154590206042, #new 2026-12-10: a block of HEX8, WEDGE6 and PYRAMID5 imported from Abaqus and gmsh, the patch test across the types, the eigenfrequencies and the static deflection against the HEX8 mesh of the same cells and HEX20, their convergence; failed checks plus the tip deflection in mm (#4035)
        'femGeometricStiffeningTest.py':2.2358814983606687, #new 2026-12-10: the unit inertia loads, the geometric stiffening matrices of a clamped HEX20 blade (Southwell against Euler-Bernoulli and the full mesh) and of a free rotor with the inertia-relief mode of its stretch (the umbrella mode) (#4029)
        'femReducedCampbellTest.py':2.5546085091386814, #new 2026-12-11: the Campbell diagram of a reduced free rotor with and without geometric stiffening (ComputeCampbellDiagram with reduced, geometricStiffening) against the full mesh and the full mesh prestressed at its centrifugal state, zero matrices, in the turning frame against the linearized ObjectFFRFreducedOrder, the refusals (#4044)
        'femParametricStiffeningTest.py':26.834018666661382, #new 2026-12-11: the reduced stiffness of a large centrifugal prestress fitted over the speed (ComputeParametricStiffeningMatrices): the static state against FrameMotion, the Campbell diagram of a soft blade (global basis of the speeds) against the prestressed full mesh where the linear stiffening is 18 percent low, a small prestress, the secant of one speed, the fit in ObjectFFRFreducedOrder by a forceUserFunction, a free rotor with inertia relief (#4053); 2026-12-11: the fit by the parameters of ObjectFFRFreducedOrder against the forceUserFunction, the value unchanged (#4054)
        'ffrfParametricStiffeningRotorTest.py':0.01158988684237977, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.011589886842304664; 2026-12-15: 11 modes of the bladed rotor instead of 10, which cut through a pair of equal eigenfrequencies (#4220), before 0.011587894915589314; 2026-12-12: the disk rotor with modes of the other sign gives the same motion (#4083), the value unchanged; new 2026-12-11: the parametric stiffening of ObjectFFRFreducedOrder on an unbalanced disk rotor and a soft bladed rotor on spring bearings: the frame or the mesh tilted against the rotors along z, the parameters against a forceUserFunction, the Jacobian against the numerical one (#4054)
        'ffrfSpinUpSolidTest.py':0.04468633272185565, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.04468632238591847; 2026-12-13: the hyper-reduced body with the default Newton tolerance (#4151), before 0.04468632246224804; 2026-12-12: the reduced body with ObjectReducedSolidForces against the full mesh added to the result (#4104), before 0.039847367485296895; new 2026-12-11: the spin-up beam of Kane et al. as ObjectFFRFreducedOrder with geometricStiffnessMatrices against ObjectSolidFEM of the same TET10 mesh with LoadDistributed FrameMotion in the frame of the hub and against ObjectBeamGeometricallyExact2D; the linear reduced body diverges (#4041)
        'ffrfHyperReducedLinkTest.py':0.06473314234541987, #2026-12-13: the elements of the hyper-reduction that tie by the symmetry of the mesh taken in a fixed order, not by round-off (#4161); before 0.0672166414519975; new 2026-12-13: a hyper-reduced link (ObjectReducedSolidForces, BestFit interfaces) between two joints, bent by 1 rad and twisted by 0.5 rad, against ObjectSolidFEM with the same joints: the errors of the end position and of the joint torque; the markers in Alternative mode ten times worse (#4105)
        'ffrfRotorTwoDisksTest.py':0.605799631077846, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.6058117811132706; 2026-12-13: the strain of the solids from the displacement gradient (#4151): the offsets of the stiffening move by 3e-11, near the critical speed, before 0.6058117809940925; 2026-12-12: the modes with a deterministic sign (#4079), round-off, before 0.6058117809942124; new 2026-12-11: the two-disk rotor of Holzinger et al. (2026), the steady whirl of ObjectFFRFreducedOrder with the secant stiffening against the full mesh, ObjectSolidFEM with FrameMotion in the turning frame, near the critical speed (#4041)
        'femPrestressedStiffnessTest.py':548.6376619260781, #new 2026-12-10: the tangent stiffness at a prestressed state (ComputeMassAndStiffnessMatrices with prestressState): the static state of a TET10 and a HEX20 cantilever against the system Jacobian, zero prestress the linear matrices, the bending frequency of a simply supported plate raised by a membrane tension against Kirchhoff (#4036)
        'femMeshEvaluatorTest.py':0.05979229538738752, #new 2026-12-11: the MeshEvaluator of the element formulas without a system for all element types: forces, tangent and its directional derivative against differences and the temporary system, the geometric stiffness of a given stress, the projected element forces, a Newton solve against the static solver (#4052)
        'ffrfGeometricStiffeningTest.py':3.2008301563978367, #new 2026-12-10: the stiffening of a reduced body through a forceUserFunction: the spin-up beam against ObjectBeamGeometricallyExact2D, the rotating beam against Hodges and Rutkowski, the rotor on bearings (#4032); 2026-12-10: by geometricStiffnessMatrices of the object, the forceUserFunction to 1e-12, the basis independence and the Jacobian, result unchanged (#4034)
        'femMeshDrawingTest.py':883, #2026-12-11: the solid elements of a HEX8 and a HEX20 block are one ObjectSolidFEM, which draws the faces of the surface only (#4068), before 1171; new 2026-12-10: the faces of HEX8 and HEX20 meshes drawn as a reduced body and as solid elements, the quadrilaterals as two triangles with the diagonal hidden, HEX20 curved, TET10 as before, a triangleMesh of HEX20 and TET10 rows padded with -1, the rows refused (#4014)
        'solidDeformationScaleTest.py':0.103125, #new 2026-12-11: bodies.deformationScaleFactor for ObjectSolidElement HEX20, ObjectSolidFEM TET10 and ObjectSolidTetrahedron TET4, the drawn points with the scale 0, 1 and 10, the contour colors unscaled; failed checks plus the drawn displacement of HEX20 with the scale 10 (#4037)
        'femCheckMeshTest.py':4.8080604124904465, #new 2026-12-09: FEMmodel.CheckMesh on meshes broken on purpose, inverted and degenerate elements of all seven types, unused and duplicate nodes, connected components and ties; failed checks plus the smallest scaled Jacobians of the block meshes (#3996)
        'femScaleGeometryTest.py':0.9386566747459575, #new 2026-12-09: FEMmodel.ScaleGeometry, a block in mm scaled to m against the block in m, the matrices of mm-t-s converted with keepMatrices, the refusals; failed checks plus the first eigenfrequency in kHz (#3997)
        'femRotorMeshTest.py':0.7692757965563213, #2026-12-10: its own tolerance 1e-10, the eigensolver of scipy moves it by 5e-12 between runs; new 2026-12-09: FEMmodel.CreateCylinderMesh and CreateRotorMesh, cylinders, tubes and a stepped rotor of Hex8, Hex20, Tet4 and Tet10, CheckMesh, the masses against the polygons and circles, the sets, the bending eigenfrequencies against a Timoshenko beam, the bearing seats as RBE3 interfaces; failed checks plus the first bending eigenfrequencies of the shaft, the rotor and the reduced rotor in kHz (#4000)
        'ffrfRotorCampbellTest.py':4.47194313747759, #new 2026-12-10: the reduced FFRF rotor of CreateRotorMesh on bearings, its Campbell diagram in the rotating frame mapped by the circumferential harmonics against the full mesh and a Timoshenko beam, the critical speed, orthotropic bearings at standstill, the umbrella mode of the disk without stress stiffening (#4008); 2026-12-11: the reduced diagram by ComputeCampbellDiagram(rotatingFrameBody=...), result unchanged (#4009)
        'femSurfaceLoadTest.py':1.9160956880376752, #new 2026-12-10: FEMmodel.GetSurfaceLoadVector, pressure and traction on the faces of all seven types, the resultants and moments, the weights of the 6- and 8-node faces, the curved faces of cylinders, a cantilever of Hex20 against Timoshenko and the pressure of Tet10 against LoadSurfacePressure; failed checks plus the tip deflection in mm (#4006)
        'femQuadraticElementsTest.py':1.6081704054007406, #new 2026-12-10: FEMmodel.ConvertToQuadraticElements, blocks of Tet4, Hex8, Wedge6 and rotors of Tet4, Hex8 converted against the meshes of Tet10, Hex20, Wedge15 (nodes, elements, sets, eigenfrequencies), mixed meshes, the refusals; failed checks plus the first eigenfrequency of the converted Hex8 rotor in kHz (#4007)
        'femConvertToTetrahedraTest.py':-0.6735576582883812, #new 2026-12-13: FEMmodel.ConvertToTetrahedra, sheared blocks of Hex8, Wedge6, Pyramid5, Hex20, Wedge15 (volume, mass, conformity, sets), mixed bars of two materials against the original mesh and Tet4 blocks, J2 plasticity on converted cubes, the centroid split, the refusals; failed checks plus the tip deflection of the converted quadratic bar (#4168)
        'solidFEMTest.py':0, #new 2026-11-16: ObjectSolidFEM on the Abaqus blocks: against single elements, Abaqus matrices, threads, gravity, view, explicit; failed checks (#3531)
        'solidThermalExpansionTest.py':0, #new 2026-11-16: LawThermalExpansion and the nodal temperatures of the solid tetrahedra: free and clamped cube, bent bar, Jacobians; failed checks (#3533)
        'solidFEMMaterialsTest.py':0.3724042660988388, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.3724042660987423; new 2026-12-10: ObjectSolidFEM of two materials against one object per material, plastic history in one, nodal stresses per material, MeshNodalOutputs, heat conduction, DeleteMaterial, refusals (#4028)
        'solidFEMFrameMotionTest.py':0.07140485677756964, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.07140476744410536; 2026-12-13: the strain of the solids from the displacement gradient (#4151): the Southwell coefficient of the static state, converged to the Newton tolerance, moves by 1.5e-9, before 0.07140476886588938; new 2026-12-10: LoadDistributed FrameMotion on ObjectSolidFEM: the derivatives against differences, a thin rotating disk against the plane-stress solution, the Southwell coefficient of a rotating cantilever against Hodges and Rutkowski with the gyroscopic eigenvalues, the spin-up beam in the rotating frame against ObjectBeamGeometricallyExact2D (#4033)
        'solidFEMRotorTurningFrameTest.py':0.4432648979744354, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.44336051208466426; 2026-12-13: the strain of the solids from the displacement gradient (#4151), round-off, before 0.44336051208423477; new 2026-12-13: a mass point on a spring fixed in space and a rotor of ObjectSolidFEM in the turning frame with LoadDistributed FrameMotion against the analytic solution and the rotor turning in the fixed frame; the angle held by a single node grows, by two opposite nodes not (#4076)
        'solidHeatEquationTest.py':0, #new 2026-12-05: the heat equation of ObjectSolidFEM: transient and steady conduction, heat source, convection, thermal expansion by the computed temperature, Jacobians, threads; failed checks (#3916)
        'staticSolverODE1Test.py':9.828181818181818, #new 2026-12-05: SolveStatic with ODE1 coordinates held at their initial values and solved for the steady state, next to an ODE2 spring (#3917)
        'hurtyCraigBamptonModesTest.py':0, #new 2026-12-05: ComputeHurtyCraigBamptonModes with noStaticModes against the fixed-boundary eigenvalues; fem.interfaces saved and loaded in NPZ, PKL, HDF5; failed checks (#3913, #3914)
        'bifurcationDiagramTest.py':0, #new 2026-12-05: BifurcationDiagram of the Duffing oscillator - period doubling into chaos in the stroboscopic section, maxima, crossings, carryState; failed checks (#3918)
        'lyapunovExponentTest.py':0, #new 2026-12-05: LargestLyapunovExponent of the Lorenz system, a damped oscillator, a constrained double pendulum (the neighbour on the constraints, TrapezoidalGGL); ZeroOneTestForChaos; failed checks (#3918)
        'harmonicBalanceTest.py':0, #new 2026-12-06: HarmonicBalance and ContinuationOfHarmonicBalance - the linear oscillator, the Duffing folds against shooting, a pendulum on a distance constraint against shooting in its angle, van der Pol with the frequency unknown; failed checks (#3918)
        'hopfBifurcationTest.py':0, #new 2026-12-06: Hopf points of ContinuationOfEquilibria with dynamicStability and FirstLyapunovCoefficient - Rayleigh-van der Pol super- and subcritical, a block on a belt with Stribeck friction, the cycles against shooting; failed checks (#3918)
        'periodicSolutionsTest.py':0, #new 2026-12-06: PeriodicSolution and ContinuationOfPeriodicSolutions by shooting - the van der Pol cycle (period, multiplier), the Duffing frequency response through two folds, the linear oscillator, period doubling of the Mathieu equation; failed checks (#3918)
        'continuationEquilibriaTest.py':0, #new 2026-12-05: ContinuationOfEquilibria - the von Mises truss through its limit points, the Euler load of a column as branch point, the imperfect column against the elastica; failed checks (#3918)
        'kinematicSolverMassPointTest.py':0, #new 2026-12-06: SolveKinematic, a mass point on a rod with a drive: positions, velocities, accelerations, rod and drive force against the analytic solution, with and without mass, two difference steps; failed checks (#1821)
        'kinematicSolverSliderCrankTest.py':0, #new 2026-12-06: SolveKinematic, a slider-crank in 3D with Euler parameters and Tait-Bryan angles, dense and sparse, against the closed form; the crank torque by a forward simulation; failed checks (#1821, #1822)
        'kinematicSolverCompliantTest.py':0, #new 2026-12-06: SolveKinematic with a flexible component: the quasi-static coordinate, its derivatives and the kineto-static drive force; a free coordinate refused; failed checks (#1821)
        'kinematicSolverRobotTest.py':0, #new 2026-12-06: SolveKinematic as inverse dynamics of the Puma 560 in redundant coordinates against Robot.InverseDynamics; failed checks (#1822)
        'markerAccelerationTest.py':0, #new 2026-12-07: Acceleration and AngularAcceleration of markers: rigid body markers against the body outputs for three rotation parametrizations, a 2D body in the kinematic solver against the analytic solution, a kinematic tree marker against differences; failed checks (#3922)
        'actuatorLoadsCraneTest.py':0, #new 2026-12-07: SolveKinematic with actuators and servo constraints: the cylinder force of a luffing crane against the moment balance, the payload joint against its inertia, ComputeActuatorLoads, a forward simulation; failed checks (#1822)
        'kinematicSolverTransmissionTest.py':0, #new 2026-12-07: SolveKinematic with drives: the transmission ratios of a slider-crank against the closed form, of a two-link arm against its Jacobian, of a GenericJoint drive; failed checks (#3924)
        'kinematicSolverRefusalsTest.py':0, #new 2026-12-06: SolveKinematic refuses redundant constraints and velocity-level constraints, stops at a dead point; the post-step function of the user kept; failed checks (#1821)
        'frictionBeltChaosTest.py':0, #new 2026-12-05: a LuGre friction oscillator on a belt with a symbolic right-hand side: period 1, 2 and chaos by BifurcationDiagram, LargestLyapunovExponent, ZeroOneTestForChaos; failed checks (#3918)
        'symbolicUserConnectorsTest.py':2.4259475317566124, #2026-11-29: shorter (#3798), before 6.340335689918898; 2026-11-01: also one rigid-body spring-damper of each formulation in one system (#3203), before 4.340335689918898; new 2026-11-01: CreateCartesianSpringDamper, CreateRigidBodySpringDamper, CreateCoordinateConstraint, CreateTorque of UserItemCreator against the built-in items and SymbolicSystem (#3193)
        'ode1LoadsJacobianTest.py':2.9190873782554334, #2026-11-06: the ODE1 coordinates start from their derivatives at the initial state (#3258), before 2.927867492140418; new 2026-11-02: the Jacobian of loads on ODE1 coordinates and of the ODE1 dependencies of loads, AddODE1LoadDependencies, fewer Newton iterations (#1548)
        'genericDAEDataTest.py':3.0016605544097006, #new 2026-11-01: data nodes and postNewtonStepUserFunction of ObjectGenericDAE, a held controller against a PreStepUserFunction (#3195)
        'symbolicSystemDataTest.py':5.237348361433805, #new 2026-11-01: SymbolicSystem with data coordinates and post-Newton steps, the discontinuous iteration of the Python solvers against SolveDynamic (#3196)
        'symbolicSparseMatrixProductTest.py':3.9947333613069547, #2026-11-29: shorter (#3798), before 5.994733361306955; new 2026-11-01: SparseMatrix against the dense product, its operations, the export, a recorded chain of springs (#3199)
        'symbolicSystemODE1AETest.py':1, #new 2026-10-28: ODE1 and algebraic coordinates in SymbolicSystemBase: a NumpySystem of three masses, a lag and a constraint against ObjectGenericODE2, ObjectGenericODE1 and ObjectConnectorCoordinate, SolveGeneralizedAlpha and SolveExplicit equal to SolveDynamic (#3134)
        'symbolicSystemParametersTest.py':0, #new 2026-10-29: named exudyn.symbolic.Real as parameters of user items: UserItemCreator keeps them, Equations() keeps m1 and k, the derivatives by them against central differences by SetParameterValues, the numpy code with them as arguments, a wrong value refused (#3152)
        'symbolicSystemVariablesTest.py':0, #new 2026-10-29: SystemVariables, the system variables as one VariableSet and the marker states as expressions of them, equal to the marker outputs of mbs, a Jacobian against central differences, Equations() in them (#3151)
        'symbolicSystemLoadsTest.py':1, #new 2026-10-27: the built-in loads in SymbolicSystem on point nodes, coordinates and a user rigid body, SolveExplicit equal to SolveDynamic, the Jacobian, the refusals (#3118)
        'symbolicUserJointsTest.py':1, #new 2026-10-28: UserItemCreator, revolute, prismatic and spherical joints and a distance constraint as ObjectJointUser, equal to the built-in joints, Python and recorded (#3140)
        'symbolicUserRigidBodiesTest.py':1, #new 2026-10-28: UserItemCreator, a chain of user rigid bodies with spring-dampers and torsional spring-dampers by the Create functions of mbs, equal to the built-in items, Python and recorded, RK44 and generalized-alpha (#3128); as SymbolicSystem, SolveExplicit and SolveGeneralizedAlpha equal to SolveDynamic, the Jacobian, the times (#3129)
        'symbolicJacobianExpressionsTest.py':1, #new 2026-10-29: esym.Jacobian, the derivative as new expressions, against EvaluateJacobian, the Hessian (#3163)
        'symbolicSystemItemJacobiansTest.py':1, #2026-10-29: against central differences and SolveDynamic, the chain rule removed (#3169); new 2026-10-29: the one-pass Jacobians of the connectors and joints of SymbolicSystem (#3166)
        'symbolicUserItemsDrawingTest.py':0, #new 2026-10-29: the connectors and joints of UserItemCreator drawn by the graphicsDataUserFunction of ObjectConnectorUser and ObjectJointUser, in GetGraphicsData, hidden with connectors.show = False, following the bodies (#3147, #3161)
        'symbolicUserTorsionalTurnsTest.py':-5.875971355804401, #2026-11-29: shorter (#3798), before 18.07629768112802; new 2026-11-02: CreateTorsionalSpringDamper of UserItemCreator with unlimitedRotations, the turns in a data node, against the built-in item and SymbolicSystem (#3218)
        'symbolicUserContactFrictionTest.py':8.713528251466258, #2026-11-29: shorter (#3798), before 8.713599747497733; new 2026-11-02: CreateSphereSphereContact of UserItemCreator with friction, a ball sliding until it rolls, against the built-in contact and SymbolicSystem (#3219)
        'symbolicSolversAdaptiveStepTest.py':6.282526878006822, #new 2026-11-02: SolveGeneralizedAlpha and SolveExplicit with the recommended step size of a contact, against SolveDynamic (#3220)
        'symbolicUserContactTest.py':8.412290123244567, #2026-11-29: shorter (#3798), before 8.784501778567048; 2026-11-02: the contacts on the connector interface with dv/dq (#3201); before 8.784501778454816; 2026-11-01: switched by a data node, both impact models, against built-in and SymbolicSystem (#3197), before 0.8675607974381709; new 2026-11-01: CreateSphereSphereContact of UserItemCreator against mbs.CreateSphereSphereContact, recorded, SymbolicSystem (#3187)
        'symbolicUserItemsTest.py':1, #new 2026-10-27: UserItemCreator, a chain of user mass points and spring-dampers by the Create functions of mbs, equal to the built-in items, recorded, SolveExplicit (#3125)
        'symbolicVectorDiffTest.py':1, #new 2026-10-26: Diff of symbolic vectors and matrices, EvaluateJacobian, cMath with symbolic arguments (#3115, #3114)
        'symbolicHTTest.py':0, #new 2026-11-01: kinematics.HT and Twist against exudyn.HT and exudyn.cUtilities, RelativeTwist and esym.Jacobian against central differences (#3174)
        'symbolicUtilitiesTest.py':7.024076141931356, #new 2026-10-23: exudyn.symbolics.kinematics with exudyn.symbolic, numpy, math and cMath against cUtilities (#3069)
        'userJointTest.py':28.40668457810784, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 28.4066845781105; 2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before 28.406684578106482; 2026-11-29: shorter (#3798), before 28.41174846637395; 2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 28.411748466347245; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 28.411748466345937; 2026-10-25: the screw over 2.5 turns, periodic, with its jacobianUserFunction, a missing Jacobian refused (#3100, #3101), before -1.8272301913592162; new 2026-10-24: ObjectJointUser, a screw joint against the analytic solution at index 3 and 2, a spherical joint against ObjectJointSpherical, the refusals (#2976)
        'userMarkerTest.py':-0.3569348679866761, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before -0.3569348653551045; 2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before -0.3569348653534026; new 2026-10-24: MarkerUser, the midpoint of two mass points and a rigid marker in a revolute joint against built-in markers, the refusals (#3065)
        'userConnectorContactTest.py':26.270769709822304, # 2026-11-18: the Jacobian update after a switch of a contact (#3574), before 26.270810078736748;2026-11-06: the sensors at the multiples of the write period within the reduced steps (#3286); before 26.270810078732666; new 2026-10-25: ObjectContactSphereSphere as ObjectConnectorUser with data node and postNewtonStepUserFunction, against the built-in contact, the refusals (#3102)
        'userConnectorTest.py':0.3942810317420553, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.3942810318185941; 2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 0.3942810318186798; new 2026-10-23: ObjectConnectorUser with ConnectorMarkers: a spring-damper, a rigid body, a ball on an ANCF cable, the refusals (#2975)
        'userGraphicsDataTest.py':5.65312, #new 2026-10-23: graphicsData of ObjectUserBody in local coordinates, mapped by the positionUserFunction, against ObjectRigidBody and on a bent user cable, Python and symbolic (#3064)
        'userMassIntegralTest.py':-5.698910955852505, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before -5.698910955889436; 2026-11-29: shorter (#3798), before -5.686955690889934; new 2026-10-23: MarkerBodyMass and LoadMassProportional on ObjectUserBody by its massIntegralUserFunction, a user ANCF cable and a mass point (#3063)
        'userOutputVariablesTest.py':2.0832023621123557, #new 2026-10-22: strain, potential energy and acceleration of ObjectUserBody by its outputVariableUserFunction, Python and symbolic (#3057)
        'userParametersTest.py':-0.1640216949061788, #new 2026-10-22: the parameters of ObjectUserBody, one symbolic recording for two parameter sets, ParameterLayout (#3056)
        'userTypesTest.py':2.0, #new 2026-10-12: the user types of OutputVariableType, NodeType, MarkerType, their names and aliases, ObjectUserBody.outputVariableUserFunction (#2989)
        'rotationMarkerDeprecationTest.py':-0.1340286192730491, #2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before -0.1340286194620787; new 2026-10-03: rotationMarker0/1 against localHT of the markers, the deprecation warning once per session (#2745, #2801)
        'contactFrictionCircleCable2DnoFrictionTest.py':0.805219428562081, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.8052196344904814; new 2026-10-05: no tangential force without a friction model, whatever the slip state (#1290); 1000 steps 2026-10-09 (#2912)
        'systemContainerLifetimeTest.py':-3.809999999999995, #new 2026-10-05: the MainSystem of AddSystem and GetSystem keeps its SystemContainer alive (#2851)
        'contactCurveCirclesFrictionTest.py':8.60000000020186, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 8.600000000000129; 2026-11-22: the analytic Jacobian, the default Newton tolerance (#3635), before 8.600000000000378; 2026-11-22: the point model, the friction torque on the circle, t = 0.2 (#3634), before 8.399999999953684; new 2026-10-07: friction and output variables of ObjectContactCurveCircles (#2867)
        'coordinateSpringDamperExtVelocityOffsetTest.py':0.6999999999999977, #new 2026-10-07: velocityOffset in the damper force (#2867)
        'fileHeaderThreadsTest.py':33,                                #new 2026-10-07: the threads in the version line of the file headers (#1450)
        'connectorFrameOutputsTest.py':26, #2026-10-06: SlidingCoordinate of JointSliding2D counted once (#2872), before 25; new 2026-10-06: the frame outputs of joints and connectors, HomogeneousTransformation(Local), Displacement, the 2D joints (#2870)
        'createLinearSpringDamperTest.py':2.9930635558130834, #new 2026-10-05: mbs.CreateLinearSpringDamper, static deflection in three ways and a dynamic run (#1953, #1954)
        'initialAccelerationsTest.py':-0.1433100745972907, #2026-11-06: a prescribed motion at position and velocity level and a rolling coin (#303, #574), before -5.348914688112718; 2026-11-06: a rigid body on a spherical joint with Euler parameters, a Lie group node and Rxyz (#3289), before -2.587; new 2026-10-05: the initial accelerations of the generalized-alpha method with a constraint and initial velocity (#2235)
        'genericODE2matrixFormatsTest.py':2.0892372406725492, #new 2026-10-05: ObjectGenericODE2 with dense and sparse matrices and solvers (#777)
        'restartFileTest.py':-2.931849, #2026-11-06: the composition of rotation vectors without the quantization of small angles (#3288); before -2.93185; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before -2.931759; 2026-11-02: the contacts on the connector interface with dv/dq (#3201); before -2.93176; 2026-10-06: the final state rounded to 6 digits, it differs on Linux in the 10th (#2874), before -2.9317602918648324; new 2026-10-05: a simulation continued from its restart file computes what the uninterrupted one computes, generalized-alpha and RK44 (#2850)
        'createItemNumbersTest.py':10.51570788490935, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 10.51570788491543; 2026-11-18: the Jacobian update after a switch of a contact (#3574), before 10.515707884914624;2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 10.51570788484358; new 2026-10-05: the Create functions take bodies, nodes or markers in itemNumbers, bodyNumbers deprecated (#2863)
        'implicitRungeKuttaSolversTest.py': 216.0, #2026-11-08: Radau5, the reference Radau5 with h/8 (#3318), before 206.0; new 2026-11-05: the C++ solvers TrapezoidalGGL, LobattoIIIA4, LobattoIIIC4GGL, Radau3: their orders and the automatic step size (#3261)
        'implicitRungeKuttaSmallStepTest.py': 8004, #new 2026-11-06: LobattoIIIA4 and Radau3 with steps 1e-5 and the Newton tolerance 1e-12 (#3307)
        'contactDistanceOutputTest.py':5.359115493374737, #2026-11-18: the torus 0.1 beside the path of the ball, out of the plane of the torus (#3595), before 5.272467570487764; new 2026-11-07: the output variable Distance of the sphere contacts, also when deactivated (#3319)
        'contactUserFunctionTest.py':2.785234085413002, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 2.7852343521116087; 2026-12-03: the slip regime of the friction below frictionProportionalZone proportional (#3841), before 2.785235811063086; 2026-11-25: a reduced step starts from the state of the start of the step (#3717), before 2.7852392407685875; 2026-11-18: the Jacobian update after a switch of a contact (#3574), before 2.785239240769;new 2026-11-07: the contactForceUserFunction of the sphere-cylinder and sphere-triangle contacts, Python and symbolic, against the built-in law (#3324)
        'convexDistanceTest.py':15.364213562373093, #2026-11-18: two checks of the resting shapes (#3578)
        'newtonRoundOffTest.py':7.00981, #new 2026-11-22: the Newton iteration accepted at the round-off level of its residual, a mass on stiff springs at 100 m, static and dynamic (#3643)
        'massPointNodesTest.py':177.223954, #new 2026-11-22: mass points on slope and rigid-body nodes, rigid bodies and beams refused on slope nodes (#3649)
        'markerBeamCurveTest.py':555.072625, #2026-11-23: (d) unequal elements, (e) the reference circle, (f) locked rotations; the end elements continued (#3654), before 549.027014; new 2026-11-23: MarkerBeamCurve: C2 at the element boundaries, Jacobians, ObjectJointCurve on a flexible cantilever against ObjectJointSliding, a closed ring (#3651)
        'contactSphereCurveTest.py':7.974473, #new 2026-11-23: ObjectContactSphereCurve, a ball at rest on an arc, sliding and rolling on two inclined rails through the segments, resting on a clamped ANCF cable (#3658)
        'contactCurveCurveTest.py':63.9019, #new 2026-11-23: ObjectContactCurveCurve, crossing rods, parallel rods, a rod sliding through segments, a cable on a tube, the blended contact (#3662)
        'ANCFBeam3NodeTest.py':14.656667, #new 2026-11-23: ObjectANCFBeam with 3 nodes, cantilever, slender cantilever, twist, gravity on a free element, eigenfrequency, rotary inertia of the section (#3663, #3664, #3665)
        'markerBeamCurveBeamsTest.py':41.604917, #2026-11-29: shorter (#3798), before 41.920368; new 2026-11-23: MarkerBeamCurve on ObjectANCFBeam (2, 3 nodes) and ObjectBeamGeometricallyExact, arc, Jacobians, a body with locked rotations on a twisted cantilever (#3666, #3667)
        'ANCFBeamReferenceStrainsTest.py':16.531369, #new 2026-11-23: ObjectANCFBeam with 2 and 3 nodes, a stress-free arc, a bimetal strip of reference curvature, reference axial strain and twist (#3668)
        'contactCurveCurveFrictionTest.py':10.169895, #new 2026-11-23: ObjectContactCurveCurve with friction at point and line contact, the impact model against ObjectContactSphereSphere, contactForceUserFunction; the user function of ObjectContactSphereCurve (#3669)
        'contactBeamImpactTest.py':8.70045, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 8.700463; 2026-11-29: shorter (#3798) and the Newton round-off level (#3792), before 8.700245; 2026-11-26: the numerical Jacobian of the tube contacts with the coordinates of their new segment (#3757), before 8.700244; 2026-11-25: fewer step reductions with the exact Jacobian of ObjectANCFBeam, steps halved (#3213), before 8.710623; new 2026-11-23: flexible beams (ObjectANCFBeam, ObjectBeamGeometricallyExact) hitting a rod and each other through ObjectContactCurveCurve, energy and momentum (#3671)
        'contactCircleCurveTest.py':13.333289, #new 2026-11-24: ObjectContactCircleCurve, a wheel at rest, a disc thrown along a tube rolling with 2/3 v0, the user function, a wheel on a flexible rail, a tilted wheel (#3674); 2026-11-25: the analytic Jacobian against the numerical one (#3698)
        'contactCurvePlanarBodiesTest.py':18.333246, #new 2026-12-16: the 3D curve contacts with planar bodies, a disc on ObjectANCFCable2D and ObjectBeamGeometricallyExact2D at rest and rolling, the geometry out of the plane refused (#4231)
        'contactCircleCable2DTest.py':1.999191631790054, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 1.999191631789848; new 2026-11-25: the frictionless and the friction circle-cable contact with an offset agree at rest (#3695)
        'contactCurveTriangleTest.py':0.01985441, #new 2026-11-24: ObjectContactCurveTriangle, a rigid rod at rest on a quad and sliding on a tilted triangle with friction, a flexible beam at rest on the floor (#3699)
        'markerBeamCurveElementShapeTest.py':10.47771844, #new 2026-11-24: MarkerBeamCurve with elementShape, the curve of the cable, ObjectANCFBeam and ObjectBeamGeometricallyExact elements, ObjectJointCurve on it as ObjectJointSliding (#3700)
        'materialSolidUserHistoryTest.py':-0.04893931, #2026-12-12: all 7 variables of HistoryLocal against the history of the elements, result unchanged (#4084); new 2026-11-24: the history of MaterialSolidUser, J2 plasticity against LawPlasticityJ2 and HistoryLocal against StrainPlasticLocal, a Maxwell branch with the step size of mbs.systemData.GetTime against LawViscoelasticMaxwell (#3690)
        'solidPiezoPatchTest.py':-0.02878976, #2026-11-29: shorter (#3798), before -0.02856059; new 2026-11-24: a PZT patch on a steel strip as MaterialSolidUser, the eigenstress of the voltage against initialStress and the bimetal beam theory, the charge density as history (#3692)
        'materialSolidUserPostNewtonTest.py':0.06298166, #2026-11-29: shorter (#3798), before 0.07442972; new 2026-11-24: the postNewtonUserFunction of MaterialSolidUser, a Prandtl element of stick and slip switched after the Newton solves against LawPlasticityJ2 under a cyclic load (#3691)
        'markerBeamCurveBeam2DTest.py':18.00006093, #new 2026-11-24: MarkerBeamCurve on ObjectBeamGeometricallyExact2D, the curve of the nodes in the plane against ObjectANCFCable2D, its Jacobians, elementShape (#3696)
        'solutionStorageTest.py':27.834983, #new 2026-11-25: the solution kept in memory, GetSolutionData against the file, append, the export, rows of different sizes, the size limit, the static solver (#3710)
        'jointCurve2DTest.py':12.605623, #new 2026-11-24: ObjectJointCurve2D against ObjectJointSliding2D on a cable, a 2D rigid body with its rotation locked in a valley of 2D geometrically exact beams, a prescribed s (#3697)
        'materialSolidUserTest.py':-0.03581885, #new 2026-11-24: MaterialSolidUser, Neo-Hooke, Mooney-Rivlin, Hooke and Kelvin-Voigt as user laws against the built-in materials, symbolic and Python, its Jacobian (#3688)
        'geometricallyExactBeamDampingTest.py':6.035063, #2026-11-29: shorter (#3798), before 6.03513; new 2026-11-24: the damping of ObjectBeamGeometricallyExact, its Jacobian by the velocities, the damping ratio of a cantilever against c omega/2 and ObjectANCFBeam (#3675)
        'curveBuilderBeamsTest.py':10.000285, #new 2026-11-24: exudyn.curves.CurveBuilder (#3686) and beams.GenerateBeamElementsAlongCurve for all beam types (#3687)
        'beamSectionOutputDrawingTest.py':8.5, #new 2026-11-23: StrainLocal, CurvatureLocal, ForceLocal, TorqueLocal of ObjectANCFBeam (#3679), the contour on the section geometry of the 3D beams (#3677), the slopes of the ANCF nodes drawn as a basis (#3678)
        'generateBeamElementsAlongLineTest.py':5.013335, #new 2026-11-23: GenerateBeamElementsAlongLine with ObjectANCFCable, ObjectANCFBeam with 2 and 3 nodes, ObjectBeamGeometricallyExact on an inclined line with axisY (#3680)
        'beamDeformationScaleTest.py':11.949977, #2026-11-24: the rotation of the sections scaled (#3704), before 9.949977; new 2026-11-24: deformationScaleFactor for the drawing of the five beam types (#3676)
        'visualizationStateGraphicsTest.py':8, #2026-12-21: a row set into the current state with its time, the same image as in the Visualization configuration (#4330), before 6; new 2026-11-23: GetGraphicsData and RedrawAndGetImage draw a solution state set into the Visualization configuration (#3661)
        'markerSuperElementCurveTest.py':26.99939, #2026-11-29: shorter (#3798), before 27.043443; 2026-11-23: MarkerSuperElementCurve on a cantilever of tetrahedra (ObjectSolidFEM) against the beam, on its reduced-order model, a mass point along it, the Jacobians on a free reduced body (#3655); on ObjectGenericODE2 and ObjectFFRF with the coordinates of a segment, a mass point through the segments (#3657)
        'jointCurveTracksTest.py':18.351744214338133, #2026-12-21: the position equations of ObjectJointCurve in the local frame of modified Newton (#4320), before 18.35174421435271; 2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 18.351744214322455; new 2026-11-23: ObjectJointCurve, a rigid body on closed tracks of C1, C2 and C4: the jumps of the angular velocity and acceleration (#3653)
        'jointCurveTest.py':20.40943972, #2026-12-21: (a) the Jacobians of modified Newton in the local frame (#4320), +1, before 19.40943972; 2026-11-23: (f) a prescribed s, (g) the twist (#3653); new 2026-11-22: ObjectJointCurve on MarkerRigidCurve: helix (analytic), against ObjectJointSliding on fixed ANCF cables, a rigid body with locked rotations on a looping, a point on a turning disc (energy, momentum) (#3650)
        'slidingJointReactionTest.py':4.246568519675535, #2026-12-21: the position equations of ObjectJointCurve in the local frame of modified Newton (#4320), before 4.246568519675381; 2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 4.2465685198157725; 2026-11-28: on ObjectJointCurve with elementShape (#3786); new 2026-11-23: ObjectJointSliding on a free bent cable keeps the linear and angular momentum; the change of the sliding coordinate no multiplier (#3652)
        'markerRigidCurveTest.py':10.55039127, #new 2026-11-22: MarkerRigidCurve on a rigid body, a rigid node and a kinematic-tree link against the curve moved by hand, the Jacobians, mbs.GetMarkerCurveOutput (#3647)
        'contactSphereSphereSwitchAtStepStartTest.py':3.699566614930232, #new 2026-11-26: a contact switching closer to the start of the step than the minimum step size (#3755)
        'contactSphereDeformableSurfaceTest.py':19.376253, #2026-12-04: the analytic Jacobian against the numerical one in (a), (d), (f), 4 checks more (#3868), before 15.376253; 2026-12-02: the two-sided MarkerShellSurface, (g) a ball from below (#3837), before 13.376253; 2026-11-29: shorter (#3798), before 13.350811; 2026-11-26: (f) a heavy ball across a soft plate (#3757), before 10.350811; new 2026-11-26: ObjectContactSphereSurface on MarkerShellSurface and MarkerSuperElementSurface: a plate and a solid block against a point load, sliding across elements and triangles, an impact on a free reduced body (#3749)
        'contactSphereSurfaceTest.py':18.192564, #2026-12-04: (i) a ball across the seam beside the pole of a bowl (#3889), before 16.192564; 2026-12-02: (h) a ball beside a two-sided bowl (#3837), before 14.192564; 2026-12-02: a ball beside the pole of a bowl (#3840), before 12.192564; new 2026-11-26: ObjectContactSphereSurface on MarkerRigidSurface: a plane, an incline of three patches with and without friction, a bore, off a sphere, a free plate (#3746)
        'surfacesTest.py':25.762662972592995, #new 2026-11-26: exudyn.cUtilities.Surface and exudyn.surfaces, the exact patches, the derivatives, Bezier, boxes, the closest point (#3745)
        'femVolumeToSurfaceTest.py':21.3536, #2026-11-26: the Hex8 triangles outward, also for hexahedra of negative volume (#3758), before 17.3432; new 2026-11-26: FEMinterface.VolumeToSurfaceElements on Tet4, Tet10 and Hex8 blocks, two element lists, 24000 Tet4 in less than 3 s (#3753)
        'curvesTest.py':31.000064349372842, #new 2026-11-22: exudyn.cUtilities.Curve and exudyn.curves, screws, splines, transitions, boxes, the closest point, the switch of the segment (#3646)
        'convexConvexContactTest.py':9.948739074180082, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 9.94873907412253; 2026-12-03: the slip regime of the friction below frictionProportionalZone proportional (#3841), before 9.948739074122265; 2026-11-18: the Jacobian update after a switch of a contact (#3574), before 9.948739073691192;2026-11-07: an icosahedron dropped flat, the points in contact in the first blocks (#3349), before 8.769306311053006; 2026-11-07: the resting icosahedron, EPA refined (#3346), before 7.769306311053007; 2026-11-07: the resting cube, EPA (#3338), before 6.769306311053007; new 2026-11-07: ObjectContactConvexConvex, Distance, the contact points of faces, friction, the user function (#3331)
        'coneContactTest.py':6.694817130343234, #new 2026-11-07: ObjectContactConeCone and ObjectContactConeTriangle, Distance, standing, upside down, lying on a side line (#3332)
        'hollowContactTest.py':5.0186324058130305, #2026-12-12: the check of the smallest gap at a clearance of 1e-3 of the radius (#4090); before 4.0186324058130305; new 2026-11-07: isHollowCylinder1 and isHollowCone1: a shaft in a bore, a shaft through a ring, a cone in a seat, the refusal of a shaft too large (#3334)
        'journalBearingTest.py':15.789005005353138, #2026-12-13: the friction torque, a large polar inertia, the user function with the torque (#4115), before 15.789003378137934; 2026-12-13: filmBoundary=ZeroPressure the default, the eccentricities changed by 1e-10 in the transient, the user function against FixedPiFilm, +1, the mirrored journals to 1e-12 (#4114), before 14.7890033780527; 2026-12-12: the user function with the relative position and velocity, the angular velocities and the axes, returning force and torque (#4119), +3, before 11.7890033780527; 2026-12-12: a bearing turning about its axis, three checks (#4113), +3, before 8.7890033780527; 2026-11-29: shorter (#3798), before 8.789003041184289; 2026-11-25: a reduced step starts from the state of the start of the step (#3717), before 8.7890035111785; 2026-11-22: the Newton iteration accepted at the round-off level, the eccentricity and the load capacity closer to the closed form (#3643), before 8.789021494752873; 2026-11-12: the user function without ** and np.dot, the same bits on every platform and in both modules (#3482), before 8.789027047564257; 2026-11-07: journals turning the other way, |w| in the radial force (#3345), before 7.789028309612511; new 2026-11-07: ObjectJournalBearing, the short bearing at its closed-form equilibrium, floating journals, the long bearing, the user function, the dry contact (#3335)
        'journalBearingFilmTest.py':8.927348714648161, #2026-12-13: the friction torque turns the dropped journal of FixedPiFilm (#4115), before 8.927225565821438; new 2026-12-13: the closed forms of filmBoundary=ZeroPressure against the quadrature of the positive pressure, a journal dropped onto the film without rotation (#4114)
        'journalBearingTorqueTest.py':12.999994161657172, #new 2026-12-13: the friction torque against Petroff and the quadrature, Info against the closed forms and JournalBearingState, the pressure, the angular momentum of free bodies, the default names in PlotSensor and a scope (#4115)
        'journalBearingDrawingTest.py':38.2682, #new 2026-12-13: the drawing of ObjectJournalBearing with connectors.journalBearings, the defaults unchanged, the counts of film and hill, the drawn journal and the hill measured on raytraced images (#4117); 2026-12-13: 27.2682 -> 29.2682, two checks of the force arrows through the axis (#4138); 2026-12-13: 29.2682 -> 33.2682, four checks of alphaTransparency and surfaceGap (#4145); 2026-12-13: 33.2682 -> 34.2682, the colors from the range of contour, pressureRange removed (#4146); 2026-12-13: 34.2682 -> 38.2682, four checks of the bases showBasisJournal, showBasisBearing, basisSize (#4153)
        'journalBearingMixedFrictionTest.py':11.761723669189694, #2026-12-13: the climb of a journal sliding on the asperities to the attitude angle -arctan(mu_d), +1 (#4152), before 10.761723669189694; new 2026-12-13: the asperity contact below transitionGap with the exponent and the regularized friction, the momenta of free bodies, the Stribeck curve of a run-up (#4116)
        'journalBearingTemperatureTest.py':18.67046581832661, #new 2026-12-13: VogelParameters of an ISO VG 46 oil, the viscosity of the temperature, the side flow against the axial flow of the pressure, the thermal model against its analytic solution, a heated bearing (#4118)
        'contactPlasticityTest.py':5.400193744425405, # 2026-11-18: the Jacobian update after a switch of a contact (#3574), before 5.400193744426681;new 2026-11-07: the adhesive elasto-plastic model of the contact points of ObjectContactConvexConvex (#3336)
        'capsulePrimitiveContactTest.py':16.948902336288814, #new 2026-11-08: capsules and ObjectContactPrimitiveConvex (#3364, #3365, #3366)
        'createPrimitiveContactsTest.py':11.238989678570016, #2026-12-12: the direction of the contact points in the ring relative to its clearance (#4090), before 11.238989678562266; 2026-11-07: a ball on an infinite plane given as a list (#3347), before 10.139087778562265; new 2026-11-07: the Create functions of the primitive contacts, bodies resting at their closed-form heights (#3342)
        'robotFromURDFdataTest.py':7.795297300351321, #new 2026-11-08: a Robot from the data of the URDF import (#3356)
        'reduceURDFrobotDataTest.py':18.366644415833562, #new 2026-11-08: locked joints and removed links of URDF data (#3372)
        'outputInterpolationOrderTest.py':12.00015959838674, #new 2026-11-09: the order of the output within the step (#3379)
        'automaticStepLieGroupTest.py':5.000000000056531, #new 2026-11-09: the first step with Lie group nodes (#3313)
        'robotFloatingBaseTest.py':4.803800000000002, #new 2026-11-09: a floating base for Robot (#3359)
        'robotPathPlanningTest.py':25, #2026-11-13: equally spaced waypoints without a line of length zero (#3411); 24: 2026-11-10, the checks of ProfileJointPath (#3397); before: 20, #new 2026-11-09: path planning of a serial robot (#3383)
        'robotNavigationTest.py':44.46530100307383, #new 2026-11-09: navigation of mobile robots (#3384)
        'robotDeprecatedJointLoadsTest.py':10, #2026-11-28: the joint loads removed, their arguments raise a TypeError (#3361), before 9; new 2026-11-09: the deprecated joint loads of CreateRedundantCoordinateMBS (#3386)
        'lieGroupOutputWithinStepTest.py':4, #new 2026-11-09: the output within the step of Lie group nodes (#3389)
        'urdfCompleteInertiasTest.py':22.43333333333333, #new 2026-11-09: estimates of inertias of imported robots (#3357)
        'robotCollisionShapesTest.py':29.9, #new 2026-11-09: the collision shapes of a robot (#3382); 2026-11-20: with FitCapsuleToPoints and ConvexHullOfMesh (#3610)
        'robotCollisionModelTest.py':14.05, #new 2026-11-09: the collision check of a robot (#3380)
        'contactPrimitivesTableTest.py':11.52260897768747, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 11.52235739134898; 2026-12-05: a restitution coefficient 0 refused at Assemble (#3898), before 10.52235739134898; 2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before 10.521635422882557; 2026-12-03: the slip regime of the friction below frictionProportionalZone proportional (#3841), before 10.52233340692481; 2026-12-02: no friction of a pulling normal force (#3847), before 10.52157023402739; 2026-11-25: a reduced step starts from the state of the start of the step (#3717), before 10.52156600189437; 2026-11-18: the Jacobian update after a switch of a contact (#3574), before 10.52155087018863;new 2026-11-07: all primitive contacts on a shaken table, the first 0.4 s, its own tolerance 1e-7 (#3343)
        'cylinderContactTest.py':9.846609927589673, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 9.846609927601587; 2026-12-02: no friction of a pulling normal force (#3847), before 9.846609927613153; 2026-11-29: shorter (#3798), before 9.846609913220105; 2026-11-07: the gap offset of the side points made continuous (#3332), before 9.846609913280105; new 2026-11-07: ObjectContactCylinderCylinder and ObjectContactCylinderTriangle, Distance, the contact points of line and face contacts, the user function (#3329)
        'sphereCylinderContactTest.py':8.61378889821755, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 8.613788897721243; 2026-12-03: the slip regime of the friction below frictionProportionalZone proportional (#3841), before 8.613788897718097; 2026-11-18: the Jacobian update after a switch of a contact (#3574), before 8.613788897624831;new 2026-11-07: ObjectContactSphereCylinder, its Distance against cUtilities.Distance, at rest on cap and side, rolling with friction (#3320) #new 2026-11-07: exudyn.cUtilities.Distance of convex shapes by GJK and EPA against closed forms and random pairs (#3317)
        'sphereTrianglePlaneTest.py':6.457012455656452, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 6.457012458030155; 2026-12-03: the slip regime of the friction below frictionProportionalZone proportional (#3841), before 6.456921399986578; 2026-12-02: no friction of a pulling normal force (#3847), before 6.456291533960837; 2026-11-25: a reduced step starts from the state of the start of the step (#3717), before 6.456291520443615; new 2026-11-07: the option infinitePlane of ObjectContactSphereTriangle (#3323)
        'kinematicChainTest.py':37.53287798230574, #new 2026-11-05: exudyn.cUtilities.KinematicChain against the Python functions of Robot (#3259)
        'rollingContactComparisonTest.py':13.17210153469169, #2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before 13.172101534691365; 2026-12-03: the slip regime of the friction below frictionProportionalZone proportional (#3841), before 13.172101537515688; new 2026-11-29: ObjectConnectorRollingDiscPenalty with an inclined disc against ObjectJointRollingDisc, ObjectContactConvexRoll of spherical profile against ObjectContactSphereTriangle (#3805)
        'roboticsManipulabilityTest.py':1504.46545004134, #new 2026-11-29: the manipulability measures of robotics.special against the closed form and central differences (#3805)
        'ANCFBeamShearTorsionTest.py':53.482784266348226, #new 2026-11-30: ObjectANCFBeam in shear against the Timoshenko beam and ObjectBeamGeometricallyExact, in torsion against T L/GJ (#3805)
        'processingOptimizationTest.py':28.617331780049835, #new 2026-11-30: processing.Minimize and GeneticOptimization on problems with a known optimum, the bounds clamped (#3805)
        'roboticsMobileKinematicsTest.py':21.791487030951355, #2026-12-21: MobileKinematics multiplies by the Jacobian without BLAS, the same bits on every CPU (#4338), before 21.79205671599281; 2026-12-21: the connector Jacobians with dv/dq and domega/dq of the markers (#4319) - its discontinuous iteration stops at maxIterations, so the result depends on the Newton iterates, before 21.81017720080719; 2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 21.7953301691796; 2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before 21.79533016917944; 2026-12-02: the friction of the rolling discs of the pressing force only (#3850), before 21.799211501806262; new 2026-11-30: robotics.mobile.MobileKinematics against the closed form of the rollers and a simulated platform (#3805)
        'bicycleLinearizationTest.py':-53.809412794602395, #2026-12-07: ranks of the scaled matrices (#3937); 2026-11-30: mbs.ComputeLinearizedMotion, the benchmark bicycle linearized about its steady motion against the eigenvalues of Meijaard et al. 2007 (#3807, #3811)
        'sensorRotationVectorTest.py':106.4985786810024, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 106.49857869220553; 2026-12-05: renamed from sensorContinuousRotationTest.py (#3895); two checks more, SetSensorStoredData of -1 on a sensor without rows and the start after an appending simulation (RG9 cleanup), before 104.4985786922055; 2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before 104.49857869220419; 2026-12-01: RotationVector sensors over several turns, SetSensorStoredData, MarkerBodiesRelativeRotationCoordinate and a servo-constraint (#3824)
        'serialRobotMultiTurnTest.py':27.85068369852301, #2026-12-21: the connector Jacobians with dv/dq and domega/dq of the markers (#4319), before 27.85068369850942; 2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 27.850683698238335; 2026-12-02: the control starts at the trajectory (#3842), before 27.850683892215496; 2026-12-01: two UR5 with axes turning several times, controlled by torsional and by coordinate spring-dampers, RotationVector sensors (#3825)
        'interfaceGenericODE2Test.py':3.01289367953299, #2026-12-03: the static solver scales the constraint equations for the sparse LU (#3863), before 3.0128936795319117; new 2026-12-01: MarkerSuperElementInterface on ObjectGenericODE2, two linear blocks joined by ObjectJointInterface and ObjectConnectorInterfaceSpringDamper against one (#3827)
        'femEmbeddedPointTest.py':1.597473020666507, #new 2026-12-01: FEMinterface.GetEmbeddedPoint, points inside a Tet4 and a Tet10 mesh as MarkerSuperElementPosition, the bending line of a block (#2980)
        'femEmbeddedPointTypesTest.py':1.6001106031236039, #new 2026-12-09: FEMmodel.GetEmbeddedPoint for every element type, distorted and curved elements, a mesh of several types, cFEM.LocalPosition, the bending line of a Hex20 cantilever; failed checks plus the deflections (#3989)
        'smoothTriangleMeshTest.py':13.4068, #new 2026-12-01: surfaces.SmoothTriangleMesh, Gregory triangles G1 across the edges of a sphere mesh, a ball in a bore of smooth and of flat triangles against the exact bore (#3831)
        'smoothMeshSurfaceTest.py':9.7895, #2026-12-02: 500 steps, the closest point continues across the edges during the Newton iteration, the force of the smooth triangles to 0.0025 m g of the exact one (#3835), before 9.7386 with 1000 steps; new 2026-12-01: MarkerSuperElementSurface patchType=1, the smooth triangles over a bent block of Tet4, G1, the Jacobians, a ball in the bore against the exact bore and the faces (#3832)
        'contactCurveSurfaceTest.py':0.10902867, #new 2026-12-01: ObjectContactCurveSurface, a beam on a plane patch as on the quad of ObjectContactCurveTriangle, a rope over a drum, exact and as a smooth triangle mesh (#3833)
        'surfaceNeighboursTest.py':416, #new 2026-12-02: the neighbours of the patches across their edges, of plane patches, a SmoothTriangleMesh, the faces of a Tet4 block and the elements of a plate (#3835)
        'convexEdgeContactTest.py':2.839122661450083, #2026-12-21: the start of the box without @, the same bits on every CPU (#4338), before 2.838187589184485; 2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 2.8391226876236; 2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before 2.839122682949197; 2026-12-02: no friction of a pulling normal force (#3847), before 2.8390051110881176; 2026-12-02: a box sliding over the edge of a tilted plate, ObjectContactConvexConvex with the crossings of the edges (#3839)
        'sensorBodyForceMassPointTest.py':28.61999999999997, #new 2026-12-02: SensorBody Force of mass points, from connectors, constraints and loads (#1989)
        'sensorBodyForceRigidBodyTest.py':71.83374035052988, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 71.83373992314088; 2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before 71.83373990667846; new 2026-12-02: SensorBody Force, Torque, ForceLocal, TorqueLocal of rigid bodies, the GeneralContact as a source (#1989)
        'sensorBodyForceFFRFTest.py':404.40000000000003, #new 2026-12-02: SensorBody Force, Torque of the reference frame of ObjectFFRFreducedOrder, ForceCoordinates of FFRF bodies and superelements (#1989)
        'contactSurfaceSurfaceTest.py':0.16979, #2026-12-02: no friction of a pulling normal force (#3847), before 0.16989; 2026-12-01: ObjectContactSurfaceSurface, a cube at rest on a plane, sliding with friction on a plane and on the faces of a linear solid block (#3834)
        'contactDrawingSettingsTest.py':0.099902, #new 2026-12-03: the contact items draw the surfaces of their markers by their curvature, the curves, the points; the deprecated names (#3852)
        'contactSoftSolidSphereTest.py':0.159923, #new 2026-12-03: a steel ball rolling with friction over a soft mat of Tet10, ObjectContactSurfaceSurface with the points on the mat against a SpherePatch; the gap of a point inside a sphere (#3841)
        'coordinateVectorInterfaceMarkerTest.py':1.150496061452247, #new 2026-12-01: ObjectConnectorCoordinateVector on MarkerSuperElementInterface, the scaling matrix, the jacobianUserFunction and the differences agree (#3815)
        'rigidBody2DcenterOfMassTest.py':-0.7627449037532732, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before -0.7627449037533292; new 2026-12-01: CreateRigidBody(create2D=True) with a center of mass against the 3D body (#3816), the joints of 3D bodies refused between planar items (#3817)
        'springDamperUserForceOutputTest.py':7.677524792728757, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 7.677524792751855; new 2026-12-01: the outputs of the spring-dampers with a user function, coincident points (#3818), the messages of the sensors (#3819)
        'masslessBodiesTest.py':-2.98232624526567, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before -2.982326245562915; new 2026-12-01: a massless link between joints, a massless point between springs, the errors of the explicit solvers (#3820)
        'constraintScalingStiffTest.py':-0.01320236354810185, #new 2026-12-04: the constraints of a clamped steel block scaled by the stiffness, static, generalized-alpha and Radau5, EigenSparse and EXUdense, linearSolver.scaleConstraints on and off (#3867)
        'solidFEMLinearStiffnessTest.py':0.000262839773101084, #2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before 0.00026283977315694207; new 2026-12-03: ObjectSolidFEM with linearKinematics and a linear material, the element matrices computed once, against single elements and numericalJacobian (#3857)
        'rotordynamicsTest.py':19.23636100491551, #2026-12-07: ranks of the scaled matrices (#3937); new 2026-12-07: Campbell diagram, critical speed and stability threshold of a Jeffcott rotor, exudyn.analysis.rotordynamics (#3936)
        'femModelSetsTest.py':3.4614716247130604, #2026-12-13: the strain of the solids from the displacement gradient (#4151), round-off, before 3.461471624709876; 2026-12-11: the matrices of two materials from one ObjectSolidFEM, the sums in another order (#4056), before 3.461471624709381; new 2026-12-07: named node, element and surface sets of the FEMmodel, the material per element set (#3930)
        'postProcessingModesTest.py':1.432948660792267, #new 2026-12-07: the stress and strain modes in C++ against ObjectSolidFEM, materials per element set (#3939)
        'rotorUnbalanceTest.py':6.213357352966861, #2026-12-08: the short version in the suite; new 2026-12-07: the unbalance response of a Jeffcott rotor by harmonic balance, linear and with a cubic bearing through its folds (#3940)
        'femModalToolsTest.py':0.1328068983393433, #2026-12-12: the modes with a deterministic sign (#4079): the clamped reduced body, whose joint constrains coordinates the modes fixed already, ill-conditioned (6e-9 relative), before 0.13280689912230556; 2026-12-11: the eigenvalues of ComputeCampbellDiagramFromMatrices dense and sparse by the factorization of the quadratic pencil, result unchanged (#4010); 2026-12-09: the SuperLU factorization of exudyn.FEM ordered by the minimum degree of A^T + A (#3998), before 0.13280689859463846; new 2026-12-08: the modal tools of the FEMmodel, modal damping of the reduced body, the Campbell diagram dense and sparse (#3941)
        'modalDampingTest.py':0.14129462476557475, #new 2026-12-08: Rayleigh damping corrected in the given modes, of a free and a clamped reduced beam and of a free chain, against zeta_i and the Rayleigh ratios
        'freeFreeDampingTest.py':0.8842136577466476, #new 2026-12-09: damping ratios measured on a free ObjectSolidFEM applied to the free-free modes of a reduced Hurty-Craig-Bampton body, paired by frequency and by MAC, the warning beyond the accurate range (#3964)
        'freeInterfaceModesTest.py':0.10667867502368152, #new 2026-12-09: inertia-relief and free-interface modes in the mean-axis frame, the free-free frequencies of a beam against Euler-Bernoulli, the reduced body free and clamped against the full mesh (#3987)
        'linearStateSpaceTest.py':6.249999933677521, #new 2026-12-08: exudyn.analysis.linear, the state space, frequency response and PSD response of an oscillator against the analytic values, in the coordinates and the modes, a pendulum at its static equilibrium
        'iso2631ComfortTest.py':2.19753260445916, #new 2026-12-08: exudyn.analysis.comfort, ISO 2631-1 of a simulated seat, sines against the analytic a_w, VDV, MTVV and crest factor, the health and motion sickness, a random signal from the time signal and from its PSD
        'abaqusSetsImportTest.py':2.6209525670339886, #new 2026-12-08: the Abaqus import of several element blocks and types, node, element and surface sets of the part and of the assembly, against CreateBlockMesh (#3943)
        'femMergeMeshesTest.py':2.6209525670339917, #new 2026-12-08: two blocks merged by FEMmodel.Merge and MergeCoincidentNodes against the block meshed at once (#3944)
        'femSurfacePatchesTest.py':78.1024, #2026-12-10: two checks of the default featureAngle (was 76.1024, #4005); new 2026-12-09: FEMmodel.GetSolidSurfaceFaces and GetSolidSurfacePatches, a block with a bore of each element type, two blocks, an element set, hexahedra with wedges (#3999)
        'tieSurfacesTest.py':2.203009135669261, #new 2026-12-08: FEMmodel.TieSurfaces, matching and non-matching blocks tied, the modes and the static response (#3945)
        'tieSurfacesQuadTest.py':0.9994152960690355, #2026-12-09: the SuperLU factorization of exudyn.FEM ordered by the minimum degree of A^T + A (#3998), before 0.9994152960687486; new 2026-12-09: FEMmodel.TieSurfaces with the quadrilateral master faces of every type, linear fields, the patch test of subdivided faces, Hex20 tied to Tet10 against the bars meshed at once, nested Hex8, ObjectFFRFreducedOrder of the tied bar; failed checks plus the deflection ratio (#3990)
        'abaqusAssemblyImportTest.py':3.7427648842546333, #new 2026-12-08: an Abaqus assembly of placed instances by *Include, merged against the block meshed at once; wedges C3D6, C3D15 (#3946)
        'abaqusMaterialsMatrixTest.py':10550.0, #new 2026-12-08: the Abaqus materials per element set and the matrices of *MATRIX OUTPUT as MATRIX INPUT and COORDINATE with a dofMapping (#3951)
        'abaqusExportTest.py':5.451992202083431, #new 2026-12-08: FEMmodel.ExportToAbaqusInputFile read back by the import: nodes, elements of all types, sets, materials, eigenfrequencies (#3952)
        'ansysArchiveImportTest.py':15.618075705853599, #new 2026-12-08: FEMmodel.ImportFromAnsysArchive of .cdb files: NBLOCK, EBLOCK with the degenerate bricks, CMBLOCK as sets, MPDATA (#3957)
        'ansysTextMeshRotorTest.py':5.858836032934229, #new 2026-12-12: the Ansys text export of the mesh of the two-disk rotor of Holzinger et al. (2026), read by ReadNodalCoordinatesFromAnsys and ReadElementsFromAnsys, its mass and eigenfrequencies with Exudyn's Hex8 (#4078)
        'ansysMatrixMarketTest.py':84.0, #new 2026-12-13: ReadMatrixFromAnsysMMF reads the Matrix Market header, a general matrix with all its entries, symmetric and skew-symmetric ones mirrored, against scipy.io.mmread (#4160)
        'gmshImportTest.py':15.541947530123192, #new 2026-12-08: FEMmodel.ImportFromGmsh of files of gmsh 4.15: Tet10, Hex20 and Wedge15 with their mid nodes, the physical groups as sets (#3953)
        'matrixMarketImportTest.py':16.179943914767378, #new 2026-12-08: mass and stiffness matrices read from Matrix Market files, symmetric and general with a dofMapping (#3954)
        'femMeshGeneratorsTest.py':4.421062339361532, #new 2026-12-08: CreateBlockMesh placed by an HT against FEMmodel.Transform (#3947), the 2D quad meshes (#3948), the extrusion (#3949), the hexahedra split (#3950)
        'flexibleRotorSteadyMotionTest.py':1.2544500692291893, #new 2026-12-08: the steady motion of a spinning reduced body against the analytic stretch, the Campbell diagram about it (#3942)
        'femInterfaceLegacyTest.py':58.587757886688586, #2026-12-09: the SuperLU factorization of exudyn.FEM ordered by the minimum degree of A^T + A (#3998), before 58.58775788668843; new 2026-12-07: the deprecated FEMinterface gives the results of FEMmodel with the earlier names and arguments, warns once and is counted (#3929)
        'libraryDeprecationTest.py':4, #new 2026-10-03: a deprecated function and argument of the Python library warn once per session at the user's line and are counted (#2807)
        'modelLibraryTest.py':18.49097906527899, #2026-12-21: the connector Jacobians with dv/dq and domega/dq of the markers (#4319), before 18.49097906530315; 2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 18.490979056824024; 2026-11-26: the Jacobian of the superelement markers along the Euler parameters (#3215), before 18.49097905679096; 2026-11-12: the initial angular velocity of its rotation vector nodes without np.dot (#3482), before 18.490979056790675; 2026-11-06: a restart of the modified Newton method takes the ODE1 derivatives of the start of the step (#3300), before 18.49098226089841; 2026-11-06: the ODE1 coordinates start from their derivatives at the initial state (#3258), before 18.491003336653357; 2026-11-06: the term of the initial velocities in the initial accelerations along the motion, with the part along the Euler parameters (#3289) and the stages of Lie group nodes in the implicit Runge-Kutta solvers by Runge-Kutta-Munthe-Kaas (#3290), before 18.49100303707696; 2026-11-06: the composition of rotation vectors without the quantization of small angles (#3288); before 18.4910098095576; new 2026-11-05: the models of modelLibrary.py, each with its step and half of it (#3257)
        'homogeneousTransformationInterfaceTest.py':9.245684006275722, #new 2026-10-03: exu.HT with the node coordinates, Relative, the interpolations, angle and axis (#2810)
        'homogeneousTransformationTest.py':178.9377398330175, #new 2026-10-02: exudyn.HT against the 4x4 matrices of rigidBodyUtilities, and the output variable HomogeneousTransformation (#2780)
        'inspectTest.py':50, #2026-12-07: the output variable Acceleration of the position marker (#3922), before 49; 2026-10-04: the node types a node marker requests (#2817), before 47; 2026-10-02: the output variable HomogeneousTransformation of the rigid body and its node (#2780), before 45; 2026-10-02: a rigid body reports PotentialEnergy = 0 (#2202), before 44; new 2026-10-01: mbs.Inspect (#2203); the number of listed members, refusals included
        'energiesTest.py':17.614884358875663, #kinetic and potential energy of simple bodies and spring-dampers (#2202); 2026-10-01 with what the energies refuse and the gravity connector; before 8.724884363749222
        'geometricallyExactBeamOutputTest.py':-6.07948751391636, #section forces, moments and strains of the 3D beam (#2753)
        'geometricallyExactBeamElbowCantilever.py':-5.579926018587773, #2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before -5.579926018617533; 2026-09-30: consistent mass matrix (#1273); #right-angle cantilever of Simo and Vu-Quoc 1988, free oscillations (#2730)
        'geometricallyExactBeamMassTest.py':2.994207079324639, #2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before 2.994207079132445; consistent mass matrix of the 3D beam: rigid motion exact (#1273)
        'geometricallyExactBeam2DquadraticTest.py':0.7426300926713576, #2026-11-11: the substitution by the rows of the factors (#3441); before 0.7426300926718995; the 3-node planar geometrically exact beam (#2208)
        'genericODE1duplicateNodeTest.py':3.103629126428439, #2026-11-06: the ODE1 coordinates start from their derivatives at the initial state (#3258), before 3.1091750014354522; 2026-10-29: by a rhsUserFunction, so still numerical (#3143); #numerical ODE1 Jacobian with a coordinate addressed twice (#1424)
        'genericDAESymbolicTest.py':3.3727141116537247, #2026-11-06: the ODE1 coordinates start from their derivatives at the initial state (#3258), before 3.372634031542532; new 2026-11-01: ObjectGenericDAE with recorded force and rhs user functions, their Jacobians in one pass against the numerical ones (#3189)
        'genericDAETest.py':4.960954116006587, #2026-11-06: the ODE1 coordinates start from their derivatives at the initial state (#3258), before 4.961903224846149; new 2026-10-30: ObjectGenericDAE against ObjectGenericODE2, ObjectGenericODE1, a CoordinateConstraint and SolveGeneralizedAlpha (#3170)
        'genericODE1JacobianTest.py':5.503370567615138, #2026-11-06: the ODE1 coordinates start from their derivatives at the initial state (#3258), before 5.4903220576244625; new 2026-10-29: the analytic ODE1 Jacobian of ObjectGenericODE1, the system matrix, against the numerical one of a rhsUserFunction (#3143)
        'contactSphereTorusMomentumTest.py':4.227231107117413, #2026-11-18: the projection of the sphere into the plane of the torus along its normal (#3595), before 4.227231105583975; 2026-11-18: the friction error of the post Newton step with the contact force (#3547), before 4.227231105381639; 2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 4.227231105386786; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 4.2272311053853535; 2026-11-02: the contacts on the connector interface with dv/dq (#3201); before 4.227231105376637; 2026-09-30: step size recommended also where a contact ends (#2109); before 4.227231105610667; #momentum conservation of the sphere-torus contact (#2127)
        'explicitSolversPostNewtonTest.py':4.557659968062345, #2026-11-09: no growth of the step size after a reduction by the post-Newton step (#3394); before: 4.557717726320049, #2026-11-09: rotations of Lie group nodes in the output (#3389); before: #2026-11-06: the composition of rotation vectors without the quantization of small angles (#3288); before 4.557718115990415; 2026-11-06: the PI step size controller of DOPRI5 and ODE23 (#3245); before 4.563482811411022; 2026-11-06: the sensors at the multiples of the write period within the recommended steps (#3286); before 4.563482002223684; 2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before 4.563482002223224;2026-10-01: Jacobian of the torsional spring-damper by AD (#2745); before 4.563482002223096;  #2026-09-30: DOPRI5 with large steps added, and the step size recommended where a contact ends (#2109); before 4.097033066855782; #PostNewton states with every explicit integrator (#2754)
        'contactComparisonTest.py':4.773734739232079, #2026-12-03: the slip regime of the friction below frictionProportionalZone proportional (#3841), before 4.773734739232028; 2026-10-05: GeneralContact with keepContactWhilePenetrating as a fifth case (#2848); before 4.561317500364976; #2026-10-04: GeneralContact as a fourth case and the sliding ball (#1848, #1947); before 1.200116276111891; #2026-09-30: step size recommended also where a contact ends (#2109); before 1.200040705928356; #deepest points and end heights, three contact objects, two laws (#2749, #2750)
        'generalContactTriangleMomentumTest.py':4.035299999910515, #2026-11-29: the Newton round-off level (#3792), before 4.035299999516601; 2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 4.035299999516676; new 2026-10-05: momentum conservation of the GeneralContact sphere-triangle contact (#2849)
        'inactiveConnectorForceTest.py':16204.677320386909, #new 2026-10-05: an inactive connector reports no force (#984)
        'ANCFThinPlateRevisionTest.py':20, #2026-10-05: ShellMesh instead of the builder, the thickness function, the visualization settings (#2859, #2864); before 18; #new 2026-10-05: the tests of the ANCF thin plate of the working copy 2026, the number of tests that passed (#2857, #2858)
        'kinematicTreeFloatingBaseTest.py':-0.3517711539871561, #2026-11-06: the composition of rotation vectors without the quantization of small angles (#3288); before -0.35177115398691783; new 2026-11-02: the floating base on three kinds of nodes against a redundant model, RK44 on the Lie group node (#1549)
        'kinematicTreeMarkerCacheTest.py':2.59755238204898, #2026-12-21: the connector Jacobians with dv/dq and domega/dq of the markers (#4319), before 2.597552382049265; 2026-11-02: the Jacobian of ObjectKinematicTree its own, with d(M q_tt)/dq (#3211), before 2.5975523820602433; new 2026-11-02: the markers on the cache of the frames, one and four threads (#3229)
        'kinematicTreePrismaticJacobianTest.py':1.249999999999995, #5 cases of 0.25 (#2740)
        'kinematicTreeTest.py':-1.3093839602164108, #2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before -1.309383960216409;
        'kinematicTreeUserFunctionTest.py': 0.1452255602102048,      #2026-11-02: the Jacobian of ObjectKinematicTree its own, with d(M q_tt)/dq (#3211), before 0.14522556021139238; new 2026-10-04: the forceUserFunction of ObjectKinematicTree gets the velocities (#2845)
        'laserScannerTest.py':2.695064443768281 ,                   #new 2024-04-29
        'linearFEMgenericODE2.py': 0.38767197129755937,              #new 2024-10-06 for jacobianUserFunction in GenericODE2
        'loadUserFunctionTest.py': 1.8051173706570725, #2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before 1.8051173706570727;new 2024-10-10 for visualization of time-dependent loads
        'LShapeGeomExactBeam2D.py':-0.9181474510515215,             #2026-01-09 update due to autodifferentiation
        'mainSystemExtensionsTests.py': 57.64639447537338, #2026-11-06: the term of the initial velocities in the initial accelerations along the motion, with the part along the Euler parameters (#3289), before 57.64639447537324; 2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 57.646394475373; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 57.64639446941533; 2026-10-02: loads through the marker functions (#2745), before 57.64639446941518; JointGeneric on the connector interface, reaction forces summed in another order (#2745), before 57.64639446941507; #2026-10-01: constraints on the connector interface, reaction forces summed in another order (#2745), before 57.646394469414666;          #updated 2023-11-16; updated 2023-06-09; old: new 2023-05-19
        'mainSystemUserFunctionsTest.py': 4.069301305919595,        #new 2024-10-17
        'manualExplicitIntegrator.py':2.0596986296922988,
        'matrixContainerTest.py':56.5,                              #new 2024-10-09
        'mecanumWheelRollingDiscTest.py':3.889568816416637, #2026-12-21: the connector Jacobians with dv/dq and domega/dq of the markers (#4319), before 3.889568816597961; 2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 3.889568816591717; 2026-11-25: a reduced step starts from the state of the start of the step (#3717), before 3.8895688162157533; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 3.8895688163077313; 2026-10-14: a Trajectory and TorsionalSpringDamper motors, 4 s (#948); before 0.2714267238324342 with torques controlled in a load user function, 0.5 s
        'movingGroundRobotTest.py':-0.003858384333510467, #2026-12-21: the connector Jacobians with dv/dq and domega/dq of the markers (#4319), before -0.003858384331268134; 2026-12-02: the control starts at the trajectory (#3842), before -0.003858384310591096; 2026-11-08: Robot.SetControl with the static compensation of the trajectory (#3363), the torques with the sign of the joint
        'NGsolveCMStest.py':0.06953224930655295, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.06953224923173146; re-measured 2026-09-16 (#2466) against the COMMITTED testData/netgenTestMesh.pkl; the model rewrites that tracked file whenever its load fails, and the result then moves by 2.4e-8 (#2469); changed 2025-05-05 (new .pkl file with newer ngsolve); until 2024-10-11: 0.06953227339277462
        'objectFFRFreducedOrderAccelerations.py':0.1000057024579983, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.10000570245889191; before 2022-07-22 (because often small fails); 0.5000285122944431,#before 2022-02-20 (accuracy of internal sensors is higher): 0.5000285122930983,
        'objectFFRFreducedOrderTest.py':0.005355233268974008, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.005355233268058772; until 2022-03-18 (div result by 5): 0.026776166340247865,
        'objectFFRFTest.py':0.006460010811963046, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.0064600108120842666; before 2022-02-20 (accuracy of internal sensors is higher): 0.006460010812070858,
        'objectFFRFTest2.py':0.03552188071130466, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.035521880690182486; before 2022-02-20 (accuracy of internal sensors is higher): 0.03552188069032863,
        'objectGenericODE2Test.py':-2.3163788975858212e-05, #2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before -2.316378897585508e-05;
        'PARTS_ATEs_moving.py':0.44656762760262064, #2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before 0.4465676276026208;
        'pendulumFriction.py':0.3999999877698231, #2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before 0.3999999877698214;
        'typeInformationTest.py':0.0,                                 #new 2026-09-15: number of disagreements of exudyn.types with the C++ module
        'exceptionTypesTest.py':0.0,                                  #new 2026-09-18: number of provoked errors that raised NOTHING
        'pickleCopyMbs.py':0.2583013564074029, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.2583013564102547; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 0.2583013564103506; new 2025-05-10
        'plotSensorTest.py':1.0,
        'postNewtonStepContactTest.py':0.057286638346409235,
        'preStageUserFunctionTest.py':2.2498392564608247, #new 2026-11-16 (#3535)
        'contourColorInterpolationTest.py':9.600000143051147, #new 2026-11-16 (#3539)
        'solidMeanDilatationTest.py':31.70865311907493, #2026-11-25: the weights of Tet10 interfaces from the 6-node triangles (#3730), before 31.708827119074932; new 2026-11-17 (#3544)
        'solidPlasticityJ2Test.py':1.81818182, #new 2026-11-17: J2 plasticity of ObjectSolidTetrahedron, the stress after unloading (#3545)
        'solidFEMPlasticityTest.py':1.81818182, #new 2026-11-17: J2 plasticity of ObjectSolidFEM, the stress after unloading (#3550)
        'solidViscoelasticMaxwellTest.py':14.30219988, #new 2026-11-17: generalized Maxwell law, the relaxed stress (#3551)
        'solidPressureTest.py':-0.002, #new 2026-11-17: surface pressure of ObjectSolidTetrahedron, the displacement -p/E (#3559)
        'coordinateConstraintForceTest.py':-50.0, #new 2026-11-17: the Force of CoordinateConstraint, the same sign in all solvers (#3552, #3553)
        'jointForceBasicTest.py':-160.0, #new 2026-11-17: the Force of DistanceConstraint, SphericalJoint, RevoluteJoint2D, the same sign in all solvers (#3554)
        'jointForce3DTest.py':6.5, #new 2026-11-18: ForceLocal and TorqueLocal of the 3D joints the force and torque on marker 0 in J0, Torque of PrismaticJoint2D, alternativeConstraints refused (#3581, #3582, #3583)
        'ANCFThinPlateCantileverTest.py':3.9748842151838932, #new 2026-11-17: large deflection of a cantilever, ANCF thin plate strip vs. ANCFCable2D, full and reduced integration (Sze et al. 2004); the strip under an end moment (#3564, #3565)
        'ANCFThinPlateSlitAnnularPlateTest.py':2.6788075040376365, #new 2026-11-17: slit annular plate under a lifting line force, polar surface map (Sze et al. 2004) (#3564)
        'ANCFThinPlateHemisphericalShellTest.py':0.5277247633332154, #new 2026-11-17: quarter of the hemispherical shell with a hole under radial forces (Sze et al. 2004); the linear case of MacNeal and Harder (#3564, #3565)
        'ANCFThinPlateFallingTaperedPlateTest.py':-0.49296103517556966, #2026-11-18: the mass-proportional load from the mass matrix, exact for the variable thickness (#3567); before -0.49291946550832466; #new 2026-11-17: plate with linearly varying thickness falling under gravity, pinned at a corner (#3564)
        'ANCFThinPlatePinchedCylinderTest.py':0.11501650740872393, #new 2026-11-17: pinched cylinder with rigid diaphragms, octant, displacement control (Sze et al. 2004) (#3564)
        'ANCFThinPlateSchwabPlateTest.py':2.310471688007392, #new 2026-11-17: square plate of Schwab et al. 2007, static cantilever and eigenfrequencies (#3564)
        'ANCFThinPlateJacobianTest.py':14, #new 2026-12-03: the analytic Jacobian of ObjectANCFThinPlate against a numerical one, full and reduced integration, Kelvin-Voigt and mass-proportional damping, the number of comparisons that pass (#3836)
        'contactSphereTriangleRollingTest.py':0.6496340865298746, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.649634086275136; new 2026-11-17: rolling resistance of ContactSphereTriangle, the velocity after 1 s (#3560)
        'contactCylinderTriangleRollingTest.py':0.6730120470798059, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.6730120458883952; 2026-11-18: the Jacobian update after a switch of a contact (#3574), before 0.6730120458864391;new 2026-11-18: rolling resistance of ContactCylinderTriangle, the velocity after 1 s (#3546)
        'contactCylinderCylinderRollingTest.py':6.321297012898578, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 6.321297014927048; new 2026-11-18: rolling resistance of ContactCylinderCylinder, the angular velocity after 0.5 s (#3548)
        'solidInitialStressTest.py':1.10932655, #2026-11-29: shorter (#3798), before 1.11190556; new 2026-11-18: the initial stress of the solid tetrahedra, the frequency ratio of the prestressed bar (#3597)
        'solidFEMPressureTest.py':0.0038124301514771146, #2026-12-14: loadSurfacePressureTest.py merged into it - the resultant of both modes, the load factor and the user function, Follower against Reference at a deformed state, the refusals (#4175), result unchanged; 2026-12-09: the pressure by LoadSurfacePressure, summed in another order, 5.5e-15 relative (#3976), before 0.0038124301514771354; new 2026-11-19: the surface pressure of ObjectSolidFEM, the cylinder against Lame (#3599)
        'mass1DDrawingTest.py':2.0, #new 2026-12-09: ObjectMass1D drawn with its referenceRotation (#3980)
        'solidQuadPressureTest.py':-0.0023999999999999577, #new 2026-12-09: LoadSurfacePressure on the quadrilaterals of 4 and 8 nodes, the uniaxial stress of blocks of each type, the closed surface of HEX20 and WEDGE15, the follower stiffness against the numerical Jacobian, the refusals; failed checks plus the displacement -p L/E (#3985)
        'loadSurfacePressureFFRFTest.py':3.183033565034285, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 3.1830335624517705; new 2026-12-09: LoadSurfacePressure with BodyFixed on ObjectFFRFreducedOrder and ObjectFFRF, the spinning block against ObjectSolidFEM with Follower and the rigid body, the frame stiffness, the refusals (#3986)
        'convergenceWarningsTest.py':-5.950025070533549e-06, #new 2026-12-09: the warning of the solvers about a Follower LoadSurfacePressure without computeLoadsJacobian, simulationSettings.convergenceWarnings (#3981)
        'loadDistributedTest.py':2.600094535332618e-05, #new 2026-11-19: LoadDistributed, the rotating disc against the analytic solution (#3600)
        'slidingJoint2DReactionTest.py':0.49999999999999717, #new 2026-11-19: the reaction forces of JointSliding2D without the sliding coordinate, the global Force (#3603)
        'markerSuperElementRigidBeamTest.py':27.12933898347558, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 27.129338982875495; 2026-11-26: the Jacobian of the superelement markers along the Euler parameters (#3215), before 27.12933898294742; 2026-11-25: the weights of Tet10 interfaces from the 6-node triangles (#3730), before 27.131858212155336; new 2026-11-20: MarkerSuperElementRigid, the three rotation modes on beams of ObjectFFRFreducedOrder against tetrahedra (#3606); +1: the modal best fit against the mesh nodes (#3612); 2026-11-20: rotationMode, three setups, references cut like the reduced model (#3613); 2026-11-21: the couple by localHT, turning with the interface (#3621)
        'markerSuperElementRigidSolidTest.py':2.1942531395843647, #2026-12-13: the strain of the solids from the displacement gradient (#4151), round-off, before 2.1942531395844953; 2026-12-03: the static solver scales the constraint equations for the sparse LU (#3863), before 2.194253139584118; 2026-11-25: the weights of Tet10 interfaces from the 6-node triangles (#3730), before 2.196495842736616; new 2026-11-20: MarkerSuperElementRigid on ObjectSolidFEM, the end moment against the elastica: BestFit for superelements without a frame (#3613)
        'markerSuperElementCoordinatesTest.py':0.9985038223019276, #2026-11-25: the weights of Tet10 interfaces from the 6-node triangles (#3730), before 0.9982883335246264; new 2026-11-21: MarkerSuperElementRigid/Position on ObjectSolidFEM depend on the coordinates of their mesh nodes only (#3614)
        'ctrlCStopTest.py':2.500000000000001, #new 2026-11-21: CTRL-C stops a simulation cleanly (#3628)
        'contactCurveCirclesMarkersTest.py':0.2997, #2026-11-22: the point model (#3634), before 0.2998500000000006; new 2026-11-22: ObjectContactCurveCircles with circle markers at offsets and on bodies of different kinds (#3625)
        'contactCurveCirclesModelsTest.py':0.7817927834101648, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.7817927834294425; 2026-11-22: the analytic Jacobian, the default Newton tolerance (#3635), before 0.781792783412401; new 2026-11-22: the integral and the point model of ObjectContactCurveCircles against analytic results (#3634)
        'rollerChainDriveTest.py':200, #new 2026-11-22: RollerChain, RollerChainSprocket and RollerChainDrive of exudyn.machines; the checks and the numbers of links (#3631)
        'explicitSolversPostNewton2Test.py':27.845585099999997, #2026-11-29: shorter (#3798), before 27.77913336; 2026-11-22: ConvexRoll, FrictionCircleCable2D, the solids with plasticity and viscoelasticity, the rotation counter under RK44 and DOPRI5 against the implicit solver, the refusal of a sliding joint (#3642, #3644, #3645)
        'explicitRollingDiscTest.py':0.04498307, #2026-11-29: shorter (#3798), before 0.07205409; new 2026-11-22: RollingDiscPenalty with RK44 and DOPRI5 against the implicit solver, DOPRI5 through an impact with nan stages (#3641)
        'explicitEliminatedCoordinatesTest.py':-0.50118554, #new 2026-11-22: the explicit solvers take the eliminated coordinates out of the mass matrix; an ANCF cantilever clamped by constraints against the implicit solution (#3639)
        'diagnosticsTest.py':151, #new 2026-11-22: exudyn.diagnostics, the events of a sliding joint at the end of its chain, of inconsistent initial conditions and of a deprecated name (#3638)
        'diagnosticsWarningsTest.py':12, #new 2026-11-25: the warnings of exudyn.diagnostics from Python and C++, printed, suppressed, stored (#3711)
        'solverStatisticsTest.py':1779, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 1980; new 2026-12-20: exudyn.diagnostics.solverStatistics, the counts of generalized-alpha, DOPRI5 and the static solver (#4306)
        'standardMaterialsTest.py':21.699239032800925, #2026-12-03: the static solver scales the constraint equations for the sparse LU, 5e-12 from EXUdense (#3863), before 21.69923903285693; 2026-12-03: the element matrices of linearKinematics computed once (#3857), before 21.699239032853395; 2026-11-29: the static Newton iteration to the round-off level, the deflection not rounded: one step with the numerical Jacobian left 1e-6, which the fast module on Linux moved (#3784), before 21.699251; new 2026-11-25: StandardMaterial of exudyn.materials, the groups, a cantilever of copper and titanium (#3720)
        'ANCFBeamJacobianTest.py':16.64686859678111, #new 2026-11-25: the ODE2 Jacobian of ObjectANCFBeam against a numerical one, 2 and 3 nodes, damping, reference strains (#3213)
        'libraryErrorsTest.py':3, #new 2026-11-25: the errors of the Python library raise, the warnings counted once; SolidOfRevolution with nTiles < 2, the convexity of Generatrix2Polynomial (#3716)
        'rollerChainPolygonEffectTest.py':0.964597, #new 2026-11-22: the polygon effect of a roller chain, the speed of the strand against the exact kinematics (#3636); 10 links on the sprocket (#3637)
        'solidPlasticStrainNodesTest.py':0.01318538, #2026-12-12: HistoryLocal of all 7 variables at the nodes and in the view, result unchanged (#4084); new 2026-11-18: the plastic strain at the nodes from the field of the integration points (#3596)
        'contactSphereTorusRollingTest.py':7.500477427583085, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 7.500477418240217; new 2026-11-18: rolling resistance of ContactSphereTorus, the angular velocity after 0.5 s (#3547)
        'raytracerNOGLFWtest.py':0.27836450211731,                  #2026-12-18: the coordinate system in front of the ellipsoid that hid it, as OpenGL draws it (#4272); before 0.28115402115529; 2026-12-13: the texts drawn with the mean of the font pixels each pixel covers (#4129); before 0.28116347876044; 2026-12-12: lines drawn in steps of at most one pixel, 180 of 108000 pixels of the edges (#4091); before 0.28118192946363; 2026-12-11: the reflected rays of the chrome floor start off the surface (#4026); before 0.28115557230831; 2026-11-12: soft shadows sampled on a rotated spiral, adaptive, depth-aware filtering, transparent occluders, relative shadow-ray offset (#3470-#3477); before 0.28013531271596; 2026-10-10: the edges of the bricks in front of the focal plane are drawn (#2951); before 0.28161678591179; 2026-10-01: the node of the rigid body is raytraced as a sphere (#2709); new 2026-01-03
        'reevingSystemSpringsTest.py':2.215664398430641, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 2.2156643963423805; 2026-11-11: the common tangent of two sheaves normalizes nB by its own length (#3412), before 2.2155575717433043; 2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before 2.215557571743304;new 2023-07-17 (old solution contained compression forces: 2.213190117855691),
        'helicalJointTest.py':62.32477543283614, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 62.3247754312461; new 2026-11-11 (#3421, #3422)
        'screwGraphicsTest.py':0.9068896291331781, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.9068896323640016; new 2026-11-11 (#3425)
        'involuteGearMeshTest.py':5.986171417247471, #2026-12-21: the flank of InvoluteGear sampled from its start to its end with the pitch point, the tooth thickness exact, 1000 teeth and 3 points per flank (#4336), before 5.779880890315486; new 2026-12-12: the tooth thickness of InvoluteGear on the pitch circle, external and internal, the outline of many teeth, the ring drawn; the play of the drawn teeth against InvoluteGearMesh at a larger center distance and with thinned teeth, the refusals (#4098)
        'pardisoSolverTest.py':6.488142024986682, #new 2026-11-11: LinearSolverType.PardisoMKL and the sleeping workers (#3431, #3428); the same with and without MKL
        'parallelSubstitutionTest.py':119.33631608827318, #new 2026-11-11: exu.special.solver.parallelSubstitution (#3432)
        'persistentThreadsTest.py':9.803795126547822, #new 2026-11-11: exu.special.solver.StartPersistentThreads (#3437)
        'threadPlacementTest.py':-5.988047563090855, #new 2026-11-13: exu.special.solver.pinThreadsToCores and workersIdleSpinTime (#3494)
        'parallelResidualTest.py':-7.298045513530521, #new 2026-11-13: objects, loads, reaction forces and algebraic equations of a residual in one parallel region (#3494)
        'userNodeMarkerTest.py':0.4647887105261809, #new 2026-11-14: MarkerNodeUser, a coordinate marker on several nodes by user functions (#3236)
        'explicitEulerParametersTest.py':2.3286083, #new 2026-11-14: the explicit solvers with NodeRigidBodyEP, the constraint on the acceleration level and the projection, against generalized-alpha (#3507)
        'userKinematicTreeTest.py':1.43516409, #2026-11-29: shorter (#3798), before 1.76153993; new 2026-11-14: UserItemCreator.CreateKinematicTree against mbs.CreateKinematicTree (#3508)
        'kinematicTreeJointForceTest.py':61.25700339940642, #new 2026-12-03: the joint reaction and the external force of the links of a kinematic tree by SensorKinematicTree against Newton-Euler (#1989)
        'kinematicTreeLinkForcesTest.py':2.188611459222069, #new 2026-11-14: linkForces and linkTorques of ObjectKinematicTree against loads on MarkerKinematicTreeRigid, the arguments of mbs.CreateKinematicTree (#3509, #3510)
        'vectorListsTest.py':3735.0, #new 2026-11-14: Vector2D/3D/6DList and Matrix3D/6DList iterate, raise IndexError and copy a list of their own type (#3512)
        'userKinematicTreeFloatingBaseTest.py':1.40790132,#2026-11-29: shorter (#3798), before 4.01166858; 
        'robotUserKinematicTreeTest.py':9.69545673, #2026-12-02: the control starts at the trajectory (#3842), before 9.69545549; 2026-11-29: the end stop recommends the step to the switch (#1415), before 9.69545127; new 2026-11-15: Robot.CreateKinematicTree with a UserItemCreator against ObjectKinematicTree: TX2-90L with control, friction, end stop and sensors, ANYmal on a floating base, SymbolicSystem (#3519)
        'userKinematicTreeParametersTest.py':2.61057246, #new 2026-11-15: UserItemCreator.SetKinematicTreeParameter in a preStepUserFunction against mbs.SetObjectParameter of ObjectKinematicTree (#3518)
        'userKinematicTreeJointsTest.py':1.233388, #2026-11-29: shorter (#3798), before 4.09659912; new 2026-11-15: the revolute, prismatic and spherical joints of UserItemCreator on the markers of the user kinematic tree against the built-in items, SymbolicSystem (#3517)
        'userKinematicTreeSymbolicSystemTest.py':2.11965789, #new 2026-11-15: the user kinematic tree with its markers, connectors, a distance constraint and loads in SymbolicSystem (#3515)
        'userKinematicTreeMarkerTest.py':25.15828016, #new 2026-11-14: UserItemCreator.AddKinematicTreeMarker against MarkerKinematicTreeRigid, connectors, loads, sensor, joint, GeneralContact (#3513) #new 2026-11-14: UserItemCreator.CreateKinematicTree on a floating NodeRigidBodyEP against ObjectKinematicTree, implicit and explicit (#3511)
        'itemHandlesTest.py':-0.42716691117748506, #new 2026-12-04: the item handles, oMass.mass, oSpring.markerNumbers, oSpring.visualization, sensor.GetValues(), and the parameter IDs (#3878)
        'materialHandlesTest.py':-0.012251956197463804, #new 2026-12-04: the material handles, mSteel.youngsModulus, mSteel.damping.beta, dict(mSteel), the parameter IDs of the material paths, a block solved with Young's modulus doubled through the handle (#3883)
        'caughtErrorRendererTest.py':22, #new 2026-12-12: an Exudyn error caught by the script does not stop the render window, the number of errors caught (#4082)
        'rendererDiagnosisTest.py':356, #new 2026-12-20: SC.renderer.GetDiagnosis, the triangles and lines of the scene as CTRL+F2 shows them (#4295)
        'viewHideMbsTest.py':0.0, #new 2026-11-11: view0.scene.hideMbs, the number of failed checks (#3442)
        'robotCamerasTest.py':0.0, #new 2026-12-16: the images of two cameras from one view without a window, the number of failed checks (#4234)
        'objectFFRFsparseMassMatrixTest.py':0.003021880711304735, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.0030218806901878416; new 2026-11-12: ObjectFFRF.sparseMassMatrix, the mass matrix as triplets (#2183, #3449)
        'linearSolverDropThresholdTest.py':0.8802969138869624, #2026-12-21: the connector Jacobians with dv/dq and domega/dq of the markers (#4319), before 0.8802969138878017; new 2026-11-12: linearSolver.dropThreshold, the near-zero entries of the sparse Newton Jacobian left out (#3448)
        'objectFFRFtaitBryanTest.py':0.451995135408343, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.4519951374422514; new 2026-12-11: ObjectFFRF on Tait-Bryan angles, the free rotor spinning and tilting against the rigid body and Euler parameters, the Jacobian with the terms of dG/dt theta_t (#4045)
        'objectFFRFanalyticJacobianTest.py':0.00011154128519423781, #2026-11-29: shorter (#3798), before 0.002746006960099919; new 2026-11-12: the analytic ODE2 Jacobian of ObjectFFRF against numericalJacobian = True (#3447)
        'objectFFRFreducedOrderMarkerModesTest.py':0.06127724952195418, #2026-11-20: the tangent operator as the rate of the rotation (#3451), a BestFit case (#3613); new 2026-11-12: ObjectFFRFreducedOrder.precomputeMarkerModes, the superelement markers from the weighted modes, HCB RBE2/RBE3 with 0-11 eigenmodes (#2184, #3450)
        'raytracerDuringSolveTest.py':2, #new 2026-11-12: the raytracer on threads of its own while the solver runs on 4 threads, images on 1 and 4 threads equal (#3438)
        'reevingSystemTangentTest.py':3.025965077828625, #new 2026-11-11: the common tangent of two sheaves with non-parallel axes (#3412)
        'relativeRotationTranslationMechanism.py':1.509631854432171, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 1.509631854432837; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 1.509631854432179; new 2026-09-11
        'resultsMonitorTest.py': 1.0,                               #new 2026-09-19; exudyn.misc.resultsMonitor: the four file types, incremental reading, the CLI return codes
        'revoluteJointPrismaticJointTest.py':1.253880671011551, #2026-12-21: the connector Jacobians with dv/dq and domega/dq of the markers (#4319), before 1.2538806710115; 2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 1.253880679636874; 2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before 1.253880679636513; 2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 1.253880679636072; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 1.253880679925025; 2026-10-02: rigid joints on the connector interface, reaction forces summed in another order (#2745), before 1.2538806799241744;    #new 2022-07-11 (CState Parallel); #changed to some analytic Connector jacobians (CartSpringDamper), implicit solver (modified Newton restart, etc.); before 2022-01-18: 1.2538806799243265,
        'robotTrajectoryProfilesTest.py': 24.364104965254423, #new 2026-11-05: ProfilePolynomial5, ProfileCartesianLinear on the Staubli TX2-90L (#3262)
        'rigidBody2Dtest.py':-0.5055295731320579, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before -0.5055295700922421; new 2025-02-05: added arbitrary COM to 2D rigid body
        'rigidBodyAsUserFunctionTest.py':8.95086527155215,
        'rigidBodyCOMtest.py':3.40943146778522, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 3.4094315141663936; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 3.409431467726291
        'rigidBodySpringDamperIntrinsic.py':0.5475337606162911, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.5472368462738424; 2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before 0.5472368463087868; 2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 0.5472368463072981; 2026-11-02: the hydraulic actuator and the intrinsic rigid-body spring-damper on the connector interface (#3201), before 0.5472368463287056; 2026-10-01: on the connector interface (#2745), round-off of the projection; before 0.5472368462985283; new 2023-11-30 (intrinsic formulation for rigid body spring damper)
        'rollingCoinTest.py':1.068186970681579, #2026-11-06: the initial accelerations with C_q v of the velocity-level constraints (#574), before 1.0634381189351096; 2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 1.0634381189361193; until 2024-04-29 (without force): 0.0020040999273379673
        'rollingDiscTangentialForces.py':1.034201736828039, #2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before 1.034201735216242; 2026-11-06: the initial accelerations with C_q v of the velocity-level constraints (#574), before 1.034201738566985; 2026-11-06: the term of the initial velocities in the initial accelerations along the motion, with the part along the Euler parameters (#3289), before 1.0342017423165806; 2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 1.0342017348669337; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 1.034201740283854; 2026-10-02: JointGeneric on the connector interface, reaction forces summed in another order (#2745), before 1.034201740253807; #2026-10-01: constraints on the connector interface, reaction forces summed in another order (#2745), before 1.0342017404650015;        #new 2024-05-04: RollingDiscPenalty: switch to local computation of tangential forces
        'rollingCoinPenaltyTest.py':0.034688874770541424, #2026-11-11: the rolling friction against the velocity of the trail of the tilted coin (#926), before 0.03489603106780028; 2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 0.03489603106786523; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 0.03489603106322919; 2026-11-02: the contacts on the connector interface with dv/dq (#3201); before 0.03489603106786701
        'rotatingTableTest.py':7.838280051249916, #2026-12-21: the connector Jacobians with dv/dq and domega/dq of the markers (#4319), before 7.838280050939175; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 7.838280045161607; 2026-11-02: the contacts on the connector interface with dv/dq (#3201); before 7.838280044952864; 2026-10-15: step size 0.0025 instead of 0.005, the drift of TrapezoidalIndex2 below constraintDriftTolerance (#565); before 7.838680414273868; 2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before 7.838680414273867;2026-10-01: Jacobian of the rigid-body spring-damper by AD (#2745), before 7.838680375029852; until 2024-05-04 (before slight change in RollingDiscPenalty): 7.838680371309492
        'scissorPrismaticRevolute2D.py':27.20255648904434, #2026-12-21: the connector Jacobians with dv/dq and domega/dq of the markers (#4319), 48 Newton iterations more, as with the numerical Jacobian of 2022, before 26.722556541316987; 2026-11-01: the analytic connector Jacobians, 48 Newton iterations fewer, as forODE2Connectors has no effect (#3205); 2022-07-11 (CState Parallel): 27.202556489044277
        'sensorUserFunctionTest.py':45.0,            
        'serialRobotFullNewtonTest.py':3190.162112154438, #full Newton on the stiff PD controllers of the Puma560: the connector Jacobians with dv/dq and domega/dq (#4319)
        'serialRobotTest.py':-0.771674508082843, #2026-12-21: the connector Jacobians with dv/dq and domega/dq of the markers (#4319), before -0.7716745076365368; 2026-12-02: the control starts at the trajectory (#3842), before -0.7716745035626993; 2026-11-08: Robot.SetControl with the static compensation of the trajectory (#3363), the torques with the sign of the joint
        #value changed 2026-09-18 (#2502): the joint helpers now
        #convert the joint position with a fixed summation order, so this result no longer
        #depends on which numpy release built the marker positions. It is the value numpy
        #2.2.4 produced and the one an explicit sum produces; the old 7.256859912845965 was
        #what numpy 2.4.6's matmul happened to give
        'sliderCrank3Dbenchmark.py':5.791191493851774, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 5.791191498693422; 2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before 5.791191498592315; 2026-11-12: CreateRigidBody transforms the initial angular velocity of the rotation vector node without np.dot, the same bits on every platform and in both modules (#3482), before 5.7911914993916; 2026-11-06: the term of the initial velocities in the initial accelerations along the motion, with the part along the Euler parameters (#3289), before 5.791191505820713; 2026-11-06: the composition of rotation vectors without the quantization of small angles (#3288); before 5.7911915103432765; 2026-11-05: the IFToMM model of 2026 (#2326) - Lie group nodes, joints in the body frames, generalized-alpha with the default spectral radius - replaces the former model (Euler parameters, 7.2568600591641665); tEnd 0.5 of the 5 s of the benchmark
        'sliderCrank3Dtest.py':3.3642761735819824, #2026-11-10: the joints with analytic derivatives, the velocity level by the twists (#2884), before 3.3642761737162674; 2026-11-06: the term of the initial velocities in the initial accelerations along the motion, with the part along the Euler parameters (#3289), before 3.3642761721569; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 3.364276178092191
        'sliderCrankFloatingTest.py':0.5916491630726964, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.5916491633788337
        'solverExplicitODE1ODE2test.py':2.0696926769200483, #2026-11-06: the PI step size controller and the absolute values in the error scale of DOPRI5, smaller errors (#3245); before 3.3767933275918964; new 2022-07-11 (CState Parallel); 
        'sparseMatrixSpringDamperTest.py':-0.06779862812271391,     #changed to analytic Spring-Damper jacobian (missing d(vel)/dpos term): -0.06779862983767654,
        'sphereTriangleTest2.py':4.179866019687433, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 4.179827906726448; 2026-12-03: the slip regime of the friction below frictionProportionalZone proportional (#3841), before 4.180180371867295; 2026-12-02: no friction of a pulling normal force (#3847), before 4.356252080611672; 2026-11-25: a reduced step starts from the state of the start of the step (#3717), before 4.356250093803567; 2026-11-18: the Jacobian update after a switch of a contact (#3574), before 4.356250090534825;2026-11-11: the substitution by the rows of the factors (#3441); before 4.356250090534689; 2026-11-06: the composition of rotation vectors without the quantization of small angles (#3288); before 4.356293936759868; 2026-11-02: the rigid body's own Jacobian by automatic differentiation (#3209), before 4.356293936758741; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 4.356293936760721; 2026-11-02: the contacts on the connector interface with dv/dq (#3201); before 4.356293935400209; 2026-09-30: step size recommended also where a contact ends (#2109); before 4.35608275479331;                 #changed: 2026-01-23 (sparse acc(vel) initialization); new 2025-06-22
        'sphericalJointTest.py':4.409080443835897, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 4.409080445924648; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 4.409080446574851; 2026-10-01: constraints on the connector interface, reaction forces summed in another order (#2745), before 4.409080446575154;                  #new 2022-07-11 (CState Parallel);
        'springDamperUserFunctionTest.py':0.5062872273010876, #2026-10-11: initial values from exudyn.cMath and cUtilities (#2962, #2963); before 0.5062872273010924;
        'stiffFlyballGovernor.py':0.8962488779109433, #2026-11-06: the composition of rotation vectors without the quantization of small angles (#3288); before 0.8962488779114737; 
        'superElementRigidJointTest.py':0.01521720891407665, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.015217208913989099; before 2022-02-20 (accuracy of internal sensors is higher): 0.015217208913983024,
        'symbolicUserFunctionTest.py':0.10039884426884882,          #2023-12-13
        'symbolicModuleTest.py':0.9484129575069745,                 #2023-12-14
        'taskmanagerTest.py':-0.2456194178144424, #2026-11-06: the ODE1 coordinates start from their derivatives at the initial state (#3258), before -0.23406814273662005; 2026-10-29: the analytic Jacobian of ObjectGenericODE1 (#3167); before -0.23406814272950313; #2024-10-08
        'velocityVerletTest.py':4.365184132226787,                  #2024-10-07
        }

    return refSol


#%%+++++++++++++++++++++++++++++++++++++++
#test models that take noticeably longer than the rest: above 1.2 s in a suite of about 100 s serially (#3798). Data, not
#decorators: runTestSuite.py --fast and the pytest marker both read this
#list, so there is one definition. Update it when a model changes substantially.
def SlowTests():
    """the test models that take longest, with their seconds in a serial run of the suite (Windows, regular module,
    1.14.18, 2026-11-29, after the models were shortened, #3798); runTestSuite.py --fast skips them, and --parallel
    starts them first, longest first, so that none of them is left running alone at the end (#3497)"""

    return {
        'femParametricStiffeningTest.py': 8.0, #the Hurty-Craig-Bampton modes of four stiffness matrices twice (degree 2 and 3), the full mesh at five states (2026-12-11)
        'solidFEMFrameMotionTest.py': 5.5, #the spin-up of the full mesh and the eigenvalues of the rotating beam
        'solidFEMRotorTurningFrameTest.py': 1.5, #the rotor in the fixed and the turning frame in time, two dense complex eigenvalue problems (2026-12-13)
        'ffrfGeometricStiffeningTest.py': 3.6, #the spin-up beam three times, the rotor with two bases (2026-12-10)
        'ffrfHyperReducedLinkTest.py': 4.0, #the snapshots of the second interface in pairs of directions, the full mesh and two reduced links over 100 steps (2026-12-13)
        'ffrfSpinUpSolidTest.py': 3.3, #the spin-up of the full mesh, the reduced bodies and the beam, the training of the hyper-reduced body (2026-12-12)
        'ffrfRotorTwoDisksTest.py': 8.0, #the static whirl of the full mesh at three speeds, two reduced bodies over 0.3 s (2026-12-11)
        'femReducedCampbellTest.py': 2.5, #the sparse diagrams of the full mesh, plain and prestressed (2026-12-11)
        'interfaceSpringDamperFFRFTest.py': 3.5,
        'explicitSolversPostNewton2Test.py': 3.2,
        'interfaceJointFFRFTest.py': 2.6,
        'contactBeamImpactTest.py': 2.4,
        'symbolicImplicitRungeKuttaTest.py': 2.3, #the solvers of exudyn.symbolics in Python
        'objectFFRFtaitBryanTest.py': 1.9, #the tilting rotor as full mesh twice, its Jacobian four times (2026-12-11)
        'markerSuperElementCurveTest.py': 1.8,
        'rollerChainDriveTest.py': 1.5,
        'solidFEMMixedMeshTest.py': 1.5, #three bars as one mesh and as single elements, static and dynamic (2026-12-11)
        'ffrfParametricStiffeningRotorTest.py': 1.6, #the fit of two rotors and of the disk rotor with flipped modes, eleven short simulations and six Jacobians (2026-12-12)
        'symbolicTrapezoidalGGLStepSizeTest.py': 1.5,
        'pardisoSolverTest.py': 1.3,
        'ffrfRotorCampbellTest.py': 1.3, #the eigenvalues of the full mesh at four speeds
        'contactSoftSolidSphereTest.py': 1.2,
        'symbolicScalarExportTest.py': 1.2,
        'contactPrimitivesTableTest.py': 1.2,
        'generalContactImplicitFrictionTest.py': 2.7, #five models, each with RK44 and two implicit solvers (2026-12-14)
        }


#%%+++++++++++++++++++++++++++++++++++++++
#test models that --parallel runs in the interpreter of the suite, after the others, as a serial run does: their results
#depend on the threads of the BLAS of numpy and scipy, which the parallel interpreters run with one thread each, so
#that they would differ from the reference by round-off (1e-13 to 1e-12, #3798)
def SerialTests():
    """name -> reason"""
    return {
        'solidFEMMassStiffnessTest.py': 'the eigenfrequencies of the block mesh, through the linear algebra of numpy',
        'ANCFThinPlateSchwabPlateTest.py': 'the eigenfrequencies by scipy',
        'femModelSetsTest.py': 'the dense eigenfrequencies of the block mesh, through the linear algebra of numpy',
        'gmshImportTest.py': 'the dense eigenfrequencies of the imported mesh, through the linear algebra of numpy',
        'matrixMarketImportTest.py': 'the eigenfrequencies of the read matrices, through the linear algebra of numpy',
        'ansysArchiveImportTest.py': 'the dense eigenfrequencies of the imported mesh, through the linear algebra of numpy',
        'ansysTextMeshRotorTest.py': 'the eigenfrequencies of the imported mesh, through the linear algebra of numpy and scipy',
        'solidElementHex8Test.py': 'the bending eigenfrequency of HEX8, through the linear algebra of numpy',
        'freeFreeDampingTest.py': 'the dense free-free eigenfrequencies of the reduced body, through the linear algebra of numpy',
        'solidElementPyramidTest.py': 'the bending eigenfrequency of PYRAMID5, through the linear algebra of numpy',
        'ffrfRotorTwoDisksTest.py': 'the free-free modes and the stiffening matrices of the rotor mesh, through the linear algebra of numpy',
        }


#%%+++++++++++++++++++++++++++++++++++++++
#test models that need an OPTIONAL package, i.e. one that is not in [project.optional-dependencies]
#'tests' or that a small CI runner should not have to install. A pull-request run can skip these
#(runTestSuite.py --fast, pytest -m 'not optionalPackage'), a nightly run must not.
#Derived 2026-09-16 from the imports of the models themselves.
def OptionalPackageTests():

    return {
        'ACFtest.py': 'ngsolve',
        'NGsolveCMStest.py': 'ngsolve',
        'NGsolveTetrahedraImportTest.py': 'ngsolve',
        'NGsolveBackendTest.py': 'ngsolve',
        'geometryTest.py': 'netgen',
        'geometryContactPairsTest.py': 'netgen',
        'geometryMultibodyTest.py': 'netgen',
        'geometryModelDescriptionTest.py': 'netgen',
        'geometryFlexibleBodiesTest.py': 'netgen',
        'FEMmaterialArgumentsTest.py': 'ngsolve',
        'allExudynModulesTest.py': 'stable_baselines3',  #the RL part; skipped without it
        }


#%%+++++++++++++++++++++++++++++++++++++++
#return the test models which exist but are deliberately NOT executed by the test suite,
#name -> reason. A reason is required: a bare exclusion list is how the set rotted in the
#first place, and a sentence per entry makes an unjustified
#exclusion visible when the file is read.
#
#Anything listed here is skipped by the coverage check. Anything NOT listed and not in a
#reference list makes the check fail - see testRunnerTools.CheckTestCoverage.
#The reasons are what a run of each file the way runTestSuite.py does showed, not a guess from the
#file name.
def DeliberatelyNotRun():

    return {
        #--- not headless: a hard 'useGraphics = True' AFTER the exudynTestGlobals block
        #    overrides the runner's False, so these open a render window and never return
        'modelLibrary.py':
            'the library of models for tests (GetModel), not a test model; modelLibraryTest.py runs it (#3257)',
        'ANCFoutputTest.py':
            'testIsActive = False after the line that reads it overrides the runner (timeout >300s)',

        #--- broken or drifted: they run, but what they produce cannot be used as a reference
        'ANCFBeamEigTest.py':
            'runs clean in 0.23s but its testResult line is commented out',
        'LieGroupIntegrationUnitTests.py':
            'its 10 tests pass, but it prints its results instead of setting testResult - give it '
            'one and it can be a test model',
        'createContactSphereSphere.py':
            'calls SolutionViewer although writeSolutionToFile=useGraphics, so it raises when '
            'run headless; the value -0.21704884156413973 is computed before the crash',
        'objectFFRFreducedOrderStressModesTest.py':
            'the stress-mode import needs the optional pyansys',
        'ACFtest.py':
            'needs the optional netgen/ngsolve and reads back a sensor file it does not write in '
            'this configuration',
        'simulatorCouplingTwoMbs.py':
            'did not finish within 300s headless; needs investigation before it can be a test',

        #--- unstable, not merely inaccurate
        'sphereTriangleTest.py':
            'the explicit integrator goes unstable in a certain configuration: 3.8226 on an '
            'AVX2 Windows build, 69880 on a baseline build and 59370 on Linux. A smaller step '
            'size removes the divergence but leaves a solution that looks wrong on inspection, '
            'so this is a model defect, not a tolerance question; phase R10 (#2466)',

        }

#%%+++++++++++++++++++++++++++++++++++++++
#return per-test factors which are multiplied with the global test tolerance,
#for tests which are known to be less reproducible than the rest
def TestExamplesToleranceFactors():

    tolFact = {
        'serialRobotTest.py': 100,                                  #the sparse linear solver EigenSparse
        #the energies after a dynamic run: -5.9e-11 (rel. 3.3e-12) with numpy 2.2 (venvP310, Windows, 2026-10-07) and on
        #Linux (WSL, 1.12.372) against the reference of numpy 2.4; a round-off difference, not a platform one (#2900)
        'energiesTest.py': 1e4,
        #through the linear algebra of numpy, whose versions and libraries (pip OpenBLAS, conda MKL) sum in other orders:
        #1e-13 to 1e-12 with numpy 2.2 of conda against the reference of numpy 2.4 of pip (release logs of 1.14.6, #3784)
        'userRigidBodyTest.py': 100,
        'userTetrahedronTest.py': 100,
        'interfaceLayerTest.py': 100,
        'modelLibraryTest.py': 100,
        'ANCFThinPlateSchwabPlateTest.py': 100,
        'markerSuperElementRigidBeamTest.py': 100,
        'interfaceSharedNodesTest.py': 100,
        'interfaceNodesOnLineTest.py': 100,
        'solidFEMInterfaceWeightsTest.py': 100,
        #the least squares of the interface coefficients (FEM GetInterface) differ by 1e-14 between numpy 2.3.4
        #and 2.5.5, the result by 4e-13 through the stiff clamping springs (#3912)
        'interfaceGenericODE2Test.py': 100,
        #the lowest eigenvalue of the dense generalized problem of a block mesh, lambda_max/lambda_min = 2.6e5 for HEX20:
        #the round-off of the Cholesky factor and of eigvalsh moves the eigenfrequency of 0.1 by up to 1.5e-11; 1.2e-11
        #between 1, 2, 4 and all threads of OpenBLAS with numpy 2.4.6, 4e-12 between the environments (#4112)
        'solidElementHex20Test.py': 2000,
        'solidElementWedgeTest.py': 2000,
        'solidElementReducedIntegrationTest.py': 2000,
        }

    return tolFact

#%%+++++++++++++++++++++++++++++++++++++++
#return the set of tests which are not reproducible across machines by their nature:
#  - contact and friction models, which are chaotic, so a different machine gives a
#    materially different error and the size of that error says nothing about correctness
#These tests are still executed and their failures are reported prominently, but they do
#NOT set the process exit code (see runTestSuite.py --exit-code), because an automated run
#which goes red at random is an alarm nobody reads.
#
#POPULATE FROM EVIDENCE, NOT FROM FILE NAMES: run the suite on Windows, Linux and macOS and
#compare the per-test ERROR values. Anything varying by orders of magnitude belongs here. A
#name match on contact/friction/eigen hits about a third of the suite and is far too coarse.
def SensitiveTests():

    sensitive = set([
        ])

    return sensitive

#%%+++++++++++++++++++++++++++++++++++++++
#return the set of tests with KNOWN, UNRESOLVED differences between Windows and Linux.
#
#These are contact and friction models whose results differ between the two platforms - some
#by little, some by a lot. The reference values are the Windows ones, so on Linux these tests
#report a failure which is real but already known, and is therefore excluded from the exit
#code ON LINUX ONLY. On Windows they must still pass: nothing here weakens the platform the
#reference values come from.
#
#This is deliberately separate from SensitiveTests(): those are non-deterministic everywhere
#and can never be pinned down, whereas these are reproducible differences with a cause that
#has not been found yet. They are scheduled for investigation of the revision plan;
#the list should SHRINK as they are resolved, and each entry removed is a real fix.
#
#Measured 2026-09-10 on manylinux_2_28 / cp313 / numpy 2.4.6, relative to the Windows
#reference values (Linux tolerance is 3e-11):
def UnresolvedOnLinux():

    #2026-10-10 (#2954): with the portable math functions, nine of the twelve entries agree with Windows to the last
    #bit (manylinux_2_28 / cp313 / numpy 2.5.3 in docker, and WSL / glibc 2.39 / numpy 2.2.4): coordinateSpringDamperExt,
    #rigidBodySpringDamperIntrinsic, rollingDiscTangentialForces, contactSphereSphereTest, sphereTriangleTest2,
    #generalContactFrictionTests, sliderCrank3Dbenchmark, generalContactImplicit1, computeItemTest - their differences
    #came from the math library.
    #2026-10-11 (#2963): the last three - generalContactCylinderTest, createSphereTriangleContact,
    #createSphereQuadContact - computed initial values and points with math.sin and math.cos of the platform; with
    #exudyn.cMath they agree with Windows to the last bit (WSL / glibc 2.39 / numpy 2.2.4)
    unresolved = set([])

    return unresolved

#%%+++++++++++++++++++++++++++++++++++++++
#the models whose result under the FAST module on Linux differs from that of the fast module on Windows, which
#AVX2ReferenceSolutionUpdate() holds, by more than the Linux tolerance of 3e-11: what UnresolvedOnLinux() is to the
#regular module, excluded from the exit code on Linux under the fast module only. Measured 2026-11-29 (#3784),
#manylinux_2_28 / cp313 / numpy 2.5.5 against Windows / Python 3.13; the regular module agrees on both platforms.
def UnresolvedOnLinuxFastModule():

    return set([
        'createSphereQuadContact.py',               #6.0e-9, contact switching
        'createSphereTriangleContact.py',           #1.0e-10, contact switching
        'geometricallyExactBeamRightAngleFrame.py', #4.1e-10, one Newton failure at step 218, then a smaller step
        'standardMaterialsTest.py',                 #4.7e-11 (relative 2e-12), static Newton at the round-off level
        ])

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def UnresolvedOnMacOS():
    """the models whose result differs on macOS by more than their tolerance

    What UnresolvedOnLinux() is to Linux. The reference values are the Windows ones, so a difference
    here is the same kind of reproducible platform difference and not a fault of the model. The set
    also applies to Linux on ARM (aarch64).

    Since the portable math functions (#2954) and Eigen without fused multiply-add on arm64 (#2990),
    macOS ARM gives the Windows results: V1.13.90.dev1, Python 3.13
    (tmp/MacOS/testSuiteLog_V1.13.90.dev1_darwin-ARM-64bit-P3.13.txt), all 193 test models and 94 mini
    examples within their tolerance, the models of this list with an error of 0 or 1e-16.
    V1.13.876.dev1: all 430 test models and 120 mini examples, contactPrimitivesTableTest with an error of 0.

    A model that is in this set and passes is not a problem: the set says "a difference here proves
    nothing", not "there must be one"."""

    unresolved = UnresolvedOnLinux() | set([
        #GitHub CI of 1.13.3 on cp314 only (numpy 2.5.3): the modes of the reduced order FFRF model come from numpy's
        #eigenvalue solver, not from Exudyn; passed with Python 3.13 on 2026-10-16 (#2919)
        'objectFFRFreducedOrderTest.py',        #rel. 1.3e-08
        #GitHub CI of 1.14.447 on macos-15 (#4221): the box tumbles over the edge of the plate, which amplifies round-off;
        #the fast module differs by 9.4e-4 as well, see AVX2ReferenceSolutionUpdate(); passes on Linux ARM
        'convexEdgeContactTest.py',             #4.7e-4
        #GitHub CI of 1.14.584 on macos-15, cp311 arm64 (#4355): many impacts on the shaken table amplify round-off of the
        #local-frame modified Newton; passes on Linux ARM
        'contactPrimitivesTableTest.py',        #2.4e-5
        ])

    return unresolved

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#return reference solutions for mini examples in dictionary
def MiniExamplesReferenceSolution():
    refSol = {
        #results after change to new Jacobian, diff about 1e-12
        'LoadMassProportional.py':-4.904999999999998,
        'MarkerSuperElementPosition.py':1.0039999999354785,
        'ObjectANCFCable2D.py':-0.5013058140308901,
        'ObjectANCFCable.py':-0.5013058140308919, #added 2023-10-15
        'ObjectConnectorSpringDamper.py':0.9733828995763039, #until 2022-01-25 (before analytical Jac for SpringDamper):0.9733828995759499,
        'ObjectConnectorCartesianSpringDamper.py':-0.0009999999999750209,
        'ObjectConnectorRigidBodySpringDamper.py':-0.5349299510886986, #2026-10-01: Jacobian by AD (#2745); the same in exudynCPPfast since 2026-10-09 (#2912)
        'ObjectConnectorLinearSpringDamper.py':0.0004999866342440002, #previously had error, did not run
        'ObjectConnectorTorsionalSpringDamper.py':0.0004999866342439671,
        'ObjectConnectorCoordinateSpringDamper.py':0.0019995154213252597,
        'ObjectConnectorGravity.py':1.0000000000000484,
        'ObjectConnectorDistance.py':-0.9861806727696236,
        'ObjectConnectorCoordinate.py':0.04999999999999982,
        'ObjectGenericODE2.py':1.0039999999354785,
        'ObjectGenericODE1.py':-0.8206847097689384,
        'ObjectGenericDAE.py':0.04641633228789453, #2026-11-06: the ODE1 coordinates start from their derivatives at the initial state (#3258), before 0.04815547453526271
        'ObjectUserBody.py':-4.904999999999998, #new 2026-10-12 (#2986)
        'ObjectJointRevoluteZ.py':0.49999999999999795,
        'ObjectJointHelicalZ.py':-2.44029850746268, #new 2026-11-11 (#3421): -F h t^2/(2 (Jzz + m h^2)) exactly
        'ObjectKinematicTree.py':-3.134018551808591,
        'ObjectMass1D.py':2.0,
        'ObjectMassPoint.py':2.0,
        'ObjectMassPoint2D.py':2.0,
        'ObjectRigidBody2D.py':4.356194490192344,
        'ObjectRotationalMass1D.py':2.0,
        #the objects (#2732)
        'ObjectGround.py':-0.09809999999999997,
        'ObjectRigidBody.py':1.094997864754158, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 1.0949978521569106
        'ObjectANCFBeam.py':-0.3381249577084063, #2026-11-25: the exact Jacobian of ObjectANCFBeam (#3213), before -0.3381249577076517
        'ObjectBeamGeometricallyExact2D.py':-0.3381249616596102,
        'ObjectBeamGeometricallyExact.py':-0.33812496093079464,
        'ObjectANCFThinPlate.py':-0.06986346700419381, #2026-10-13: the clamping joints act on the symmetric basis of the slopes (#2228), before -0.06987478663348738; 2026-10-05: material curvature measure, Gauss 5x5 (#2857); before -0.06987553667440825
        'ObjectSolidTetrahedron.py':0.0022812709519621777, #new 2026-11-16: one TET4 of a material item, statically loaded (#3453)
        'ObjectSolidElement.py':0.00047585077157430433, #new 2026-12-08: one HEX8 of a material item, statically loaded
        'ObjectSolidFEM.py':-0.005084353867814584, #new 2026-11-16: a cube of six TET4 as a mesh of a material item, under gravity, static (#3531)
        'ObjectReducedSolidForces.py':0.16770118109800644, #new 2026-12-12: one TET4 reduced to the stretch of a corner, the hyper-reduced force, static (#4104)
        'ObjectALEANCFCable2D.py':0.2500092945807542,
        'ObjectJointALEMoving2D.py':0.7249978132591198,
        'ObjectConnectorCoordinateSpringDamperExt.py':0.050495049504950505,
        'ObjectConnectorCoordinateVector.py':0.49999999999999867,
        'ObjectContactCoordinate.py':-0.000999999999999999,
        'ObjectContactCircleCable2D.py':-0.08340198524399384, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before -0.08340198465657866
        'ObjectContactFrictionCircleCable2D.py':-0.09630714639271877, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before -0.09630714358562675; 2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before -0.0963071435860746
        'ObjectContactSphereSphere.py':1.0999019,
        'ObjectContactSphereCylinder.py':0.29990189999999994, #new 2026-11-07 (#3320)
        'ObjectContactCylinderCylinder.py':0.24984590488034125, #new 2026-11-07 (#3329)
        'ObjectContactCylinderTriangle.py':0.6660221966958427, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.6660221958696484; 2026-12-03: the slip regime of the friction below frictionProportionalZone proportional (#3841), before 0.6660221951482568; 2026-11-18: the Jacobian update after a switch of a contact (#3574), before 0.6660221951420814;new 2026-11-07 (#3329)
        'ObjectContactPrimitiveConvex.py':0.29979453984045523, #new 2026-11-08 (#3364)
        'ObjectContactConvexConvex.py':0.2998038, #new 2026-11-07 (#3331)
        'ObjectContactConeCone.py':0.19979453984045525, #new 2026-11-07 (#3332)
        'ObjectContactConeTriangle.py':0.09979453984045523, #new 2026-11-07 (#3332)
        'ObjectJournalBearing.py':-8.021494411272222e-05, #2026-12-13: the planar journal, a 2D rigid body (#4136), before -8.02141824739392e-05; 2026-12-13: the friction torque slows the journal (#4115), before -7.819684920039933e-05; 2026-12-13: filmBoundary=ZeroPressure the default (#4114), before -7.819684920461297e-05; new 2026-11-07 (#3335)
        'ObjectContactSphereTriangle.py':0.09990189999999996,
        'ObjectContactSphereTorus.py':0.10101,
        'ObjectContactCurveCircles.py':0.09934293888474853, #2026-11-25: a reduced step starts from the state of the start of the step (#3717), before 0.09934293899304791; 2026-11-22: the integral model (#3634), before 0.09949999999999998
        'ObjectConnectorRollingDiscPenalty.py':-1.9999976933948558, #2026-11-02: the contacts on the connector interface with dv/dq (#3201); before -1.999997689449951
        'ObjectJointRollingDisc.py':-1.9999976540123938,
        'ObjectJointGeneric.py':-3.134020198305019, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before -3.134020197105706; 2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before -3.134020197069104; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before -3.134020196852591
        'ObjectJointPrismaticX.py':0.999999999999996,
        'ObjectJointSpherical.py':-0.003786191457463467, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before -0.003786192057099639; 2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers (#3867), before -0.003786192075409292; 2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before -0.003786192183655731
        'ObjectJointRevolute2D.py':-3.133419660916723, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before -3.133419661240955
        'ObjectJointPrismatic2D.py':0.24999999999999895,
        'ObjectJointSliding2D.py':1.0999999999999979,
        'MarkerBeamCurve.py':1.2,
        'ObjectContactSphereCurve.py':0.1499018999999999, #new 2026-11-23 (#3658)
        'ObjectContactSphereSurface.py':0.0999018999999999, #new 2026-11-26 (#3746)
        'ObjectContactCurveTriangle.py':0.019852081369420734, #new 2026-11-24 (#3699)
        'ObjectContactCurveSurface.py':0.019852081369420734, #new 2026-12-01 (#3833)
        'ObjectContactSurfaceSurface.py':0.099995095, #new 2026-12-01 (#3834)
        'ObjectContactCurveCurve.py':0.03987672390427313, #new 2026-11-23 (#3662)
        'ObjectContactCircleCurve.py':0.21997534478085465, #new 2026-11-24 (#3674)
        'MarkerSuperElementCurve.py':1.2000000000000002,
        'ObjectJointCurve.py':0.6250000000000014,
        'ObjectJointCurve2D.py':0.12297698118165512, #2026-12-21: the position equations of ObjectJointCurve in the local frame of modified Newton (#4320), before 0.1229770150174685; 2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.12297704101154812
        'ObjectConnectorReevingSystemSprings.py':-0.9999999999998965,
        'ObjectConnectorUser.py':0.07074575611653322, #new 2026-10-23 (#2975)
        'ObjectJointUser.py':1.0, #new 2026-10-24 (#2976)
        'MarkerBodyUser.py':0.07074575611265864, #new 2026-10-24 (#3065); renamed from MarkerUser.py 2026-10-26 (#3103); 2026-11-04 with its positionJacobianUserFunction instead of central differences, 7e-12 (#3107)
        'MarkerNodeUser.py':-0.5, #new 2026-11-14 (#3236)
        'ObjectConnectorHydraulicActuatorSimple.py':1.0,
        #the markers, loads and sensors (#2732)
        'MarkerBodyMass.py':-4.904999999999998,
        'MarkerBodyPosition.py':-0.1,
        'MarkerBodyRigid.py':0.01000000000259357, #2026-11-02: the local Jacobians along the Euler parameters, the reaction forces of the system-wide one by lambda (#3201), before 0.009999999998437646; 2026-10-01: Jacobian of the rigid-body spring-damper by AD (#2745), before 0.010000000002617884
        'MarkerNodePosition.py':-0.49698039550402484,
        'MarkerNodeRigid.py':0.9999999999999968,
        'MarkerNodeCoordinate.py':0.1,
        'MarkerNodeCoordinates.py':0.49999999999999867,
        'MarkerNodeODE1Coordinate.py':0.6321205587976437,
        'MarkerNodeRotationCoordinate.py':2.0,
        'MarkerBodiesRelativeTranslationCoordinate.py':0.3,
        'MarkerBodiesRelativeRotationCoordinate.py':2.0,
        'MarkerRelativeTranslationCoordinate.py':0.3,
        'MarkerRelativeRotationCoordinate.py':2.0,
        'MarkerSuperElementRigid.py':0.49999999999999795,
        'MarkerSuperElementInterface.py':0., #new 2026-11-25 (#3733)
        'ObjectJointInterface.py':-78.47999999999999, #new 2026-11-26 (#3742)
        'ObjectConnectorInterfaceSpringDamper.py':0.1999999999969208, #2026-11-26: a layer at four points (#3743), before 0.20000000000197563; new 2026-11-25 (#3733)
        'MarkerKinematicTreeRigid.py':0.24999999999999897,
        'MarkerRigidCurve.py':0.5,
        'MarkerShellSurface.py':1.25, #2026-12-02: renamed from MarkerPlateSurface, two-sided on the midsurface (#3837), before 1.26; new 2026-11-26 (#3749)
        'MarkerSuperElementSurface.py':2., #new 2026-11-26 (#3749)
        'MarkerNodesSurface.py':-0.0020000000000000018, #new 2026-12-09 (#3977)
        'MarkerRigidSurface.py':1.5, #new 2026-11-26 (#3746)
        'MarkerObjectODE2Coordinates.py':0.49999999999999795,
        'MarkerBodyCable2DCoordinates.py':1.0999999999999979,
        'MarkerBodyCable2DShape.py':-0.08340198524399384, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before -0.08340198465657866
        'LoadForceVector.py':0.24999999999999897,
        'LoadTorqueVector.py':0.9996439640915146, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.9996439632248505
        'LoadCoordinate.py':0.16667520761043855,
        'LoadDistributed.py':0.2195121951219512,
        'LoadSurfacePressure.py':-0.0020000000000000018, #new 2026-12-09 (#3976)
        'SensorNode.py':2.0,
        'SensorObject.py':10.000000000000009,
        'SensorBody.py':0.7, #2026-10-01: the body at [0.5,0.2] (#2764); before 0.5
        'SensorSuperElement.py':0.499999999999998,
        'SensorKinematicTree.py':0.749999999999999,
        'SensorMarker.py':0.9999999999999999,
        'SensorLoad.py':-2.0,
        'SensorUserFunction.py':2.23606797749979,
        #the nodes (#2732)
        'Node1D.py':1.99999999999999,
        'NodeGenericData.py':0.051,
        'NodeGenericODE1.py':0.36787944120235555,
        'NodeGenericODE2.py':1.0999997699320834,
        'NodePoint.py':3.5,
        'NodePoint2D.py':-2.9049999999999967,
        'NodePoint2DSlope1.py':-0.3333332497979799,
        'NodePointGround.py':0.10000000000000009,
        'NodeUser.py':0.8414709848078965, #new 2026-10-18 (#2974)
        'NodePointSlope1.py':-0.3333332497979799,
        'NodePointSlope12.py':-0.06986346700419381, #2026-10-13: the clamping joints act on the symmetric basis of the slopes (#2228), before -0.06987478663348738; 2026-10-05: material curvature measure, Gauss 5x5 (#2857); before -0.06987553667440825
        'NodePointSlope23.py':-0.3381249577084063, #2026-11-25: the exact Jacobian of ObjectANCFBeam (#3213), before -0.3381249577076517
        'NodeRigidBody2D.py':3.0,
        'NodeRigidBodyEP.py':1.570788051117979, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 1.5707880511569134
        'NodeRigidBodyRotVecLG.py':1.5707963267948846, #2026-11-06: the composition of rotation vectors (#3288); before 1.5707963267949465; 
        'NodeRigidBodyRxyz.py':1.5707963267948934,
        }
    import exudyn as exu

    if 'experimentalNewSolver' in exu.sys: #needs some corrected results
        refSol['ObjectConnectorRigidBodySpringDamper.py'] = -0.5349299542344889 #diff to other solvers: 3.6e-9

    
    return refSol




def PerformanceTestsReferenceSolution():

    refSol = {
        #the file-level value of a model with several runs is the result of its LAST run; the
        #single runs below are what is actually judged (#2460)
        #split out of TestModels/contact/generalContactSpheresTest.py (#2513);
        #the value is unchanged, because the copy keeps the branch the performance run took
        'generalContactSpheresPerf.py': -1.779402864432933, #2026-09-16: performance run shortened to tEnd*0.2; before: -5.98425321234168
        'perf3DRigidBodies.py':4.541173417942123, #2026-09-16: tEnd 1 -> 0.7; before: 5.307943301446709
        'perfObjectFFRFreducedOrder.py':21.008631024412047, #2026-12-17: modified Newton in the local frame (#4262), within the Newton tolerance, before 21.00863102425483
        'perfRigidPendulum.py':2.4256466332819606, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), within the Newton tolerance 1e-6 of the model over 1e6 steps (relativeTolerance 1e-10: 2.46843, the same in both frames), before 2.4735499258576223; 2026-12-04: the constraints scaled by the stiffness of the coordinates in the implicit solvers, within the Newton tolerance 1e-6 of the model (#3867), before 2.4735499221669413; 2026-11-06: the initial accelerations, the differences of fourth order summed in another order (#303), found by the performance tests at the checkpoint of #3299, before 2.4735499208275304; 2026-11-06: the term of the initial velocities in the initial accelerations by a central difference of fourth order (#3289), a long implicit run with inconsistent initial velocities, before 2.473544662086979; 2026-10-10: the portable math functions (#2954), a long implicit run that amplifies one ULP of sin/cos; before 2.473549926393305; 2026-10-08: modified Newton is the default of timeIntegration.newton since 2026-10-03 (#2815, #2900); before: 2.4735499200766586; changed to some analytic Connector jacobians (CartSpringDamper), implicit solver(modified Newton restart, etc.); before 2022-01-18: 2.4745344452543323,
        'perfSpringDamperExplicit.py':0.52,
        'perfSpringDamperUserFunction.py':0.5065575310983877,
        'perfConnectorInterface.py':1.887176681522813, #2026-11-06: the composition of rotation vectors (#3288); before 1.8871766817354405; new 2026-10-01 (#2745)
        'perfAccessFunctionsAD.py':439.41627874357835, #new 2026-10-02 (#2744)
        'perfLargeMassSpringChain.py':0.01426191722384829, #2026-09-16: rigid body chain, last run n=20000; before (mass points): 0.03136079550415616
        'perfSolidFEM.py':0.00010510777711939568, #2026-11-26: meshes of 3087 coordinates, 40 steps (#3752); before 4.906261501164709e-06; new 2026-11-16: ObjectSolidFEM, TET4 and TET10 on 1 and 8 threads (#3531)
        'perfGraphicsRigidBodies.py':10.20000000225, #new 2026-12-14: the graphics data of 1000 rigid bodies, built and drawn as instances of their meshes (#4179)
        'perfSymbolicSparseMatrix.py':18.257075598086132, #new 2026-11-29: the times of the symbolic sparse matrix products of symbolicSparseMatrixProductTest (#3798)
        'perfUserFunctions.py':0.6945286696349366, #new 2026-10-16: typical user functions, Python and symbolic (#2996); 2026-10-18: rigid6, ode1x6, mass6, preStep (#2982)

        #the single runs of the models that solve several sizes or thread counts. Measured
        #2026-09-16 on Windows cp313; deterministic (repeated runs bit-identical).
        #The three contact runs solve the SAME system with 1, 4 and 8 threads, so they share one
        #value - a deviation between thread counts is a finding, not a tolerance question.
        'generalContactSpheresPerf:nt1': -1.779402864432934,
        'generalContactSpheresPerf:nt4': -1.779402864432934,
        'generalContactSpheresPerf:nt8': -1.779402864432934,
        'perfLargeMassSpringChain:rigid-n1000-explicit' : 0.00969140311923411,
        'perfLargeMassSpringChain:rigid-n1000-implicit' : 0.02018347680683519,
        'perfLargeMassSpringChain:rigid-n5000-explicit' : 0.03706120534025104,
        'perfLargeMassSpringChain:rigid-n5000-implicit' : 0.01663000270673365,
        'perfLargeMassSpringChain:rigid-n20000-explicit': 0.01426191722384829,
        #the connector interface (#2745) - measured 2026-10-01 on Windows cp313
        'perfConnectorInterface:spring-n200-implicit':             8.22290006421909, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 8.222900066918616; 2026-11-02: the local Jacobians along the Euler parameters (#3201), before 8.222900067049855; 2026-10-08: modified Newton is the default of timeIntegration.newton since 2026-10-03 (#2815, #2900); before: 8.222900073211406
        'perfConnectorInterface:spring-n200-explicit':             6.071378918057476, #2026-11-06: the composition of rotation vectors (#3288); before 6.071378919533291
        'perfConnectorInterface:gravity-n200-implicit':            17.452516360952007,
        'perfConnectorInterface:coordinate-n1000-explicit':        0.9526968492542502,
        'perfConnectorInterface:rigid-n100-implicit':              1.5527250884249166, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 1.552725084801644; 2026-10-08: modified Newton is the default of timeIntegration.newton since 2026-10-03 (#2815, #2900); before: 1.552725088397863
        'perfConnectorInterface:rigid-n100-explicit':              1.887176681522813, #2026-11-06: the composition of rotation vectors (#3288); before 1.8871766817354405
        #typical user functions, each as Python and as symbolic function, which compute the same (#2996) - measured
        #2026-10-16 on Windows cp313
        'perfUserFunctions:spring-python':                0.05386283407605861,
        'perfUserFunctions:spring-symbolic':              0.05386283407605861,
        'perfUserFunctions:cartesian-python':             0.0014831340538506632,
        'perfUserFunctions:cartesian-symbolic':           0.0014831340538506632,
        'perfUserFunctions:load-python':                  0.010228708405763877,
        'perfUserFunctions:load-symbolic':                0.010228708405763877,
        'perfUserFunctions:generic6-python':              0.0021661492424455936,
        'perfUserFunctions:generic6-symbolic':            0.0021661492424455936,
        'perfUserFunctions:generic10-python':             0.0026733098226563758,
        'perfUserFunctions:generic10-symbolic':           0.0026733098226563758,
        'perfUserFunctions:generic100-python':            0.21138030449447787,
        'perfUserFunctions:generic100-symbolic':          0.21138030449447787,
        'perfUserFunctions:rigid6-python':                0.0008349292410866855,
        'perfUserFunctions:rigid6-symbolic':              0.0008349292410866855,
        'perfUserFunctions:ode1x6-python':                0.00032001095136912787,
        'perfUserFunctions:ode1x6-symbolic':              0.00032001095136912787,
        'perfUserFunctions:mass6-python':                 0.016573990749079354,
        'perfUserFunctions:mass6-symbolic':               0.016573990749079354,
        'perfUserFunctions:preStep-python':               0.047740963780680185,
        'perfUserFunctions:preStep-symbolic':             0.047740963780680185,
        #the graphics data of 1000 rigid bodies (#4179): the checksum of the triangles of GetGraphicsData, the same
        #for every run - measured 2026-12-14 on Windows cp313
        'perfGraphicsRigidBodies:getGraphicsData-n1000':         10.20000000225,
        'perfGraphicsRigidBodies:openGLFrame-n1000':             10.20000000225,
        'perfGraphicsRigidBodies:modernFrame-n1000':             10.20000000225,
        #the access functions of the bodies (#2744): hand-written, and for the cable the derivative of J^T f by automatic
        #differentiation - measured 2026-10-02 on Windows cp313
        'perfAccessFunctionsAD:rigidEP-n100-implicit':           1.5527250884249166, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 1.552725084801644; 2026-10-08: modified Newton is the default of timeIntegration.newton since 2026-10-03 (#2815, #2900); before: 1.552725088397863
        'perfAccessFunctionsAD:rigidRxyz-n100-implicit':         38.069780973674625, #2026-12-23: the connector Jacobians on body markers (#4319), before 38.0697809725236; 2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 38.06977882602512; 2026-10-08: modified Newton is the default of timeIntegration.newton since 2026-10-03 (#2815, #2900); before: 38.06978409054861
        'perfAccessFunctionsAD:rigidRxyz-n100-explicit':         39.70816787868968,
        'perfAccessFunctionsAD:rigid2D-n200-implicit':           333.2416865618659, #2026-12-23: the connector Jacobians on body markers (#4319), before 333.24168656202767; 2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 333.2416865462153; 2026-10-08: modified Newton is the default of timeIntegration.newton since 2026-10-03 (#2815, #2900); before: 333.2416865794323
        'perfAccessFunctionsAD:cable-n200-implicit':             0.14313283435263527, #2026-12-21: modifiedNewtonInLocalFrame True by default (#4305), before 0.14313283378374353; 2026-11-10: a cable of 10 m with a smooth initial velocity, which modified and full Newton give alike (#2914); before: 0.004663297110155585
        'perfAccessFunctionsAD:rigid2D-n200-explicit':           439.41627874357835,
        #the mesh of nonlinear tetrahedra on 1 and 8 threads, its tasks in the parallel loops (#3531) - measured
        #2026-11-26 on Windows cp313, meshes of 3087 coordinates (#3752); the threads with load balancing sum in another order
        'perfSolidFEM:tet4-threads1':                    0.00010326556325437952,
        'perfSolidFEM:tet4-threads8':                    0.00010326556325430441,
        'perfSolidFEM:tet10-threads1':                   0.00010510777711939568,
        'perfSolidFEM:tet10-threads8':                   0.00010510777711939568,
        }

    return refSol












#%%+++++++++++++++++++++++++++++++++++++++

#%%+++++++++++++++++++++++++++++++++++++++
#the SECOND reference set: what changes when the module carries the AVX2 vector extensions
#(#2470).
#
#The regular module exudynCPP is compiled for the baseline instruction set (#2466) and
#the values above are ITS values; exudynCPPfast additionally carries AVX2, and the AVX branches of
#Use_avx.h sum in a different order, which moves results. This dict is an UPDATE to the values
#above, not a copy of them: only the models that move by more than their tolerance appear here, so
#the two sets cannot drift apart for the other 80+ models.
#
#THIS LIST IS MEANT TO SHRINK. Most entries are last-digit rounding; the large ones are models
#which amplify it (stick-slip, rolling contact). Each entry is either explained and removed by a
#fix, or removed by choosing model parameters that do not amplify roundoff - see phase R10.
#Ordered by drift, largest first, so the worst offenders are the work list.
#
#The Linux fast module agrees except for UnresolvedOnLinuxFastModule().
#Recorded again 2026-11-06 from the fast-module suite of 1.13.406 (#3294): every model and mini example whose fast
#result differs from the regular value by more than its tolerance, 46 entries; recorded 2026-10-10 with the portable
#math functions (#2954). Recorded 2026-10-09 on Windows with the exudynCPPfast (AVX2) of 1.13.0 - cp310 and cp313 give identical values. The
#first record (2026-09-17) was not renewed when the regular values above moved (the modified Newton default #2815,
#the deterministic joint setup #2502, ...), so the fast-module suite of the 1.13 release failed on stale entries (#2912).
#Re-record from the '_fast' logs whenever the regular values move. The module reports its vector extensions in
#exudyn.config.Version(True); testRunnerTools.ModuleUsesAVX2() reads that.
def AVX2ReferenceSolutionUpdate():

    refSolAVX2 = {
        'generalContactFrictionTests.py':          12.022115875486731,        #drift 4.8e-03
        'convexEdgeContactTest.py':                2.838187597585863,         #drift 9.4e-04
        'contactPrimitivesTableTest.py':           11.521770342338304,        #drift 5.9e-04
        'generalContactCylinderTest.py':           12.246589711797922,        #drift 3.1e-04
        'contactBeamImpactTest.py':                8.700239,                  #drift 2.2e-04
        'sphereTriangleTest2.py':                  4.179975196100511,         #drift 1.5e-04
        'explicitSolversPostNewtonTest.py':        4.557770844507367,         #drift 1.1e-04
        'createJointAxisFeaturesTest.py':          16.781427025764398,        #drift 2.2e-05
        'contactSphereSphereTest.py':              0.4113703289637088,        #drift 3.0e-06
        'restartFileTest.py':                      -2.931848,                 #drift 1.0e-06
        'generalContactImplicit1.py':              0.7758156549599001,        #drift 8.9e-08
        'sensorBodyForceRigidBodyTest.py':         71.83373987773635,         #drift 4.5e-08
        'createSphereTriangleContact.py':          4.838926121418758,         #drift 2.8e-08
        'coordinateSpringDamperExt.py':            17.49830283328239,         #drift 2.8e-08
        'createSphereQuadContact.py':              1.1244630032585012,        #drift 1.9e-08
        'jointAxisFeaturesMarkersTest.py':         1.7975239245091568,        #drift 1.5e-08
        'computeItemTest.py':                      71.26280786192554,         #drift 4.6e-09
        'rollingDiscTangentialForces.py':          1.0342017408763016,        #drift 4.0e-09
        'helicalJointTest.py':                     62.32477542985392,         #drift 1.4e-09
        'journalBearingMixedFrictionTest.py':      11.761723668494747,        #drift 6.9e-10
        'sliderCrank3Dbenchmark.py':               5.7911914993141504,        #drift 6.2e-10
        'homogeneousTransformationParameterTest.py': 8.981932847919815,         #drift 4.3e-10
        'geometricallyExactBeamMassTest.py':       2.994207079492395,         #drift 1.7e-10
        'contactSphereTorusMomentumTest.py':       4.227231107256069,         #drift 1.4e-10
        'rigidBodySpringDamperIntrinsic.py':       0.5472368463346139,        #drift 6.1e-11
        'journalBearingTorqueTest.py':             12.99999416162628,         #drift 3.1e-11
        'geometricallyExactBeamRightAngleFrame.py': 3.3061810769871256,        #drift 3.0e-11
        'constraintScalingStiffTest.py':           -0.013202363569774653,     #drift 2.2e-11
        'ObjectJointSpherical.py':                 -0.0037861920752665108,    #drift 1.8e-11
        'fourBarMechanismIftomm.py':               0.17216652708895938,       #drift 8.9e-12
        'userConnectorContactTest.py':             26.27076970982698,         #drift 4.7e-12
        'ObjectContactFrictionCircleCable2D.py':   -0.09630714358200176,      #drift 3.6e-12
        'femSurfaceLoadTest.py':                   1.9160956880341808,        #drift 3.5e-12
        'contactCylinderTriangleRollingTest.py':   0.6730120458905576,        #drift 2.2e-12
        'sphereCylinderContactTest.py':            8.613788897723134,         #drift 1.9e-12
        'genericODE2matrixFormatsTest.py':         2.089237240674427,         #drift 1.9e-12
        'femConvertToTetrahedraTest.py':           -0.6735576582865885,       #drift 1.8e-12
        'generalContactImplicitFrictionTest.py':   31.265037387676585,        #drift 1.8e-12
        'ballBearingTest.py':                      0.036756018775660454,      #drift 1.8e-12
        'bricardMechanism.py':                     4.172189592782869,         #drift 1.6e-12
        'userMarkerTest.py':                       -0.35693486535366314,      #drift 1.4e-12
        'contactUserFunctionTest.py':              2.785234352110473,         #drift 1.1e-12
        'contactSphereTorusRollingTest.py':        7.500477418241087,         #drift 8.7e-13
        'userJointTest.py':                        28.406684578109786,        #drift 7.1e-13
        'standardMaterialsTest.py':                21.699239032801614,        #drift 6.9e-13
        'connectorRigidBodySpringDamperTest.py':   0.1827622474313096,        #drift 6.4e-13
        'generalContactSpheresTest.py':            -1.1138547720263723,       #drift 6.3e-13
        'contactCylinderCylinderRollingTest.py':   6.3212970149266,           #drift 4.5e-13
        'solidFEMRotorTurningFrameTest.py':        0.4433605120842931,        #drift 3.7e-13
        'rollingCoinTest.py':                      1.0681869706812361,        #drift 3.4e-13
        'sensorRotationVectorTest.py':             106.49857869220587,        #drift 3.4e-13
        'coordinateVectorNumericalJacobianTest.py': 0.7921083921835432,        #drift 3.1e-13
        'femEmbeddedPointTypesTest.py':            1.6001106031239125,        #drift 3.1e-13
        'ObjectJointGeneric.py':                   -3.1340201971054027,       #drift 3.0e-13
        'sphericalJointTest.py':                   4.409080445924361,         #drift 2.9e-13
        'markerSuperElementRigidSolidTest.py':     2.194253139584091,         #drift 2.7e-13
        'rollingContactComparisonTest.py':         13.17210153469142,         #drift 2.7e-13
        'roboticsMobileKinematicsTest.py':         21.795330169179376,        #drift 2.2e-13
        'sphereTrianglePlaneTest.py':              6.457012458029953,         #drift 2.0e-13
        'revoluteJointPrismaticJointTest.py':      1.2538806796370445,        #drift 1.7e-13
        'femEmbeddedPointTest.py':                 1.5974730206663823,        #drift 1.2e-13
        'robotFrictionEndStopsTest.py':            11.670965062986195,        #drift 1.0e-13
        'symbolicItemOutputTest.py':               3.4207948324001975,        #drift 9.6e-14
        'carRollingDiscTest.py':                   -0.2394004880420017,       #drift 9.4e-14
        'genericODE2test.py':                      0.03604546349916921,       #drift 8.0e-14
        'geometryTest.py':                         0.8279482049888728,        #drift 6.3e-14
        'ANCFcable2DuserFunction.py':              0.6015588367721201,        #drift 5.9e-14
        'masslessBodiesTest.py':                   -2.982326245562857,        #drift 5.8e-14
        'geometricallyExactBeam2DquadraticTest.py': 0.7426300926714134,        #drift 5.6e-14
        'coordinateSpringDamperExtImpactModelTest.py': 12.027286825237816,        #drift 5.5e-14
        'genericJointUserFunctionTest.py':         1.1922383980561109,        #drift 5.4e-14
        'contactComparisonTest.py':                4.773734739232131,         #drift 5.2e-14
        'ANCFslidingAndALEjointTest.py':           -4.426408498340312,        #drift 5.1e-14
        }

    return refSolAVX2

#%%+++++++++++++++++++++++++++++++++++++++
#models which only the REGULAR module exudynCPP can judge, name -> reason. This is not about
#accuracy: under exudynCPPfast the value such a model produces means something different, so it is
#not run there at all (#2470). Measured on 2026-09-17.
def NotJudgedOutsideRegularModule():

    return {
        'exceptionTypesTest.py':
            'it counts errors that were NOT raised, and exudynCPPfast compiles the range checks '
            'away - two of its ten cases legitimately raise nothing there; the point of the model '
            'is what a user gets from the regular module',
        'NGsolveCMStest.py':
            'it loads FEM data from the tracked testData/netgenTestMesh.pkl, which carries exudyn '
            'C++ types; under a second module the load raises \'type "Real" is already registered\', '
            'the model then REGENERATES the mesh - overwriting the tracked file - and its result '
            'moves by 2.4e-8 (#2469)',
        'raytracerUserFunctionErrorTest.py':
            'it counts the errors of a user function that arrive as exudyn.ModelError; exudynCPPfast does not '
            'wrap user functions in the catch that turns their errors into a ModelError, so the ValueError '
            'arrives as it is (#4167)',
        'caughtErrorRendererTest.py':
            'it counts the errors of user functions that arrive as exudyn.ModelError and are caught; under '
            'exudynCPPfast the error of the PreStepUserFunction arrives as the plain ValueError (#4167)',
        }

