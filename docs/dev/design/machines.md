# Machines: gear meshes, bearings, drivetrain, joints, bolted joints

A design note for the machine elements of Exudyn: gear meshes in three levels of detail, analytical rolling bearings,
the drivetrain components, the remaining joint features and bolted joints. The Python helpers go into
`exudyn.machines` (section 7); the C++ items are connectors on rigid markers, so that they work with rigid bodies and
with the rigid markers of flexible bodies (`MarkerSuperElementRigid`) alike.

*Sources: B3-B5 and B7 of ExudynFeatureSpecs_AnalysisAndObjects_revised.md, section 1 of
jointHydraulicReevingExtensions.md, the maintainer's list of 2026-12-21 (gear levels, bolted joints, bearings from
the literature). Bibliographic details marked (verify) are from memory and are checked before they are cited.*

## 1. What exists

| topic | available |
|---|---|
| gears | rigid ratio by `ObjectConnectorCoordinate` (factor); backlash and flank contact by `ObjectConnectorCoordinateSpringDamperExt` (`backlash`, `backlashStiffness`, `impactModel`; `Examples/gearBacklash.py`); involute geometry `machines.InvoluteGear`, `InvoluteGearMesh` (operating pressure angle, play), `Involute`, `InvInvolute`; the gear graphics; the demo `gearboxFlexibleFromCAD.py` with flexible shafts and wheels from CAD, whose mesh is a coordinate connector with the mesh stiffness plus tooth-force loads set per step |
| bearings | `machines.CreateBallBearing` / `GetBallBearingData` (balls and cage as bodies with contacts, detailed and slow); `ObjectJournalBearing` (hydrodynamic) with `SommerfeldNumber`, viscosity helpers |
| chains, belts | `RollerChain`, `RollerChainSprocket`, `RollerChainDrive`; belts with ANCF/ALE cables and contacts |
| joint axes | `JointAxisFeatures` on revolute, prismatic and generic joints: stiffness, damping, offsets (PD servo), limits, backlash, dry/static/viscous friction with a bristle model, servo constraint by `servoOffsetUserFunction`(`_t`); the joint coordinate over many turns (`internals/jointAxisFeatures.md`) |
| GenericJoint | `offsetUserFunction` and `offsetUserFunction_t` (velocity level, index 2) |
| flexible interfaces | `FEMmodel.GetInterface`, RBE2/RBE3 and the interface elements FlexibleIE, PolynomialIE, `MarkerSuperElementInterface`, `ObjectJointInterface`, `ObjectConnectorInterfaceSpringDamper` (`internals/interfaceElements.md`) |
| CAD | `exudyn.geometry`: STEP import, the multibody model from CAD, meshing by netgen (RG30) |
| threads | `machines.MetricThreadSizes`, `MetricThread` |

## 2. Gear meshes in three levels

All levels share the mesh geometry: base radii, operating pressure angle from the current centre distance, line of
action (inclined by the base helix angle for helical gears, giving the axial force), contact ratio; computed by
`GearGeometry` (section 7) from `InvoluteGear`/`InvoluteGearMesh`, not duplicated.

### 2.1 Level 1: rigid gears with gear-mesh forces - `ObjectConnectorGearMesh`

Two gears as rigid markers (of rigid bodies, or `MarkerSuperElementRigid` of flexible shafts); each rotates about the
local z axis of its marker. Replaces the rigid coupling by a force law along the line of action and couples rotation
and shaft/bearing displacement - what `gearboxFlexibleFromCAD.py` does by hand (a coordinate connector plus loads set
per step, without the coupling in the Jacobian).

1. Centre distance, direction of mesh: unit vector $\cv$ from gear 0 to gear 1 (current position), line of action
   $\nv$ from the operating pressure angle $\cos\alpha_w = (r_{b0} + r_{b1})/a$ (external gearing; internal with
   $r_{b1} - r_{b0}$); helical gearing: $\nv$ inclined by $\beta_b$ → axial force.
2. **Dynamic transmission error** along $\nv$: $\delta = r_{b0}\theta_0 + r_{b1}\theta_1 + (\uv_0 - \uv_1)\cdot\nv - e(\theta_0)$
   (θ continued over many turns as the relative rotation markers do; $e$ the static transmission error / flank
   modification).
3. **Force** with backlash $j$ and both flanks: $F = k(\theta_0)\,h(\delta) + d\,\dot\delta\,s(\delta)$ with the dead
   zone $h$ (back-flank contact automatically); damping only in contact, never pulling; the `impactModel` of
   `CoordinateSpringDamperExt` for the flank contact and the step size recommendation at the switch.
4. **Time-varying stiffness**: $k(\theta_0) = k_m[1 + \sum_i (a_i\cos(i z_0\theta_0) + b_i\sin(i z_0\theta_0))]$, or a
   user function; the mean $k_m$ and the harmonics from `MeshStiffnessISO6336` (single/double contact from the contact
   ratio).
5. Friction between the flanks (phase 2): sliding velocity from the distance to the pitch point, $\mu F$ normal to
   $\nv$; gives the mesh efficiency.
6. Forces and moments: $F\nv$ at the pitch point on both gears (moments $r_b F$ about the axes, radial and axial forces
   on the shafts).

Parameters: `baseRadii`, `numberOfTeeth`, `internalGear`, `helixAngle`, `meshStiffness`, `stiffnessHarmonics`,
`meshDamping`, `backlash`, `impactModel`, `restitutionCoefficient`, `transmissionErrorUserFunction`,
`meshStiffnessUserFunction`, `useCenterDistance`, `frictionCoefficient` (phase 2). Outputs: `Force` (normal, axial),
`Displacement` (δ); contact state and mesh frequency in `Info`.

Tests: very stiff → the ratio of `ConnectorCoordinate`; torsional oscillator $\omega^2 = k_m(r_{b0}^2/J_0 + r_{b1}^2/J_1)$
with `ComputeLinearStateSpace`; backlash against `coordinateSpringDamperExtBacklashGearTest.py`; parametric excitation:
the peak at the mesh frequency (with `ComputePSD`, [analysisFeatures.md](analysisFeatures.md)); `gearboxFlexibleFromCAD.py` rewritten
with the item gives the same bearing forces.

**Decision to revisit**: `internals/jointAxisFeatures.md` §7, *"not taken: an `ObjectConnectorGear` (mesh friction,
efficiency, varying mesh stiffness) - only if mesh friction is asked for"*. Level 1 asks for it on the grounds of gear
NVH and of the shaft coupling (decision M1).

### 2.2 Level 2: flexible gears with interfaces per tooth side

The gear bodies are flexible (FFRF/CMS from the CAD, RG30, RG16); the mesh force of level 1 is no longer applied at a
rigid marker but distributed over the **tooth flank in contact**, through a flexible interface (RBE3, or FlexibleIE /
PolynomialIE of `MarkerSuperElementInterface`) per tooth side. Force and torque are transferred; the flank interface
also carries a field (bending of the tooth) if it is PolynomialIE.

- **Which interface is loaded**: the teeth in mesh follow from the rotation angle and the contact ratio (1 to 2, or
  more for helical gears); the item holds the interface markers of all teeth of a gear and loads the active ones, with
  the load shared between two teeth by the single/double contact course (from the geometry, or from the compliance
  of the teeth in series).
- **Mode decoupling**: interfaces on all $2z$ flanks make the reduced basis large ($2z$ times 6 static modes plus
  fields). The standard remedy separates the scales: the **global modes** (CMS) of the wheel body and the shaft with a
  few interfaces (hub, rim), and the **local tooth compliance** (bending, shear, foundation and Hertz, Weber-Banaschek
  or the ISO 6336 tooth stiffness) as a quasi-static compliance in series with the mesh spring of level 1. The
  global modes then see the tooth force at the rim interface of the active sector. This is what level 2 proposes
  first; interfaces on every flank only as an option for small tooth counts.
- **Gears from CAD**: the geometry importer finds the toothing (the involute faces of `InvoluteGear` or the faces of a
  STEP part) and builds the flank node lists for `GetInterface`; the demo `gearboxFlexibleFromCAD.py` is the start.

Tests: the tooth force of level 2 equals level 1 for stiff bodies; the rim deflection of a thin-rim gear against a
full FE solution of one load case.

### 2.3 Level 3: flexible gears with contact and mode switching

The flank surfaces of two reduced gears in **contact** (surface contact of RG17 or MultiContact), the contact
deformation resolved by the reduced bodies: needs static modes at the contact region, which moves over the flank.
The literature solution is **static mode switching** (a parametric model order reduction): the reduced basis holds the
global modes plus the static (attachment) modes of the nodes of the currently active contact region; when the contact
moves, the basis is switched and the state projected (Tamarozzi, Heirman, Desmet 2013/2014; Blockmans et al. 2015 -
verify). Earlier approaches: Ziegler and Eberhard (modal reduction plus local contact, 2006-2009, verify), Cardona
(1995, flexible 3D gears, verify). Gives the stresses at the tooth root during the mesh (stress recovery from the same
basis). Large; in [advancedFeatures.md](advancedFeatures.md) for the implementation, kept here for the design of levels 1 and 2 (the
same geometry and interfaces).

## 3. Rolling bearings

### 3.1 Literature and levels

| level | model | literature (verify) | Exudyn |
|---|---|---|---|
| L0 | linear bearing stiffness matrix (5x5: radial, axial, tilt) at an operating point | Lim and Singh (1990) | the stiffness of `ObjectConnectorRigidBodySpringDamper` |
| L1 | quasi-static load distribution: each rolling element a contact law along its contact angle, elements at angular positions moving with the cage, no element dynamics | Palmgren (1959), Harris and Kotzalas (*Rolling Bearing Analysis*, 5th ed. 2006), Stribeck (1901: $Q_{max} \approx 4.37 F_r/Z$), de Mul, Vree, Maas (1989, 5 DOF), Houpert (1997, closed-form stiffness) | **new**: `ObjectConnectorRollingBearing` (3.2) |
| L1+ | L1 with centrifugal and gyroscopic forces of the elements (high speed), contact angles of inner and outer race different | Jones (1960) | option of the new item |
| L1d | L1 with localized defects (spall on a race as a depth function of the angle) and the waviness | Sopanen and Mikkola (2003) | option of the new item: diagnostics, BPFO/BPFI |
| L2 | elements as bodies with contacts, cage | Gupta (ADORE, dynamic) | exists: `CreateBallBearing` |
| EHL | the lubricant film stiffness and damping in series with Hertz | Hamrock and Dowson (1977, film thickness) | option, phase 3 |

Contact laws: ball, point contact $Q = K_n\delta^{3/2}$ with $K_n$ from the curvature sums of ball and races (Hertz,
the ellipticity and the elliptic integrals by the approximations of Hamrock and Brewe 1983, or AGM); roller, line
contact $Q = K_n\delta^{10/9}$ (Palmgren: $\delta = 3.84\cdot10^{-5}Q^{0.9}/l^{0.8}$ in mm, N), or the slicing
technique for crowned rollers (logarithmic profile) - the slices give the tilt moment of a roller.

### 3.2 `ObjectConnectorRollingBearing`

Inner ring (shaft) and outer ring (housing) as rigid markers, bearing axis = local z of marker 1. No rolling elements
as bodies, so fast, with the load distribution (pattern for markers, drawing and outputs: `ObjectJournalBearing`).

1. Relative displacement and tilt of the inner ring $[u_x, u_y, u_z, \psi_x, \psi_y]$ in the bearing system.
2. Element $j$ at $\psi_j = \psi_c + 2\pi j/Z$; the cage angle from $\omega_c = \tfrac12\omega_i(1 - D\cos\alpha/d_m)$
   (inner ring rotating; the general formula with both rings), carried in a data node (or an ODE1 coordinate).
3. Approach along the contact direction: $\delta_j = (u_x\cos\psi_j + u_y\sin\psi_j)\cos\alpha + (u_z +
   r_p(\psi_x\sin\psi_j - \psi_y\cos\psi_j))\sin\alpha - c/2$ (angular contact: the contact angle changes with the load
   in L1+).
4. $Q_j = K_n\max(0,\delta_j)^n$, optional damping, never pulling; the sum gives forces and tilt moments on both rings.
   The stiffness varies at the ball pass frequency by itself.

Parameters: `bearingType` (DeepGrooveBall, AngularContactBall, CylindricalRoller, TaperedRoller, SphericalRoller),
`numberOfRollingElements`, `pitchDiameter`, `rollingElementDiameter`, `contactAngle`, `radialClearance` (negative =
preload), `contactStiffness`, `contactExponent`, `contactDamping`, `cageSpeedRatio`, `defectUserFunction` (L1d).
Outputs: `Force`, `Torque`; maximum element load, the load distribution $Q_j$ and the cage angle in `Info`.

Python (section 7): `BearingStiffnessFromGeometry(...)` ($K_n$ from the curvatures and $E$, $\nu$),
`BearingDefectFrequencies(...)` (BPFO, BPFI, BSF, FTF), `BearingLifeISO281(C, P, p, a1, aISO)` (L10 from the
equivalent load; ISO 281 basic rating life; the modified reference rating life of ISO/TS 16281 from the load
distribution of the item), all from published formulas; no manufacturer catalogues in the repository.

Tests: static radial load → the Stribeck distribution; stiffness and load distribution against `CreateBallBearing` on
the same geometry; the ball pass frequency in the spectrum; an outer-race defect gives BPFO.

## 4. Drivetrain components

All components work on **scalar rotation coordinates**: `Node1D` + `ObjectRotationalMass1D`, or relative rotations
via the relative rotation markers (rigid markers, also of superelements) and `MarkerNodeRotationCoordinate`; so 1D
drivetrains (fast) and 3D models (with bearing forces) are built the same way.

| # | component | what | kind |
|---|---|---|---|
| B4a | clutch, brake: clamping force of the friction | `frictionScalingUserFunction(mbs, t, itemNumber, q, q_t) → s ≥ 0` in `CoordinateSpringDamperExt` scales the dry and static friction (the clamping force changes in time, evaluated in the Newton iteration, not one step late as `SetObjectParameter` in a PreStepUserFunction); `CreateFrictionClutch(mbs, markerIn, markerOut, meanRadius, numberOfSurfaces, μs, μk, ClampingForce, ...)` | small C++ option + Python |
| B4c | torque converter | `ObjectConnectorTorqueConverter`: speed ratio $\nu$, pump torque $(\omega_P/K(\nu))^2$, turbine torque $\mu(\nu)T_P$ from tables; reaction to ground or a third marker; lock-up by B4a in parallel | small-medium C++ |
| B4d | DC motor with current state | $L\,di/dt = U - Ri - k_e\omega$, $T = k_t i - T_f$; voltage from a user function; current limit. First as a symbolic user item (`userItems.md`), C++ item only if needed | small |
| B4e | differential, planetary gear set | functions of `exudyn.machines`, not `mbs.Create` functions (#4343, RG31.1): differential ($2\varphi_c - \varphi_l - \varphi_r = 0$), `CreatePlanetaryGearSet` (Willis $z_s\varphi_s + z_r\varphi_r - (z_s + z_r)\varphi_c = 0$) on `ObjectConnectorCoordinateVector`; planet inertias; limited slip by B4a; elastic variant with level 1 meshes (2.1) | small Python |
| B4f | helpers | `CreateShaft` (1D chain or beams), `EngineTorqueMap` (bilinear map as a load user function), a speed controller; the example "1D drivetrain": engine → clutch → gearbox → differential → wheels, with an order analysis | small-medium Python |

Tests: clutch engagement (slip torque $\mu_k F_N r_m z$, sticking when speeds meet, energy balance); DC motor run-up
against the second-order solution; planetary speed ratios with a fixed member (three cases), torque ratio
$T_r/T_s = z_r/z_s$.

## 5. Joints

What section 1 of jointHydraulicReevingExtensions.md proposed for GenericJoint is mostly done by `JointAxisFeatures`
(servo constraint on a free axis, PD servo, limits, friction, backlash) and by `offsetUserFunction_t`. What remains:

| feature | proposal | size |
|---|---|---|
| set values without Python in the Newton loop | the servo of `JointAxisFeatures` by parameters: `servoValue`, `servoVelocity`, `servoTime` with $q_s(t) = q_s + v_s(t - t_s)$, set in a PreStepUserFunction - consistent at index 2 and 3 (the pattern of `jointPositionOffsetVector`/`jointVelocityOffsetVector` of ObjectKinematicTree); in `ObjectConnectorCoordinate` as an offset with a velocity and a time | small |
| servo force limit | a saturated PD servo ($F_{max}\tanh(x/F_{max})$ or a clamp) as an option of `CoordinateSpringDamperExt`; the switching servo constraint with a force limit later | small (PD) / medium |
| **load-dependent joint friction** (B7) | the friction of `JointAxisFeatures` proportional to the reaction: $T_f = \mu r_f\lvert\lambda_r\rvert + T_0$; either a scaling user function as B4a fed with the reaction of the previous iterate (simple, lagging), or in the joint equations with the consistent derivative w.r.t. $\lambda$ (decision M4) | small-medium |
| **constant-velocity joint** (B7) | `CreateConstantVelocityJoint`: spherical joint + equal rotation about the two shaft axes (bisecting plane), first on existing items; a C++ item only if not robust at large bending angles | small-medium |
| non-collocated servo constraints | an item for prescribed outputs realized by inputs elsewhere (cranes, underactuated systems); `SolveKinematic(actuators, servoConstraints)` and `ComputeActuatorLoads` exist for the inverse dynamics (RG13.14); the forward-dynamic DAE of higher index in [advancedFeatures.md](advancedFeatures.md) | large |

## 6. Bolted joints

A bolted joint holds two parts by a pretensioned bolt and the friction of the clamped faces. In a multibody model it is
**a contact between the two parts plus a nonlinear pretensioned spring**: the bolt is the spring, the clamped faces
are a contact that takes only compression and transmits the shear by friction up to slip.

### 6.1 The joint mechanics (VDI 2230 level, from the formulas)

- Bolt resilience $\delta_S$ (shank, thread, head, nut parts) and clamped-parts resilience $\delta_P$ (the
  compression cone); load factor $\Phi = \delta_P/(\delta_S + \delta_P)$ (with the load introduction factor).
- Pretension $F_V$ (from the tightening torque with thread and head friction, or given); under an axial load $F_A$
  the bolt gets $F_V + \Phi F_A$, the clamp force $F_V - (1 - \Phi)F_A$; **separation** at $F_A = F_V/(1 - \Phi)$ -
  beyond it only the bolt carries.
- Shear: transmitted by friction up to $\mu_T F_{clamp}$ per interface; beyond it the parts **slip** (loosening,
  the hysteresis of a joint) until the bolt shank touches the hole (clearance).
- Tilting (eccentric load): the clamp pressure redistributes over the face, the gap opens on one side.

### 6.2 Rigid parts: `ObjectConnectorBoltedJoint` (proposal)

Two rigid markers (bodies, or `MarkerSuperElementRigid` of flexible parts), the bolt axis = local z of marker 0:

- **bolt**: axial spring $k_S = 1/\delta_S$ with the pretension as an offset length (set so that the static solution
  gives $F_V$, or a preload ramp in time); bending and shear stiffness of the shank; tension only above the
  pretension loss (a bolt does not push);
- **clamped face**: an annulus (inner radius = hole, outer = the cone diameter) of compressive stiffness
  $k_P = 1/\delta_P$, integrated in closed form for a rigid annulus with a linear pressure distribution and partial
  lift-off (normal force, two tilting moments, the opening gap);
- **friction** in the face plane and about the axis: Coulomb with the bristle stiffness (the data node pattern of
  `CoordinateSpringDamperExt`), the normal force = the current clamp force; shank contact in the hole clearance as a
  stop;
- outputs: bolt force, clamp force, slip displacement, gap opening, friction dissipation.

On existing items a first version needs a `RigidBodySpringDamper` with a user function (bolt and face stiffness) plus
the friction of a connector - the slip with the clamp force as normal force needs the item.

### 6.3 Flexible parts: interfaces and surfaces

- The bolt head and nut bearing faces and the clamped faces as **interfaces** of the flexible parts (RBE3 or
  PolynomialIE of `MarkerSuperElementInterface` over the annulus nodes); the bolt as a spring or a beam between the
  head and the nut interfaces; the clamped faces joined by `ObjectConnectorInterfaceSpringDamper` (an elastic layer
  over the interface) made compression-only with friction - an extension of that item (a contact option), or the
  surface contact of RG17 / MultiContact between the face meshes for the full pressure distribution.
- **From CAD** (the STEP import of `exudyn.geometry`, RG30): holes found as coaxial cylindrical faces through two parts
  give the bolt candidates; the bolt size from the diameter (`machines.MetricThread`), the grip length from the face
  distance; the dialog lists them for confirmation; `CreateBoltedJoints(model, bolts, pretension, friction)` adds the
  items of 6.2 (rigid parts) or 6.3 (flexible parts).

Tests: the joint diagram (bolt and clamp force over $F_A$, the separation load); the slip load $\mu F_V$; a tilting
load: the gap opens at the predicted moment; one flexible case against a full FE contact solution.

## 7. Python: `exudyn.machines`

`machines.py` has about 1400 lines; with the helpers below it grows to a package (decision M2):

| module | contents |
|---|---|
| `machines.gears` | `InvoluteGear`, `InvoluteGearMesh` (existing), `GearGeometry`, `MeshStiffnessISO6336`, `CreateGearPair` (level 1), the flank interfaces of level 2 |
| `machines.bearings` | `GetBallBearingData`, `CreateBallBearing` (existing), the journal bearing helpers (existing), `BearingStiffnessFromGeometry`, `BearingDefectFrequencies`, `BearingLifeISO281`, `CreateRollingBearing` |
| `machines.drivetrain` | `CreateFrictionClutch`, `CreateDifferential`, `CreatePlanetaryGearSet`, `CreateShaft`, `EngineTorqueMap` |
| `machines.chains` | `RollerChain`, `RollerChainSprocket`, `RollerChainDrive` (existing) |
| `machines.bolts` | `MetricThread` (existing), `BoltedJointParameters` (VDI 2230 resiliences), `CreateBoltedJoint(s)` |

`exudyn.machines` re-exports all names, so that existing scripts keep working.

## 8. Open decisions

| # | question | recommendation |
|---|---|---|
| M1 | revisit "not taken: ObjectConnectorGear" for level 1 (NVH, shaft coupling) | yes |
| M2 | `machines.py` into a package with submodules, names re-exported | yes, when the first new helper comes (moving a tracked file: approval) |
| M3 | level 2 first by the global modes plus the local tooth compliance in series; interfaces on all flanks only as an option | yes |
| M4 | load-dependent joint friction: scaling with the lagging reaction, or in the joint equations | scaling first; the consistent one if the lag shows |
| M5 | `ObjectConnectorRollingBearing` levels: L1 first, L1+ (Jones) and defects as options, EHL later | yes |
| M6 | bolted joint as one item (6.2) or composed of existing items | one item; the contact of flexible faces as an option of `ObjectConnectorInterfaceSpringDamper` |
| M7 | standards (ISO 6336, ISO 281, ISO/TS 16281, VDI 2230): only formulas and self-computed numbers | yes |
