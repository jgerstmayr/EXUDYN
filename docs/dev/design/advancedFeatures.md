# Advanced features: not considered for now

Features that came up in the design notes of this folder but are large, research-level, or depend on work that is
not done; kept here so that the notes of the other topics stay focused, and so that their designs can take them into
account. Nothing here is planned; an item moves into its topic note when the maintainer starts it.

| # | feature | topic | why later | depends on |
|---|---|---|---|---|
| X1 | **non-collocated servo constraints** as an item (`ObjectServoConstraint`): prescribed outputs realized by inputs elsewhere, forward dynamics of a DAE of index 5 or higher with index reduction or projection (Blajer and Kołodziejczyk 2004; Altmann, Betsch, Yang 2016; Bastos, Seifried, Brüls 2013 - verify) | joints | large; `SolveKinematic(servoConstraints)` and `ComputeActuatorLoads` cover the inverse dynamics | - |
| X2 | **gear contact of flexible gears with static mode switching** (level 3 of [machines.md](machines.md) 2.3), tooth root stresses during the mesh | machines | parametric model order reduction, basis switching in the solver | surface contact of flexible bodies, machines level 2 |
| X3 | **multi-span rope with sheave rotations** `ObjectConnectorRopeSheaves` (traction sheave, capstan slip, drum layers) | ropes | many states per rope, stick/slip per sheave | reeving extensions ([hydraulicsAndRopes.md](hydraulicsAndRopes.md) 5.1) |
| X4 | hydraulic **lines with wave propagation** (method of characteristics, transmission line models) | hydraulics | stiff, small steps | the network items |
| X5 | **FMI** import/export (co-simulation and model exchange) - an external hydraulics, control or electrics tool as an FMU, or Exudyn as an FMU | interfaces | a C API layer and a packaging of the system | - |
| X6 | **FASTSIM** and Kalker's exact theory (CONTACT) for wheel-rail creep | rail | strip discretization per contact per step | `ObjectContactWheelRail` |
| X7 | wheel and rail **wear** (Archard, the USFD wear function), profile update between runs | rail | long runs, profile remeshing | X6 |
| X8 | **tire belt dynamics**: rigid ring (SWIFT-like) and flexible ring / brush models (FTire-like) for comfort and obstacles | vehicle | large, parameter identification | `ObjectConnectorTire` |
| X9 | **cartilage contact** of the elastic foundation model between bone meshes | biomechanics | needs the mesh-mesh contact with a user law | MultiContact |
| X10 | **elastic tendon** and moving via points, full wrapping (ellipsoid, torus, obstacle sets) | biomechanics | phase 2 of the muscle | `ObjectConnectorMuscle` |
| X11 | **MuJoCo MJCF** import (MyoSuite models: tendons with sites and wrapping) | biomechanics | a second importer | the OpenSim import's data dict |
| X12 | **SPH beyond weakly compressible** (DFSPH, IISPH), fluid-structure interaction with flexible bodies | MultiContact | solver research | SPH of [multiContact.md](multiContact.md) 11 |
| X13 | **finite-volume fluid on the GPU** (incompressible, on a Cartesian grid with immersed boundaries; sloshing, simple aerodynamics of bodies) | MultiContact | a fluid solver of its own | the GPU arrays of MultiContact |
| X14 | **tetrahedral FEM on the GPU** (explicit, `ObjectSolidFEM` elements in the module's array layout) | MultiContact / RG14 | the element kernel on the device | RG14, the GPU module |
| X15 | DEM **coupled with CFD** (drag from a fluid field, unresolved CFD-DEM) | MultiContact | a fluid solver | X13 |
| X16 | **snow mechanics** beyond bonded DEM: densification by a hardening continuum model (on the height field), sintering kinetics calibrated | terrain | material research | terrain height field, bonds |
| X17 | **cutting and digging by DEM with breakable bonds** at large scale (coarse graining calibrated against T3) | terrain | calibration, particle counts | MultiContact on the GPU |
| X18 | **thermal contact** (heat conduction across contacts, frictional heating) and thermo-mechanical coupling of brakes and clutches | contact, drivetrain | coupled fields | the thermal laws of SolidFEM |
| X19 | **electric drives** beyond the DC motor: field-oriented control of PMSM/induction machines (averaged dq models), inverters | drivetrain | electrical modelling | DC motor (B4d) |
| X20 | **bearing EHL** (film stiffness and damping in series with Hertz), roller skewing, cage dynamics in the analytical model | machines | tribology | `ObjectConnectorRollingBearing` |
| X21 | **bolted joint loosening** by micro-slip under transverse vibration (Junker test), thread friction as a contact | machines | thread contact model | the bolted joint item |
| X22 | **mixed position and velocity level rows** in one object (a velocity-driven axis of a position-level joint) | solver | solver change (`UsesVelocityLevel` per object today) | - |

Each is raised as an issue (type idea, effort large) when a topic note refers to it, so that the issue list finds it;
the notes link here instead of repeating the description.
