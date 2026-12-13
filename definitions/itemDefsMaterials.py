#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# Material definitions
#
# Details:  The input of the generators for the material types and the laws of their groups (#3522):
#           the Python classes of exudyn.itemInterface and the pages of the reference manual. The C++
#           side - CMaterial, the conversion in MainMaterial - is written by hand; the test model
#           materialItemsTest.py checks that the two agree (the defaults, the parameters).
#           This IS Python: import it and read "definitions", a list of dicts.
#
#           ORDER MATTERS: the classes and the pages are emitted in this order, the material types
#           first, then the laws.
#
#           DESCRIPTIONS: read definitions/README.md, section "Writing a
#           description", before writing or changing one - what the text may
#           contain, and how it is checked.
#
# Contents: MaterialSolidBasic, MaterialSolidNeoHooke, MaterialSolidMooneyRivlin, MaterialSolidUser, LawDampingRayleigh,
#           LawThermalExpansion, LawPlasticityJ2, LawViscoelasticMaxwell, LawThermalConduction, LawThermalCapacity
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from definitionTypes import *

definitions = []

#the parameters every material type has, in this order: the name, the density, then those of its solid law, then its groups
def _NameDensity():
    return [MaterialParameter(pythonName='name', type=TString, defaultValue='',
                              description=r"""the material's unique name; empty gives 'material' followed by its number"""),
            MaterialParameter(pythonName='density', type=TReal(minimum=0), defaultValue=0.,
                              description=r"""$\rho$ [SI:kg/m^3] mass density in the reference configuration""")]

def _Groups():
    return [MaterialParameter(pythonName='damping', type=TypeSpec('LawDampingRayleigh'), defaultValue='LawDampingRayleigh()',
                              group='damping',
                              description=r"""the law of the damping group; with its defaults the material has no damping"""),
            MaterialParameter(pythonName='thermalExpansion', type=TypeSpec('LawThermalExpansion'), defaultValue='LawThermalExpansion()',
                              group='thermalExpansion',
                              description=r"""the law of the group thermalExpansion; with its defaults the material has no thermal strain"""),
            MaterialParameter(pythonName='plasticity', type=TypeSpec('LawPlasticityJ2'), defaultValue='LawPlasticityJ2()',
                              group='plasticity',
                              description=r"""the law of the group plasticity; with its defaults the material is elastic"""),
            MaterialParameter(pythonName='viscoelasticity', type=TypeSpec('LawViscoelasticMaxwell'), defaultValue='LawViscoelasticMaxwell()',
                              group='viscoelasticity',
                              description=r"""the law of the group viscoelasticity; with its defaults the material is elastic"""),
            MaterialParameter(pythonName='thermalConduction', type=TypeSpec('LawThermalConduction'), defaultValue='LawThermalConduction()',
                              group='thermalConduction',
                              description=r"""the law of the group thermalConduction; with its defaults the material conducts no heat"""),
            MaterialParameter(pythonName='thermalCapacity', type=TypeSpec('LawThermalCapacity'), defaultValue='LawThermalCapacity()',
                              group='thermalCapacity',
                              description=r"""the law of the group thermalCapacity; with its defaults the material has no heat capacity""")]

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MaterialSolidBasic   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(MaterialDefinition(
    className='MaterialSolidBasic',
    overallDescription=r"""An isotropic elastic solid given by Young's modulus and Poisson's ratio: the Saint Venant-Kirchhoff law in a geometrically nonlinear element, Hooke's law in a linear one.""",
    active=('any', ['youngsModulus']),
    members=_NameDensity() + [
        MaterialParameter(pythonName='youngsModulus', type=TReal(minimum=0), defaultValue=0.,
                          description=r"""$E$ [SI:N/m^2] Young's modulus"""),
        MaterialParameter(pythonName='poissonsRatio', type=TReal, defaultValue=0.,
                          description=r"""$\nu$ Poisson's ratio, $-1 < \nu < 0.5$"""),
        ] + _Groups(),
    detailedDescription=r"""
    The second Piola-Kirchhoff stress $\Sm$ is linear in the Green-Lagrange strain $\Em$,

    $$
    \Sm = \lambda \, \mathrm{tr}(\Em) \, \Im + 2 \mu \, \Em, \quad
    \lambda = \frac{E \nu}{(1+\nu)(1-2\nu)}, \quad \mu = \frac{E}{2(1+\nu)} .
    $$

    In a linear element, $\Em$ is the small strain and $\Sm$ the Cauchy stress.

    The law is meant for small strains at large rotations. In compression it loses stability: in uniaxial compression
    the compressive force has its largest magnitude at the stretch $1/\sqrt{3} \approx 0.58$ and decreases below it, so that a mesh where a
    principal stretch reaches this value (for example the compressed corner of a bent beam at a large rotation) fails in
    Newton's method or buckles locally. For large compressive strains use `MaterialSolidNeoHooke`, which agrees with
    this law for small strains.
    """,
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MaterialSolidNeoHooke   +++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(MaterialDefinition(
    className='MaterialSolidNeoHooke',
    overallDescription=r"""A compressible Neo-Hookean hyperelastic solid, given by Young's modulus and Poisson's ratio of its small-strain limit.""",
    active=('any', ['youngsModulus']),
    members=_NameDensity() + [
        MaterialParameter(pythonName='youngsModulus', type=TReal(minimum=0), defaultValue=0.,
                          description=r"""$E$ [SI:N/m^2] Young's modulus of the small-strain limit"""),
        MaterialParameter(pythonName='poissonsRatio', type=TReal, defaultValue=0.,
                          description=r"""$\nu$ Poisson's ratio of the small-strain limit, $-1 < \nu < 0.5$"""),
        ] + _Groups(),
    detailedDescription=r"""
    The strain energy density, with the right Cauchy-Green tensor $\Cm = \Fm\tp \Fm$, $J = \det \Fm$ and the Lame
    constants $\lambda$, $\mu$ of $E$ and $\nu$ as for `MaterialSolidBasic`, is

    $$
    \psi = \frac{\mu}{2} \left( \mathrm{tr}(\Cm) - 3 \right) - \mu \ln J + \frac{\lambda}{2} (\ln J)^2 .
    $$
    """,
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MaterialSolidMooneyRivlin   +++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(MaterialDefinition(
    className='MaterialSolidMooneyRivlin',
    overallDescription=r"""A compressible Mooney-Rivlin hyperelastic solid, given by its two constants and the bulk modulus.""",
    active=('any', ['c10', 'c01']),
    members=_NameDensity() + [
        MaterialParameter(pythonName='c10', type=TReal, defaultValue=0.,
                          description=r"""$c_{10}$ [SI:N/m^2] first Mooney-Rivlin constant"""),
        MaterialParameter(pythonName='c01', type=TReal, defaultValue=0.,
                          description=r"""$c_{01}$ [SI:N/m^2] second Mooney-Rivlin constant"""),
        MaterialParameter(pythonName='bulkModulus', type=TReal(minimum=0), defaultValue=0.,
                          description=r"""$K$ [SI:N/m^2] bulk modulus of the volumetric part"""),
        ] + _Groups(),
    detailedDescription=r"""
    The strain energy density, with the invariants $\bar I_1$, $\bar I_2$ of the isochoric right Cauchy-Green
    tensor $\bar \Cm = J^{-2/3} \Fm\tp \Fm$, is

    $$
    \psi = c_{10} (\bar I_1 - 3) + c_{01} (\bar I_2 - 3) + \frac{K}{2} (J - 1)^2 .
    $$

    The small-strain shear modulus is $\mu = 2 (c_{10} + c_{01})$.
    """,
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MaterialSolidUser   +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def MaterialSolidUser_stressUserFunction(mbs: MainSystem, t: Real, itemNumber: Index, X: Vector3D, E: Vector6D,
                                         E_t: Vector6D, h0: Vector, h: Vector, parameters: Vector) -> Vector:
    r"""A user function, which computes the second Piola-Kirchhoff stress of the material at an integration point of a solid element from the strain and the strain rate there.

    The strains and the stress are Voigt vectors in the order xx, yy, zz, yz, xz, xy, the strains with the engineering shear $2 E_{yz}$, ... A symbolic function is recorded once and serves all elements and all materials with this function; it is evaluated in the threads of the parallel loops.

    Args:
        mbs: provides MainSystem mbs to which the element belongs
        t: current time in mbs
        itemNumber: integer number $i_N$ of the object in mbs: the element, or the mesh of an ObjectSolidFEM
        X: $\mathbf{X}$ the position of the integration point in the reference configuration
        E: $\Em \in \Rcal^6$ the Green-Lagrange strain at the point, in a linear element the linearized strain; with thermal expansion that of the elastic part
        E_t: $\dot \Em \in \Rcal^6$ the rate of the strain
        h0: $\hv_0 \in \Rcal^{n_h}$ the history of the point at the start of the step, $n_h$ = numberOfHistoryVariables; empty without history
        h: $\hv \in \Rcal^{n_h}$ the history of the point as stored now: the update of the last converged Newton solve of the step, $\hv_0$ before it
        parameters: $\pv_{par}$ the vector userParameters of the material
    Returns:
        $[\Sm,\, \hv_1] \in \Rcal^{6 + n_h}$, the second Piola-Kirchhoff stress and the updated history of the point, as list or numpy array
    """

def MaterialSolidUser_postNewtonUserFunction(mbs: MainSystem, t: Real, itemNumber: Index, X: Vector3D, E: Vector6D,
                                             E_t: Vector6D, h0: Vector, h: Vector, parameters: Vector) -> Vector:
    r"""A user function, which is called at each integration point after a converged Newton solve of a step, to change the switches of the history - stick and slip, a crack open or closed, a damage threshold passed.

    The function is called serially, in the main thread; a symbolic function and a Python function are both possible. The solver repeats the Newton solve of the step while the largest error of the points of all elements exceeds `discontinuous.iterationTolerance`, at most `discontinuous.maxIterations` times.

    Args:
        mbs: provides MainSystem mbs to which the element belongs
        t: current time in mbs
        itemNumber: integer number $i_N$ of the object in mbs: the element, or the mesh of an ObjectSolidFEM
        X: $\mathbf{X}$ the position of the integration point in the reference configuration
        E: $\Em \in \Rcal^6$ the strain at the point, as the stressUserFunction gets it
        E_t: $\dot \Em \in \Rcal^6$ the rate of the strain
        h0: $\hv_0 \in \Rcal^{n_h}$ the history of the point at the start of the step
        h: $\hv_1 \in \Rcal^{n_h}$ the history of the point returned by the stressUserFunction in the converged Newton solve
        parameters: $\pv_{par}$ the vector userParameters of the material
    Returns:
        $[\varepsilon_{PN},\, \Delta t_{rec},\, \hv_{new}] \in \Rcal^{2 + n_h}$: the error of the point (0 if nothing switched), a recommended step size ($-1$: none; the smallest of all points is taken) and the new history of the point, which the next Newton solve of the step reads as $\hv$, as list or numpy array
    """

definitions.append(MaterialDefinition(
    className='MaterialSolidUser',
    overallDescription=r"""A solid whose second Piola-Kirchhoff stress is a user function of the strain and the strain rate, evaluated at each integration point; symbolic, or a Python function.""",
    active=('any', ['stressUserFunction']),
    members=_NameDensity() + [
        MaterialParameter(pythonName='stressUserFunction', type=None, defaultValue=0,
                          description=r"""the user function of the stress, a Python function or an exudyn.symbolic.UserFunction; 0: none""",
                          userFunction=MaterialSolidUser_stressUserFunction,
                          userFunctionExample=r'''
#St. Venant-Kirchhoff with the Lame constants in the parameters, symbolic
import exudyn as exu
from exudyn.utilities import * #includes itemInterface
from exudyn.advancedUtilities import CreateSymbolicUserFunction
SC = exu.SystemContainer()
mbs = SC.AddSystem()
def UFstress(mbs, t, itemNumber, X, E, E_t, h0, h, parameters):
    lam, mu = parameters[0], parameters[1]
    trace = E[0] + E[1] + E[2]
    return [lam*trace + 2*mu*E[0], lam*trace + 2*mu*E[1], lam*trace + 2*mu*E[2], mu*E[3], mu*E[4], mu*E[5]]
stressFunction = CreateSymbolicUserFunction(mbs, UFstress, 'stressUserFunction', itemTypeName='MaterialSolidUser')
material = mbs.AddMaterial(MaterialSolidUser(density=1000., stressUserFunction=stressFunction,
                                             userParameters=[5.77e8, 3.85e8]))
'''),
        MaterialParameter(pythonName='postNewtonUserFunction', type=None, defaultValue=0,
                          description=r"""the user function of the switches of the history after a converged Newton solve, a Python function or an exudyn.symbolic.UserFunction; 0: none; needs numberOfHistoryVariables > 0""",
                          userFunction=MaterialSolidUser_postNewtonUserFunction,
                          userFunctionExample=r'''
#a switch in the history: h[1] = 1 once the strain E_xx exceeds the limit parameters[2]; the stress function reads it from h
import exudyn as exu
from exudyn.utilities import * #includes itemInterface
from exudyn.advancedUtilities import CreateSymbolicUserFunction
esym = exu.symbolic
SC = exu.SystemContainer()
mbs = SC.AddSystem()
def UFpostNewton(mbs, t, itemNumber, X, E, E_t, h0, h, parameters):
    switch = esym.IfThenElse(E[0] > parameters[2], 1., h[1])
    error = esym.abs(switch - h[1])
    return [error, -1, h[0], switch]
postNewtonFunction = CreateSymbolicUserFunction(mbs, UFpostNewton, 'postNewtonUserFunction', itemTypeName='MaterialSolidUser')
'''),
        MaterialParameter(pythonName='userParameters', type=TNumpyVector, defaultValue='Vector()',
                          description=r"""$\pv_{par}$ the parameters of the law, the argument parameters of the stressUserFunction"""),
        MaterialParameter(pythonName='numberOfHistoryVariables', type=TIndex(minimum=0), defaultValue=0,
                          description=r"""$n_h$ the number of history variables per integration point, at most 48; the stressUserFunction returns their update after the stress, the elements keep them in their data nodes"""),
        ] + _Groups(),
    detailedDescription=r"""
    At each integration point an element computes the Green-Lagrange strain $\Em$ and its rate $\dot \Em$ and takes the
    second Piola-Kirchhoff stress from the user function, $\Sm = \Sm(\Em, \dot \Em)$. The derivatives
    $\partial \Sm / \partial \Em$ and $\partial \Sm / \partial \dot \Em$ enter the Jacobian of the positions and of the
    velocities; of a symbolic function they are the derivatives of the recording, of a Python function central
    differences, with 24 calls more per point. A symbolic function is evaluated in the threads of the parallel loops, an
    element with a Python function in the main thread. The stress of the strain rate is the damping of the material: a
    Kelvin-Voigt law adds $\beta \mathbb{D}_0 \dot \Em$ to the elastic stress.

    The group damping takes only the mass-proportional part $\alpha$; the stiffness-proportional part $\beta$ is
    refused, as the law has no elasticity tensor of its own - its damping is a stress of $\dot \Em$. The group
    thermalExpansion acts as for the other solid laws, the user function getting the strain of the elastic part. The
    groups plasticity and viscoelasticity and the option `meanDilatation` of the elements are refused.

    A symbolic function reads the values of its integration point with
    `mbs.GetObjectOutputBody(itemNumber, variableType, X)`, of its own arguments `itemNumber` and `X`: the Temperature of
    the nodal temperatures (the reference temperature without them), the Position, Displacement and Velocity of the
    point; the element gives them, also in the threads. The step of a rate law is
    `t - mbs.systemData.GetTime(exu.ConfigurationType.StartOfStep)`, read at every call as well
    ([](#sec-symbolicuserfunctions-reading-other-items)).

    With numberOfHistoryVariables $n_h > 0$ the law has a history per integration point - plastic and viscous strains,
    a damage, a switch. The function gets $\hv_0$, the history of the start of the step, and $\hv$, as stored now, and
    returns the stress and the update, $[\Sm,\, \hv_1]$. A law that is smooth in the strain computes $\hv_1$ from
    $\hv_0$ only, as a return mapping or a backward Euler step with the step size
    `t - mbs.systemData.GetTime(exu.ConfigurationType.StartOfStep)`, so that its derivative is consistent in the
    Newton iteration; only the derivative of $\Sm$ is used. After each converged step the element writes $\hv_1$ into
    its data node (dataNodeNumber of ObjectSolidTetrahedron, dataNodeNumbers of ObjectSolidFEM, $n_h$ values per point;
    CreateSolidFEM of exudyn.FEM.nonlinear creates them), which is $\hv_0$ of the next step. The output variable HistoryLocal gives
    the history at a local position or a mesh node, from the values at the points.

    A state that switches - stick and slip, a crack open or closed, a damage threshold - is changed by the
    postNewtonUserFunction, not inside the Newton iteration, where a switch would let it alternate. It is called at each
    point after a converged Newton solve with the arguments of the stress function, $\hv$ being the update $\hv_1$ of
    that solve, and returns $[\varepsilon_{PN},\, \Delta t_{rec},\, \hv_{new}]$; $\hv_{new}$ is stored as the
    current history, which the stress function reads as $\hv$ in the next Newton solve of the step, while $\hv_0$ stays
    that of the start of the step. The solver repeats the step while the largest error exceeds
    `discontinuous.iterationTolerance` (the discontinuous iteration, as for the postNewtonStepUserFunction of
    ObjectGenericDAE); the smallest recommended step size $\Delta t_{rec} \ge 0$ of the points goes to the automatic
    step size. Which entries of the history are switches is the convention of the law: the stress function computes
    the smooth entries of $\hv_1$ from $\hv_0$ and copies the switches from $\hv$.

    The output variables StressLocal and Stress are the stress of the user function at $\dot \Em = \mathbf{0}$; a
    Python function gives them in the main thread only, so that an element with it is drawn in the main thread. The
    material has no strain energy: the PotentialEnergy of an element with it is refused.

    Laws written so - hyperelastic, thermal, plastic, viscous, switching and piezoelectric - and their test models:
    [](#sec-symbolicuserfunctions-material-laws).
    """,
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   LawDampingRayleigh   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(MaterialDefinition(
    className='LawDampingRayleigh',
    group='damping',
    overallDescription=r"""Rayleigh damping of the group damping: a part proportional to the mass and a part proportional to the stiffness.""",
    active=('any', ['alpha', 'beta']),
    members=[
        MaterialParameter(pythonName='alpha', type=TReal(minimum=0), defaultValue=0.,
                          description=r"""$\alpha$ [SI:1/s] mass-proportional damping coefficient"""),
        MaterialParameter(pythonName='beta', type=TReal(minimum=0), defaultValue=0.,
                          description=r"""$\beta$ [SI:s] stiffness-proportional damping coefficient"""),
        ],
    detailedDescription=r"""
    An element adds the damping force $\alpha \Mm \dot \qv$ and the stiffness-proportional part $\beta$ times the
    rate of its elastic forces, written in the rate of the Green-Lagrange strain $\dot \Em$ so that it vanishes for
    a rigid body motion. The damping ratio of a mode with the eigenfrequency $\omega$ is
    $\zeta = \alpha / (2\omega) + \beta \omega / 2$.
    """,
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   LawThermalExpansion   +++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(MaterialDefinition(
    className='LawThermalExpansion',
    group='thermalExpansion',
    overallDescription=r"""Isotropic thermal expansion of the group thermalExpansion: the stretch of a free material point by a temperature different from the reference temperature.""",
    active=('any', ['coefficient']),
    members=[
        MaterialParameter(pythonName='coefficient', type=TReal, defaultValue=0.,
                          description=r"""$\alpha_T$ [SI:1/K] linear coefficient of thermal expansion"""),
        MaterialParameter(pythonName='referenceTemperature', type=TReal, defaultValue=0.,
                          description=r"""$T_0$ [SI:K] the temperature at which the material has no thermal strain"""),
        ],
    detailedDescription=r"""
    At the temperature $T$ a material point without stress is stretched equally in all directions by
    $\vartheta = 1 + \alpha_T (T - T_0)$. How the solid elements split the deformation into the thermal stretch and the
    elastic part, and where the temperature comes from: [](#sec-theory-solids).
    """,
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   LawPlasticityJ2   +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(MaterialDefinition(
    className='LawPlasticityJ2',
    group='plasticity',
    overallDescription=r"""J2 (von Mises) plasticity with linear isotropic hardening of the group plasticity, for MaterialSolidBasic.""",
    active=('any', ['yieldStress']),
    members=[
        MaterialParameter(pythonName='yieldStress', type=TReal(minimum=0), defaultValue=0.,
                          description=r"""$\sigma_y$ [SI:N/m^2] initial yield stress; 0: no plasticity"""),
        MaterialParameter(pythonName='hardeningModulus', type=TReal(minimum=0), defaultValue=0.,
                          description=r"""$H$ [SI:N/m^2] linear isotropic hardening modulus, the slope of the yield stress over the equivalent plastic strain"""),
        ],
    detailedDescription=r"""
    The Green-Lagrange strain is split additively into an elastic and a plastic part, $\Em = \Em_e + \Em_p$, and the
    second Piola-Kirchhoff stress is that of `MaterialSolidBasic` of the elastic part,
    $\Sm = \lambda \, \mathrm{tr}(\Em_e) \Im + 2 \mu \, \Em_e$; this holds for small strains with large rotations.
    The yield function, with the deviator
    $\Sm^{dev}$ and the equivalent plastic strain $\alpha$, is

    $$
    f = \sqrt{\frac{3}{2}\, \Sm^{dev} : \Sm^{dev}} - (\sigma_y + H \alpha) \le 0 .
    $$

    In a uniaxial test the stress follows $E$ up to $\sigma_y$ and then the slope $E H / (E + H)$; unloading is elastic.
    The solid elements integrate the law by the radial return with the consistent tangent and keep $\Em_p$ and $\alpha$
    as the history of their integration points: [](#sec-theory-solids-history). A linear element uses the linearized
    strain and the small-strain stress. An unloading step, also a release in one step, converges like an elastic one. A sudden
    release in a dynamic simulation gives the light nodes of the mesh large initial accelerations, which Newton does
    not overcome in the first step: set `generalizedAlpha.computeInitialAccelerations` to False there, or start with
    small steps.
    """,
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   LawViscoelasticMaxwell   ++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(MaterialDefinition(
    className='LawViscoelasticMaxwell',
    group='viscoelasticity',
    overallDescription=r"""Generalized Maxwell viscoelasticity of the group viscoelasticity: Maxwell branches of shear moduli and relaxation times parallel to the solid law.""",
    active=('any', ['shearModuli']),
    members=[
        MaterialParameter(pythonName='shearModuli', type=TNumpyVector, defaultValue='Vector()',
                          description=r"""$[G_1, \ldots, G_n]$ [SI:N/m^2] the shear moduli of the Maxwell branches, at most 8; empty: no viscoelasticity"""),
        MaterialParameter(pythonName='relaxationTimes', type=TNumpyVector, defaultValue='Vector()',
                          description=r"""$[\tau_1, \ldots, \tau_n]$ [SI:s] the relaxation times of the branches, positive, one per shear modulus"""),
        ],
    detailedDescription=r"""
    Each branch $i$ is a spring of the shear modulus $G_i$ in series with a dashpot, acting on the deviator of the
    Green-Lagrange strain, $\Em^{dev} = \Em - \frac{1}{3}\mathrm{tr}(\Em)\Im$. With the viscous strain $\Em_{v,i}$ of the
    branch, its stress and the evolution of the viscous strain are

    $$
    \Sm_i = 2 G_i \left(\Em^{dev} - \Em_{v,i}\right), \quad \tau_i \dot \Em_{v,i} = \Em^{dev} - \Em_{v,i} .
    $$

    The stress of the material is that of its solid law plus the stresses of the branches. At a sudden strain the
    material responds with its solid law plus all $G_i$; held at that strain, the stress of branch $i$ relaxes with
    $e^{-t/\tau_i}$ to that of the solid law alone. The solid elements integrate the viscous strains by the backward
    Euler method with the consistent tangent and keep them as the history of their integration points:
    [](#sec-theory-solids-history). The law works with every solid law but `MaterialSolidUser`, not together with
    `LawPlasticityJ2`, the temperature of the nodes or `meanDilatation`.
    """,
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   LawThermalConduction   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(MaterialDefinition(
    className='LawThermalConduction',
    group='thermalConduction',
    overallDescription=r"""Isotropic heat conduction of the group thermalConduction (Fourier's law), for the heat equation of the solid elements.""",
    active=('any', ['conductivity']),
    members=[
        MaterialParameter(pythonName='conductivity', type=TReal(minimum=0), defaultValue=0.,
                          description=r"""$k$ [SI:W/(m K)] thermal conductivity"""),
        ],
    detailedDescription=r"""
    The heat flux per unit reference area is $\mathbf{q} = -k \nabla_X T$, the gradient taken in the reference
    configuration. Together with `LawThermalCapacity` it gives the heat equation of a solid whose temperatures are
    coordinates: [](#sec-theory-solids-heat).
    """,
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   LawThermalCapacity   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(MaterialDefinition(
    className='LawThermalCapacity',
    group='thermalCapacity',
    overallDescription=r"""A constant specific heat of the group thermalCapacity, for the heat equation of the solid elements.""",
    active=('any', ['specificHeat']),
    members=[
        MaterialParameter(pythonName='specificHeat', type=TReal(minimum=0), defaultValue=0.,
                          description=r"""$c$ [SI:J/(kg K)] specific heat capacity"""),
        ],
    detailedDescription=r"""
    A volume $V$ of the density $\rho$ stores the heat $\rho\, c\, V\, (T - T_0)$ relative to a temperature $T_0$. The
    heat equation of the solid elements needs this group and a density different from zero:
    [](#sec-theory-solids-heat).
    """,
    ))
