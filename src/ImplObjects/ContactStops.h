/** ***********************************************************************************************
* @brief		The stops of a scalar coordinate: the limit stops and the backlash flanks of
*				ObjectConnectorCoordinateSpringDamperExt and the end stops of ObjectConnectorHydraulicActuatorSimple
* @details		Details:
*				- a stop is a penalty with stiffness, damping and the impact damping of the impact models, which
*				  pushes and never pulls; its state (0 free, < 0 at the lower stop, > 0 at the upper one, the signed
*				  penetration) is frozen in the Newton iterations and switched after them, in a data coordinate
*				- the step to a switch is recommended, as the contacts do
*
* @author		Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use		Implemented by Anthropic Claude Code
* @date			2026-12-21
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
*
************************************************************************************************ */
#ifndef CONTACTSTOPS__H
#define CONTACTSTOPS__H

#include "ImplObjects/ContactPrimitiveForce.h" //ContactImpactDampingFactor, the impact models of the contacts

namespace ContactStops {

//! the factor lambda of the impact damping of a stop with the stop stiffness and the impact velocity stored in its data
//! coordinate, the law of the contacts; 0 for the linear law or an impact velocity 0
inline Real ImpactDamping(ContactImpactModel impactModel, Real restitutionCoefficient, Real minimumImpactVelocity,
	Real stiffness, Real storedImpactVelocity, const char* itemName)
{
	if (impactModel == ContactImpactModel::Linear) { return 0.; }
	Real impactVelocity = EXUstd::Maximum(minimumImpactVelocity, storedImpactVelocity);
	if (impactVelocity <= 0) { return 0.; }
	return ContactImpactDampingFactor(impactModel, restitutionCoefficient, stiffness, impactVelocity, itemName);
}

//! the contact force of a stop that is in contact: the spring-damper of the stop and the impact damping
//! -impactDamping*delta*velocity of the impact model (delta = side*penetration the depth, impactDamping < 0 for a
//! restitution coefficient < 1, 0 for the linear law), which pushes and never pulls - it is clamped to the side of
//! the stop, as the contacts do; side < 0 for the lower stop, > 0 for the upper one; TReal for automatic differentiation
template<class TReal>
inline TReal ContactForce(Real side, const TReal& penetration, const TReal& velocity, Real stiffness, Real damping, Real impactDamping)
{
	TReal force = stiffness * penetration + damping * velocity;
	if (impactDamping != 0) { force -= impactDamping * (side * penetration) * velocity; }
	if (side > 0) { if (force < 0.) { force = 0.; } }
	else { if (force > 0.) { force = 0.; } }
	return force;
}

//! the two stops of a coordinate x with velocity v at lower and upper: the force of the frozen state currentState
//! (< 0 lower stop, > 0 upper stop, 0 free), and for the PostNewton step the new state (the signed penetration, 0 if
//! free) and the force error of a switch, added to forceError
inline Real ComputeStops(Real x, Real v, Real lower, Real upper, Real stiffness, Real damping, Real impactDamping, Real currentState,
	Real& newState, Real& forceError)
{
	Real force = 0;
	newState = currentState; //if nothing happens ... prolong current state
	if (currentState < 0)
	{
		force = ContactForce(-1., x - lower, v, stiffness, damping, impactDamping);
		if (x > lower)
		{
			newState = 0;
			forceError += fabs(currentState * stiffness);
		}
		else { newState = x - lower; }
	}
	else if (currentState > 0)
	{
		force = ContactForce(1., x - upper, v, stiffness, damping, impactDamping);
		if (x < upper)
		{
			newState = 0;
			forceError += fabs(currentState * stiffness);
		}
		else { newState = x - upper; }
	}
	else //free: no force in the frozen state
	{
		if (x > upper) { newState = x - upper; }
		else if (x < lower) { newState = x - lower; }
		forceError += fabs(newState * stiffness);
	}
	return force;
}

//! a stop reached or left in the step: the step to the switch, as the contacts recommend it - from the penetration at
//! the start of the step when leaving, from the current one when reaching the stop; v the velocity relative to the stop
inline void RecommendStepToSwitch(Real startOfStepState, Real newState, Real v, Real stepSize, Real& recommendedStepSize)
{
	if ((newState == 0) != (startOfStepState == 0) && v != 0)
	{
		Real stepToSwitch = (startOfStepState != 0) ? fabs(startOfStepState / v) :
			EXUstd::Maximum(0., stepSize - fabs(newState / v));
		if (stepToSwitch < stepSize && (recommendedStepSize < 0 || stepToSwitch < recommendedStepSize))
		{
			recommendedStepSize = stepToSwitch;
		}
	}
}

} //namespace ContactStops

#endif
