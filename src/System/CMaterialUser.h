/** ***********************************************************************************************
* @class        MaterialUserLaw
* @brief        The user function of MaterialSolidUser (#3688): the second Piola-Kirchhoff stress of the strain and the
*               strain rate at an integration point, a Python function or a symbolic one. CMaterial holds it by a shared
*               pointer, so that CMaterial.h and the element kernels stay free of pybind11; the evaluation with its
*               derivatives, MaterialSolid::UserStress, is in evaluateUserFunctions.cpp.
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-11-24 (created)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note         Bug reports, support and further information:
*               - email: johannes.gerstmayr@uibk.ac.at
*               - weblink: https://github.com/jgerstmayr/EXUDYN
*
************************************************************************************************ */
#ifndef CMATERIALUSER__H
#define CMATERIALUSER__H

#include "System/CMaterial.h"
#include "Pymodules/PythonUserFunctions.h"

//! the signature of the stressUserFunction, that of its def in definitions/itemDefsMaterials.py
typedef std::function<StdVector(const MainSystem&, Real, Index, StdVector3D, StdVector6D, StdVector6D, const StdVector&,
	const StdVector&, const StdVector&)> MaterialStressUserFunction;

class MaterialUserLaw
{
public:
	PythonUserFunctionBase<MaterialStressUserFunction> stressUserFunction; //!< 0, a Python or a symbolic function
	//! 0, or the function of the switches of a point after a converged Newton solve, of the same arguments (#3691)
	PythonUserFunctionBase<MaterialStressUserFunction> postNewtonUserFunction;
};

#endif
