/** ***********************************************************************************************
* @class        BeamSection, BeamSectionGeometry, PlateSection
* @brief        The data of the sections of structural elements: the mechanical data of a beam section, the geometry
*               of a beam section for drawing, the data of a plate section. These are the pure C++ classes, used in
*               the computation and the visualization; their Python classes are in Pymodules/PyStructuralElements.h,
*               bound through definitions/pybindStructuralElements.py.
*
* @author       Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use       Modified by Anthropic Claude Code
* @date         2022-05-08 (created)
*
* @copyright    This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
				- email: johannes.gerstmayr@uibk.ac.at
				- weblink: missing

************************************************************************************************ **/

#ifndef STRUCTURALELEMENTSDATASTRUCTURES__H
#define STRUCTURALELEMENTSDATASTRUCTURES__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "Main/OutputVariable.h"
#include "Linalg/BasicLinalg.h"

//! the mechanical data of a 2D or 3D beam section, in the section frame c
class BeamSection
{
public:
	Matrix6D dampingMatrix;                         //!< D: the 6 x 6 sectional damping matrix of the strain and curvature rates
	Matrix3D inertia;                               //!< J: the 3 x 3 sectional inertia
	Real massPerLength;                             //!< rho A: the mass per unit length
	Matrix6D stiffnessMatrix;                       //!< C: the 6 x 6 sectional stiffness matrix of the strains and curvatures

public:
	BeamSection()
	{
		dampingMatrix = Matrix6D(6, 6, 0.);
		inertia = EXUmath::zeroMatrix3D;
		massPerLength = 0.;
		stiffnessMatrix = Matrix6D(6, 6, 0.);
	};
	virtual ~BeamSection() {}

	virtual void Print(std::ostream& os) const
	{
		os << "BeamSection" << ":\n";
		os << "  dampingMatrix = " << dampingMatrix << "\n";
		os << "  inertia = " << inertia << "\n";
		os << "  massPerLength = " << massPerLength << "\n";
		os << "  stiffnessMatrix = " << stiffnessMatrix << "\n";
		os << "\n";
	}

	friend std::ostream& operator<<(std::ostream& os, const BeamSection& object)
	{
		object.Print(os);
		return os;
	}
};

//! the geometry of a beam section for drawing: a polygon, a circle or ellipse, or a circular tube
class BeamSectionGeometry
{
public:
	Real crossSectionRadiusY;                       //!< the Y radius of a circular section, the outer radius of a tube
	Real crossSectionRadiusZ;                       //!< the Z radius of a circular section
	CrossSectionType crossSectionType;              //!< Polygon, Circular or Tube
	Real innerRadius;                               //!< the inner radius of a tube
	Vector2DList polygonalPoints;                   //!< the (Y,Z) points of a polygon, in positive rotation direction

public:
	BeamSectionGeometry()
	{
		crossSectionRadiusY = 0.;
		crossSectionRadiusZ = 0.;
		crossSectionType = CrossSectionType::Polygon;
		innerRadius = 0.;
	};
	virtual ~BeamSectionGeometry() {}

	virtual void Print(std::ostream& os) const
	{
		os << "BeamSectionGeometry" << ":\n";
		os << "  crossSectionType = " << (Index)crossSectionType << "\n";
		os << "  crossSectionRadiusY = " << crossSectionRadiusY << "\n";
		os << "  crossSectionRadiusZ = " << crossSectionRadiusZ << "\n";
		os << "  innerRadius = " << innerRadius << "\n";
		os << "  polygonalPoints = " << polygonalPoints << "\n";
		os << "\n";
	}

	friend std::ostream& operator<<(std::ostream& os, const BeamSectionGeometry& object)
	{
		object.Print(os);
		return os;
	}
};

//! the data of a plate section, as ObjectANCFThinPlate takes it
class PlateSection
{
public:
	Real bendingStiffnessProportionalDamping;       //!< beta_kappa: the bending stiffness-proportional damping; negative: that of the membrane
	Matrix3DList curvatureCoefficients;             //!< D_kappa: the stiffness coefficients of the curvatures, a list of 3 x 3 matrices
	Real density;                                   //!< rho: the density
	Real massProportionalDamping;                   //!< alpha: the mass-proportional damping
	Real stiffnessProportionalDamping;              //!< beta_eps: the membrane stiffness-proportional damping
	Matrix3DList strainCoefficients;                //!< D_eps: the stiffness coefficients of the membrane strains, a list of 3 x 3 matrices
	Vector thickness;                               //!< h: 1, 4 or 12 values of the thickness

public:
	PlateSection()
	{
		bendingStiffnessProportionalDamping = -1.;
		density = 0.;
		massProportionalDamping = 0.;
		stiffnessProportionalDamping = 0.;
		thickness = Vector({ 0. });
	};
	virtual ~PlateSection() {}

	virtual void Print(std::ostream& os) const
	{
		os << "PlateSection" << ":\n";
		os << "  thickness = " << thickness << "\n";
		os << "  density = " << density << "\n";
		os << "  strainCoefficients = " << strainCoefficients << "\n";
		os << "  curvatureCoefficients = " << curvatureCoefficients << "\n";
		os << "  massProportionalDamping = " << massProportionalDamping << "\n";
		os << "  stiffnessProportionalDamping = " << stiffnessProportionalDamping << "\n";
		os << "  bendingStiffnessProportionalDamping = " << bendingStiffnessProportionalDamping << "\n";
		os << "\n";
	}

	friend std::ostream& operator<<(std::ostream& os, const PlateSection& object)
	{
		object.Print(os);
		return os;
	}
};

#endif //#ifdef include once...
