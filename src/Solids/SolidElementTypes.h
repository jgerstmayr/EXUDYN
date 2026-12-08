/** ***********************************************************************************************
* @brief        The types of the solid elements and their table: the natural coordinates of the nodes, the faces, the
*               integration points of the forces and of the mass, what the type allows; in the node order of Abaqus
*               (C3D4, C3D10, ...); docs/dev/internals/solidTetrahedra.md
*
* @author       Gerstmayr Johannes
* @date         2026-12-08 (created)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note         Bug reports, support and further information:
*               - email: johannes.gerstmayr@uibk.ac.at
*               - weblink: https://github.com/jgerstmayr/EXUDYN
*
************************************************************************************************ */
#ifndef SOLIDELEMENTTYPES__H
#define SOLIDELEMENTTYPES__H

#include "Linalg/BasicLinalg.h"

namespace Solids
{
	//! the solid element types; the value is the number of nodes, which tells the type
	enum class SolidElementType
	{
		Tet4 = 4,
		Pyramid5 = 5,
		Wedge6 = 6,
		Hex8 = 8,
		Tet10 = 10,
		Wedge15 = 15,
		Hex20 = 20
	};

	static constexpr Index typeMaxNodes = 20;		//!< the most nodes of a type, Hex20
	static constexpr Index typeMaxFaces = 6;		//!< the most faces of a type, the hexahedra
	static constexpr Index typeMaxFaceNodes = 8;	//!< the most nodes of a face, Quad8
	static constexpr Index typeMaxPointCounts = 4;	//!< the most allowed numbers of integration points of a type

	//! the table of a solid element type
	struct SolidElementInfo
	{
		SolidElementType type;
		const char* name;
		Index numberOfNodes;
		Index numberOfCorners;							//!< the first nodes; the corners 0..3 give the orientation
		Real nodes[typeMaxNodes][3];					//!< the natural coordinates of the nodes
		Index numberOfFaces;
		Index faceNumberOfNodes[typeMaxFaces];
		//! the element nodes of the faces S1, S2, ... of Abaqus: the corners ordered so that the normal by the right-hand
		//! rule points out of a positively oriented element, then the mid nodes of the face edges 0-1, 1-2, ...
		Index faces[typeMaxFaces][typeMaxFaceNodes];
		Index defaultPoints;							//!< the integration points of the forces for numberOfIntegrationPoints = 0
		Index massPoints;								//!< the integration points of the mass and of the distributed loads
		Index numberOfPointCounts;
		Index pointCounts[typeMaxPointCounts];			//!< the allowed numberOfIntegrationPoints besides 0
		bool plasticityAllowed;							//!< J2 plasticity
		bool historyAllowed;							//!< the history at the integration points: Maxwell, the user law
	};

	//! TET4, Abaqus C3D4: barycentric L1 = xi, L2 = eta, L3 = zeta
	inline constexpr SolidElementInfo tet4Info = { SolidElementType::Tet4, "Tet4", 4, 4,
		{ {0., 0., 0.}, {1., 0., 0.}, {0., 1., 0.}, {0., 0., 1.} },
		4, { 3, 3, 3, 3 }, { {0, 2, 1}, {0, 1, 3}, {1, 2, 3}, {0, 3, 2} },
		1, 4, 3, { 1, 4, 5 }, true, true };

	//! TET10, Abaqus C3D10: the corners of TET4, then the mid nodes of the edges 0-1, 1-2, 2-0, 0-3, 1-3, 2-3
	inline constexpr SolidElementInfo tet10Info = { SolidElementType::Tet10, "Tet10", 10, 4,
		{ {0., 0., 0.}, {1., 0., 0.}, {0., 1., 0.}, {0., 0., 1.},
		  {0.5, 0., 0.}, {0.5, 0.5, 0.}, {0., 0.5, 0.}, {0., 0., 0.5}, {0.5, 0., 0.5}, {0., 0.5, 0.5} },
		4, { 6, 6, 6, 6 }, { {0, 2, 1, 6, 5, 4}, {0, 1, 3, 4, 8, 7}, {1, 2, 3, 5, 9, 8}, {0, 3, 2, 7, 9, 6} },
		4, 14, 3, { 1, 4, 5 }, true, true };

	//! the table of the element type of nNodes nodes: 4 nodes TET4, else TET10, the number of nodes checked by the callers
	inline const SolidElementInfo& ElementInfo(Index nNodes)
	{
		return nNodes == 4 ? tet4Info : tet10Info;
	}
}

#endif
