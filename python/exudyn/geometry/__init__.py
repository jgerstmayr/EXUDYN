#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  exudyn.geometry: solid and B-rep geometry from CAD - imported from STEP, IGES and BREP files or built in a
#           script - with named solids, faces and edges, queries by type, direction, position and size, exact mass
#           properties, and STEP export. The backend is netgen.occ (pip install netgen-mesher), loaded on first use.
#           The package consists of geometryCore (Geometry, Selection, the generation functions, the backend contract),
#           netgenBackend, modelDescription (ModelDescription), geometryViewer (GeometryViewer, RenderImage, GeometryScene,
#           FaceRoles; its Qt dialog in geometryDialog) and multibodyModel (CreateMultibodyModel).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from .geometryCore import *                                                      # noqa: F403
from .modelDescription import *                                                  # noqa: F403
from .geometryViewer import *                                                    # noqa: F403
from .multibodyModel import *                                                    # noqa: F403

#the public names of the package: the __all__ of the modules in the order of the imports above, as a literal for the
#type checkers; the backend netgenBackend is loaded on first use, not here
__all__ = [
    #geometryCore
    'GeometryBackend', 'Geometry', 'Box', 'Cylinder', 'Sphere', 'Cone',
    'Torus', 'ExtrudePolygon', 'RevolvePolygon', 'Assembly', 'FromDict', 'Selection', 'ImportSTEP',
    'ImportIGES', 'ImportBREP',
    #modelDescription
    'ModelDescription',
    #geometryViewer
    'GeometryScene', 'RenderImage', 'FaceRoles', 'GeometryViewer',
    #multibodyModel
    'CreateMultibodyModel',
    ]
