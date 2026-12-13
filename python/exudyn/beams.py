#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  Beam utility functions, e.g. for creation of sequences of straight or curved beams.
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2022-01-30 (created)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
# Notes:    For a list of plot colors useful for matplotlib, see also utilities.PlotLineCode(...)
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from exudyn.cMath import sin, cos, pi, asin, atan2 #, sqrt, acos
import copy 
import numpy as np #for loading
import exudyn #for sensor index
import exudyn.itemInterface as eii
from exudyn.misc.deprecation import Deprecated #the deprecations of the library (#2807)
import exudyn.cMath as cMath #the math functions of the C++ code, the same bits on every platform (#2962)


#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'GenerateStraightLineANCFCable2D', 'GenerateStraightLineANCFCable',
    'GenerateBeamElementsAlongLine', 'GenerateBeamElementsAlongCurve', 'GenerateStraightBeam', 'GenerateCircularArcANCFCable2D',
    'CreateReevingCurve', 'PointsAndSlopes2ANCFCable2D', 'GenerateSlidingJoint',
    'GenerateAleSlidingJoint',
    ]

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
@Deprecated('1.11.0', 2029, use='beams.GenerateBeamElementsAlongLine')
def GenerateStraightLineANCFCable2D(mbs, positionOfNode0, positionOfNode1, numberOfElements, cableTemplate,
                                massProportionalLoad=[0,0,0], 
                                fixedConstraintsNode0=[0,0,0,0], fixedConstraintsNode1=[0,0,0,0],
                                nodeNumber0=-1, nodeNumber1=-1):
    """DEPRECATED: generate 2D ANCF cable elements along straight line given by two points; applies discretization (numberOfElements) and may apply gravity as well as nodal constraints

    Args:
        mbs: the system where ANCF cables are added
        positionOfNode0: 3D position (list or np.array) for starting point of line
        positionOfNode1: 3D position (list or np.array) for end point of line
        numberOfElements: for discretization of line
        cableTemplate: a ObjectANCFCable2D object, containing the desired cable properties; cable length and node numbers are set automatically
        massProportionalLoad: a 3D list or np.array, containing the gravity vector or zero
        fixedConstraintsNode0: a list of 4 binary values, indicating the coordinate contraints on the first node (x,y-position and x,y-slope); use None in order to apply no constraints
        fixedConstraintsNode1: a list of 4 binary values, indicating the coordinate contraints on the last node (x,y-position and x,y-slope); use None in order to apply no constraints
        nodeNumber0: if set other than -1, this node number defines the node that shall be used at positionOfNode0
        nodeNumber1: if set other than -1, this node number defines the node that shall be used at positionOfNode1

    Returns:
        returns a list containing created items [cableNodeList, cableObjectList, loadList, cableNodePositionList, cableCoordinateConstraintList]

    Note:
        use GenerateBeamElementsAlongLine instead

    Example:
        see Examples/ANCF_cantilever_test.py
    """
    return GenerateStraightBeam.__wrapped__(mbs=mbs, positionOfNode0=positionOfNode0, positionOfNode1=positionOfNode1, 
                                numberOfElements=numberOfElements, beamTemplate=cableTemplate,
                                gravity=massProportionalLoad, 
                                fixedConstraintsNode0=fixedConstraintsNode0, fixedConstraintsNode1=fixedConstraintsNode1,
                                nodeNumber0=nodeNumber0, nodeNumber1=nodeNumber1)
    

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
@Deprecated('1.11.0', 2029, use='beams.GenerateBeamElementsAlongLine')
def GenerateStraightLineANCFCable(mbs, positionOfNode0, positionOfNode1, numberOfElements, cableTemplate,
                                massProportionalLoad=[0,0,0], fixedConstraintsNode0=[0,0,0, 0,0,0], fixedConstraintsNode1=[0,0,0, 0,0,0],
                                nodeNumber0=-1, nodeNumber1=-1):
    """DEPRECATED: generate 3D ANCF cable elements along straight line given by two points; applies discretization (numberOfElements) and may apply gravity as well as nodal constraints

    Args:
        mbs: the system where ANCF cables are added
        positionOfNode0: 3D position (list or np.array) for starting point of line
        positionOfNode1: 3D position (list or np.array) for end point of line
        numberOfElements: for discretization of line
        cableTemplate: a ObjectANCFCable object, containing the desired cable properties; cable length and node numbers are set automatically
        massProportionalLoad: a 3D list or np.array, containing the gravity vector or zero
        fixedConstraintsNode0: a list of binary values, indicating the coordinate contraints on the first node (position and slope); 4 coordinates for 2D and 6 coordinates for 3D node; use None in order to apply no constraints
        fixedConstraintsNode1: a list of binary values, indicating the coordinate contraints on the last node (position and slope); 4 coordinates for 2D and 6 coordinates for 3D node; use None in order to apply no constraints
        nodeNumber0: if set other than -1, this node number defines the node that shall be used at positionOfNode0
        nodeNumber1: if set other than -1, this node number defines the node that shall be used at positionOfNode1

    Returns:
        returns a list containing created items [cableNodeList, cableObjectList, loadList, cableNodePositionList, cableCoordinateConstraintList]

    Example:
        see Examples/ANCF_cantilever_test.py
    """
    return GenerateStraightBeam.__wrapped__(mbs=mbs, positionOfNode0=positionOfNode0, positionOfNode1=positionOfNode1, 
                                numberOfElements=numberOfElements, beamTemplate=cableTemplate,
                                gravity=massProportionalLoad, 
                                fixedConstraintsNode0=fixedConstraintsNode0, fixedConstraintsNode1=fixedConstraintsNode1,
                                nodeNumber0=nodeNumber0, nodeNumber1=nodeNumber1)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def _BeamNode(className, nodeType, position, A, slope):
    """the node item of a beam of className at position, with the frame A = [t, n, b] of the cross section and the
    slope (the derivative of the axis, for the ANCF cables)"""
    from exudyn.rigidBodyUtilities import GetRigidBodyNode
    p = list(position)
    if className in ['ObjectANCFCable2D', 'ObjectALEANCFCable2D']:
        return eii.NodePoint2DSlope1(referenceCoordinates=p[0:2] + list(slope[0:2]))
    if className == 'ObjectANCFCable':
        return eii.NodePointSlope1(referenceCoordinates=p + list(slope))
    if className == 'ObjectBeamGeometricallyExact2D':
        return eii.NodeRigidBody2D(referenceCoordinates=p[0:2] + [atan2(A[1, 0], A[0, 0])])
    if className == 'ObjectANCFBeam':
        return eii.NodePointSlope23(referenceCoordinates=p + list(A[:, 1]) + list(A[:, 2]))
    return GetRigidBodyNode(nodeType, position=p, rotationMatrix=A)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
_beamTypes = ['ObjectANCFCable2D', 'ObjectALEANCFCable2D', 'ObjectANCFCable', 'ObjectBeamGeometricallyExact2D',
              'ObjectANCFBeam', 'ObjectBeamGeometricallyExact']

def _TemplateWithSection(beamTemplate, beamSection, beamType, functionName):
    """the beam template of a generator: as given without a section; with a section, a copy of the template with its
    section parameters from the section, or without a template a beam of beamType on the section"""
    if beamSection is None:
        return beamTemplate
    if beamTemplate is None:
        if beamType not in _beamTypes:
            raise ValueError(functionName + ': beamType must be one of ' + ', '.join(_beamTypes) + ', but received ' + str(beamType))
        return getattr(eii, beamType)(sectionData=beamSection)
    className = type(beamTemplate).__name__
    if className not in _beamTypes:
        raise ValueError(functionName + ': beamTemplate must be a beam object, e.g. ObjectANCFBeam(...)')
    template = copy.deepcopy(beamTemplate)
    if hasattr(type(template), '_sectionParameters'): #the beams with scalar section parameters
        filled = type(template)(sectionData=beamSection)
        for name in type(template)._sectionParameters:
            setattr(template, name, getattr(filled, name))
    else: #ObjectANCFBeam, ObjectBeamGeometricallyExact store the section
        template.sectionData = beamSection
    return template

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def GenerateBeamElementsAlongLine(mbs, positionStart, positionEnd, numberOfElements,
                           beamTemplate=None,
                           gravity=[0,0,0],
                           groundConstraintsStart=None, groundConstraintsEnd=None,
                           nodeNumberStart=None, nodeNumberEnd=None,
                           EI=None, EA=None, GA=None,
                           axisY=None, nodeType=exudyn.NodeType.RotationEulerParameters,
                           beamSection=None, beamType='ObjectANCFBeam'):
    """create beam elements of any beam type along a straight line given by two points; applies discretization (numberOfElements) and may apply gravity as well as nodal ground constraints

    Args:
        mbs: the system where beam elements are added
        positionStart: 3D position (list or np.array) for starting point of line
        positionEnd: 3D position (list or np.array) for end point of line
        numberOfElements: for discretization of line
        beamTemplate: a beam object (ObjectANCFCable2D, ObjectALEANCFCable2D, ObjectBeamGeometricallyExact2D, ObjectANCFCable, ObjectANCFBeam, ObjectBeamGeometricallyExact), containing the desired beam type and properties; the size of nodeNumbers in the template defines the order of ObjectBeamGeometricallyExact2D and ObjectANCFBeam (2=linear, 3=quadratic, with a middle node in each element); finite (beam) element length and node numbers are filled automatically; for ALE element, the beamTemplate.nodeNumbers[2] must be set in the template and will not be overwritten
        gravity: a 3D list or np.array, containing the gravity vector or zero
        groundConstraintsStart: a list of True/False values, indicating the coordinate contraints on the first node (position and slope or rotation); must agree with the number of coordinates in the node; use None to add no constraints
        groundConstraintsEnd: a list of True/False values, indicating the coordinate contraints on the last node (position and slope or rotation); must agree with the number of coordinates in the node; use None to add no constraints
        nodeNumberStart: if not None, this node number defines the node that shall be used at positionStart; allow to connect with other beams
        nodeNumberEnd: if not None, this node number defines the node that shall be used at positionEnd; allow to connect with other beams
        EI: not used
        EA: not used
        GA: not used
        axisY: for ObjectANCFBeam and ObjectBeamGeometricallyExact, the direction of the local y-axis of the cross section, made perpendicular to the line; None: the second column of ComputeOrthonormalBasis of the line direction
        nodeType: for ObjectBeamGeometricallyExact, the exudyn.NodeType of its rigid body nodes
        beamSection: an exudyn.BeamSection, which gives the section parameters of all elements: those of a copy of
                     beamTemplate, whose other parameters stay, or without beamTemplate those of a beam of beamType
        beamType: the beam object made on beamSection when beamTemplate is None, e.g. 'ObjectANCFCable2D'

    Returns:
        returns a dict containing created items {'nodes', 'elements', 'nodePositions', 'constraintObjects', 'loads'}

    Example:
        import exudyn as exu
        from exudyn.utilities import * #includes itemInterface
        from exudyn.beams import GenerateBeamElementsAlongLine
        import numpy as np
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        #a cantilever of 3-node ObjectANCFBeam elements with a rectangular cross section 0.02 wide (y) and 0.01 high (z)
        section = exu.BeamSection()
        section.stiffnessMatrix = np.diag([2e6, 8e5, 8e5, 2, 1.7, 6.7])
        section.massPerLength = 0.16
        section.inertia = 1e-6*np.diag([6.7, 1.3, 5.3])
        beamTemplate = ObjectANCFBeam(nodeNumbers=[0, 0, 0], sectionData=section)
        beamData = GenerateBeamElementsAlongLine(mbs, positionStart=[0, 0, 0], positionEnd=[1, 0, 0], numberOfElements=4,
                                                 beamTemplate=beamTemplate, gravity=[0, 0, -9.81],
                                                 groundConstraintsStart=[True]*9, axisY=[0, 1, 0])
        #beamData['nodes'], beamData['elements'], ...; assemble and solve
    """
    from exudyn.rigidBodyUtilities import ComputeOrthonormalBasis
    beamTemplate = _TemplateWithSection(beamTemplate, beamSection, beamType, 'GenerateBeamElementsAlongLine')
    if beamTemplate is None or '__class__' not in beamTemplate.__dir__():
        raise ValueError('GenerateBeamElementsAlongLine: beamTemplate must be a beam object, e.g. ObjectANCFBeam(...), or beamSection must be given')
    className = str(beamTemplate.__class__.__name__)
    if len(positionStart) not in [2, 3] or len(positionEnd) not in [2, 3]:
        raise ValueError('GenerateBeamElementsAlongLine: positionStart and positionEnd must be 3D vectors')
    positionStart = list(positionStart) + [0.]*(3 - len(positionStart)) #2D positions of the planar beams
    positionEnd = list(positionEnd) + [0.]*(3 - len(positionEnd))
    if numberOfElements <= 0 or numberOfElements != int(numberOfElements):
        raise ValueError('GenerateBeamElementsAlongLine: number of elements must be integer, non-zero and positive')

    p0 = np.array(positionStart, dtype=float)
    vDiff = np.array(positionEnd, dtype=float) - p0
    lDiff = cMath.norm(vDiff)
    if lDiff == 0.:
        raise ValueError('GenerateBeamElementsAlongLine: the distance between positionStart and positionEnd is zero')
    direction = (1./lDiff)*vDiff
    #the frame of the cross section of the 3D beams: [direction, y, z]
    A = np.array(ComputeOrthonormalBasis(direction))
    if axisY is not None:
        y = np.array(axisY, dtype=float) - (np.array(axisY, dtype=float) @ direction)*direction
        if cMath.norm(y) < 1e-12*cMath.norm(axisY):
            raise ValueError('GenerateBeamElementsAlongLine: axisY must not be parallel to the line')
        y = (1./cMath.norm(y))*y
        A = np.array([direction, y, np.cross(direction, y)]).T

    is2D = className in ['ObjectANCFCable2D', 'ObjectALEANCFCable2D', 'ObjectBeamGeometricallyExact2D']
    if is2D and (positionStart[2] != 0 or positionEnd[2] != 0):
        raise ValueError('GenerateBeamElementsAlongLine: positionStart and positionEnd must have zero z-components for 2D beam elements')

    if className not in ['ObjectANCFCable2D', 'ObjectALEANCFCable2D', 'ObjectANCFCable', 'ObjectBeamGeometricallyExact2D',
                         'ObjectANCFBeam', 'ObjectBeamGeometricallyExact']:
        raise ValueError('GenerateBeamElementsAlongLine: invalid beamTemplate "'+className+'" (maybe not implemented)')
    def Node(p):
        """the node of the beam type at the position p"""
        return _BeamNode(className, nodeType, p, A, direction)
    #3 nodes in an element: the middle node at the middle of the element
    numberOfNodes = 3 if (className in ['ObjectBeamGeometricallyExact2D', 'ObjectANCFBeam'] and len(beamTemplate.nodeNumbers) == 3) else 2

    nDOFnode = len(Node(p0).referenceCoordinates)
    for constraints in [groundConstraintsStart, groundConstraintsEnd]:
        if constraints is not None and len(constraints) != nDOFnode:
            raise ValueError('GenerateBeamElementsAlongLine: the ground constraints must have the size '+str(nDOFnode)+' of the coordinates of the node')

    beamLength = lDiff/numberOfElements
    beamTemplate.length = beamLength
    nodes = [mbs.AddNode(Node(p0)) if nodeNumberStart is None else nodeNumberStart]
    nodePositions = [p0.tolist()]
    elements = []
    loads = []
    for i in range(numberOfElements):
        if numberOfNodes == 3:
            p = p0 + beamLength*direction*(i+0.5)
            nodePositions += [p.tolist()]
            nodes += [mbs.AddNode(Node(p))]
        p = p0 + beamLength*direction*(i+1)
        nodePositions += [p.tolist()]
        if i == numberOfElements-1 and nodeNumberEnd is not None:
            nodes += [nodeNumberEnd]
        else:
            nodes += [mbs.AddNode(Node(p))]
        #do not override all node numbers, as nodeNumbers[2] may be the ALE node
        beamTemplate.nodeNumbers[0:numberOfNodes] = nodes[-numberOfNodes:]
        oBeam = mbs.AddObject(beamTemplate)
        elements += [oBeam]

        if cMath.norm(gravity) != 0:
            mBodyMass = mbs.AddMarker(eii.MarkerBodyMass(bodyNumber=oBeam))
            loads += [mbs.AddLoad(eii.Gravity(markerNumber=mBodyMass, loadVector=gravity))]

    constraintObjects = []
    for (constraints, node, position) in [(groundConstraintsStart, nodes[0], positionStart), (groundConstraintsEnd, nodes[-1], positionEnd)]:
        if constraints is not None:
            mGround = mbs.AddMarker(eii.MarkerNodeCoordinate(nodeNumber=mbs.AddNode(eii.NodePointGround(referenceCoordinates=position)), coordinate=0))
            for j in range(len(constraints)):
                if constraints[j] != 0:
                    mNode = mbs.AddMarker(eii.MarkerNodeCoordinate(nodeNumber=node, coordinate=j))
                    constraintObjects += [mbs.AddObject(eii.CoordinateConstraint(markerNumbers=[mGround, mNode]))]

    return {'nodes': nodes,
            'elements': elements,
            'nodePositions': nodePositions,
            'constraintObjects': constraintObjects,
            'loads': loads,
            }

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def GenerateBeamElementsAlongCurve(mbs, curve, beamTemplate=None, numberOfElements=None, globalElementMaxLength=None,
                                   nodesAtJoints=True, closed=None, nodeType=exudyn.NodeType.RotationEulerParameters,
                                   gravity=[0,0,0], groundConstraintsStart=None, groundConstraintsEnd=None,
                                   addCurveMarker=False, beamSection=None, beamType='ObjectANCFBeam'):
    """create beam elements of any beam type along a curve of exudyn.curves; the nodes lie on the curve with its frame
    [t, n, b] as the frame of the cross section (n the local y-axis); the curved reference configuration is stress-free:
    the ANCF elements get strainIsRelativeToReference = 1, ObjectBeamGeometricallyExact2D includeReferenceRotations =
    True and the reference curvature of its element (the 2-node element the length of its chord; the quadratic axis of
    the 3-node element follows the curve to a small strain), and
    ObjectBeamGeometricallyExact takes its nodes as reference anyway

    Args:
        mbs: the system where beam elements are added
        curve: an exudyn.curves.CurveBuilder, or the matrix of the segments (CurveMatrix, SplineCurve, CurveBuilder.Segments())
        beamTemplate: a beam object (ObjectANCFCable2D, ObjectBeamGeometricallyExact2D, ObjectANCFCable, ObjectANCFBeam, ObjectBeamGeometricallyExact) with its properties; the size of nodeNumbers defines the order of ObjectBeamGeometricallyExact2D and ObjectANCFBeam (2 or 3 nodes); length and node numbers are filled in; the 2D beams need a curve in the x-y plane
        numberOfElements: the number of elements, distributed over the pieces by their lengths, at least one per piece; or None
        globalElementMaxLength: the largest element length, the elements of each piece of equal length; or None; one of numberOfElements and globalElementMaxLength must be given
        nodesAtJoints: True: nodes at the joints of the pieces (of the CurveBuilder, else of the segments); False: the elements of equal length along the whole curve
        closed: True for a closed chain, the last node being the first one; None: closed if the CurveBuilder is closed (False for a matrix)
        nodeType: for ObjectBeamGeometricallyExact, the exudyn.NodeType of its rigid body nodes
        gravity: a 3D list or np.array, containing the gravity vector or zero
        groundConstraintsStart: a list of True/False values for the coordinates of the first node, constrained to ground; None for none
        groundConstraintsEnd: a list of True/False values for the coordinates of the last node, constrained to ground; None for none
        addCurveMarker: True: a MarkerBeamCurve on the elements, with the curve as reference curve, under 'curveMarker'
        beamSection: an exudyn.BeamSection, which gives the section parameters of all elements: those of a copy of
                     beamTemplate, whose other parameters stay, or without beamTemplate those of a beam of beamType
        beamType: the beam object made on beamSection when beamTemplate is None, e.g. 'ObjectBeamGeometricallyExact'

    Returns:
        returns a dict containing created items {'nodes', 'elements', 'nodePositions', 'constraintObjects', 'loads', 'curveParameters', 'curveMarker'}; curveParameters are the curve parameters of the nodes, curveMarker the marker or None

    Example:
        import numpy as np
        import exudyn as exu
        from exudyn.utilities import * #includes itemInterface
        from exudyn.beams import GenerateBeamElementsAlongCurve
        import exudyn.curves as curves
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        c = curves.CurveBuilder(position=[0, 0, 0], tangent=[1, 0, 0], up=[0, 0, 1])
        c.Line(1.).Arc(radius=0.5, angle=np.pi, bank=np.pi/2).Line(1.)
        section = exu.BeamSection()
        section.stiffnessMatrix = np.diag([1e6, 4e5, 4e5, 50, 100, 100])
        section.massPerLength = 1.
        section.inertia = 1e-4*np.diag([2, 1, 1])
        beamData = GenerateBeamElementsAlongCurve(mbs, c, ObjectBeamGeometricallyExact(nodeNumbers=[0, 0], sectionData=section),
                                                  globalElementMaxLength=0.1, groundConstraintsStart=[True]*7)
    """
    from exudyn.cUtilities import Curve
    from exudyn.curves import CurveBuilder, CurveMatrix
    if isinstance(curve, CurveBuilder):
        segments = curve.Segments()
        joints = list(curve.joints)
        if closed is None: closed = curve.closed
    else:
        segments = CurveMatrix([curve])
        joints = list(np.concatenate([[0.], np.cumsum(segments[:, 1])]))
        if closed is None: closed = False
    beamTemplate = _TemplateWithSection(beamTemplate, beamSection, beamType, 'GenerateBeamElementsAlongCurve')
    if beamTemplate is None or '__class__' not in beamTemplate.__dir__():
        raise ValueError('GenerateBeamElementsAlongCurve: beamTemplate must be a beam object, e.g. ObjectANCFBeam(...), or beamSection must be given')
    className = str(beamTemplate.__class__.__name__)
    if className not in ['ObjectANCFCable2D', 'ObjectANCFCable', 'ObjectBeamGeometricallyExact2D', 'ObjectANCFBeam', 'ObjectBeamGeometricallyExact']:
        raise ValueError('GenerateBeamElementsAlongCurve: invalid beamTemplate "'+className+'"')
    if (numberOfElements is None) == (globalElementMaxLength is None):
        raise ValueError('GenerateBeamElementsAlongCurve: give either numberOfElements or globalElementMaxLength')
    c = Curve(segments)
    length = c.Length()
    if not nodesAtJoints: joints = [0., length]
    pieces = [joints[i + 1] - joints[i] for i in range(len(joints) - 1)]
    if globalElementMaxLength is not None:
        if not globalElementMaxLength > 0: raise ValueError('GenerateBeamElementsAlongCurve: globalElementMaxLength must be positive')
        counts = [max(1, int(np.ceil(piece/globalElementMaxLength - 1e-12))) for piece in pieces]
    else:
        if numberOfElements != int(numberOfElements) or numberOfElements < len(pieces):
            raise ValueError('GenerateBeamElementsAlongCurve: numberOfElements must be an integer, at least the number of pieces ('+str(len(pieces))+')')
        counts = [max(1, int(round(numberOfElements*piece/length))) for piece in pieces]
        while sum(counts) > numberOfElements: counts[int(np.argmax([counts[i] if counts[i] > 1 else 0 for i in range(len(counts))]))] -= 1
        while sum(counts) < numberOfElements: counts[int(np.argmax([pieces[i]/counts[i] for i in range(len(counts))]))] += 1
    #the curve parameters of the element ends
    sEnds = [joints[0]]
    for (i, n) in enumerate(counts):
        sEnds += list(joints[i] + (joints[i + 1] - joints[i])*np.arange(1, n + 1)/n)

    numberOfNodes = 3 if (className in ['ObjectBeamGeometricallyExact2D', 'ObjectANCFBeam'] and len(beamTemplate.nodeNumbers) == 3) else 2
    is2D = className in ['ObjectANCFCable2D', 'ObjectBeamGeometricallyExact2D']
    def State(s):
        e = c.Evaluate(c.FindSegment(s), s)
        return np.array(e['position']), np.array(e['frame'])
    def NodeItem(s):
        position, A = State(s)
        if is2D and (abs(position[0][2]) > 1e-12*max(1., length) or abs(A[2, 0]) > 1e-12):
            raise ValueError('GenerateBeamElementsAlongCurve: the 2D beams need a curve in the x-y plane')
        return _BeamNode(className, nodeType, position[0], A, position[1])

    if className in ['ObjectANCFCable2D', 'ObjectANCFCable', 'ObjectANCFBeam']:
        beamTemplate.strainIsRelativeToReference = 1.
    elif className == 'ObjectBeamGeometricallyExact2D':
        beamTemplate.includeReferenceRotations = True #with the reference curvature of each element, below

    nDOFnode = len(NodeItem(sEnds[0]).referenceCoordinates)
    for constraints in [groundConstraintsStart, groundConstraintsEnd]:
        if constraints is not None and len(constraints) != nDOFnode:
            raise ValueError('GenerateBeamElementsAlongCurve: the ground constraints must have the size '+str(nDOFnode)+' of the coordinates of the node')

    nodes = [mbs.AddNode(NodeItem(sEnds[0]))]
    curveParameters = [sEnds[0]]
    nodePositions = [State(sEnds[0])[0][0].tolist()]
    elements, loads = [], []
    nElements = len(sEnds) - 1
    for i in range(nElements):
        if numberOfNodes == 3:
            sMid = 0.5*(sEnds[i] + sEnds[i + 1])
            nodes += [mbs.AddNode(NodeItem(sMid))]
            curveParameters += [sMid]
            nodePositions += [State(sMid)[0][0].tolist()]
        if closed and i == nElements - 1:
            nodes += [nodes[0]]
        else:
            nodes += [mbs.AddNode(NodeItem(sEnds[i + 1]))]
            curveParameters += [sEnds[i + 1]]
            nodePositions += [State(sEnds[i + 1])[0][0].tolist()]
        beamTemplate.length = sEnds[i + 1] - sEnds[i]
        if className == 'ObjectBeamGeometricallyExact2D':
            #the curvature of the reference rotations is its reference curvature; the 2-node element has the length of
            #its chord, so that the axial strain of its straight reference axis vanishes at its integration point
            A0, A1 = State(sEnds[i])[1], State(sEnds[i + 1])[1]
            angle = atan2(A0[0, 0]*A1[1, 0] - A0[1, 0]*A1[0, 0], A0[0, 0]*A1[0, 0] + A0[1, 0]*A1[1, 0])
            pEnd = np.array(nodePositions[0] if (closed and i == nElements - 1) else nodePositions[-1])
            if numberOfNodes == 2:
                beamTemplate.length = cMath.norm(pEnd - np.array(nodePositions[-2 if not (closed and i == nElements - 1) else -1]))
            beamTemplate.referenceCurvature = angle/beamTemplate.length
        beamTemplate.nodeNumbers[0:numberOfNodes] = nodes[-numberOfNodes:]
        oBeam = mbs.AddObject(beamTemplate)
        elements += [oBeam]
        if cMath.norm(gravity) != 0:
            loads += [mbs.AddLoad(eii.Gravity(markerNumber=mbs.AddMarker(eii.MarkerBodyMass(bodyNumber=oBeam)), loadVector=gravity))]
    if closed: nodes = nodes[:-1]

    constraintObjects = []
    lastNode = nodes[0] if closed else nodes[-1]
    for (constraints, node, position) in [(groundConstraintsStart, nodes[0], nodePositions[0]), (groundConstraintsEnd, lastNode, nodePositions[-1])]:
        if constraints is not None:
            mGround = mbs.AddMarker(eii.MarkerNodeCoordinate(nodeNumber=mbs.AddNode(eii.NodePointGround(referenceCoordinates=position)), coordinate=0))
            for j in range(len(constraints)):
                if constraints[j] != 0:
                    mNode = mbs.AddMarker(eii.MarkerNodeCoordinate(nodeNumber=node, coordinate=j))
                    constraintObjects += [mbs.AddObject(eii.CoordinateConstraint(markerNumbers=[mGround, mNode]))]
    curveMarker = None
    if addCurveMarker:
        curveMarker = mbs.AddMarker(eii.MarkerBeamCurve(bodyNumbers=elements, closed=bool(closed), referenceSegments=segments,
                                                        visualization=eii.VMarkerBeamCurve(show=False)))
    return {'nodes': nodes, 'elements': elements, 'nodePositions': nodePositions, 'constraintObjects': constraintObjects,
            'loads': loads, 'curveParameters': curveParameters, 'curveMarker': curveMarker}

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
@Deprecated('1.11.0', 2029, use='beams.GenerateBeamElementsAlongLine')
def GenerateStraightBeam(mbs, positionOfNode0, positionOfNode1, numberOfElements, beamTemplate,
                         gravity=[0,0,0], fixedConstraintsNode0=None, fixedConstraintsNode1=None,
                         nodeNumber0=-1, nodeNumber1=-1):
    """DEPRECATED: generic function to create beam elements along straight line given by two points; applies discretization (numberOfElements) and may apply gravity as well as nodal constraints

    Args:
        mbs: the system where beam elements are added
        positionOfNode0: 3D position (list or np.array) for starting point of line
        positionOfNode1: 3D position (list or np.array) for end point of line
        numberOfElements: for discretization of line
        beamTemplate: a Beam object (ObjectANCFCable2D, ObjectBeamGeometricallyExact2D, ObjectALEANCFCable2D, etc.), containing the desired beam type and properties; for Beam2D the size of nodeNumbers in the template defines the order (2=linear, 3=quadratic); finite (beam) element length and node numbers are filled automatically; for ALE element, the beamTemplate.nodeNumbers[2] must be set in the template and will not be overwritten
        gravity: a 3D list or np.array, containing the gravity vector or zero
        fixedConstraintsNode0: a list of binary values, indicating the coordinate contraints on the first node (position and slope); must agree with the number of coordinates in the node; use None to add no constraints
        fixedConstraintsNode1: a list of binary values, indicating the coordinate contraints on the last node (position and slope); must agree with the number of coordinates in the node; use None to add no constraints
        nodeNumber0: if set other than -1, this node number defines the node that shall be used at positionOfNode0
        nodeNumber1: if set other than -1, this node number defines the node that shall be used at positionOfNode1

    Returns:
        returns a list containing created items [cableNodeList, cableObjectList, loadList, cableNodePositionList, cableCoordinateConstraintList]

    Example:
        import exudyn as exu
        from exudyn.utilities import * #includes exudyn.beams
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        #example of flexible pendulum
        beamTemplate = ObjectBeamGeometricallyExact2D(massPerLength=0.02,
                            crossSectionInertia=8e-9,
                            bendingStiffness=8e-4,
                            axialStiffness=2000,
                            shearStiffness=650,
                            visualization=VObjectBeamGeometricallyExact2D(drawHeight = 0.002))
        #create straight beam with 10 elements, apply gravity and fix (x,y) position of node 0 (rotation left free)
        beamInfo = GenerateStraightBeam(mbs, positionOfNode0=[0,0,0], positionOfNode1=[0.5,0,0],
                                        numberOfElements=10, beamTemplate=beamTemplate,
                                        gravity=[0,-9.81,0], fixedConstraintsNode0=[1,1,0],)
        #beamInfo contains nodes, beamObjects, loads, etc.
        #Assemble and solve
    """
    beamData = GenerateBeamElementsAlongLine(mbs, positionStart=positionOfNode0, positionEnd=positionOfNode1,
                                             numberOfElements=numberOfElements, beamTemplate=beamTemplate, gravity=gravity,
                                             groundConstraintsStart=fixedConstraintsNode0, groundConstraintsEnd=fixedConstraintsNode1,
                                             nodeNumberStart=None if nodeNumber0 == -1 else nodeNumber0,
                                             nodeNumberEnd=None if nodeNumber1 == -1 else nodeNumber1)
    return [beamData['nodes'], beamData['elements'], beamData['loads'], beamData['nodePositions'], beamData['constraintObjects']]


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def GenerateCircularArcANCFCable2D(mbs, positionOfNode0, radius, startAngle, arcAngle, 
                                   numberOfElements, cableTemplate,
                                   massProportionalLoad=[0,0,0], fixedConstraintsNode0=[0,0,0,0], fixedConstraintsNode1=[0,0,0,0],
                                   nodeNumber0=-1, nodeNumber1=-1, setCurvedReferenceConfiguration=True, verboseMode=False):
    r"""generate cable elements along circular arc with given start point, radius, start angle (measured relative to $x$-axis, in positive rotation sense) and angle of arc

    Args:
        mbs: the system where ANCF cables are added
        positionOfNode0: 3D position (list or np.array) for starting point of line
        radius: radius of arc
        startAngle: start angle of arc in radians  ($0 \ldots 2 \pi$), defines the direction of the slope vector, measured relative to $x$-axis, in positive rotation sense
        arcAngle: total angle of arc in radians ($0 \ldots 2 \pi$), measured in positive rotation sense (negative angle reverts curvature and center point of circle)
        numberOfElements: for discretization of arc
        cableTemplate: a ObjectANCFCable2D object, containing the desired cable properties; cable length and node numbers are set automatically
        massProportionalLoad: a 3D list or np.array, containing the gravity vector or zero
        fixedConstraintsNode0: a list of 4 binary values, indicating the coordinate contraints on the first node (x,y-position and x,y-slope)
        fixedConstraintsNode1: a list of 4 binary values, indicating the coordinate contraints on the last node (x,y-position and x,y-slope)
        nodeNumber0: if set other than -1, this node number defines the node that shall be used at positionOfNode0
        nodeNumber1: if set other than -1, this node number defines the node that shall be used at positionOfNode1
        setCurvedReferenceConfiguration: if True, the curvature +/-(1/radius) is set as a reference configuration (sign depends on arcAngle); if False, the reference configuration is straight
        verboseMode: if True, prints out information on created nodes

    Returns:
        returns a list [cableNodeList, cableObjectList, loadList, cableNodePositionList, cableCoordinateConstraintList]
    """
    cableNodeList=[]
    cableNodePositionList=[positionOfNode0]
    cableObjectList=[]
    loadList=[]
    cableCoordinateConstraintList=[]
    if len(positionOfNode0) != 3:
        exudyn.diagnostics.Warn('beams.positionNot3D', 'GenerateCircularArcANCFCable2D: positionOfNode0 should be a 3D vector')

    if (numberOfElements <= 0 or numberOfElements != int(numberOfElements)): 
        raise ValueError('GenerateCircularArcANCFCable2D: number of elements must be integer, non-zero and positive')

    if (radius <= 0.): 
        raise ValueError('GenerateCircularArcANCFCable2D: radius must be > 0')

    if (arcAngle == 0.): 
        raise ValueError('GenerateCircularArcANCFCable2D: arcAngle must be non-zero')

    #length of one element:
    cableLength = radius*abs(arcAngle)/numberOfElements
    # exudyn.Print('cableLength=',cableLength)
    # exudyn.Print('p0=', positionOfNode0)
    
    #reverse normal and slope, means changing the curvature and center point of arc
    arcSign = 1.
    if arcAngle < 0.:
        arcSign = -1.

    # slope vector of first node
    cableSlopeVec = np.array([ cMath.cos(startAngle),cMath.sin(startAngle),0.])
    cableNormal =   np.array([-cMath.sin(startAngle),cMath.cos(startAngle),0.])
    
    #center point of circle for creation of arc:
    pCenter = arcSign*radius*cableNormal + np.array(positionOfNode0)
    # exudyn.Print('pCenter=',pCenter)

    # add first ANCF node (straight reference configuration):
    if (nodeNumber0!=-1):
        cableNodeList+=[nodeNumber0]
    else:
        nCable0 = mbs.AddNode(eii.Point2DS1(referenceCoordinates=[positionOfNode0[0],positionOfNode0[1],cableSlopeVec[0],cableSlopeVec[1]])) 
        cableNodeList+=[nCable0]
        if verboseMode:
            exudyn.Print('  node 0: pos=', positionOfNode0[0],',',positionOfNode0[1],', slope=',cableSlopeVec[0],',',cableSlopeVec[1])
    
    cableTemplate.length = cableLength

    oldReferenceCurvature = cableTemplate.referenceCurvature 
    if setCurvedReferenceConfiguration:
        cableTemplate.referenceCurvature = arcSign/radius #set reference curvature, such that beam is pre-curved
    
    # add all other ANCF nodes (straight reference configuration) and attach Gravity marker to them:
    for i in range(numberOfElements): 
        phi = (i+1)*arcAngle/float(numberOfElements)
        #new node:
        pArc = pCenter + arcSign*radius*cMath.sin(phi)*cableSlopeVec - arcSign*radius*cMath.cos(phi)*cableNormal
        #new slope:
        vArc = cMath.cos(phi)*cableSlopeVec + cMath.sin(phi)*cableNormal
        # exudyn.Print('pArc'+str(i)+'=',pArc)
        # exudyn.Print('vArc'+str(i)+'=',vArc)
        
        positionOfCurrentNode=[pArc[0],pArc[1],0.]
        cableNodePositionList+=[positionOfCurrentNode]

        if verboseMode:
            exudyn.Print('  node '+str(i+1)+': pos=', positionOfCurrentNode[0],',',positionOfCurrentNode[1],', slope=',vArc[0],',',vArc[1])
        
        if (i==numberOfElements-1 and nodeNumber1!=-1):
            nCableLast = nodeNumber1
        else:
            nCableLast = mbs.AddNode(eii.Point2DS1(referenceCoordinates=[positionOfCurrentNode[0],positionOfCurrentNode[1],
                                                                     vArc[0],vArc[1]]))

        # exudyn.Print('cableNodeList=',cableNodeList)
        
        cableNodeList+=[nCableLast]
        
        cableTemplate.nodeNumbers[0:2]=[cableNodeList[i],cableNodeList[i+1]]
            
        oCable=mbs.AddObject(cableTemplate)
        cableObjectList+=[oCable]

        if cMath.norm(massProportionalLoad) != 0:
            mBodyMassLast = mbs.AddMarker(eii.MarkerBodyMass(bodyNumber=oCable))
            lLoadLast=mbs.AddLoad(eii.Gravity(markerNumber=mBodyMassLast,loadVector=massProportionalLoad))
            loadList+=[lLoadLast]
        
    
    if (cMath.norm(list(fixedConstraintsNode0)+list(fixedConstraintsNode1)) ) != 0:
        # ground "node" at 0,0,0:
        nGround = mbs.AddNode(eii.NodePointGround(referenceCoordinates=[0,0,0])) 
        # add marker to ground "node": 
        mGround = mbs.AddMarker(eii.MarkerNodeCoordinate(nodeNumber = nGround, coordinate=0))
    

        for j in range(4):            
            if fixedConstraintsNode0[j] != 0:            
                #fix ANCF coordinates of first node
                mCableCoordinateConstraint0 = mbs.AddMarker(eii.MarkerNodeCoordinate(nodeNumber = nCable0, coordinate=j)) #add marker
                cBoundaryCondition=mbs.AddObject(eii.CoordinateConstraint(markerNumbers=[mGround,mCableCoordinateConstraint0])) #add constraint
                cableCoordinateConstraintList+=[cBoundaryCondition]
            
        for j in range(4):            
            if fixedConstraintsNode1[j] != 0:                 
                # fix right end position coordinates, i.e., add markers and constraints:
                mCableCoordinateConstraint1 = mbs.AddMarker(eii.MarkerNodeCoordinate(nodeNumber = nCableLast, coordinate=j))#add marker
                cBoundaryCondition=mbs.AddObject(eii.CoordinateConstraint(markerNumbers=[mGround,mCableCoordinateConstraint1])) #add constraint  
                cableCoordinateConstraintList+=[cBoundaryCondition]

     
    if setCurvedReferenceConfiguration:
        cableTemplate.referenceCurvature = oldReferenceCurvature        
    
    return [cableNodeList, cableObjectList, loadList, cableNodePositionList, cableCoordinateConstraintList]








#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def CreateReevingCurve(circleList, drawingLinesPerCircle = 64, numberOfANCFnodes=-1, 
                       removeLastLine=False, removeFirstLine=False,
                       radialOffset = 0., closedCurve=False,
                       graphicsElementsPerCircle=64, graphicsNodeSize=0,
                       colorCircles=[0.,0.5,1.,1.], colorLines=[1.,0.5,0.,1.]):
    """CreateReevingCurve for creating the geometry of a reeving system based on circles with radius and left/right side of passing the circles; left/right is seen in the direction passing from one to the next circle

    Args:
        circleList: list containing center position, radius and 'L' (left) or 'R' (right) passing of circle
        radialOffset: additional offset added to circles to account for half height of rope or beam
        closedCurve: if True, the system adds circleList[0] and  circleList[1] at end of list and sets removeLastLine=True and removeFirstLine=False, in order to generate a closed curve according to given circles; furthermore, the number of nodes becomes equal to the number of elements in this case
        drawingLinesPerCircle: number of lines in lineData per one revolution
        numberOfANCFnodes: if not -1, function also generates nodes with equidistant distribution along curve!
        graphicsElementsPerCircle: number of drawing lines generated in graphicsDataLines per circle revolution (larger generates better approximation of circles)
        graphicsNodeSize: if not 0, addes graphics representation of nodes generated; for check if mesh is correct
        removeFirstLine: removes first line generated, which may be unwanted
        removeLastLine: removes last line generated, which may be unwanted
        colorCircles: RGBA color for circles
        colorLines: RGBA color for lines

    Returns:
        return a dictionary with {'ancfPointsSlopes':ancfPointsSlopes, 'elementLengths':elementLengths, 'elementCurvatures':elementCurvatures, 'totalLength':totalLength, 'circleData':circle2D, 'graphicsDataLines':graphicsDataLines, 'graphicsDataCircles':graphicsDataCircles }; 'ancfPointsSlopes' denotes 4-dimensional vector with (x/y) position and (x/y) slope coordinates in a row; 'elementLengths' is the list of curved lengths for elements between nodes (size is 1 smaller than number of nodes), 'elementCurvatures' is the list of scalar curvatures between nodes (according to list of elementLengths), 'totalLength' is the total length of the reeving line, 'circleData' represents the lines and arcs calculated for the reeving system, 'graphicsDataLines' is the graphicsData for the lines and 'graphicsDataCircles' represents the graphicsData for the circles

    Example:
        #list with circle center, radius and side at which rope runs
        circleList = [[[0,0],0.2,'L'],
                      [[0,1],0.2,'L'],
                      [[0.8,0.8],0.4,'L'],
                      [[1,0],0.2,'L'],
                      [[0,0],0.2,'L'],
                      [[0,1],0.2,'L'],
                      ]
        [] = CreateReevingCurve(circleList,
                                removeLastLine=True, #allows closed curve
                                numberOfANCFnodes=50)
    """
    nodesANCFcreated = numberOfANCFnodes
    minP=np.array([ 1e30, 1e30, 1e30])
    maxP=np.array([-1e30,-1e30,-1e30])
    
    circleListExt = copy.deepcopy(circleList)
    
    if closedCurve:
        circleListExt += [circleList[0]]
        circleListExt += [circleList[1]]
        removeLastLine=True 
        removeFirstLine=False
        if nodesANCFcreated!=-1:
            nodesANCFcreated += 1
    
    graphicsDataCircles = [] #optional graphics for circles
    for circle in circleListExt:
        #exudyn.Print(circle)
        pos = [circle[0][0],circle[0][1],0]
        r = circle[1]+radialOffset
        if circle[1] <= 0.:
            raise ValueError('CreateReevingCurve: radius in circleList may not be zero or negative!')

        graphicsDataCircles += [{'type':'Circle', 'color':colorCircles,
                  'position':pos,'radius':r}]
        minP = np.minimum(minP, np.array(pos)-[r,r,0])
        maxP = np.maximum(maxP, np.array(pos)+[r,r,0])
    
    #+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #create list of lines and arcs:
    
    #list of dictionaries for lines and arcs; everything in 2D
    #lines: {'type':'LINE', 'point0':np.array([0,0]), 'point1':np.array([0,0])}
    #circularArcs: {'type':'ARC', 'point0':np.array([0,0]), 'center':np.array([0,0]), 'radius':1, 'startAngle':angle0, 'arcAngle':angle1}
    curve2D = []

    #start points from circle 0:
    circle = circleListExt[0]
    pos0 = np.array([circle[0][0],circle[0][1]])
    r0 = circle[1]+radialOffset
    side0=circle[2]
    p1Last = [] #point from last arc; empty if no arc to continue
    # pos0 = np.array([-1,-0.8])
    # r0 = 0.2
    # side0='L'
    # p1Last = [] #point from last arc; empty if no arc to continue


    totalLength = 0.
    
    for i, circle in enumerate(circleListExt):
        #exudyn.Print(circle)
        if i==0: #first circle is used already
            continue 
    
        pos1 = np.array([circle[0][0],circle[0][1]])
        r1 = circle[1]+radialOffset
        side1 = circle[2]
        if r0 < 0. or r1 < 0.: continue
    
        vv = pos1-pos0
        L = cMath.norm(vv)
        if L==0: 
            raise ValueError('CreateReevingCurve: distance of circles is zero')
        vv0 = (1./L)*vv
        nv0 = np.array([-vv0[1],vv0[0]])
    
        sign0 = 1
        sign1 = 1
        if side0 == 'R':
            sign0 = -1
        if side1 == 'R':
            sign1 = -1
        alpha = asin((sign1*r1 - sign0*r0)/L)
    
        p0 = pos0+sign0*nv0*cos(alpha)*r0+vv0*sin(-sign0*alpha)*r0
        p1 = pos1+sign1*nv0*cos(alpha)*r1+vv0*sin(-sign1*alpha)*r1
        
        # exudyn.Print('circle',i,', alpha=',alpha,', p0=',p0,', p1=',p1)
        # exudyn.Print('  vv0=',vv0,', nv0=', nv0, ', sign0=',sign0, ', sign1=',sign1)
        # exudyn.Print('  r0=',r0,', r1=', r1,', pos0=', pos0,', pos1=', pos1)
    
    
        #add arc from end of last line
        if list(p1Last) != []:
            vr0 = p1Last-pos0
            angle0=atan2(vr0[1],vr0[0])-sign0*0.5*pi
            vr1 = p0-pos0
            angle1=atan2(vr1[1],vr1[0])-sign0*0.5*pi
            arcAngle = (angle1-angle0)
            if arcAngle < 0 and side0=='R':
                arcAngle+=2.*pi
            if arcAngle > 0 and side0=='L':
                arcAngle-=2.*pi
            # exudyn.Print('aa=',arcAngle)
            curve2D+=[{'type':'ARC', 'point0':p1Last, 
                       'radius':r0, 'startAngle':angle0, 'endAngle':angle1, 'arcAngle':arcAngle}]
            totalLength += abs(r0*arcAngle)
    
        #only add this line, if not excluded!
        if not ((removeFirstLine and i==1) or
                (removeLastLine and i==len(circleListExt)-1)):
            segmentLength = cMath.norm(p1-p0)
            if segmentLength == 0.:
                exudyn.diagnostics.Warn('beams.degeneratedCurve', 'CreateReevingCurve: curve seems to be degenerated, check location of circles')
            curve2D += [{'type':'LINE', 'point0':p0, 'point1':p1}]
            totalLength += segmentLength
    
        #for next circle:
        p1Last = copy.deepcopy(p1)
        pos0 = copy.deepcopy(pos1)
        r0 = copy.deepcopy(r1)
        side0 = copy.deepcopy(side1)
    
    #create single line:
    lineData=[]
    
    if nodesANCFcreated > 0 and nodesANCFcreated < 2:
        raise ValueError('CreateReevingCurve: numberOfANCFnodes must be either -1 [deactivated] or > 2 !')

    numberOfElements = nodesANCFcreated-1
    lElem = totalLength/numberOfElements
    ancfPointsSlopes = [] #list of 4D vectors with nodal points+slopes
    elementLengths = [] #curved length for elements stored
    elementCurvatures = [] #curvature of element i, between nodes i and i+1
    
    arcCoord = 0 #remember how far already gone!
    nextArcCoord = 0 #this is the acrCoord with the next node
    tol = 1e-10 #make sure to add last node, which can have some round-off errors
    
    #now create nodes for ANCF elements:
    
    for item in curve2D:
        if item['type']=='LINE':
            p0 = item['point0']
            p1 = item['point1']
            lineData+=list(p0)+[0]
            lineData+=list(p1)+[0]
            L = cMath.norm(p1-p0)
            startCoord = arcCoord  #this is the arcCoordinate of the start of this line/curve
            endCoord = arcCoord+L  #this is the arcCoordinate of the end of this line/curve
            while nextArcCoord <= endCoord*(1.+tol):
                slope = (1/L)*(p1-p0)
                p = p0 + (nextArcCoord-startCoord)*slope
                ancfPointsSlopes+=[list(p)+list(slope)]
                if nextArcCoord != 0:
                    elementLengths += [lElem]
                    elementCurvatures += [0.] #represents straight line!
                nextArcCoord += lElem
            arcCoord = endCoord
        elif item['type']=='ARC':
            startAngle = item['startAngle']
            arcAngle = item['arcAngle']
            p0 = item['point0']
            r = item['radius']
    
            arcSign = 1.
            if arcAngle < 0.:
                arcSign = -1.
    
            # slope vector of first node
            vv0 = np.array([ cMath.cos(startAngle),cMath.sin(startAngle)])
            nv0=   np.array([-cMath.sin(startAngle),cMath.cos(startAngle)])
    
            #center point of circle for creation of arc:
            pCenter = arcSign*r*nv0 + p0

            nARC = int(abs(arcAngle)*graphicsElementsPerCircle/(2*pi))+1
        
            for i in range(nARC):
                phi = (i+1)*arcAngle/float(nARC)
                #new node:
                pArc = pCenter + arcSign*r*cMath.sin(phi)*vv0 - arcSign*r*cMath.cos(phi)*nv0
                lineData+=list(pArc)+[0]
            
            L = abs(r*arcAngle)
            startCoord = arcCoord  #this is the arcCoordinate of the start of this line/curve
            endCoord = arcCoord+L  #this is the arcCoordinate of the end of this line/curve
            while nextArcCoord <= endCoord*(1.+tol):
                phi = (nextArcCoord-startCoord)/L*arcAngle
    
                pArc = pCenter + arcSign*r*cMath.sin(phi)*vv0 - arcSign*r*cMath.cos(phi)*nv0
                vArc = cMath.cos(phi)*vv0 + cMath.sin(phi)*nv0
    
                ancfPointsSlopes+=[list(pArc)+list(vArc)]
                if nextArcCoord != 0:
                    elementLengths += [lElem]
                    curvature = arcSign*1./r #correct sign, whether it is left or right

                    elementCurvatures += [curvature] #r may not be zero!
                nextArcCoord += lElem
            
            arcCoord = endCoord
    
    exudyn.Print('Reeving system total length=', totalLength)
    # exudyn.Print('ANCF nodes=', ancfPointsSlopes)
    
    graphicsDataLines = [{'type':'Line', 'color':colorLines, 
                  'data':lineData} ]

    if graphicsNodeSize!= 0:
        for ps in ancfPointsSlopes:
            graphicsDataLines += [{'type':'Circle', 'color':colorLines,
                  'position':[ps[0],ps[1],0],'radius':graphicsNodeSize}]

    return {'ancfPointsSlopes':ancfPointsSlopes, 'elementLengths':elementLengths, 
            'elementCurvatures':elementCurvatures, 'totalLength':totalLength, 'circleData':curve2D, 
            'lineData':lineData, 'graphicsDataLines':graphicsDataLines, 'graphicsDataCircles':graphicsDataCircles }


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def PointsAndSlopes2ANCFCable2D(mbs, ancfPointsSlopes, elementLengths, cableTemplate, massProportionalLoad=[0,0,0], 
                                fixedConstraintsNode0=[0,0,0,0], fixedConstraintsNode1=[0,0,0,0], firstNodeIsLastNode=True,
                                elementCurvatures=[], graphicsSizeConstraints=-1):
    """Create nodes and ANCFCable2D elements in MainSystem mbs from a given set of nodes, elements lengths and a template for the cable, based on output of function CreateReevingCurve(...); function works similar to GenerateStraightLineANCFCable2D, but for arbitrary geometry (curved elements); optionally add loads and constraints

    Args:
        mbs: the system where ANCF elements and nodes are added
        ancfPointsSlopes: list of position and slopes for nodes, provided as 4D numpy arrays, as returned by CreateReevingCurve(...)
        elementLengths: list of element lengths per element, as returned by CreateReevingCurve(...)
        cableTemplate: a ObjectANCFCable2D object, containing the desired cable properties; cable length and node numbers are set automatically
        massProportionalLoad: a 3D list or np.array, containing the gravity vector to be applied to all elements or zero
        fixedConstraintsNode0: a list of 4 binary values, indicating the coordinate contraints on the first node (x,y-position and x,y-slope)
        fixedConstraintsNode1: a list of 4 binary values, indicating the coordinate contraints on the last node (x,y-position and x,y-slope)
        firstNodeIsLastNode: if True, then the last node is using the node number of the first node and the curve is closed; otherwise, the first and last nodes are different, and the curve is open
        elementCurvatures: optional list of pre-curvatures of elements, used to override the cableTemplate entry 'referenceCurvature'; use 0. for straight lines!
        graphicsSizeConstraints: if set other than -1, it will be used as the size for drawing applied coordinate constraints

    Returns:
        returns a list [cableNodeList, cableObjectList, loadList, cableNodePositionList, cableCoordinateConstraintList]
    """
    cableNodeList=[]
    cableNodePositionList=[]
    cableObjectList=[]
    loadList=[]
    cableCoordinateConstraintList=[]
    
    # add first ANCF node (straight reference configuration):
    nodeNumber0 = mbs.AddNode(eii.Point2DS1(referenceCoordinates=ancfPointsSlopes[0])) 
    cableNodeList+=[nodeNumber0]
    cableNodePositionList+=[ancfPointsSlopes[0][0],ancfPointsSlopes[0][1],0] #3D
    numberOfElements = len(ancfPointsSlopes)-1
    
    # add all other ANCF nodes (straight reference configuration) and attach Gravity marker to them:
    for i in range(numberOfElements): 
        # pointSlope0 = ancfPointsSlopes[i]
        # pointSlope1 = ancfPointsSlopes[i+1]

        cableTemplate.length = elementLengths[i]
        if elementCurvatures != []:
            cableTemplate.referenceCurvature = elementCurvatures[i]
        
        if (i==numberOfElements-1 and firstNodeIsLastNode):
            nodeNumberLast = nodeNumber0
        else:
            nodeNumberLast = mbs.AddNode(eii.Point2DS1(referenceCoordinates=ancfPointsSlopes[i+1]))
        cableNodeList+=[nodeNumberLast]

        cableNodePositionList+=[ancfPointsSlopes[i+1][0],ancfPointsSlopes[i+1][1],0] #3D
       
        
        cableTemplate.nodeNumbers[0:2]=[cableNodeList[i],cableNodeList[i+1]]
            
        oCable=mbs.AddObject(cableTemplate)
        cableObjectList+=[oCable]

        if cMath.norm(massProportionalLoad) != 0:
            mBodyMassLast = mbs.AddMarker(eii.MarkerBodyMass(bodyNumber=oCable))
            lLoadLast=mbs.AddLoad(eii.Gravity(markerNumber=mBodyMassLast,loadVector=massProportionalLoad))
            loadList+=[lLoadLast]
        
    
    if (cMath.norm(list(fixedConstraintsNode0)+list(fixedConstraintsNode1)) ) != 0:
        # ground "node" at 0,0,0:
        nGround = mbs.AddNode(eii.NodePointGround(referenceCoordinates=[0,0,0])) 
        # add marker to ground "node": 
        mGround = mbs.AddMarker(eii.MarkerNodeCoordinate(nodeNumber = nGround, coordinate=0))
    
        if (firstNodeIsLastNode and
            cMath.norm(fixedConstraintsNode1)  != 0):
            raise ValueError('PointsAndSlopes2ANCFCable2D: fixedConstraintsNode1 must be [0,0,0,0] in case t firstNodeIsLastNode==True')

        for j in range(4):            
            if fixedConstraintsNode0[j] != 0:            
                #fix ANCF coordinates of first node
                mCableCoordinateConstraint0 = mbs.AddMarker(eii.MarkerNodeCoordinate(nodeNumber = nodeNumber0, coordinate=j)) #add marker
                cBoundaryCondition=mbs.AddObject(eii.CoordinateConstraint(markerNumbers=[mGround,mCableCoordinateConstraint0],
                                                                      visualization=eii.VCoordinateConstraint(drawSize=graphicsSizeConstraints))) #add constraint
                cableCoordinateConstraintList+=[cBoundaryCondition]
            
        for j in range(4):            
            if fixedConstraintsNode1[j] != 0:                 
                # fix right end position coordinates, i.e., add markers and constraints:
                mCableCoordinateConstraint1 = mbs.AddMarker(eii.MarkerNodeCoordinate(nodeNumber = nodeNumberLast, 
                                                                                 coordinate=j))#add marker
                cBoundaryCondition=mbs.AddObject(eii.CoordinateConstraint(markerNumbers=[mGround,mCableCoordinateConstraint1],
                                                                      visualization=eii.VCoordinateConstraint(drawSize=graphicsSizeConstraints))) #add constraint
                cableCoordinateConstraintList+=[cBoundaryCondition]
            
    
    return [cableNodeList, cableObjectList, loadList, cableNodePositionList, cableCoordinateConstraintList]





#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#sliding joint utilities

def GenerateSlidingJoint(mbs,cableObjectList,markerBodyPositionOfSlidingBody,localMarkerIndexOfStartCable=0,slidingCoordinateStartPosition=0):
    """generate a sliding joint from a list of cables, marker to a sliding body, etc.

    Returns:
        returns the sliding joint object
    """

    cableMarkerList = []#list of Cable2DCoordinates markers
    offsetList = []     #list of offsets counted from first cable element; needed in sliding joint
    offset = 0          #first cable element has offset 0
    
    for item in cableObjectList: #create markers for cable elements
        m = mbs.AddMarker(eii.MarkerBodyCable2DCoordinates(bodyNumber = item))
        cableMarkerList += [m]
        offsetList += [offset]  
        offset += mbs.GetObjectParameter(item,'length')
    
    nodeDataSlidingJoint = mbs.AddNode(eii.NodeGenericData(initialCoordinates=[localMarkerIndexOfStartCable,slidingCoordinateStartPosition],numberOfDataCoordinates=2)) #initial index in cable list
    
    oSlidingJoint = mbs.AddObject(eii.ObjectJointSliding2D(markerNumbers=[markerBodyPositionOfSlidingBody,cableMarkerList[localMarkerIndexOfStartCable]], 
                                                      slidingMarkerNumbers=cableMarkerList, 
                                                      slidingMarkerOffsets=offsetList, 
                                                      nodeNumber=nodeDataSlidingJoint))

    return [oSlidingJoint]





def GenerateAleSlidingJoint(mbs,cableObjectList,markerBodyPositionOfSlidingBody,AleNode,
                            localMarkerIndexOfStartCable=0,AleSlidingOffset=0,
                            activeConnector=True, penaltyStiffness=0):
    """generate an ALE sliding joint from a list of cables, marker to a sliding body, etc.

    Returns:
        returns the sliding joint object
    """
    cableMarkerList = []#list of Cable2DCoordinates markers
    offsetList = []     #list of offsets counted from first cable element; needed in sliding joint
    offset = 0          #first cable element has offset 0
    usePenalty = (penaltyStiffness!=0) #penaltyStiffness=0 ==> no penalty formulation!
    
    for item in cableObjectList: #create markers for cable elements
        m = mbs.AddMarker(eii.MarkerBodyCable2DCoordinates(bodyNumber = item))
        cableMarkerList += [m]
        offsetList += [offset]  
        offset += mbs.GetObjectParameter(item,'length')
    
    nodeDataAleSlidingJoint = mbs.AddNode(eii.NodeGenericData(initialCoordinates=[localMarkerIndexOfStartCable],numberOfDataCoordinates=1)) #initial index in cable list   
    oAleSlidingJoint = mbs.AddObject(eii.ObjectJointALEMoving2D(markerNumbers=[markerBodyPositionOfSlidingBody,cableMarkerList[localMarkerIndexOfStartCable]], 
                                                      slidingMarkerNumbers=cableMarkerList, slidingMarkerOffsets=offsetList,
                                                      nodeNumbers=[nodeDataAleSlidingJoint, AleNode], slidingOffset=AleSlidingOffset,activeConnector=activeConnector,
                                                      usePenaltyFormulation = usePenalty, penaltyStiffness=penaltyStiffness))


    return [oAleSlidingJoint]




