#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is a submodule of the EXUDYN python robotics library
#
# Details:  The utilities contains functionality for mobile robots 
#           based on the EXUDYN example MecanumWheel RollingDiscPenality
#           specific friction angle of rolling disc is used to model rolls of mecanum wheels
#           
#
# Author:   Martin Sereinig, Peter Manzl (Original implementation) and Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2021-10-01
# Updated:  2023-09-15
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute 
# it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
# Notes:    the kinematics of four-wheeled mecanum platforms (o- and x-configuration); the wheels turn about the
#           platform y-axis
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

# exudyn imports
from exudyn.misc.docmeta import docmeta
import exudyn as exu
from exudyn.itemInterface import *
from exudyn.utilities import *
import exudyn.graphics as graphics
from exudyn.robotics import *

import numpy as np
from exudyn.misc.deprecation import Deprecated #the deprecations of the library (#2807)
import exudyn.cMath as cMath #the math functions of the C++ code, the same bits on every platform (#2962)

def _MatrixTimesVector(matrix, vector):
    """matrix @ vector (or @ a matrix of vectors as its columns) as a sum of the columns times the components, in this
    order: the same bits on every platform, while @ calls the BLAS library, whose kernel depends on the CPU"""
    vector = np.asarray(vector)
    columns = matrix if vector.ndim == 1 else matrix[:, :, None] #the vectors as the columns of a matrix
    result = columns[:, 0]*vector[0]
    for k in range(1, len(vector)):
        result = result + columns[:, k]*vector[k]
    return result

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'MobileRobot2MBS', 'MobileKinematics', 'Generatrix2Polynomial', 'GeneratrixRoll', 'FunDiffPoly',
    'FunDDiffPoly', 'MecanumXYphi2WheelVelocities', 'MecanumWheelVelocity2XYphi',
    ]

def MobileRobot2MBS(mbs, mobileRobot, markerGround, flagGraphicsRollers=True, *args, **kwargs):
    """add items to existing mbs to build up a mobile robot platform,
    there are options that can be passed as args / kwargs, which can contains options as described below.
    The robot platform is built out of rigid bodies where the wheels can be modeled as rolling discs
    (mecanum wheel x/o configuration) or with a detailed mecanum wheel simulation approach

    Args:
        mbs: the multibody system which will be extended
        markerGround: a rigid body marker, at which the robot will be placed (usually ground)
        mobileRobot: a dictionary including all information about the mobile robot platform

    Returns:
        the function returns a dictionary containing nodes, body, object and marker numbers of individual mobile robot parts
        nPlatformList, bPlatformList, oPlatformList, mPlatformList; nodes, bodies, objects and marker of the platform [nPlattform] [bPlattform] [oPlattform]  []
        oAxisList, mAxlesList; objects and marker of the axles  [a1, a2, a3, a4]
        nWheelsList, bWheelsList, oRollingDiscsList, mWheelsList; nodes, bodys, objects and markers of the four wheels [w1, w2, w3, w4]

    Note:
        for coordinate system, see Python function definition
    """
    # platform setup:
    # ^Y
    # |    W3 +---------+ W1
    # |       |         |
    # |       |    +    | car center point
    # |       |         |
    # |    W4 +---------+ W2 
    # |
    # |
    # +-------->X
    # define mobile robot platform, example values taken from the mobile robot Leobot, build from the university of Innsbruck 2019-2021 
    # mobileRobot = { 'gravity':                    [0,0,-9.81],             # gravity in m/s^2
    #                 'platformDimensions':        [0.5, 0.7 , 0.2612-0.0452],       # [width, length, hight]
    #                 'platformMass':               58.6-16.06,                    # platform mass- manipulator mass 
    #                 'platformInitialPose':        HTrotateZ(0)@HTtranslate([0.0,0,(0.0452+(0.2612-0.0452)/2.0)]),  # platform initial pose as HT middle of platform (box representation) 
    #                 'platformInitialOmega':       [0,0,0],  # platform initial rotational velocity around x,y,z axis
    #                 'platformInitialVelocity':    [0,0,0],  # platform initial translational velocity in x,y,z direction
    #                 'platformCOM':                [0.0, 0.0, 0.0],       # center of mass shift to base coordinate system
    #                 'platformBaseCoordinate':     [0.0 ,0.0 ,0.0], # geometric center  in middle of platform                   
    #                 'platformInertia':            InertiaCuboid,     # platform inertia w.r.t. COM!                    
    #                 'platformRepresentation':     'stl',          # 'box' or 'stl' graphical representation of the mobile platform 
    #                 'platformStlFile':            'stl/huellgeometrie.STL',  # path to the used stl file 
    #                 'wheelType':                  0,                      # 0=wheeltype wheel o-config, 1=mecanum wheel x-config, 2=standard wheel  (always in bottom view)
    #                 'friction':                   [0.4, 0.0075, 0.05],    # [dryFriction1, dryFriction2,rollFriction]= [0.4,0.0075,0.05] for LeoBot (Master Thesis Manzl)
    #                 'frictionAngel':              pi/4,                   # friction angle theta=pi/4 for mecanum wheel, theta=0 for standard wheel  
    #                 'wheelBase':                  0.400,                    # distance between center of wheels (wheel axes) between front and back  
    #                 'wheelTrack':                 0.390,                    # distance between center of wheels between left and right 
    #                 'wheelRoh':                   1800,                    # density of wheel in kg/m^3
    #                 'wheelRadius':                0.0762,                   # radius of wheel in m 
    #                 'wheelWidth':                 0.076,                  # width of wheel in m, just for graphics     
    #                 'wheelMass':                  2.406,                    # Mass of one mecanum wheel, leobot measured
    #                 'wheelInertia':               InertiaCylinder,   # inertia for infinitely small ring:
    #                 'wheelNumbers':               4,                       # number of wheels on platform
    #                 'serialRobotMountpoint':      HTtranslate([0.211,0,-0.105]),  # serial robot mount point as HT from platform center coordinate system in middle of platform center
    #                 'debugOffset':                debugOffsetNumber       # number to set the initial position in z, to a new value avoid oscillations
    #                 'flagFlexible':                False                   # if True change RigidBody plate to flexible plate
    #                 }  

    # node, body,marker and object number for platform 
    nPlatformList = []           
    bPlatformList = []           
    mPlatformList = []    
    oPlatformList =[]   

    # node, body, marker number for wheels
    nWheelsList = [] 
    bWheelsList = []
    mWheelsList = []
    oRollingDiscsList = []   
    mAxlesList = []
    oAxlesList =  []
    if 'linearRegularization' not in mobileRobot: 
        mobileRobot['linearRegularization'] = True

    # wheel parameter
    rWheel = mobileRobot['wheelRadius']        
    wWheel = mobileRobot['wheelWidth']        
    p0Wheel = [0,0,rWheel+mobileRobot['debugOffset']    ]      # origin of disc center point at reference, such that initial contact point is at [0,0,0]
    omega0Wheel = [0,0,0]       # initial angular velocity around z-axis
    inertiaWheel = mobileRobot['wheelInertia']
    mobileRobot['wheelRoh'] = mobileRobot['wheelMass'] /  (wWheel*rWheel**2*np.pi) # mass / Volume
    inertiaWheel = InertiaCylinder(density=mobileRobot['wheelRoh']  , length=wWheel, outerRadius=rWheel, axis=0)

    #platform parameters:
    p0Car = HT2translation(mobileRobot['platformInitialPose']) 
    p0Car[2] += mobileRobot['debugOffset'] 
    wCar = mobileRobot['platformDimensions'][0]
    lCar = mobileRobot['platformDimensions'][1]
    hCar = mobileRobot['platformDimensions'][2] 
    mCar = mobileRobot['platformMass']-4*inertiaWheel.mass #
    inertiaPlatform = mobileRobot['platformInertia']
    inertiaPlatform = InertiaCuboid(density=mCar/(lCar*wCar*hCar), sideLengths=[wCar, lCar, hCar])
    inertiaPlatform = inertiaPlatform.Translated(mobileRobot['comShiftPlatform'])
    inertiaPlatform.com  = mobileRobot['platformCOM'] #translate COM

    # to make mobileRobot dictionary global 
    mbs.variables['mobileRobot'] = mobileRobot
    ################
    graphicsPlatformList=[]
    # drawing platform coordinate system 
    graphicsPlatformList += [graphics.Cylinder([0,0,0], [0.5,0,0], 0.001, graphics.color.red)]
    graphicsPlatformList += [graphics.Cylinder([0,0,0], [0,0.5,0], 0.001, graphics.color.green)]
    graphicsPlatformList += [graphics.Cylinder([0,0,0], [0,0,0.2], 0.001, graphics.color.blue)]

    if mobileRobot['platformRepresentation']=='box':
        graphicsPlatformList += [graphics.Brick(centerPoint=[0.0,0.0,0.0],size=[lCar, wCar-1.1*wWheel, hCar], color=graphics.color.steelblue[0:3]+[0.2])]
    if mobileRobot['platformRepresentation'] == 'stl':
        try:
            stlGrafics = graphics.FromSTLfileASCII(mobileRobot['platformStlFile'],color=[1,1,1,1])
            graphicsPlatformList += [stlGrafics]
        except Exception:
            exu.Print('stl not found, maybe wrong directory, use box instead')
            graphicsPlatformList += [graphics.Brick(centerPoint=[0,0,2.0],size=[lCar, wCar-1.1*wWheel, hCar], color=graphics.color.steelblue[0:3]+[0.2])]

    rb = mbs.CreateRigidBody(inertia=inertiaPlatform,
                             referencePosition=p0Car,
                             referenceRotationMatrix=HT2rotationMatrix(mobileRobot['platformInitialPose']),
                             initialAngularVelocity=mobileRobot['platformInitialOmega'],
                             initialVelocity=mobileRobot['platformInitialVelocity'],
                             gravity=mobileRobot['gravity'],
                             graphicsDataList=graphicsPlatformList,
                             returnDict=True)
    [nPlatform, bPlatform] = [rb['nodeNumber'], rb['bodyNumber']]
    
    mbs.SetObjectParameter(bPlatform, 'name', 'Base')
    mbs.SetNodeParameter(nPlatform, 'name', 'BaseCenter')
    nPlatformList += [nPlatform]
    bPlatformList += [bPlatform]
    # marker in center of platform
    mCenterPlatform = mbs.AddMarker(MarkerBodyRigid(name='mCenterPlatform',bodyNumber=bPlatform))   #p0Car     
    mPlatformList += [mCenterPlatform]
    # marker in center of baseplate
    mCenterBase = mbs.AddMarker(MarkerBodyRigid(name='mCenterBase',bodyNumber=bPlatform, localHT=exu.HT(translation=[0,0,-mobileRobot['platformDimensions'][2]/2])))     #VAdd (p0Car)
    mPlatformList += [mCenterBase]
    # generic joint in center of base plate            
    oBasePlateJoint = mbs.AddObject(GenericJoint(markerNumbers=[markerGround, mCenterBase], activeConnector = True, 
                            constrainedAxes=[0,0,0,0,0,0],
                            visualization=VObjectJointGeneric(axesRadius=0.05, axesLength=2.4,color = [0.5,1.,0,0.1])))  
    oPlatformList += [oBasePlateJoint]
    
    # marker on platform for serial robot placement
    # note that the local coordinate system of the base must be in accordance with the DH-parameters, i.e., the z-axis must be the first rotation axis. For correction of the base coordinate system, use rotationMarkerBase
    mRobotArmMounting = mbs.AddMarker(MarkerBodyRigid(name='mRobotArmMounting',bodyNumber=bPlatform, localHT=exu.HT(translation=HT2translation(mobileRobot['serialRobotMountpoint']))))
    mPlatformList += [mRobotArmMounting]
    mRevoluteBody0 = []
    mRevoluteBody1 = []
    # wheel parameter
    param = {'r':  mobileRobot['wheelRadius'], 
            'lRoll': wWheel, 
            'nRolls': 8, 
            'delta': np.pi/4,
            'rRoll': mobileRobot['wheelRadius']*0.25}
    param['dRoll'] = param['r'] - param['rRoll']
    
    if flagGraphicsRollers: 
        Generatrix2Polynomial(param, GeneratrixRoll, tol=1e-8, nTest = 1001)
    rCyl = param['rRoll']
    nCyl = param['nRolls']
    
    ################## build all 4 wheels and add them to main platform body 
    for iWheel in range( mobileRobot['wheelNumbers'] ):
        strWheelNum = str(iWheel)

        # setup friction angle regarding wheelType 0->0configuration, 1->Xconfiguration, 2->standard wheel
        frictionAngle = -mobileRobot['frictionAngle']*pow(-1,(1-mobileRobot['wheelType'])) #45°
        if iWheel == 1 or iWheel == 2: #difference in diagonal
            frictionAngle *= -1
        if mobileRobot['wheelType']==2:
            frictionAngle = 0
        # additional graphics for visualization of rollers on the wheel (JUST FOR DRAWING!):
        graphicsWheel = [graphics.Cylinder(pAxis=[-0.55*wWheel,0,0], vAxis=[1.1*wWheel,0,0], radius=0.34*rWheel, color=graphics.color.lightred)]
        
        if flagGraphicsRollers: 
            contour =  [[-param['lRoll']/2, 0]]  
            x = np.linspace(start = - param['lRoll']/2, stop = param['lRoll']/2, num=21) 
            for i in range(np.size(x)):
                contour+= [[x[i], np.polyval(param['aPoly'], x[i])]]
            contour += [[param['lRoll']/2, 0]] # for a closed contour
            graphRoll = []
                
        # draw cylinders on each wheel
        for i in range(nCyl): 
            iPhi = i/nCyl*2*np.pi
            # drawing as cylinders
            if flagGraphicsRollers: # draw as cylinders
                pAxle = np.array([0,-(param['r']-param['rRoll'])*cMath.sin(iPhi), - (param['r']-param['rRoll'])*cMath.cos(iPhi)])    
                vAxle = RotationMatrixX(-iPhi ) @  RotationMatrixZ(frictionAngle) @ [0.5*param['lRoll'],0,0]
                graphicsWheel += [graphics.SolidOfRevolution(pAxis=pAxle, vAxis=vAxle, contour=contour, color=graphics.color.blue[0:3]+[1],# color=graphics.color.blue[0:3] +[alpha], 
                                                nTiles = 16)]        
            else:
                pAxle = np.array([0,rWheel*cMath.sin(iPhi),-rWheel*cMath.cos(iPhi)])
                vAxle = [0.5*wWheel*cMath.cos(frictionAngle+np.pi/2),0.5*wWheel*cMath.sin(frictionAngle+np.pi/2),0]
                vAxle2 = RotationMatrixX(iPhi)@vAxle
                rColor = graphics.color.grey
                if i >= nCyl/2: rColor = graphics.color.darkgrey
                graphicsWheel += [graphics.Cylinder(pAxis=pAxle-vAxle2, vAxis=2*vAxle2, radius=rCyl, 
                                                color=rColor)]
        # mounting wheels according platform setup
        dx = 0.5 * mobileRobot['wheelBase']
        dy = 0.5 * mobileRobot['wheelTrack']
        if iWheel == 2 or iWheel == 3: dx *= -1
        if iWheel == 1 or iWheel == 3: dy *= -1
        kRolling = mobileRobot['wheelContactStiffness']
        dRolling = mobileRobot['wheelContactDamping']
        v0Wheel = mobileRobot['platformInitialVelocity'] #approx.
        initialRotation = RotationMatrixZ(-pi/2)
        pOff = [dx,dy,0-p0Car[2]]    #[dx,dy,0]
        poseWheel = (np.array(p0Car) + (HT2rotationMatrix(mobileRobot['platformInitialPose'])  @ (np.array(p0Wheel) + pOff)))
        #add a wheel body to the main platform body
        dictWheeln = mbs.CreateRigidBody(referencePosition=poseWheel,  
                                         referenceRotationMatrix=HT2rotationMatrix(mobileRobot['platformInitialPose']) @ initialRotation,  
                                         initialVelocity=v0Wheel,  
                                         initialAngularVelocity=omega0Wheel,  
                                         inertia=inertiaWheel,  
                                         gravity=mobileRobot['gravity'],  
                                         graphicsDataList=graphicsWheel,  
                                         returnDict=True)  
        nWheelsList += [dictWheeln['nodeNumber']]
        bWheelsList += [dictWheeln['bodyNumber']]
        #markers for rigid body:
        mWheel = mbs.AddMarker(MarkerBodyRigid(bodyNumber=dictWheeln['bodyNumber']))
        mWheelsList += [mWheel]
        mAxle = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bPlatform, localHT=exu.HT(translation=np.array(pOff) + [0,0,p0Wheel[2]])))
        mAxlesList += [mAxle]
        jointLink = mbs.CreateRevoluteJoint(itemNumbers=[bPlatform, dictWheeln['bodyNumber']], 
                                            position=pOff[0:2] + [pOff[2] + p0Wheel[2]], 
                                            axis=[0,1,0],
                                            useGlobalFrame=False, 
                                            show=True,
                                            axisRadius=wWheel*0.05, 
                                            axisLength=wWheel*1.2)
        mRevoluteBody0 += [mbs.GetObject(jointLink)['markerNumbers'][0]]
        mRevoluteBody1 += [mbs.GetObject(jointLink)['markerNumbers'][1]]
        oAxlesList +=[jointLink]  
        nGeneric = mbs.AddNode(NodeGenericData(initialCoordinates=[0,0,0], numberOfDataCoordinates=3))
        dataGap = (poseWheel[-1] - mobileRobot['wheelRadius'])
        if dataGap < 0: # initialize contact with the current gap between the wheel and ground
            mbs.SetNodeParameter(nGeneric, 'initialCoordinates', [0,0,dataGap])
        oRolling = mbs.AddObject(ObjectConnectorRollingDiscPenalty(name='wheel'+strWheelNum,markerNumbers=[markerGround, mWheel], nodeNumber = nGeneric,
                                                    discRadius=rWheel, dryFriction=[mobileRobot['friction'][0], mobileRobot['friction'][1]], dryFrictionAngle=frictionAngle,
                                                    viscousFriction = mobileRobot['viscousFrictionWheel'], 
                                                    dryFrictionProportionalZone= mobileRobot['proportionalZone'], 
                                                    rollingViscousFriction=mobileRobot['friction'][2], 
                                                    useLinearProportionalZone=mobileRobot['linearRegularization'], 
                                                    contactStiffness=kRolling, contactDamping=dRolling,
                                                    visualization=VObjectConnectorRollingDiscPenalty(show=False)))
        oRollingDiscsList += [oRolling]
    d = {'nPlatformList': nPlatformList,
        'bPlatformList': bPlatformList,
        'oRollingDiscsList': oRollingDiscsList,
        'oAxlesList': oAxlesList, 
        'oPlatformList':oPlatformList,
        'mPlatformList': mPlatformList,
        'nWheelsList':nWheelsList,
        'bWheelsList':bWheelsList,
        'mWheelsList': mWheelsList,
        'mAxlesList': mAxlesList,
        'mAxlesBodyRot0': mRevoluteBody0, 
        'mAxlesBodyRot1':  mRevoluteBody1
        }
    return d

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#+++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
@docmeta(author='Peter Manzl, Johannes Gerstmayr')
class MobileKinematics:
    """calculate 4 wheel velocities for a mecanum wheel driven platform with given platform velocities

    Note:
        the wheels W1..W4 are at (+ly,+lx), (+ly,-lx), (-ly,+lx), (-ly,-lx) and turn about the platform y-axis, a
        positive wheel velocity drives in +x; o-configuration (wheeltype=0): w = (vx -+ vy -+ (lx+ly)*omega)/R;
        x-configuration (wheeltype=1): the rotation acts only through ly-lx, none for a square platform; a positive
        omega rotates CCW in the x/y plane viewed from top; the same convention as MobileRobot2MBS; for the coordinate
        system, see the Python class definition
    """
# platform setup:
# ^Y
# |    W3 +---------+ W1
# |       |         |
# |       |    +    | car center point
# |       |         |
# |    W4 +---------+ W2 
# |
# |
# +-------->X

    @docmeta(author='Peter Manzl')
    def __init__(self, R, lx, ly, flagAdjusted = False, lcx=0, lcy=0, wheeltype=0): 
        """initialize mobileKinematics class

        Args:
            R: wheel radius
            lx: half the wheel track (distance of the wheels from the x-axis)
            ly: half the wheel base (distance of the wheels from the y-axis)
            flagAdjusted: experimental kinematics adjusted to the center of mass at (lcx, lcy); it ignores wheeltype
            lcx: x-coordinate of the center of mass, for flagAdjusted
            lcy: y-coordinate of the center of mass, for flagAdjusted
            wheeltype: 0=o-configuration, 1=x-configuration
        """
        if wheeltype ==0: cc = 1
        elif wheeltype == 1: cc = -1
        else: raise ValueError('MobileKinematics: wheeltype must be 0 (o-configuration) or 1 (x-configuration), not {}'.format(wheeltype))
        
        if not(flagAdjusted): 
            self.Jacobian = 1/R * np.array([[1, -cc, -lx - cc*ly], 
                                            [1,   cc,   lx + cc*ly], 
                                            [1,   cc,  -lx - cc*ly], 
                                            [1,   -cc,  lx + cc*ly]])
        else:  # todo: add wheeltype to adjusted, this is used to test adjusted kinematics 
            c1 = 1/(4*lx*ly) # m*g/(4*Lx*Ly)
            c2 = ly*lcx
            F1 = ((ly+lcy)*lx + c2) * c1
            F2 = ((ly-lcy)*lx + c2) * c1
            F3 = ((ly+lcy)*lx - c2) * c1
            F4 = ((ly-lcy)*lx - c2) * c1
            self.Jacobian = 1/R * np.array([[1,  -1*F1, -lx - ly + lcx + lcy], 
                                            [1,    1*F2,   lx + ly-lcx + lcy], 
                                            [1,    1*F3,  -lx - ly - lcx + lcy], 
                                            [1,   -1*F4,  lx + ly + lcx + lcy]])
        self.JacobianPInv = np.linalg.pinv(self.Jacobian)
    
    @docmeta(author='Peter Manzl')
    def GetWheelVelocities(self, vDes):
        """calculate wheel velocities from Cartesian velocities

        Args:
            vDes: desired velocity [vx, vy, omega] in the robot's local frame
            vx: platform  translational velocity in local x direction
            vy: platform translational velocity in local y direction
            omega: platform rotational velocity around local z axis

        Returns:
            w: wheel velocities w=[w0,w1,w2,w3]
        """
        if len(vDes) == 3: 
            return _MatrixTimesVector(self.Jacobian, vDes)
        else: 
            if len(vDes[0,:]) > len(vDes[:,0]): vDes = vDes.transpose()
            if len(vDes.shape) != 2: 
                raise Exception('kinematics can not be calculated for given vDes')
            if len(vDes[0,:]) != 3: 
                raise Exception('wrong dimensions for Kinematics equation! ')
            nSteps = len(vDes[:,0])
            w = np.zeros([nSteps, 4]) 
            for i in range(nSteps): 
                w[i,:] = _MatrixTimesVector(self.Jacobian, vDes[i,:])
            return w

    @docmeta(author='Peter Manzl')
    def GetCartesianVelocities(self, w): 
        """calculate Cartesian velocities from wheel velocities

        Args:
            w: wheel velocities w=[w0,w1,w2,w3]

        Returns:
            v: Cartesian velocity [vx, vy, omega] in the robot's local frame
            vx: platform  translational velocity in local x direction
            vy: platform translational velocity in local y direction
            omega: platform rotational velocity around local z axis
        """
        if len(w) == 4: 
            return _MatrixTimesVector(self.JacobianPInv, w)
        else: 
            if len(w[0,:]) > len(w[:,0]): w = w.transpose()
            if len(w.shape) != 2: 
                raise Exception('kinematics can not be calculated for given vDes')
            if len(w[0,:]) != 4: 
                raise Exception('wrong dimensions for Kinematics equation! ')
            nSteps = len(w[:,0])
            v = np.zeros([nSteps, 3]) 
            for i in range(nSteps): 
                v[i,:] = _MatrixTimesVector(self.JacobianPInv, w[i,:])
            return v   

@docmeta(author='Peter Manzl')
def Generatrix2Polynomial(param, GeneratrixFunction, tol=1e-14, nFit=101, nTest = 1001): 
    """create a polynomial describing a generatrix function

    Args:
        param: list containing data (lRoll, aPoly, ...)

    Note:
        create and fit a polynomial of an order high enough to approximate the given GeneratrixFunction
        with a given tolerance. The error is measured as the Chebyshev distance.
    """
    u = np.linspace(-np.pi/4, np.pi/4 , nFit) # calculate error with more! 
    x, y = GeneratrixFunction(u, param)

    # to check error 
    uTest = np.linspace(-np.pi/4, np.pi/4 , nTest)
    xTest, yTest =  GeneratrixFunction(uTest, param)

    iRoll = np.array(x > -param['lRoll']/2) & np.array(x < param['lRoll']/2)
    iRollTest = np.array(xTest > -param['lRoll']/2) & np.array(xTest < param['lRoll']/2)
    try: # add one additional index at start and end of the Roll if it exists. 
        iRoll[np.where(iRoll)[0][[0,-1]] + [-1,1]] = True 
        iRollTest[np.where(iRollTest)[0][[0,-1]] + [-1,1]] = True 
    except IndexError: 
        pass
    x = x[iRoll]
    y = y[iRoll]
    xTest = xTest[iRollTest]
    yTest = yTest[iRollTest]
    coefficients = []
    y_fit = []
    err = []
    order = [] 
    nFits = 10
    #++++++++++++++++++++++++++++++++++++++++++
    #approximate function values y via polynomial given by ** coeffs
    #iterate over polyfit until error of approximation is smaller than tol
    #==>nFits ==> int(maxOrder/2)
    for i in range(nFits): 
        order += [2*i]
        coefficients += [np.polyfit(x, y, order[i], rcond=None, full=False, w=None, cov=False)]
        err     += [yTest - np.polyval(coefficients[i], xTest)]
        
        #break for loop if tolerance reached
        if max(abs(err[i])) < tol:
            ibest = i
            break
    maxErr = np.max(np.abs(err),1)
    if np.min(maxErr) > tol:
        exu.diagnostics.Warn('robotics.polynomialFitInaccurate', 'Generatrix2Polynomial: err fitted polynomial = ' + str(np.min(maxErr))+  ' of Polynomial > tol = ' + str(tol))
        ibest = np.argmin(maxErr)
    param['aPoly'] = coefficients[ibest]
    param['aPoly0'] = coefficients[1] # use for starting point of Newton
    # the roll must be strictly convex: its radius y(x) is then concave, the second derivative negative
    ddy = np.zeros(xTest.size)
    for i in range(xTest.size): 
        ddy[i] = FunDDiffPoly(xTest[i], param['aPoly']) #
    if (max(ddy) >= 0): 
        exu.diagnostics.Warn('robotics.rollNotConvex', 'Generatrix2Polynomial: the roll seems not to be strictly convex: d^2y/dx^2 >= 0 occurs in the fitted generatrix!')
        
    param['dyBoundary'] = [-FunDiffPoly(-param['lRoll']/2, param['aPoly']), -FunDiffPoly(param['lRoll']/2, param['aPoly'])] 
    param['xBoundary'] = [-param['lRoll']/2, param['lRoll']/2]
    return 

@docmeta(author='Peter Manzl')
def GeneratrixRoll(u, param): 
    """generatrix function for a roll of a Mecanum wheel

    Args:
        u: parameter, max. +- pi/2
        param['r']: radius of the associated Mecanum wheel
        param['delta']: angle of the rolls rotation axis to the wheels rotation axis
        param['dRoll']: smallest distance of roll axis to the wheel axis

    Returns:
        x and y values for the function in the local frame. The rotation around the
        local x-yxis creates the surface of the roll.

    Note:
        parametric equation, x,y are the generatrix of the roll in
        its local frame with the axis of rotation x, see [Gfrerrer2008].
    """
    x = param['dRoll']*cMath.cos(param['delta'])**2/cMath.sin(param['delta']) * cMath.tan(u) + param['r'] *cMath.sin(param['delta'])*cMath.sin(u);
    y = np.sqrt(cMath.cos(param['delta'])**2 * cMath.tan(u)**2 + 1) * (param['r']*cMath.cos(u)- param['dRoll']);
    return x, y

@docmeta(author='Peter Manzl')
def FunDiffPoly(x,a): 
    """calculates the derivative of the polynomial $a0*x^n + ... $

    Args:
        x: value at which the polynomial is evaluated
        a: coefficients

    Returns:
        f:

    Note:
        helper function polynomial describing a generatrix function
    """
    f = 0
    k = np.size(a)-1
    for i in range(k): 
        f += (k-i)*x**(k-i-1)*a[i] 
    return f

@docmeta(author='Peter Manzl')
def FunDDiffPoly(x, a): 
    """calculates the second derivative of a polynomial

    Args:
        x: value at which the polynomial is evaluated
        a: coefficients

    Returns:
        f:

    Note:
        helper function polynomial describing a generatrix function
    """
    k = a.size -2  # order of the new polynomial 
    ddf = 0
    for i in range(k):
        ddf += (k-i+1)*(k-i)*(x** (k-i-1)) *a[i]
    return ddf





# old functions, deprecated
################################################################################
@Deprecated('1.11.0', 2029, use='MobileKinematics')
def MecanumXYphi2WheelVelocities(xVel, yVel, angVel, R, Lx, Ly, wheeltype):
    """DEPRECATED: the wheel velocities of a mecanum platform for the velocities [xVel, yVel, angVel]; use MobileKinematics"""
    if wheeltype == 0: # O-configuration
        LxLy2 = (Lx+Ly)/2
        mat = (1/R)*np.array([[1,-1,-LxLy2],
                            [1,+1,+LxLy2],
                            [1,+1,-LxLy2],
                            [1,-1,+LxLy2]])
    elif wheeltype == 1:# X-configuration 
        LxLy2 = (Lx-Ly)/2
        mat = (1/R)*np.array([[-1,-1,-LxLy2],
                            [+1,-1,+LxLy2],
                            [+1,-1,-LxLy2],
                            [-1,-1,+LxLy2]])    
        return mat @ [xVel, yVel, angVel]
    elif wheeltype == 2: # standard wheel
        exu.diagnostics.Warn('robotics.wheelTypeNotImplemented', 'MecanumXYphi2WheelVelocities: standard wheel not implemented yet, this function is only a placeholder!')
        LxLy2 = (Lx+Ly)/2
        mat = (1/R)*np.array([[-1,+1,+LxLy2],
                            [-1,-1,-LxLy2],
                            [-1,-1,+LxLy2],
                            [-1,+1,-LxLy2]])
    return mat @ [xVel, yVel, angVel]

@Deprecated('1.11.0', 2029, use='MobileKinematics')
def MecanumWheelVelocity2XYphi(w, R, Lx, Ly, wheeltype): 
    """DEPRECATED: the platform velocities [xVel, yVel, angVel] of a mecanum platform for the wheel velocities w; use MobileKinematics"""
    c = 0
    LxLy2 = 0
    
    if wheeltype == 0: 
        LxLy2 = (Lx+Ly)/2
        c = 1
    elif wheeltype == 1: 
        LxLy2 = (Lx-Ly)/2
        c = -1
    elif wheeltype == 2: 
        exu.diagnostics.Warn('robotics.wheelTypeNotImplemented', 'MecanumWheelVelocity2XYphi: standard wheel not implemented yet')
    else: 
        exu.diagnostics.Warn('robotics.wheelTypeNotImplemented', 'MecanumWheelVelocity2XYphi: only wheeltypes 0 (O-Configuration) and 1 (X-Configuration) are considered!') 
        return []
    mat = R/(4) * np.array([[1, 1, 1, 1], 
                            [-c, c, c, -c], 
                            [-1/LxLy2, 1/LxLy2, -1/LxLy2, 1/LxLy2]])
    return mat @ w
    
