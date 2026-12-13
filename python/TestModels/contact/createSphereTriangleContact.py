#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Test for SphereQuadContact, combining sphere-sphere and sphere-triangle contact
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2025-06-29
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.cMath import sin, cos
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

# import exudyn
# from exudyn.advancedUtilities import RaiseTypeError, IsVector, IsReal, ExpectedType, IsValidObjectIndex, IsValidNodeIndex, \
#                                     IsValidRealInt, IsValidPRealInt, IsValidURealInt, IsIntVector, \
#                                     IsValidBool, IsSquareMatrix, IsNone, IsNotNone, IsInteger
# import exudyn.itemInterface as eii

# #**function: return True, if x is int, np.integer or similar types that can be automatically casted to pybind11
# def IsValidInt(x):
#     if (isinstance(x, int)
#         or isinstance(x, np.integer)
#         ):
#         return True
#     return False

# #internal function, which checks bodyList and bodyOrNodeList and returns appropriate bodyOrNodeList
# def ProcessBodyNodeLists(bodyNumbers, bodyOrNodeList, localPosition0, localPosition1, where, bodyList=[None,None]):
#     if not exudyn.__useExudynFast:
#         if not isinstance(bodyList, list) or len(bodyList) != 2:
#             RaiseTypeError(where=where, argumentName='bodyList', received = bodyList, expectedType = 'list of 2 body numbers')
#         if not isinstance(bodyNumbers, list) or len(bodyNumbers) != 2:
#             RaiseTypeError(where=where, argumentName='bodyNumbers', received = bodyNumbers, expectedType = 'list of 2 body numbers')

#     causingArgName = 'bodyOrNodeList'
#     if IsNotNone(bodyNumbers[0]) or IsNotNone(bodyNumbers[1]):
#         bodyOrNodeList = [bodyNumbers[0],bodyNumbers[1]] #flat copy, but otherwise would lead to change of args (mutable args!)
#         causingArgName = 'bodyNumbers'
#     elif IsNotNone(bodyList[0]) or IsNotNone(bodyList[1]):
#         exu.Print('WARNING: bodyList in MainSystem Create functions is deprecated; use bodyNumbers instead!')
#         bodyOrNodeList = [bodyList[0],bodyList[1]] #flat copy, but otherwise would lead to change of args (mutable args!)
#         causingArgName = 'bodyList'

#     if not exudyn.__useExudynFast:
#         if not isinstance(bodyOrNodeList, list) or len(bodyOrNodeList) != 2:
#             RaiseTypeError(where=where, argumentName='bodyOrNodeList', received = bodyOrNodeList, expectedType = 'list of 2 body or node numbers')
    
#         if not (isinstance(bodyOrNodeList[0], exudyn.ObjectIndex) or (isinstance(bodyOrNodeList[0], exudyn.NodeIndex) and localPosition0==[0.,0.,0.])):
#             RaiseTypeError(where=where, argumentName=''+causingArgName+'[0]', received = bodyOrNodeList[0], 
#                             expectedType = 'expected either ObjectIndex, or NodeIndex AND localPosition0=[0.,0.,0.]')
            
#         if not (isinstance(bodyOrNodeList[1], exudyn.ObjectIndex) or (isinstance(bodyOrNodeList[1], exudyn.NodeIndex) and localPosition1==[0.,0.,0.])):
#             RaiseTypeError(where=where, argumentName=''+causingArgName+'[1]', received = bodyOrNodeList[1], 
#                             expectedType = 'expected either ObjectIndex, or NodeIndex AND localPosition1=[0.,0.,0.]')
    
#     return bodyOrNodeList



# exudyn.MainSystem.CreateSphereQuadContact = MainSystemCreateSphereQuadContact



testIsActive = exu.sys.get('testIsActive', False)
#testIsActive = True

testSolution = 0

SC = exu.SystemContainer()
mbs = SC.AddSystem()

methodList = ['trigs','quad'] #0=trigs, 1=quad
listSolutions = []

for methodNum, method in enumerate(methodList):
    mbs.Reset()

    exu.Print('\n\n***********************************')
    exu.Print('*** Test contact create method: '+method+' ***')
    exu.Print('***********************************\n')

    radius=0.1
    mass = 0.2                              #mass in kg
    contactStiffness = 2e4                  #stiffness of spring-damper in N/m
    contactDamping = 0*5e-4*contactStiffness  #damping constant in N/(m/s)
    dynamicFriction = 0.2
    restitutionCoefficient = 0.75
    impactModel = 2

    isExplicitSolver = False
    tEnd = 0.25     #shortened for the test suite, with the step size unchanged (#2494)
    stepSize = 2e-4 #*10

    g = 9.81
    
    size = 1
    
    
    oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0,0,0],size=2*size,
                                                                       color=graphics.color.lightgrey[0:3]+[graphics.material.indexChrome],
                                                                       alternatingColor=graphics.color.lightgrey2[0:3]+[graphics.material.indexChrome],
                                                                       ), ])
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
    mGround2 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=[0,0,-radius])))
    
    listMasses=[]
    sPosList=[]
    
    ny = 4
    cnt = -1
    for jy in range(ny):
        
        for ix in range(max(1,jy)):
            cnt+=1
            x = (ix-(jy-1)*0.5)*2*radius
            y = -4*radius + jy*radius*np.sqrt(3)
            
            vy = 2*sin(cnt*pi/3)
            vx = 2*cos(cnt*pi/3)

            massFact = 1
            
            #for explicit solver, we need Lie group node:
            nodeType=exu.NodeType.RotationRotationVector if isExplicitSolver else exu.NodeType.RotationEulerParameters

            oMass = mbs.CreateRigidBody(referencePosition=[x,y,radius],
                                        initialVelocity=[vx,vy,0],
                                        initialAngularVelocity=[0,0,0],
                                        nodeType=nodeType,
                                        inertia=InertiaSphere(mass=massFact*mass, radius=radius),
                                        gravity = [0,0,-g],
                                        graphicsDataList=[graphics.Sphere(radius=radius,
                                                                          color=graphics.colorList[cnt][0:3]+[graphics.material.indexDefault], 
                                                                          nTiles=24)],
                                        )
            listMasses.append(oMass)
            mMass = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oMass))

            if False: #object mode
                for oMass2 in listMasses[:-1]:
                    mMass2 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oMass2))
                    nData1 = mbs.AddNode(NodeGenericData(initialCoordinates=[0.1,0,0,0],
                                                        numberOfDataCoordinates=4))
                    oSSC = mbs.AddObject(ObjectContactSphereSphere(markerNumbers=[mMass, mMass2],
                                                                    nodeNumber=nData1,
                                                                    spheresRadii=[radius, radius],
                                                                    contactStiffness = contactStiffness,
                                                                    dynamicFriction=dynamicFriction,
                                                                    impactModel = impactModel,
                                                                    restitutionCoefficient = restitutionCoefficient,
                                                                    visualization=VObjectContactSphereSphere(show=True),
                                                                    ))
            else:
                #create contact between each sphere:
                for oMass2 in listMasses[:-1]:
                    oSSC = mbs.CreateSphereSphereContact(itemNumbers=[oMass, oMass2],
                                                         spheresRadii=[radius, radius],
                                                         contactStiffness = contactStiffness,
                                                         dynamicFriction = dynamicFriction,
                                                         impactModel = impactModel,
                                                         restitutionCoefficient = restitutionCoefficient,
                                                         show=True,
                                                         )

            if method=='trigs': #create 2 triangles
                trianglePoints0 = exu.Vector3DList([[-size,-size,0],[size,-size,0],[-size,size,0]])
                trianglePoints1 = exu.Vector3DList([[size,-size,0],[size,size,0],[-size,size,0]])
                includeEdgesList = [5,3] 
                
                trigList = [trianglePoints0,trianglePoints1]
                for k, trianglePoints in enumerate(trigList):
                    oSSC = mbs.CreateSphereTriangleContact(itemNumbers=[oMass, oGround],
                                                           trianglePoints=trianglePoints,
                                                           includeEdges=includeEdgesList[k],
                                                           sphereRadius=radius,
                                                           contactStiffness = contactStiffness,
                                                           dynamicFriction=dynamicFriction,
                                                           impactModel = impactModel,
                                                           restitutionCoefficient = restitutionCoefficient,
                                                           show = True
                                                           )
            else: #alternative with quads
                quadPoints = exu.Vector3DList([[-size,-size,0],[size,-size,0],[size,size,0],[-size,size,0]])
                oSSC = mbs.CreateSphereQuadContact(itemNumbers=[oMass, oGround],
                                                   quadPoints=quadPoints,
                                                   includeEdges=15, #all edges
                                                   sphereRadius=radius,
                                                   contactStiffness = contactStiffness,
                                                   dynamicFriction=dynamicFriction,
                                                   impactModel = impactModel,
                                                   restitutionCoefficient = restitutionCoefficient,
                                                   show = True
                                                   )
                
    
            sPos=mbs.AddSensor(SensorBody(bodyNumber=oMass, storeInternal=True,
                                          outputVariableType=exu.OutputVariableType.Position))
            sPosList.append(sPos)
    
    #exu.Print(mbs)
    mbs.Assemble()
    
    simulationSettings = exu.SimulationSettings()
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
    simulationSettings.solution.file.writePeriod = 0.005
    simulationSettings.solution.sensors.writePeriod = 0.001  #output interval
    simulationSettings.timeIntegration.numberOfSteps = int(tEnd/stepSize)
    simulationSettings.timeIntegration.endTime = tEnd
    #simulationSettings.timeIntegration.realtime.active = True
    simulationSettings.timeIntegration.newton.absoluteTolerance = 1e-6
    simulationSettings.timeIntegration.newton.relativeTolerance = 1e-6

    simulationSettings.timeIntegration.stepInformation = 3 #remove flag 64 which shows step reduction warnings


    simulationSettings.timeIntegration.newton.useModifiedNewton = True
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    
    simulationSettings.show.statistics = True
    simulationSettings.timeIntegration.verboseMode = 1
    SC.visualizationSettings.view0.scene.drawCoordinateSystem = False
    SC.visualizationSettings.general.showSolverInformation = False
    
    
    if not testIsActive:
        SC.visualizationSettings.openGL.light0.shadow = 0.3
        SC.renderer.Start()              #start graphics visualization
        if methodNum == 0:
            SC.renderer.DoIdleTasks()    #wait for pressing SPACE bar to continue
    
    mbs.SolveDynamic(simulationSettings)
    
    if not testIsActive:
        #SC.renderer.DoIdleTasks()
        SC.renderer.Stop()               #safely close rendering window!
    
        if False:
            mbs.PlotSensor(sPosList, components=[2]*len(sPosList))
        
    #+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    ode2 = mbs.systemData.GetODE2Coordinates()
    listSolutions.append(ode2)
    
    testSolution += cMath.norm(ode2)

diff = listSolutions[0] - listSolutions[1]
exu.Print('solution diff=',cMath.norm(diff))

for i, sol in enumerate(listSolutions):
    exu.Print('solver=',str(methodList[i]),'\nsol=',sol[0:6])

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
exu.Print('solution of createSphereQuadContact=',testSolution) 
exu.sys['testResult'] = testSolution
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

if not testIsActive:
    mbs.SolutionViewer() #the last method



