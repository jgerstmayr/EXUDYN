#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# Exudyn: output variable descriptions shared by several items
#
# Only texts that four or more items use verbatim are named here. Below that threshold a
# constant costs the reader more than the repetition does - naming all 69 repeated texts
# would save 130 lines but force a lookup to read any single description.
#
#           DESCRIPTIONS: read definitions/README.md, section "Writing a
#           description", before writing or changing one - what the text may
#           contain, and how it is checked.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

#used by 15 items
OVDZeroVectorForCompleteness = r"""$[0,0,0]$ (only for completeness)"""

#used by 7 items
OVDCoordinatesTotalNode = 'displacement plus reference coordinates of node'

#used by 6 items
OVDHomogeneousTransformation = r'$[A_{00},\,A_{01},\,A_{02},\,p_0,\,A_{10},\,\ldots,\,0,\,0,\,0,\,1]\cConfig\tp$vector with 16 components of the homogeneous transformation $[\LU{0b}{\Rot}\;\LU{0}{\pv};\;\Null\tp\;1]\cConfig$ (rotation matrix and position, as the output variables RotationMatrix and Position), row by row; the Get...Output functions return it as exu.HT, a sensor stores the 16 values'

OVDRotationMatrixRowMajor = r'$[A_{00},\,A_{01},\,A_{02},\,A_{10},\,\ldots,\,A_{21},\,A_{22}]\cConfig\tp$vector with 9 components of the rotation matrix $\LU{0b}{\Rot}\cConfig$ in row-major format, in any configuration; the rotation matrix transforms local ($b$) to global (0) coordinates'

#used by 5 items
OVDIdentityMatrixForCompleteness = 'identity matrix (only for completeness)'

#used by 5 items
OVDAngularVelocityNode = r'$\LU{0}{\tomega}\cConfig = \LU{0}{[\omega_0,\,\omega_1,\,\omega_2]}\cConfig\tp$global 3D angular velocity vector of node'

#used by 5 items
OVDAngularVelocityLocalNode = r'$\LU{b}{\tomega}\cConfig = \LU{b}{[\omega_0,\,\omega_1,\,\omega_2]}\cConfig\tp$local (body-fixed)  3D angular velocity vector of node'

#used by 5 items
OVDPositionMarker0 = r'$\LU{0}{\pv}_{m0}$current global position of position marker $m0$'

#used by 5 items
OVDVelocityMarker0 = r'$\LU{0}{\vv}_{m0}$current global velocity of position marker $m0$'

#used by 4 items
OVDAccelerationNode = r'$\LU{0}{\av}\cConfig = [\ddot q_0,\,\ddot q_1,\,\ddot q_2]\cConfig\tp$global 3D acceleration vector of node'

#used by 4 items
OVDCoordinatesTotalNodeRotation = 'displacement/rotation coordinates of node including reference configuration'

#used by 4 items
OVDAngularVelocityBody = r'$\LU{0}{\tomega}\cConfig$global 3D angular velocity vector of body'

#used by 4 items
OVDAngularVelocityLocalBody = r'$\LU{b}{\tomega}\cConfig$local (body-fixed) 3D angular velocity vector of body'

#used by 4 items
OVDVelocityCoordinatesODE2 = r'all ABRV:ODE2 velocity coordinates'

#used by 4 items
OVDGeneralizedForces = 'generalized forces for all coordinates (residual of all forces except mass*accleration; corresponds to ComputeODE2LHS)'

#used by 4 items
OVDHomogeneousTransformationJoint = r'$\LU{0}{\Hm}_{J0}$the joint frame $J0$ as homogeneous transformation: its rotation matrix and the position of marker $m0$, as 4x4 matrix $[\LU{0}{\Rot}_{J0}\;\LU{0}{\pv}_{m0};\;\Null\tp\;1]$; the Get...Output functions return it as exu.HT, a sensor stores its 16 values row by row'

#used by 5 items
OVDHomogeneousTransformationLocalJoint = r'$\LU{J0}{\Hm}_{J1} = \LU{0}{\Hm}_{J0}^{-1}\,\LU{0}{\Hm}_{J1}$the joint frame $J1$ relative to the joint frame $J0$: the relative rotation matrix $\LU{0}{\Rot}_{J0}\tp\LU{0}{\Rot}_{J1}$ and the relative position $\LU{0}{\Rot}_{J0}\tp(\LU{0}{\pv}_{m1}-\LU{0}{\pv}_{m0})$; for a joint the identity up to its free axes and its drift; returned and stored as HomogeneousTransformation'

#used by 4 items
OVDVelocityLocalJoint = r'$\LU{J0}{\Delta\vv}$relative translational velocity in local joint0 coordinates'
