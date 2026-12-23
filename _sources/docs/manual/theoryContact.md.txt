(seccontacttheory)=
# Modeling of contact in Exudyn

The `GeneralContact` module, see {ref}`sec-generalcontact`, provides a simple, efficient and versatile interface to a general contact module. The motivation for this module is based on the need for simple contact modeling in robotics, but also for the efficient modeling of beam-cylinder or beam-beam contact. `GeneralContact` does not provide contact between deformable meshes; the contact items on curves and surfaces do, see {ref}`sec-theory-curves` and {ref}`sec-theory-surfaces`.

`GeneralContact` uses a linear contact law with linear damping; a nonlinear law, Hertzian with `contactStiffnessExponent` = 1.5, and impact models with a restitution coefficient are available with the contact items between primitive shapes, see {ref}`sec-contact-primitives`. Furthermore, read the notes in `GeneralContact` carefully, how stiffness and damping is realized -- e.g., stiffness may be a serial spring against the other object, while damping is implemented as parallel damper.

(fig-available-contact)=
```{figure} /docs/figures/contactAvailable.*
:width: 650

Contact: possible coupling of geometrical objects in Exudyn.
```

The implemented and possible couplings of contact objects are:

- simulate spherical particles; in 2D, spheres are represented as circles
- simulate clustered spherical [circular] particles which consist of rigid bodies made of a cluster of spheres; several contact spheres are attached to one rigid body by using rigid body markers; in 2D, spheres are represented as circles
- simulate the contact of spheres with triangular meshes, e.g., in order to provide some limitations of the range of motion for your objects
- simulate the contact between arbitrarily shaped rigid bodies
- simulate the contact between rolls (spheres) and ANCF cable elements; to enable cable-cable contact, spheres must be attached and distributed along the cable elements

In all use cases, explicit integrators are much faster and they are recommended, as long as your problem allows to do so.

## Contact of meshed rigid bodies

The contact between arbitrarily shaped rigid bodies is more involved and needs further explanations (which more or less also applies to the contact of spheres with triangular meshes). The geometry is approximated by a mesh consisting of flat triangles, which are attached to a rigid body (marker). The triangles obtain a contact stiffness against spheres. There are special cases, depending if the sphere gets in contact with the triangle plane or with the triangle edge. Having contact with edges, usually involves several triangles at the same time (specifically at vertices), which leads to higher contact stiffness as compared to a planar contact. Nevertheless, for flat planes, contact computation takes care, that contact stiffness is constant in the whole plane, independently of the number of involved triangles.
In order to realize contact between meshed rigid bodies, both body-attached meshes are added via the `GeneralContact` function

- `AddTrianglesRigidBodyBased(...)`

In addition, all mesh vertices are added as spheres with markers using

- `AddSphereWithMarker(...)`

However, as we need a certain finite radius of the spheres, the mesh must be shrunk for this purpose (and it needs to have according thickness). Shrinking of the (consistent) triangular mesh can be done by the utility function of `exudyn.graphicsDataUtilities`

- ` ShrinkMeshNormalToSurface(...)`;
- in order to reduce artifacts at object edges, it is recommended to refine the mesh, using the utility function `RefineMesh(...)`

According examples can be found in test models, but there will be a more convenient function for contact of meshes attached to rigid bodies in the future.

All contacts can be created in a `GeneralContact` object -- which is not a regular object in mbs -- created by

- `gContact = mbs.AddGeneralContact()`

Note that one can create several, independent contact objects.
Hereafter, spheres, triangles, ... are added with appropriate functions, see {ref}`sec-generalcontact`.
Note that triangles need to be correctly numbered (see correct normals in {numref}`fig-trianglenormals`),
which defines inside/outside of a triangluar mesh.

## Regularized friction

Within a regularized friction law, similar to a well known law attributed to Haff-Werner, the friction force $\fv_f$ is computed from static (dry) friction coefficient $\mu_s$ and the friction regularization velocity (global regularization coefficient stored in `GeneralContact.frictionProportionalZone`) $v_{\mu,reg}$

$$
\begin{aligned}
  v_t &= |\LU{0}{\vv_t}|, \\
  \fv_f(v_t, |f_c|, \mu_s, v_{\mu,reg}, v_t, \LU{0}{\vv_t} ) &=
  \begin{cases}
    \frac{\mu_s \cdot |f_c|}{v_{\mu,reg}}\LU{0}{\vv_t}, \quad \mathrm{if} \quad v_t < v_{\mu,reg} \\
    \mu_s \cdot |f_c| \frac{\LU{0}{\vv_t}}{v_t} , \quad \mathrm{else}
  \end{cases}
\end{aligned}
$$ (eq-generalcontactregularizedfriction)

**Note** that the following equations represent the computed contact relations in high detail, but minor cases and flags, such as the `intraSpheresContact` are not described here, but must be carefully considered in the description of `GeneralContact`, see {ref}`sec-generalcontact`.

(seccontactspheresphere)=
## Sphere-sphere contact: equations

The contact model between two spheres follows a penalty formulation, using a spring and optional damper to model the contact.
Currently, only linear springs are utilized, however, the user is free to modify the equations in the code to model any nonlinear case as well.
The equations for sphere-sphere contact in contact normal direction are very similar to the `ObjectConnectorSpringDamper`, see {ref}`sec-item-objectconnectorspringdamper`.
Every sphere is attached to a position-based marker (which can be attached itself to position nodes, rigid body nodes, point masses, rigid bodies as well as flexible bodies, with explicit and implicit solvers). A sphere on a marker without orientation does not rotate; with friction, `Assemble` warns about it.
In C++, the sphere attached to marker 0 is denoted as `sphereI` and
the sphere attached to marker 1 is denoted as `sphereJ`.
Input parameters for this contact model are

| intermediate variables | symbol | description |
|---|---|---|
| sphere $i$ radius | $r_i$ | radius of sphere $i$, attached to marker 0 |
| sphere $j$ radius | $r_j$ | radius of sphere $j$, attached to marker 1 |
| sphere $i$ contact stiffness | $k_i$ | N/m |
| sphere $j$ contact stiffness | $k_j$ | N/m |
| sphere $i$ contact damping | $d_i$ | N/m |
| sphere $j$ contact damping | $d_j$ | N/m |
| friction pairing coefficient | $\mu_{ij}$ | the friction coefficient stored in the the friction pairings matrix, resulting from the friction indices of spheres $i$ and $j$ |

Marker positions and velocities are given by the relations:

| intermediate variables | symbol | description |
|---|---|---|
| sphere $i$ position | $\LU{0}{\pv}_{m0}$ | current global position which is provided by marker m0 |
| sphere $j$ position | $\LU{0}{\pv}_{m1}$ | current global position which is provided by marker m1 |
| marker m0 position Jacobian | $\LU{0}{\Jm_{pos,m0}}$ | with interpretation as variation of the position $\delta \LU{0}{\pv}_{m0} = \LU{0}{\Jm_{pos,m0}} \delta \qv_{m0}$; assuming that $\qv_{m0}$ represents the generalized coordinates of marker $m0$ |
| marker m1 position Jacobian | $\LU{0}{\Jm_{pos,m1}}$ | with interpretation as variation of the position $\delta \LU{0}{\pv}_{m1} = \LU{0}{\Jm_{pos,m1}} \delta \qv_{m1}$; assuming that $\qv_{m0}$ represents the generalized coordinates of marker $m0$ |
| sphere $i$ velocity | $\LU{0}{\vv}_{i}$ | current global velocity which is provided by marker m0 |
| sphere $j$ velocity | $\LU{0}{\vv}_{j}$ |  |
| relative position | $\LU{0}{\nv}$ | $\LU{0}{\pv}_{j} - \LU{0}{\pv}_{i}$ |
| Distance$^*$ | $L = \vert\LU{0}{\nv}\vert$ |  |
| unit vector$^*$ | $\LU{0}{\nv_0} = \frac{1}{L} \LU{0}{\nv}$ | vector in contact normal direction |
| gap$^*$ | $g = L - (r_i + r_j)$ |  |
| penetration$^*$ | $p  = -g = r_i + r_j - L$ |  |

In case of rigid bodies and non-zero friction, we also compute angular velocities and orientation,

| intermediate variables: rigid bodies and friction | symbol | description |
|---|---|---|
| sphere $i$ angular velocity | $\LU{m0}{\tomega}_{i}$ | current local angular velocity provided by marker $m0$ |
| marker $m0$ orientation | $\LU{0,m0}{\Am}$ | transformation from marker m0 (body-fixed) to global coordinates |
| sphere $j$ angular velocity | $\LU{m1}{\tomega}_{j}$ | current local angular velocity provided by marker $m1$ |
| marker $m1$ orientation | $\LU{0,m1}{\Am}$ | transformation from marker m0 (body-fixed) to global coordinates |
| marker $m0$ rotation Jacobian | $\LU{0}{\Jm_{rot,m0}}$ | with interpretation as derivative of the global angular velocity $\LU{0}{\tomega}_{m0} = \LU{0}{\Jm_{rot,m0}} \dot \qv_{m0}$; assuming that $\dot \qv_{m0}$ represents the generalized velocities of marker $m0$ |
| marker $m1$ rotation Jacobian | $\LU{0}{\Jm_{rot,m1}}$ | with interpretation as derivative of the global angular velocity $\LU{0}{\tomega}_{m1} = \LU{0}{\Jm_{rot,m1}} \dot \qv_{m1}$; assuming that $\dot \qv_{m1}$ represents the generalized velocities of marker $m1$ |

 Contact between spheres with global index $g_i$ and another sphere with global index $g_j$ is active, if

- Bounding box of sphere $g_j$ intersects with a box in the searchtree which also intersects with bounding box of sphere $g_i$ AND
- if Bounding box of sphere $g_j$ intersects with bounding box of sphere $g_i$ AND
- if the condition $L^2 < \left(r_i + r_j\right)^2$ holds OR if $g_j$ belongs to the active set of $g_i$ (computed in PostNewtonStep).

Note that quantities $^*$ are only computed if contact is active.

### Contact relations for sphere $g_i$ (marker $m0$) and sphere $g_j$ (marker $m1$)

 If contact is active, we compute the global position of the contact point (considering also penetration, a more consistent contact point would be $\LU{0}{\pv_{c}^*} = \LU{0}{\pv_{m0}} + (r_i - \frac{p}{2}) \cdot \nv_0$, subtracting the half penetration.), (note that we have to consider the penetration when computing the contact points, attributing penetration equally to both sides; we introduce therefore the modified radii $r_i^* = r_i-\frac{p}{2}$ and $r_j^* = r_j-\frac{p}{2}$.)

$$
  \LU{0}{\pv_{c}} = \LU{0}{\pv_{m0}} + r_i^* \cdot \nv_0 \, ,
$$

(fig-contact-spheres)=
```{figure} /docs/figures/generalContactSpheres.*
:width: 400

Geometrical relations for contact of two spheres $i$ and $j$ with according markers $m0$ and $m1$.
```

the velocities of the spheres at the contact point (In case of no friction, the angular velocities are not included in these relations),

$$
\begin{aligned}
  \LU{0}{\vv_{c,i}} &= \LU{0}{\vv_i} + \left( \LU{0,m0}{\Am} \LU{m0}{\tomega}_{i} \right) \times
               \left( \LU{0}{\pv_c} - \LU{0}{\pv_i} \right)
              = \LU{0}{\vv_i} + r_i^* \cdot \left( \LU{0,m0}{\Am} \LU{m0}{\tomega}_{i} \right) \times \LU{0}{\nv_0}, \\
  \LU{0}{\vv_{c,j}} &= \LU{0}{\vv_j} + \left( \LU{0,m1}{\Am} \LU{m1}{\tomega}_{j} \right) \times
               \left( \LU{0}{\pv_c} - \LU{0}{\pv_j} \right)
              = \LU{0}{\vv_j} - r_j^* \cdot \left( \LU{0,m1}{\Am} \LU{m1}{\tomega}_{j} \right) \times \LU{0}{\nv_0},
\end{aligned}
$$

the velocity in contact normal direction, which can be computed from sphere's center points,

$$
  v_n = \LU{0}{\nv_0\tp} \left( \LU{0}{\vv_j} - \LU{0}{\vv_i} \right)
      = \LU{0}{\nv_0\tp} \left( \LU{0}{\vv_{c,j}} - \LU{0}{\vv_{c,i}} \right)
  \, ,
$$

the velocity in tangential direction, considering the tangential velocities,

$$
\begin{aligned}
  \LU{0}{\vv_t} &= \LU{0}{\vv_{c,j}} - \LU{0}{\vv_{c,i}} - v_n \cdot \LU{0}{\nv_0}
  = \left( \Im - \LU{0}{\nv_0} \otimes \LU{0}{\nv_0}\right) \left(\LU{0}{\vv_{c,j}} - \LU{0}{\vv_{c,i}} \right), \\
  &= \left( \Im - \LU{0}{\nv_0} \otimes \LU{0}{\nv_0}\right)
  \left( \LU{0}{\vv_j} + r_j^* \cdot \LU{0}{\tilde \nv_0} \LU{0,m1}{\Am} \LU{m1}{\tomega}_{j}
        -\LU{0}{\vv_i} + r_i^* \cdot \LU{0}{\tilde \nv_0} \LU{0,m0}{\Am} \LU{m0}{\tomega}_{i} \right) \\
  &= \left( \Im - \LU{0}{\nv_0} \otimes \LU{0}{\nv_0}\right)
  \left( \LU{0}{\vv_j} + r_j^* \cdot \LU{0}{\tilde \nv_0} \LU{0}{\tomega}_{j}
        -\LU{0}{\vv_i} + r_i^* \cdot \LU{0}{\tilde \nv_0} \LU{0}{\tomega}_{i} \right)
  \, ,
\end{aligned}
$$

the effective contact stiffness coefficient based on the stiffness $k_i$ of sphere $i$ and stiffness $k_j$ of sphere $j$,

$$
  k_c = \frac{k_i \cdot k_j}{k_i + k_j} \, ,
$$

and the effective contact damping coefficient (Note that this simplicial damping law is used according to the idea of parallel dampers, because serial dampers would not allow to adjust damping for different particles) based on the damping $k_i$ of sphere $i$ and damping $k_j$ of sphere $j$

$$
  d_c = d_i + d_j \, .
$$

The contact force (negative contact pressure) is computed from gap $g$ and normal velocity $v_n$,

$$
  f_c = k_c \cdot g + d_c \cdot v_n \, ,
$$

and the total vectorial contact force is computed with the help of {eq}`eq-generalcontactregularizedfriction`, defining the friction force $\fv_f(v_t, |f_c|, \mu_s, v_{\mu,reg}, v_t, \LU{0}{\vv_t} )$,

$$
  \LU{0}{\fv_c} = f_c \cdot \nv_0 + \fv_f
  \, .
$$

The torque due to friction for sphere $i$ and sphere $j$ results into (note that both signs are the same and that $\LU{0}{\fv_f}$ could be replaced by $\fv_c$)

$$
  \LU{0}{\ttau_{f,i}} = (-r_i^* \cdot \nv_0) \times \LU{0}{\fv_f}, \quad
  \LU{0}{\ttau_{f,j}} = (-r_j^* \cdot \nv_0) \times \LU{0}{\fv_f}
  \, .
$$

### Generalized forces due to contact

Based on the contact pressure and the friction forces, forces and torques are applied via the markers' Jacobians, resulting in generalized forces to whatever the marker is attached to.

The generalized forces to the marker $m0$ and $m1$ (sphere $i$ and $j$) are computed as

$$
\begin{aligned}
  \fv_{m0,LHS} = -\LU{0}{\Jm_{pos,m0}\tp} \LU{0}{\fv_c} +
                 \LU{0}{\Jm_{rot,m0}\tp} \LU{0}{\ttau_{f,i}}, \\
  \fv_{m1,LHS} = \LU{0}{\Jm_{pos,m1}\tp} \LU{0}{\fv_c} +
                 \LU{0}{\Jm_{rot,m1}\tp} \LU{0}{\ttau_{f,j}} \, .
\end{aligned}
$$

### Jacobi matrix for sphere $g_i$ and sphere $g_j$

For implicit time integration, the (contact) Jacobian (Here, we only consider the local Jacobian related to the coordinates underlying the two markers $m0$ and $m1$; in the implementation, the parts of the Jacobian are added to the sparse system) represents the derivative of the generalized forces

$$
  \fv_{LHS} = \vp{\fv_{m0,LHS}}{\fv_{m1,LHS}}
$$

with respect to the generalized coordinates affected by the two markers,

$$
  \qv = \vp{\qv_{m0}}{\qv_{m1}} \, .
$$

The Jacobian thus reads (**NOTE** that only terms marked in **green** are currently fully implemented and terms in **blue** are approximated, while other terms are neglected)

$$
  \termA{ \Jm_{c}  = \frac{\partial \fv_{LHS}}{\partial \qv}
           = \mp{\frac{\partial \fv_{m0,LHS}}{\partial \qv_{m0}}}{\frac{\partial \fv_{m0,LHS}}{\partial \qv_{m1}}}
                {\frac{\partial \fv_{m1,LHS}}{\partial \qv_{m0}}}{\frac{\partial \fv_{m1,LHS}}{\partial \qv_{m1}}} }
  \, ,
$$

The single terms may be expressed as

$$
\begin{aligned}
  \termA{\frac{\partial \fv_{m0,LHS}}{\partial \qv_{m0,1}} }
  &= -\frac{\partial \LU{0}{\Jm_{pos,m0}\tp}}{\partial \qv_{m0,1}} \LU{0}{\fv_c}
     \termC{-\LU{0}{\Jm_{pos,m0}\tp}} \termA{\frac{\partial \LU{0}{\fv_c}}{\partial \qv_{m0,1}}} \\
  &\quad +\frac{\partial \LU{0}{\Jm_{rot,m0}\tp}}{\partial \qv_{m0,1}} \LU{0}{\ttau_{f,i}}
     +\termC{\LU{0}{\Jm_{rot,m0}\tp}} \termA{\frac{\partial \LU{0}{\ttau_{f,i}}}{\partial \qv_{m0,1}}}
  \, ,
\end{aligned}
$$

and similar for $m_1$.
In order to simplify implementation (avoiding arrays with 3 indices) and improve computational efficiency,
derivatives of Jacobians are realized as

$$
  \frac{\partial \LU{0}{\Jm_{pos,m0}\tp}}{\partial \qv_{m0}} \LU{0}{\fv_c} =
  \frac{\partial \LU{0}{\Jm_{pos,m0}\tp} \LU{0}{\bar \fv_c}}{\partial \qv_{m0}}
  \, ,
$$

in which $\LU{0}{\bar \fv_c} = \LU{0}{\fv_c}$, but assumed to be a constant and not depending on $\qv$ in the computation of derivatives.
Note that derivatives for position Jacobians, e.g., $\frac{\partial \LU{0}{\Jm_{pos,m0}\tp} \LU{0}{\bar \fv_c}}{\partial \qv_{m0}}$ or rotation
Jacobians are provided by the markers.

For the jacobians, we need to compute the derivatives of the following terms (terms that are implemented are marked in green; black terms are not implemented or unused) (to keep derivations short, we use $\LU{0}{\Jm_{pos}}$, which represents $-\LU{0}{\Jm_{pos,m0}}$ in case of
$\frac{\partial }{\partial \qv_{m0}}$ and $\LU{0}{\Jm_{pos,m1}}$ in case of $\frac{\partial }{\partial \qv_{m1}}$):

- $L = \left(\LU{0}{\nv}\!\tp\LU{0}{\nv}\right)^\frac{1}{2}$:

$$
    \termC{\diffmOI{L} =
    \diffmOI{\left(\LU{0}{\nv}\!\tp\LU{0}{\nv}\right)^\frac{1}{2} } =
    \frac{1}{L}\left(\LU{0}{\nv}\!\tp \diffmOI{\LU{0}{\nv}} \right) =
    \frac{1}{L}\left(\LU{0}{\nv}\!\tp \LU{0}{\Jm_{pos}} \right) =
    \left(\LU{0}{\nv_0}\!\tp \LU{0}{\Jm_{pos}} \right) }
$$

- $L^{-1} = \left(\LU{0}{\nv}\!\tp\LU{0}{\nv}\right)^{-\frac{1}{2}}$:

$$
    \termC{\diffmOI{L^{-1}} =
    \diffmOI{\left(\LU{0}{\nv}\!\tp\LU{0}{\nv}\right)^{-\frac{1}{2}} } =
    -\frac{1}{ L^3}\left(\LU{0}{\nv}\!\tp \diffmOI{\LU{0}{\nv}} \right) =
    -\frac{1}{ L^2}\left(\LU{0}{\nv_0}\!\tp \LU{0}{\Jm_{pos}} \right) }
$$

- $\LU{0}{\nv} = \LU{0}{\pv}_{j} - \LU{0}{\pv}_{i}$:

$$
    \termC{\diffmOI{\LU{0}{\nv}} = \LU{0}{\Jm_{pos}} }
$$

- $\LU{0}{\nv_0} = \frac{1}{L} \LU{0}{\nv}$: (NOTE: dyadic product $\otimes$)

$$
    \termC{\diffmOI{\LU{0}{\nv_0}} =
        -\frac{1}{L^3}\left(\LU{0}{\nv}\otimes \LU{0}{\nv} \right) \LU{0}{\Jm_{pos}}
        +\frac{1}{L} \LU{0}{\Jm_{pos}}
        =
        \frac{1}{L}\left(\Im - \LU{0}{\nv_0}\otimes \LU{0}{\nv_0} \right) \LU{0}{\Jm_{pos}}
        }
$$

- $g = L - r_i + r_j$:

$$
    \termC{\diffmOI{g} = \LU{0}{\nv_0}\!\tp \LU{0}{\Jm_{pos}} }
$$

- $v_n = \left( \LU{0}{\vv}_j - \LU{0}{\vv}_i \right)\tp \LU{0}{\nv_0}$ (**NOTE**: only valid in case that markers are attached to node or body reference point!!!):

$$
    \termC{\diffmOI{v_n} =
    \left( \LU{0}{\vv}_j - \LU{0}{\vv}_i \right)\tp \left(
     \frac{1}{L}\left(\Im - \LU{0}{\nv_0}\otimes \LU{0}{\nv_0} \right) \LU{0}{\Jm_{pos}}
       \right)  }
$$



$$
    \termC{
    \diffmOIt{v_n} = \LU{0}{\nv_0\tp} \LU{0}{\Jm_{pos}} }
$$

- $f_c = k_c \cdot g + d_c \cdot v_n$:

$$
\begin{aligned}
    \termA{\diffmOI{f_c} } &=
    \termC{k_c \diffmOI{g} + d_c \diffmOI{v_n} } \\
    &= \termC{k_c \cdot \LU{0}{\nv_0}\!\tp \LU{0}{\Jm_{pos}} + d_c \cdot \left( \LU{0}{\vv}_j - \LU{0}{\vv}_i \right)\tp
     \frac{1}{L}\left(\Im - \LU{0}{\nv_0}\otimes \LU{0}{\nv_0} \right) \LU{0}{\Jm_{pos}} }
\end{aligned}
$$



$$
    \diffmOIt{f_c} =
     \termC{d_c \diffmOIt{v_n} =  d_c \LU{0}{\nv_0\tp} \LU{0}{\Jm_{pos}} }
$$

- $\LU{0}{\vv_t} = \LU{0}{\vv_{c,j}} - \LU{0}{\vv_{c,i}} - v_n \cdot \LU{0}{\nv_0}=
\left( \Im - \LU{0}{\nv_0} \otimes \LU{0}{\nv_0}\right) \left( \LU{0}{\vv_j} -\LU{0}{\vv_i} \right) +
        r_j^* \cdot \LU{0}{\tilde \nv_0} \LU{0}{\tomega}_{j} +
        r_i^* \cdot \LU{0}{\tilde \nv_0} \LU{0}{\tomega}_{i}$:

$$
\begin{aligned}
    \diffmOI{\LU{0}{\vv_t}} &=
    -\LU{0}{\nv_0} \otimes \left( \LU{0}{\vv}_j - \LU{0}{\vv}_i \right)\tp \frac{1}{L}\left(\Im - \LU{0}{\nv_0}\otimes \LU{0}{\nv_0} \right) \LU{0}{\Jm_{pos}}
    -v_n \frac{1}{L}\left(\Im - \LU{0}{\nv_0}\otimes \LU{0}{\nv_0} \right) \LU{0}{\Jm_{pos}} \\
    &\quad + r_{i,j} \cdot \left( -\frac{1}{L}\LU{0}{\tilde \tomega}_{i,j}\left(\Im - \LU{0}{\nv_0}\otimes \LU{0}{\nv_0} \right) \LU{0}{\Jm_{pos}}
      + \LU{0}{\tilde \nv_0} \diffmOI{\LU{0}{\tomega}_{i,j}} \right)
\end{aligned}
$$

- velocity coordinate derivatives for $\LU{0}{\vv_t}$:

$$
\begin{aligned}
    \termC{\frac{\partial \LU{0}{\vv_t}}{\partial \dot \qv_{m0}} } &= \termC{
    \left( \Im - \LU{0}{\nv_0} \otimes \LU{0}{\nv_0}\right) \left(-\LU{0}{\Jm_{pos,m0}} \right)
    + r_i^* \cdot \LU{0}{\tilde \nv_0} \LU{0}{\Jm_{rot,m0}}
    } \, ,
    \\
    \termC{\frac{\partial \LU{0}{\vv_t}}{\partial \dot \qv_{m1}} } &= \termC{
    \left( \Im - \LU{0}{\nv_0} \otimes \LU{0}{\nv_0}\right) \left(\LU{0}{\Jm_{pos,m1}} \right)
    + r_j^* \cdot \LU{0}{\tilde \nv_0} \LU{0}{\Jm_{rot,m1}} }
\end{aligned}
$$

The contact force reads (note that because $f_c$ is always negative, the sign of regularization term is negative),

$$
  \LU{0}{\fv_c} = f_c \cdot \LU{0}{\nv_0} + \fv_f
                =
              \begin{cases}
                f_c \left(\LU{0}{\nv_0} - \frac{\mu_s}{v_{\mu,reg}}\LU{0}{\vv_t} \right), \quad \mathrm{if} \quad |\LU{0}{\vv_t}| < v_{\mu,reg} \\
                f_c \cdot \LU{0}{\nv_0} + \fv_f, \quad \mbox{else with $\fv_f = const.$}
              \end{cases}
$$

Thus we introduce a factor $\delta_f$, which is $\delta_f=1$ in the regularized small velocity state, and in the saturated (constant) friction force we use $\delta_f=0$.
Thus, the jacobian of the contact force $\LU{0}{\fv_c}$ reads (note the diadic product $\otimes$),

$$
\begin{aligned}
 \termC{ \diffmOI{\LU{0}{\fv_c}} } &=
   \termC{\left(\LU{0}{\nv_0} - \delta_f \frac{\mu_s}{v_{\mu,reg}}\LU{0}{\vv_t} \right) \otimes \diffmOI{f_c} } \\
  &\quad \termC{ + f_c \left(\diffmOI{\LU{0}{\nv_0}} - \delta_f \frac{\mu_s}{v_{\mu,reg}} \diffmOI{\LU{0}{\vv_t}} \right) } \\
  &= \termC{\left(\LU{0}{\nv_0} - \delta_f \frac{\mu_s}{v_{\mu,reg}}\LU{0}{\vv_t} \right) \otimes
         \left( k_c \diffmOI{g} + d_c \diffmOI{v_n} \right) } \\
  &\quad \termC{ + f_c \left(\diffmOI{\LU{0}{\nv_0}} - \delta_f \frac{\mu_s}{v_{\mu,reg}} \diffmOI{\LU{0}{\vv_t}} \right) } \\
  &=
  \termC{\left(\LU{0}{\nv_0} - \delta_f \frac{\mu_s}{v_{\mu,reg}}\LU{0}{\vv_t} \right) \otimes
         \left(k_c \cdot \LU{0}{\nv_0\tp} + d_c \cdot \left( \LU{0}{\vv}_j - \LU{0}{\vv}_i \right)\tp
         \frac{1}{L}\left(\Im - \LU{0}{\nv_0}\otimes \LU{0}{\nv_0} \right) \right) \LU{0}{\Jm_{pos}} } \\
  &\quad \termC{ + f_c \cdot \left( \ldots \right) }
\end{aligned}
$$

The jacobian for the contact force $\LU{0}{\fv_c}$ w.r.t. velocity marker coordinates reads, note that $\LU{0}{\nv_0} \otimes \LU{0}{\nv_0} - \Im = -\left( \Im - \LU{0}{\nv_0} \otimes \LU{0}{\nv_0} \right)$,

$$
\begin{aligned}
  \termC{ \frac{\partial \LU{0}{\fv_c}}{\partial \dot \qv_{m0,1}} }
  &= \termC{ \left(\LU{0}{\nv_0} - \delta_f \frac{\mu_s}{v_{\mu,reg}}\LU{0}{\vv_t} \right) \otimes \frac{\partial f_c}{\partial \dot \qv_{m0,1}} } \\
  &\quad \termC{ - f_c \, \delta_f \frac{\mu_s}{v_{\mu,reg}} \frac{\partial \LU{0}{\vv_t}}{\partial \dot \qv_{m0,1}} }
\end{aligned}
$$

$$
\begin{aligned}
  \termC{ \frac{\partial \LU{0}{\fv_c}}{\partial \dot \qv_{m0}} }
  &=   \termC{ -d_c \left(\LU{0}{\nv_0} - \delta_f \frac{\mu_s}{v_{\mu,reg}}\LU{0}{\vv_t} \right) \otimes
  \left( \LU{0}{\nv_0\tp} \LU{0}{\Jm_{pos,m0}}\right) } \\
  &\quad
  \termC{ - f_c \cdot \delta_f \frac{\mu_s}{v_{\mu,reg}}
  \left( -\left( \Im - \LU{0}{\nv_0} \otimes \LU{0}{\nv_0} \right)
  \LU{0}{\Jm_{pos,m0}} + r_i^* \cdot \LU{0}{\tilde \nv_0} \LU{0}{\Jm_{rot,m0}} \right)
  }
 \\
  \termC{ \frac{\partial \LU{0}{\fv_c}}{\partial \dot \qv_{m1}} }
  &=   \termC{ d_c \left(\LU{0}{\nv_0} - \delta_f \frac{\mu_s}{v_{\mu,reg}}\LU{0}{\vv_t} \right) \otimes
  \left( \LU{0}{\nv_0\tp} \LU{0}{\Jm_{pos,m1}}\right) } \\
  &\quad
  \termC{ - f_c \cdot \delta_f \frac{\mu_s}{v_{\mu,reg}}
  \left( \left( \Im - \LU{0}{\nv_0} \otimes \LU{0}{\nv_0} \right)
  \LU{0}{\Jm_{pos,m1}} + r_j^* \cdot \LU{0}{\tilde \nv_0} \LU{0}{\Jm_{rot,m1}} \right)
  }
\end{aligned}
$$

 The jacobians for torques are computed for the case that friction is in the regularized small velocity state ($\delta_f=1$), while otherwise derivatives of $\LU{0}{\ttau_{f,(i,j)}}$ are zero,

$$
\begin{aligned}
  \LU{0}{\ttau_{f,i}} &= (-r_i^* \cdot \LU{0}{\nv_0}) \times \left( -f_c \cdot\delta_f \frac{\mu_s}{v_{\mu,reg}}\LU{0}{\vv_t} \right) , \\
  \LU{0}{\ttau_{f,j}} &= (-r_j^* \cdot \LU{0}{\nv_0}) \times \left( -f_c \cdot\delta_f \frac{\mu_s}{v_{\mu,reg}}\LU{0}{\vv_t} \right) ,
\end{aligned}
$$

in case of no friction or constant friction forces, $\delta_f=0$.
The jacobians follow from (accordingly for $\ttau_{f,i}$, $\ttau_{f,j}$ and derivatives w.r.t $\qv_{m0,1}$):

$$
\begin{aligned}
    \frac{\partial \LU{0}{\ttau_{f,(i,j)}}}{\partial \qv_{m0,1}}
    &=\frac{\partial \left(-r_ {(i,j)} \cdot \LU{0}{\nv_0} \right) \times \left( -f_c \cdot \delta_f \frac{\mu_s}{v_{\mu,reg}}\LU{0}{\vv_t} \right) }{\partial \qv_{m0,1}} \\
   &= \left(-r_ {(i,j)} \frac{\partial \LU{0}{\nv_0}}{\partial \qv_{m0,1}}\right) \times \left( -f_c \cdot \delta_f \frac{\mu_s}{v_{\mu,reg}}\LU{0}{\vv_t} \right) \\
   &\quad + \left(-r_ {(i,j)} \cdot \LU{0}{\nv_0} \right) \times \left( -f_c \cdot \delta_f \frac{\mu_s}{v_{\mu,reg}} \frac{\partial \LU{0}{\vv_t}}{\partial \qv_{m0,1}}\right) + \diffmOI{f_c} (\ldots) \\
   &= \left( -f_c \cdot \delta_f \frac{\mu_s}{v_{\mu,reg}}\LU{0}{\tilde \vv_t} \right) \left(r_ {(i,j)} \frac{\partial \LU{0}{\nv_0}}{\partial \qv_{m0,1}} \right) \\
   &\quad + \left(-r_ {(i,j)} \cdot \LU{0}{\tilde \nv_0} \right) \left( -f_c \cdot \delta_f \frac{\mu_s}{v_{\mu,reg}} \frac{\partial \LU{0}{\vv_t}}{\partial \qv_{m0,1}}\right) + \diffmOI{f_c} (\ldots)
\end{aligned}
$$

and (note that $\LU{0}{\tilde \nv_0} \LU{0}{\nv_0} = \Null$),

$$
\begin{aligned}
    \termC{ \frac{\partial \LU{0}{\ttau_{f,(i,j)}}}{\partial \dot \qv_{m0}}  }
   &=\termC{\left(-r_ {(i,j)} \cdot \LU{0}{\tilde \nv_0} \right) \left( -f_c \cdot \delta_f \frac{\mu_s}{v_{\mu,reg}} \frac{\partial \LU{0}{\vv_t}}{\partial \dot \qv_{m0}}
     - \diffmOt{f_c} \cdot \delta_f \frac{\mu_s}{v_{\mu,reg}} \LU{0}{\vv_t} \right) } \\
   &=\termC{ \left(r_ {(i,j)} \cdot \LU{0}{\tilde \nv_0} \right) \left( f_c \cdot \delta_f \frac{\mu_s}{v_{\mu,reg}}
    \left( - \LU{0}{\Jm_{pos,m0}} + r_i^* \cdot \LU{0}{\tilde \nv_0} \LU{0}{\Jm_{rot,m0}} \right) \right. } \\
   &\quad \termC{ \left. - d_c\delta_f \frac{\mu_s}{v_{\mu,reg}} \cdot \LU{0}{\vv_t} \otimes (\LU{0}{\nv_0\tp} \LU{0}{\Jm_{pos,m0}} ) \right) }
\end{aligned}
$$

$$
\begin{aligned}
    \termC{ \frac{\partial \LU{0}{\ttau_{f,(i,j)}}}{\partial \dot \qv_{m1}} }
   &=\termC{\left(-r_ {(i,j)} \cdot \LU{0}{\tilde \nv_0} \right) \left( -f_c \cdot \delta_f \frac{\mu_s}{v_{\mu,reg}} \frac{\partial \LU{0}{\vv_t}}{\partial \dot \qv_{m1}}
     - \diffmIt{f_c} \cdot \delta_f \frac{\mu_s}{v_{\mu,reg}} \LU{0}{\vv_t} \right) } \\
   &=\termC{ \left(r_ {(i,j)} \cdot \LU{0}{\tilde \nv_0} \right) \left(f_c \cdot \delta_f \frac{\mu_s}{v_{\mu,reg}}
    \left( \LU{0}{\Jm_{pos,m1}} + r_j^* \cdot \LU{0}{\tilde \nv_0} \LU{0}{\Jm_{rot,m1}} \right) \right. } \\
   &\quad \termC{ \left. + d_c\delta_f \frac{\mu_s}{v_{\mu,reg}} \cdot \LU{0}{\vv_t} \otimes (\LU{0}{\nv_0\tp} \LU{0}{\Jm_{pos,m1}} ) \right) }
\end{aligned}
$$

(seccontactspheretriangle)=
## Sphere-triangle contact: equations

The sphere-triangle contact model follows a penalty formulation, using a spring and optional damper to model the unilateral contact behavior. Note that the model can be used for for planar (2D) contact between circles and lineas accordingly, where triangles are placed perpendicular to the $X-Y$ plane, representing lines for the contact with circles.
Currently, only linear springs are utilized, however, the user is free to modify the equations in the code to model any nonlinear

The spheres are attached to a position-based marker, as they are the same spheres as in the sphere-sphere contact.
The triangles currently may only be attached to a rigid body (but may be attached to three position-based markers in the future).
In C++, the sphere attached to marker 0 is denoted as `sphereI` with index $i$ and the triangle attached to a rigid body is denoted as `trigJ` and becomes contact object with index $j$.

Input parameters for this contact model are

| intermediate variables | symbol | description |
|---|---|---|
| sphere $i$ position | $\LU{0}{\pv_{s,i}}$ | global position of sphere $i$ |
| sphere $i$ radius | $r_i$ | radius of sphere $i$, attached to marker 0 |
| sphere $i$ contact stiffness | $k_i$ | N/m |
| sphere $i$ contact damping | $d_i$ | N/m |
| triangle $j$ points | $\LU{0}{\pv_{t,j,k}}$ | global position of vertex $k$ of triangle $j$ |
| triangle $j$ contact stiffness | $k_j$ | N/m |
| triangle $j$ contact damping | $d_j$ | N/m |
| friction pairing coefficient | $\mu_{ij}$ | the friction coefficient stored in the the friction pairings matrix, resulting from the friction indices of spheres $i$ and $j$ |

The main geometrical contact parameters are computed from a function, which computes the projected point on the triangle $j$ with the minimal distance to the sphere's position $\LU{0}{\pv_{s,i}}$. The triangle $j$ is given by the vertices ($\LU{0}{\pv_{t,j,0}}$, $\LU{0}{\pv_{t,j,1}}$, $\LU{0}{\pv_{t,j,2}}$).
As a result, we obtain the closest (projected) point on the triangle $\LU{0}{\pv_{p}}$, which is either inside the triangle or on one of the (closest) edges, potentially also at a vertex. If the projected point is inside the triangle, the flag `inside` becomes true and the closest distance is the normal distance to the plane, otherwise the flag is false.
The function for the minimal distance reads

- `[pp, inside] = MinDistTP(pt0, pt1, pt2, ps)`

We compute the vector between the two points,

$$
  \LU{0}{\tdelta_p} = \LU{0}{\pv_{p}} - \LU{0}{\pv_{s,i}}
$$

and the distance

$$
  d = |\LU{0}{\tdelta_p}|
$$

Contact is only considered, if $d < r$.

In case of contact, we compute the normalized vector

$$
  \LU{0}{\tdelta_{p0}} = \frac{1}{d} \LU{0}{\tdelta_{p}}
$$

as well as the penetration

$$
  \Delta = r_i - d
$$

In the case of a linear model, the normal contact force results as

$$
  f_n = -k \cdot \Delta^p - d \cdot \dot \Delta
$$

in which $p$ is the exponent of the penetration, which is set to $1$ by default, but could have different values according to the geometry (however, this has to be adjusted in the C++ part).

For tangential contact and damping, the relative velocity has to be computed.
The velocity of the sphere at the contact point reads

$$
  \LU{0}{\pv_{sp}} = \left( \LU{0s}{\Am} \LU{s}{\tomega_s} \right) \times \left( \LU{0}{\pv_{p}} - \LU{0}{\pv_{s,i}}  \right)
  + \LU{0}{\vv_{s,i}}
$$

Here, $\LU{0}{\vv_{s,i}}$ is the sphere's velocity at the midpoint.
The velocity of the rigid body (at which the triangle is attached) at the contact point reads

$$
  \LU{0}{\pv_{tp}} = \left( \LU{0r}{\Am} \LU{r}{\tomega_r} \right) \times \left( \LU{0}{\pv_{p}} - \LU{0}{\pv_r}  \right)
  + \LU{0}{\vv_{r}}
$$

in which $\LU{0}{\vv_{r}}$ is the rigid body's velocity at the reference point and $\LU{0}{\pv_r}$ is the rigid body's reference point.

From the latter two quantities, we are able to compute the penetration velocity

$$
  \dot \Delta = \LU{0}{\tdelta_{p0}\tp} \left( \LU{0}{\pv_{sp}} - \LU{0}{\pv_{tp}} \right)
$$

The tangent velocity vector is then computed as

$$
  \LU{0}{\tdelta_{vt}} = \left( \LU{0}{\pv_{sp}} - \LU{0}{\pv_{tp}} \right) - \dot \Delta \LU{0}{\tdelta_{p0}}
$$

The friction model follows again {eq}`eq-generalcontactregularizedfriction`, defining the friction force $\LU{0}{\fv_f}(v_t, |f_c|, \mu_s, v_{\mu,reg}, v_t, \LU{0}{\vv_t} )$, and resulting in the contact force

$$
  \LU{0}{\fv_c} = f_c \cdot \LU{0}{\tdelta_{p0}} + \LU{0}{\fv_f}
  \, .
$$

The torque due to friction for sphere marker $i$ and for triangle $j$ rigid body results into (note that both signs are the same and that $\LU{0}{\fv_f}$ could be replaced by $\LU{0}{\fv_c}$)

$$
  \LU{0}{\ttau_{f,i}} = \LU{0}{\tdelta_p} \times \LU{0}{\fv_f}, \quad
  \LU{0}{\ttau_{f,j}} = \left(  \LU{0}{\pv_{p}} - \LU{0}{\pv_r} \right) \times \LU{0}{\fv_f}
  \, .
$$

Jacobians for the derivative of contact forces w.r.t. marker positions and rotations only include the main dependencies of normal and tangential forces.

(sec-contact-primitives)=
## Contact between primitive shapes

The primitive contacts couple two rigid markers, each carrying a shape in its frame, by a penalty force: spheres,
finite cylinders and truncated cones (centered at their marker along its local z axis), triangles and their infinite
planes, and convex polytopes given by points and triangles. They are single items - one item per pair of shapes - and
need no search; `GeneralContact` is the choice for many bodies.

| item | marker 0 | marker 1 | options |
|---|---|---|---|
| `ObjectContactSphereSphere` | sphere | sphere | `isHollowSphere1`, adhesive elasto-plastic model |
| `ObjectContactSphereTriangle` | sphere | triangle | `infinitePlane` |
| `ObjectContactSphereTorus` | sphere | torus | sphere inside the tube |
| `ObjectContactSphereCylinder` | sphere | cylinder | |
| `ObjectContactCylinderCylinder` | cylinder or capsule | cylinder or capsule | `isHollowCylinder1`, `isCapsule0`, `isCapsule1` |
| `ObjectContactCylinderTriangle` | cylinder | triangle | `infinitePlane` |
| `ObjectContactConeCone` | truncated cone | truncated cone | `isHollowCone1` |
| `ObjectContactConeTriangle` | truncated cone | triangle | `infinitePlane` |
| `ObjectContactConvexConvex` | convex polytope | convex polytope | |
| `ObjectContactPrimitiveConvex` | sphere, capsule, cylinder or truncated cone | convex polytope | `primitiveType` |
| `ObjectJournalBearing` | journal | bearing | lubricated, see below |

The Create functions `mbs.CreateSphereSphereContact`, `CreateSphereTriangleContact`, `CreateSphereCylinderContact`,
`CreateCylinderCylinderContact`, `CreateCylinderTriangleContact`, `CreateConeConeContact`, `CreateConeTriangleContact`,
`CreateConvexConvexContact` and `CreatePrimitiveConvexContact` add an item with its markers and its data node, of the size the item needs: two bodies,
nodes or markers, the shapes at a local position on them, a cylinder or a cone along a local axis, the points of
triangles and polytopes in the frame of their body - for a polytope, from `graphics.ToPointsAndTrigs` of its graphics.

### Distance

The signed distance $g$ of two convex shapes - negative for a penetration -, their closest points and the unit normal
$\nv$ from shape 0 to shape 1 are computed by the algorithm of Gilbert, Johnson and Keerthi (GJK) on the cores of the
shapes, the sphere a point, and, where the cores overlap, by the expanding polytope algorithm (EPA), which gives the
penetration depth. The curved sides of cylinders and cones are refined by alternating projections of the closest
points and, in penetration, by moving shape 1 out along the normal; the sphere and the cylinder have a closed form.
The same functions are available without a system as `exudyn.cUtilities.Distance` of two `exudyn.cUtilities.ConvexShape`
in their frames, and every primitive contact has the output variable `Distance`, also while it is deactivated
(`activeConnector = False`).

### Contact points

A sphere touches at one point. A cylinder, a cone or a polytope may touch along a line or a face, and one point at the
deepest place would jump between the ends of the line and stop the Newton iteration; such contacts have up to 4 contact
points (8 for polytopes and hollow shapes), each with its own gap $g_k$, normal and point on each shape:

- **a cylinder or cone on a face** (the plane or a triangle, the cap of the other cylinder or cone): the deepest point
  of the lower rim and the other end of the side line through it, clipped to the face, and two points of the lower rim
  at $\pm 120$ degrees - a roller rests on the two ends of its line, a standing cylinder on three points of its rim;
- **side on side**: along the side line of shape 0, the ends of the interval where it penetrates shape 1 and its
  deepest point, which carries only the penetration beyond the line of the ends, so that crossed shapes touch at one
  point and parallel shapes at two;
- **inside a hollow shape**: on each rim of the inner shape, within the hollow one, the point towards the eccentricity
  and the points at $\pm 120$ degrees;
- **polytopes**: where the normal is that of a face of one shape, the points of the other shape over that face;
- otherwise the closest points of GJK and EPA.

The stiffness is that of each point, so a line contact on two points is twice as stiff as a point contact.

### Contact law

For each contact point in contact, the normal force follows from the penetration $\delta = -g$,

$$
f_N = k_c\, \delta^{n_\mathrm{exp}} - d_c\, \dot g + f_\mathrm{impact} ,
$$

with `contactStiffness` $k_c$, `contactStiffnessExponent` $n_\mathrm{exp}$, `contactDamping` $d_c$ and the term of the
impact model `impactModel` (`exu.ContactImpactModel`: `Linear`, `HuntCrossley`, `GonthierCarvalhoMartins`), which uses
the restitution coefficient and the velocity at impact. The regularized Coulomb friction with `dynamicFriction` $\mu_d$
acts against the tangential relative velocity at the contact point, proportional to it below
`frictionProportionalZone`, as in the section on regularized friction above, with the pressing normal force
$\max(f_N, 0)$: the damping pulls at the end of a contact ($f_N < 0$), and this force has no friction. With
`contactPlasticityRatio` $\lambda_P > 0$, the adhesive elasto-plastic model of `ObjectContactSphereSphere` replaces the
elastic law: loading with $k_c$, unloading and reloading with $K_2 = k_c/(1 - \lambda_P)$ from the plastic overlap
$\lambda_P \delta_{max}$, adhesion and a constant pull-off force.

The force acts on marker 0 at the contact point, the middle of the points on both shapes, and its negative on
marker 1; the outputs `Force` and `Torque` are the sums on marker 0.

(sec-contact-cylinder-disc)=
### The cylinder on a plane and the rolling disc

`ObjectContactCylinderTriangle` with `infinitePlane = True` and `ObjectConnectorRollingDiscPenalty` both model a wheel or
a round foot on the ground, with parameters of the same names, but with different laws:

| | `ObjectConnectorRollingDiscPenalty` | `ObjectContactCylinderTriangle` |
|---|---|---|
| contact points | one: the lowest point of a disc without width | the two ends of the contact line of the cylinder of length $L$ lying on its side, each with $k_c$ and $d_c$ - so $2 k_c$ and $2 d_c$ together; one at the rim when its axis is tilted further than the penetration allows |
| a tilt of the axis against the ground | no resistance | the two points hold it |
| friction force | $\mu\, \phi\, \max(f_n, 0)$ | $\mu_d \max(f_N, 0)$ |
| regularization | $\phi = (2 - v/v_\mu)\, v/v_\mu$ below $v_\mu$, linear with `useLinearProportionalZone`; above it the direction of the last post Newton step | linear below $v_{reg}$; the current direction |
| anisotropy | $\mu_x$, $\mu_y$ lateral and longitudinal, `dryFrictionAngle` | none |
| `rollingViscousFriction` $\mu_r$ | a force $-\mu_r \max(f_n, 0)\, \vv_{trail}$ at the center, against the motion of the contact point along the ground - also of a disc sliding without rolling | a torque $-\mu_r r^2 f_N\, \omega_\rho$ against the rolling about the axis - none for sliding |

Both, as all contacts, take the friction of the pressing normal force only. Where a body leaves the ground quickly -
a foot pushing off -, the linear damping pulls it to the ground for a moment with a force that can exceed its weight;
the friction of that force would hold the foot against sliding as if the ground were sticky. `leggedRobot.py` in
`python/Examples/robotics` shows both feet side by side, with their sensors.

### The data node and the active set

The contact state is kept in a `NodeGenericData` with a block of 3 coordinates per contact point - the gap, the norm of
the tangential velocity and the impact velocity of the last post Newton step -, 4 with the plastic overlap. During the
Newton iterations of a step, contact and the friction regime are those of the data node; the post Newton step updates
them and repeats the step where they changed (the discontinuous iteration), and it proposes the step size of the
contact switch.

### User functions

`contactForceUserFunction(mbs, t, itemNumber, gap, gap_t, normal, tangentialVelocity, impactVelocity)` replaces the law
for each contact point and returns the force on marker 0; the item keeps the geometry and the contact state. It can be a
symbolic user function, which is evaluated in C++.

### Drawing

An item with `visualization` `show=True` draws the shapes switched on in `visualizationSettings.contact.show` (`triangles`,
`spheres`, `tori`, `cylinders`, `cones`, `surfaces`, `curves`, `circles`, `points`) in the colors of `contact.color`, and,
with `contact.show.forces`, the force of each contact point: the force on marker 0 as a red arrow and the force on
marker 1 as a green one, their heads meeting at the contact point, `contact.forcesFactor` long per newton and of the
radius `contact.forcesRadius`. The forces are those of the state shown, with the contact state from the gaps; an item
with a user function of the force draws none, as the renderer cannot call it.

### Journal bearing

`ObjectJournalBearing` is a connector without constraints between a journal and a bearing with the clearance
$c = R_B - R_J$, whose axis is the local z axis of marker 1: it gives only the force normal to the axis and the
friction torque about it, and the axial motion and the tilting of the journal are supplied by other joints or
connectors. The oil film carries the journal by the force of the infinitely short bearing (Ocvirk) or of the infinitely
long bearing (Sommerfeld), `exu.JournalBearingModel`, as functions of the eccentricity ratio $\varepsilon = e/c$, its
rate, the rate of the attitude angle and the angular velocity of the journal, all relative to the bearing; the
asperities of journal and bearing touch where the smallest film thickness $h_0 = c - e$ is below `transitionGap` (0:
where $e > c$). The oil carries no tension: with `filmBoundary` = `exu.JournalBearingFilm.ZeroPressure` the force is
the integral of the positive pressure, over the half of the circumference between the two angles where the
pressure vanishes, which move with the rate of the eccentricity (Alshaer and Lankarani 2023 for the long bearing), in
closed form; `FixedPiFilm` integrates over the half from the largest gap whatever the rate, after Flores, Ambrosio, Claro,
Lankarani and Koshy (2009). Both give the same steady state; in a squeeze motion the fixed half gives a tangential
force, which pushes a journal sideways that falls onto the film without rotation. For a steady load $W$ the short
bearing gives

$$
W = \frac{\mu \omega R L^3}{4 c^2} \frac{\varepsilon}{(1-\varepsilon^2)^2} \sqrt{\pi^2 (1-\varepsilon^2) + 16 \varepsilon^2} ,
$$

with the viscosity $\mu$, the angular velocity $\omega$, the journal radius $R$ and the length $L$. A rigid rotor whirls
at eccentricity ratios below about 0.8. The film acts with a friction torque about the axis, on the journal and
negative on the bearing: the Couette shear over the film, and with the weight `cavitatedShear` over the cavitated rest
of the circumference, and the moment of the film force; the centered journal gets Petroff's torque
$M = -2\pi\mu R^3 L \omega/c$. The output `Info` gives the values of the bearing - the eccentricity ratio, the
attitude angle, the Sommerfeld number, the smallest film thickness and the power loss among them -, the output
`Pressure` the largest pressure and `Flow` the side flow;
`exudyn.machines.JournalBearingState` evaluates them together with the steady closed forms. The `forceUserFunction`
adds further bearing models: it gets the full relative position and velocity of the journal center, seen from the
bearing, the angular velocities and the axes of the journal and the bearing, and returns the force and the torque on
the journal, so that also a bearing of finite length or a misaligned journal can be modelled.

The asperity contact gives the mixed friction: the normal force follows the contact law of the contact primitives
above without an impact model, $f_N = k_c\,\delta^{n_\mathrm{exp}} + d_c \dot e$ with the overlap $\delta = h_{tr} - h_0$ (`contactStiffness`,
`contactStiffnessExponent`, `contactDamping`), and the friction is the regularized Coulomb friction of the contact
primitives, `dynamicFriction` and `frictionProportionalZone`, at the sliding velocity of the journal surface relative
to the bearing, $v_s = R\,\omega + \dot{\mathbf{e}}\cdot\mathbf{u}_t$; it acts tangentially at the contact point, its moment
on both markers. The load is shared between the film and the asperities: at a low speed the asperities carry it and the
friction coefficient $M/(F R)$ is about `dynamicFriction`, with a rising speed the film takes over, and the friction
coefficient is smallest where $h_0$ reaches the transition gap - the Stribeck curve is a result of the model, not a
function of it.

The viscosity of a mineral oil falls by about half per 15 K, so the temperature of the film decides the operating
point. With `viscosityTemperature` $= [A, B, C]$ the viscosity is that of Vogel, $\mu(T) = A\exp(B/(T - C))$, at the
temperature `temperature` or at the coordinate of a `temperatureNode`; `exudyn.machines.VogelParameters` fits $A$, $B$,
$C$ to the kinematic viscosities at 40 °C and 100 °C of an oil (Ubbelohde-Walther, ASTM D341). The temperature node
carries the lumped thermal model $C_{th}\dot T = P - \alpha A (T - T_{amb}) - \rho c_p Q_s (T - T_{in})$ of the
effective temperature method: the power loss of film and asperities heats the bearing, the heat transfer to the
ambient and the side flow $Q_s$ of the short bearing, $\varepsilon\omega R c L$ in the steady state, replaced by oil of
the inlet temperature, cool it. A heated bearing runs with thinner oil at a larger eccentricity.

The real clearance, about a thousandth of the radius, cannot be seen in a drawing:
`visualizationSettings.connectors.journalBearings` draws the clearance and the eccentricity magnified, the oil film
colored by its pressure and the pressure as a hill outside the bearing. The demo
[journalBearingDemo.py](../../python/Examples/demos/journalBearingDemo.py) runs a bearing drawn so, its speed and load
set by sliders, with the locus of the journal against Gümbel's half circle, the eccentricity ratio over the Sommerfeld
number and the Stribeck curve in the scopes.

## Contact relations for ANCF cable $g_i$ (marker $m0$) and sphere $g_j$ (marker $m1$)

 If contact is active, we have two relative axial reference coordinates $s_0$ and $s_1$, which define start and end location at the beam, for which the span in between intersects with the circle, see {numref}`fig-contact-ancf2dcircle`.
The intersection points are either computed based on the exact 6th order polynomial equations or using a set of linear segments for interpolation.
In this model, due to the active set strategy, the reference coordinates spanning $[s_0,\, s_1]$ are kept fixed, even though that they would change during Newton iterations. A segment stays active while its mean contact force presses, or, with `keepContactWhilePenetrating`, as long as the cable and the circle penetrate there. With friction, each integration point of a segment is in the regularized zone or slides, by its own relative velocity: in a rolling contact the relative velocity passes zero inside the contact region.

(fig-contact-ancf2dcircle)=
```{figure} /docs/figures/generalContactANCF2Dcircle.*

Geometrical relations for contact of ANCFCable2D $i$ and circle $j$ with according marker $m1$;
case a) shows a cable with nodes $n_0$ and $n_1$, partially penetrating at the midspan of the cable;
case b) shows the case of a cable where node $n_0$ is inside the cable.
```

Normal contact and tangential friction forces are then computed based on integrals over the coordinates $[s_0,\, s_1]$.
The integration is performed over $n_{ip}$ integration points $x_k \in [x_{i0},\, x_{i1},\, \ldots]$. In case of a 3 point Lobatto integration, we chose the integration points

$$
  x_k \in [s_0, (s_0+s_1)/2, s_1] \, .
$$

According weights are

$$
  w_k \in [1/3, 4/3, 1/3] \, .
$$

The ANCF cable provides the global position of an integration point $k \in \{i0,\, i1,\, \ldots\}$ via

$$
  \LU{0}{\rv(x_{k})} = \LU{0}{\Sm(x_{k})} \qv
$$

with ANCF shape function matrix $\Sm$ and current ANCF coordinates $\qv$.
Note that in the simplified case with linear segments, $\LU{0}{\rv(x_{k})}$ is computed from linear interpolation of the segment which is attached to the cable.
The velocity is computed in the same way,

$$
  \LU{0}{\dot \rv(x_{k})} = \LU{0}{\Sm(x_{k})} \dot\qv
$$

again using linear interpolation of the velocities along the straight segment, if linear segments are used.

In order to perform the integration of contact forces due to penetration as well as tangential (friction) forces, we iterate over all integration points, and sum up the according generalized forces on the cable and the circle marker object.

 The integration factor for integration point $k$ follows from

$$
  f_k = \frac{s_1 - s_0}{2} w_k \, ,
$$

assuming axial stretch of the cable element being moderately small.
The vector $\ANCFdk$ which points from the center of the circle to the cable (integration) point reads

$$
  \ANCFdk = \LU{0}{\rv(x_{k})} - \LU{0}{\pv_j}
$$

The velocity of the circle at the contact integration point $k$ follows as

$$
  \LU{0}{\vv_{c,k}} = \LU{0}{\vv_j} + \left( \LU{0,m0}{\Am} \LU{m0}{\tomega}_{j} \right) \times \ANCFdk
$$

The distance $L$ between cable and circle center point, gap $g$ and the contact normal vector read

$$
  L_k = |\ANCFdk|, \quad g= L_k - (r + h_{1/2}), \quad \LU{0}{\dv_{0,k}} = \frac{1}{L_k} \ANCFdk
$$

with the half height of the ANCF element $h_{1/2}$, which gives additional penetration. Note that this height is added on the side of the circle, which virtually represents a larger circle, behaving slightly different from a cable with thickness $h$.

 The velocity in contact normal direction reads (note that we use the velocity of the circle's center point),

$$
  v_n = \LU{0}{\dv_{0,k}} \left( \LU{0}{\dot \rv(x_{k})} - \LU{0}{\vv}_j \right)
$$

The contact force (tension! is always negative) follows in the simplistic case of a linear contact model as

$$
  f_{c,k} = k_c \cdot g  + d \cdot v_n
$$ (eq-generalcontactasfc)

with contact stiffness $k_c$ and contact normal damping $d_c$.

 In case of tangential friction, the tangential velocity reads

$$
\begin{aligned}
  \vv_{t,k} &= \LU{0}{\dot \rv(x_{k})} - \LU{0}{\vv}_{c,k} - v_n \cdot \LU{0}{\dv_{0,k}}
  = \LU{0}{\dot \rv(x_{k})} - \LU{0}{\vv_j} - \left( \LU{0,m0}{\Am} \LU{m0}{\tomega}_{j} \right) \times \ANCFdk - v_n \cdot \LU{0}{\dv_{0,k}} \\
  &= -\left(\LU{0}{\dv_{0,k}} \otimes \LU{0}{\dv_{0,k}} -\Im \right) \left( \LU{0}{\dot \rv(x_{k})} - \LU{0}{\vv}_{c,k} \right)
      +\LU{0}{\tilde \dv_k} \LU{0,m0}{\Am} \LU{m0}{\tomega}_{j}
\end{aligned}
$$

and the friction force is computed from {eq}`eq-generalcontactregularizedfriction` using the contact pressure $-f_{c,k}$ from {eq}`eq-generalcontactasfc`, while otherwise $\LU{0}{\fv_f} = \Null$.

The force vector for the contact point for integration point $k$, including integration weight $f_k$ (this is done, because all further terms are proportional to $\fv_k$.) thus reads

$$
  \LU{0}{\fv_k} = f_k \cdot \left(f_{c,k} \cdot \LU{0}{\dv_{0,k}} + \LU{0}{\fv_f} \right)
$$

The total force and torque on the circle $j$ is found by summation over all integration points $k$,

$$
  \LU{0}{\fv_{circ}} = \sum_k \LU{0}{\fv_{circ,k}}  = \sum_k \LU{0}{\fv_k}, \quad
  \LU{0}{\tv_{circ}} = \sum_k \LU{0}{\tv_{circ,k}}  = \sum_k \left( r_j \cdot \LU{0}{\dv_{0,k}} \right) \times \LU{0}{\fv_k}
$$

and the contribution to the generalized forces of the ANCF cable element (with generalized coordinates $\qv_{ANCF}$) read

$$
  \fv_{ANCF} = \sum_k \fv_{ANCF,k} = \sum_k \LU{0}{\Sm(x_{k})\tp} \cdot \LU{0}{\fv_k}
$$

The generalized {ref}`LHS <LHS>` forces for marker $m1$ (with generalized coordinates $\qv_{m1}$) thus read

$$
  \fv_{m1,LHS} = \LU{0}{\Jm_{pos,m1}\tp} \LU{0}{\fv_{circ}} +
                 \LU{0}{\Jm_{rot,m1}\tp} \LU{0}{\tv_{circ}} \, .
$$

The Jacobian matrix for the circle-ANCF contact on position level thus reads (terms that are implemented are marked in green; black terms are not implemented or unused),

$$
  \termA{
  \Jm_{c}  = \mp{\diffANCF{ \LU{0}{\fv_{ANCF}} }}
                {\diffmI{   \LU{0}{\fv_{ANCF}} }}
                {-\diffANCF{ \left( \LU{0}{\Jm_{pos,m1}\tp} \LU{0}{\fv_{circ}} + \LU{0}{\Jm_{rot,m1}\tp} \LU{0}{\tv_{circ}}\right)}}
                {\diffmI{ \left( \LU{0}{\Jm_{pos,m1}\tp} \LU{0}{\fv_{circ}} + \LU{0}{\Jm_{rot,m1}\tp} \LU{0}{\tv_{circ}}\right)}}
                }
$$

and on velocity level, it follows as

$$
  \termA{
  \Jm_{c}  = \mp{\diffANCFt{ \LU{0}{\fv_{ANCF}} }}
                {\diffmIt{   \LU{0}{\fv_{ANCF}} }}
                {-\diffANCFt{ \left( \LU{0}{\Jm_{pos,m1}\tp} \LU{0}{\fv_{circ}} + \LU{0}{\Jm_{rot,m1}\tp} \LU{0}{\tv_{circ}}\right)}}
                {\diffmIt{ \left( \LU{0}{\Jm_{pos,m1}\tp} \LU{0}{\fv_{circ}} + \LU{0}{\Jm_{rot,m1}\tp} \LU{0}{\tv_{circ}}\right)}}
                }
$$

For the calculation of the jacobian, the derivatives of the following terms are needed:

- $\ANCFdk = \LU{0}{\rv(x_{k})} - \LU{0}{\pv_j} $:

$$
    \diffANCF{\ANCFdk} = \diffANCF{\LU{0}{\rv(x_{k})} - \LU{0}{\pv_j} }
    = \LU{0}{\Sm(x_{k})}
$$



$$
    \diffmI{\ANCFdk} = \diffmI{\LU{0}{\rv(x_{k})} - \LU{0}{\pv_j} }
    = -\LU{0}{\Jm_{pos,m1}}
$$

- $\ANCFdkt = \LU{0}{\dot \rv(x_{k})} - \LU{0}{\dot \vv_j} $:

$$
    \diffANCFt{\ANCFdkt} = \diffANCF{\LU{0}{\dot \rv(x_{k})} - \LU{0}{\vv_j} }
    = \LU{0}{\Sm(x_{k})}
$$



$$
    \diffmIt{\ANCFdkt} = \diffmI{\LU{0}{\dot \rv(x_{k})} - \LU{0}{\vv_j} }
    = -\LU{0}{\Jm_{pos,m1}}
$$

- $L_k = |\ANCFdk| = \left(\LU{0}{\dv_k\tp} \ANCFdk \right) ^{1/2}$:

$$
    \diffANCFmI{ |\ANCFdk| } = \frac{1}{L_k}\left(\LU{0}{\dv_k\tp} \diffANCFdk \right) =
    \ANCFdkOtp \diffANCFdk
$$

- $L_k^{-1} = \left(\LU{0}{\dv_k\tp} \ANCFdk \right) ^{-1/2}$ (note different sign as in $L$-term due to $-1/2$):

$$
    \diffANCFmI{ L_k^{-1} } = \diffANCFmI{\left(\LU{0}{\dv_k\tp} \ANCFdk \right) ^{-1/2} } =
    -\frac{1}{L_k}\left(\ANCFdkOtp \diffANCFdk \right)
$$

- $\ANCFdkO = \frac{1}{L_k} \ANCFdk$:

$$
\begin{aligned}
    \diffANCFmI{ \ANCFdkO } &= \diffANCFmI{\frac{1}{L_k} \ANCFdk } =
    - \frac{1}{L_k^2}\ANCFdk \otimes \left(\ANCFdkOtp \diffANCFdk \right)
    + \frac{1}{L_k} \diffANCFdk \\
    &= \frac{1}{L_k} \left(\Im - \ANCFdkO \otimes \ANCFdkO \right) \diffANCFdk
\end{aligned}
$$

- $g= L_k - (r + h_{1/2})$:

$$
    \diffANCFmI{ g } = \diffANCFmI{ L_k } =
    \ANCFdkOtp \diffANCFdk
$$

- velocity at circle contact point $k$: $\LU{0}{\vv_{c,k}} = \LU{0}{\vv_j} + \left( \LU{0,m1}{\Am} \LU{m1}{\tomega}_{j} \right) \times \ANCFdk = \LU{0}{\vv_j} - \LU{0}{\tilde \dv_k} \LU{0,m1}{\Am} \LU{m1}{\tomega}_{j} $:

$$
    \diffmIt{ \LU{0}{\vv_{c,k}} } =\LU{0}{\Jm_{pos,m1}}  - \LU{0}{\tilde \dv_k} \LU{0}{\Jm_{rot,m1}}
$$

- $v_n = \ANCFdkO \left( \LU{0}{\dot \rv(x_{k})} - \LU{0}{\vv}_{c,k} \right)$: (the approximate sign is used, because $\LU{0}{\vv}_{c,k}$ includes a normal component if ANCF cable is not fully tangential, which is not considered here.)

$$
    \diffANCFmIt{ v_n } = \ANCFdkO \diffANCFt{\left( \LU{0}{\dot \rv(x_{k})} - \LU{0}{\vv}_{c,k} \right) }
    \approx
        \ANCFdkOtp \diffANCFdk
$$

- $\vv_{t,k} = \LU{0}{\dot \rv(x_{k})} - \LU{0}{\vv}_j - v_n \cdot \ANCFdkO =
  \left(\Im - \ANCFdkO \otimes \ANCFdkO \right) \left( \LU{0}{\dot \rv(x_{k})} - \LU{0}{\vv_j} \right)
      +\LU{0}{\tilde \dv_k} \LU{0}{\tomega}_{j} $:

$$
    \diffANCFt{\vv_{t,k} } = \left(\Im - \ANCFdkO \otimes \ANCFdkO \right) \LU{0}{\Sm(x_{k})}
$$



$$
    \diffmIt{\vv_{t,k} } = -\left(\Im - \ANCFdkO \otimes \ANCFdkO \right) \LU{0}{\Jm_{pos,m1}} + \LU{0}{\tilde \dv_k} \LU{0}{\Jm_{rot,m1}}
$$

- $f_{c,k} = k_c \cdot g  + d_c \cdot v_n$:

$$
    \termA{ \diffANCF{ f_{c,k} } } = \termC{ k_c \cdot \diffANCF{ g } }  + d_c \cdot \diffANCF{ v_n }
    \approx \termC{ k_c \cdot \LU{0}{\dv_{k,0}\tp} \LU{0}{\Sm(x_{k})} }
$$



$$
    \termA{ \diffmI{ f_{c,k} } } = \termC{ k_c \cdot \diffmI{ p } }  + d_c \cdot \diffmI{ v_n }
    \approx \termC{ -k_c \cdot \LU{0}{\dv_{k,0}\tp} \LU{0}{\Jm_{pos,m1}} }
$$



$$
    \termC{\diffANCFt{ f_{c,k} } = d_c \cdot \diffANCFt{ v_n } = d_c \cdot \ANCFdkO \LU{0}{\Sm(x_{k})} }
$$



$$
    \termC{\diffmIt{ f_{c,k} } = d_c \cdot \diffmIt{ v_n } = -d_c \cdot \ANCFdkO \LU{0}{\Jm_{pos,m1}} }
$$

The contact force reads (note that because $f_c$ is always negative, the sign of regularization term is negative),

$$
  \LU{0}{\fv_k} = f_k \cdot \left( f_{c,k} \cdot \ANCFdkO + \fv_f \right)
                =
              \begin{cases}
                f_k \cdot f_{c,k} \left(\ANCFdkO - \frac{\mu_s}{v_{\mu,reg}}\LU{0}{\vv_t} \right), \quad \mathrm{if} \quad |\LU{0}{\vv_t}| < v_{\mu,reg} \\
                f_k \cdot \left( f_{c,k} \cdot \ANCFdkO + \fv_f \right), \quad \mbox{else with $\fv_f = const.$}
              \end{cases}
$$

We introduce a factor $\delta_f$, which is $\delta_f=1$ in the regularized small velocity state, and in the saturated (constant) friction force we use $\delta_f=0$. Thus, the derivative of $\fv_f$, using $|f_{c,k}| = -f_{c,k}$, reads:

$$
\begin{aligned}
    \termA{ \diffANCFmIt{\fv_f} } &= \termA{ \delta_f \frac{\mu_s}{v_{\mu,reg}} \diffANCFmIt{ (-f_{c,k} \LU{0}{\vv_t}) } }
    \approx \termC{ -\delta_f f_{c,k} \frac{\mu_s}{v_{\mu,reg}} \diffANCFmIt{ \LU{0}{\vv_t} } } \\
    \termC{ \diffANCFt{\fv_f} } &\approx \termC{ -\delta_f f_{c,k} \frac{\mu_s}{v_{\mu,reg}} \left(\Im - \ANCFdkO \otimes \ANCFdkO \right) \LU{0}{\Sm(x_{k})} } \\
    \termC{ \diffmIt{\fv_f} } &\approx \termC{ -\delta_f f_{c,k} \frac{\mu_s}{v_{\mu,reg}} \left(-\left(\Im - \ANCFdkO \otimes \ANCFdkO \right) \LU{0}{\Jm_{pos,m1}}
      + \LU{0}{\tilde \dv_k} \LU{0}{\Jm_{rot,m1}} \right) }
\end{aligned}
$$

The term $\LU{0}{\fv_k}$ gives:

$$
\begin{aligned}
    \termA{\frac{\partial \LU{0}{\fv_k}}{\partial \qv_{ANCF,m1}} } &=
    \termC{f_k \cdot} \left(\termA{ \left(\ANCFdkO - \frac{\mu_s}{v_{\mu,reg}}\LU{0}{\vv_t} \right) \otimes \frac{\partial f_{c,k}}{\partial \qv_{ANCF,m1}} }
    + f_{c,k} \cdot \frac{\partial \ANCFdkO}{\partial \qv_{ANCF,m1}} + \diffANCFmI{\LU{0}{\fv_f}} \right) \\
    &\approx \termC{f_k \cdot k_c \cdot \left( \left(\ANCFdkO - \frac{\mu_s}{v_{\mu,reg}}\LU{0}{\vv_t} \right) \otimes \ANCFdkO \diffANCFmI{\LU{0}{\dv_{k}}} \right) }
\end{aligned}
$$

and the velocity terms yield

$$
\begin{aligned}
    \termA{\diffANCFt{\LU{0}{\fv_k}} } &=
    \termC{f_k \cdot \left(d_c \cdot \left(\ANCFdkO - \frac{\mu_s}{v_{\mu,reg}}\LU{0}{\vv_t} \right) \otimes \diffANCFt{v_n}  +
    \diffANCFt{\LU{0}{\fv_f}} \right) } \\
    &\approx \termC{f_k \cdot \left( d_c \cdot \left(\ANCFdkO - \frac{\mu_s}{v_{\mu,reg}}\LU{0}{\vv_t} \right) \otimes \ANCFdkO \right. } \\
    &\quad \termC{ \left. - \delta_f f_{c,k} \frac{\mu_s}{v_{\mu,reg}} \left(\Im - \ANCFdkO \otimes \ANCFdkO \right) \right)\diffANCFt{\ANCFdkt} }
\end{aligned}
$$

$$
\begin{aligned}
    \termA{\diffmIt{\LU{0}{\fv_k}} } &=
    \termC{f_k \cdot \left(d_c \cdot \left(\ANCFdkO - \frac{\mu_s}{v_{\mu,reg}}\LU{0}{\vv_t} \right) \otimes \diffmIt{v_n}  +
    \diffmIt{\LU{0}{\fv_f}} \right) } \\
    &\approx \termC{f_k \cdot \left( \left( d_c \cdot \left(\ANCFdkO - \frac{\mu_s}{v_{\mu,reg}}\LU{0}{\vv_t} \right) \otimes \ANCFdkO \right. \right. } \\
    &\quad \termC{ \left. \left. - \delta_f f_{c,k} \frac{\mu_s}{v_{\mu,reg}} \left(\Im - \ANCFdkO \otimes \ANCFdkO\right) \right) \diffmIt{\ANCFdkt}
      + \delta_f f_{c,k} \frac{\mu_s}{v_{\mu,reg}} \LU{0}{\tilde \dv_k} \LU{0}{\Jm_{rot,m1}} \right) }
\end{aligned}
$$

The single jacobian terms w.r.t. $\qv_{ANCF}$ and $\qv_{m1}$ may be expressed as

$$
\begin{aligned}
  &\termA{\frac{\partial \left( \LU{0}{\Jm_{pos,m1}\tp} \LU{0}{\fv_{circ}} + \LU{0}{\Jm_{rot,m1}\tp} \LU{0}{\tv_{circ}}\right)}{\partial \qv_{ANCF,m1}}} = \\
  &\quad \frac{\partial \LU{0}{\Jm_{pos,m1}\tp}}{\partial \qv_{ANCF,m1}} \LU{0}{\fv_{circ}}
  +\termC{\LU{0}{\Jm_{pos,m1}\tp}} \termA{\frac{\partial \LU{0}{\fv_{circ}}}{\partial \qv_{ANCF,m1}}}
  +\frac{\partial \LU{0}{\Jm_{rot,m1}\tp}}{\partial \qv_{ANCF,m1}} \LU{0}{\tv_{circ}}
  +\termC{\LU{0}{\Jm_{rot,m1}\tp}} \termA{\frac{\partial \LU{0}{\tv_{circ}}}{\partial \qv_{ANCF,m1}}}
\end{aligned}
$$

Note that similar relations follow for the time derivatives $\frac{\partial}{\partial \dot \qv_{ANCF,m1}}\left( \right) $.

 The derivatives of $\LU{0}{\fv_{ANCF}}$, $\LU{0}{\fv_{circ}}$, and

$$
  \LU{0}{\tv_{circ}} = \sum_k r_j \cdot  \ANCFdkO \times \LU{0}{\fv_k} =
                       \sum_k r_j \cdot  \LU{0}{\tilde \dv_{0,k}} \LU{0}{\fv_k}
$$

follow from

$$
\begin{aligned}
  \diffANCFmI{\LU{0}{\fv_{ANCF}} } &= \termC{\sum_k \LU{0}{\Sm(x_{k})\tp}} \termA{\frac{\partial \LU{0}{\fv_k}}{\partial \qv_{ANCF,m1}}}, \\
  \termA{\diffANCFmI{ \LU{0}{\fv_{circ}} } } &= \termA{ \sum_k \diffANCFmI{ \LU{0}{\fv_k} } }, \\
  \termA{\frac{\partial  \LU{0}{\tv_{circ}} }{\partial \qv_{ANCF,m1}}} &\approx
  \sum_k \left( \termC{r_j \cdot  \LU{0}{\tilde \dv_{0,k}} } \termA{\diffANCFmI{\LU{0}{\fv_k}} } -
                r_j \cdot \LU{0}{\tilde \fv_k} \diffANCFmI{\LU{0}{\dv_{0,k}} } \right)
\end{aligned}
$$

