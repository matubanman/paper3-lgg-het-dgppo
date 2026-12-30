# Local relative-motion observer

This note adapts the distributed velocity-observer idea in Liang et al.'s
visibility-constrained nonholonomic formation controller to the present
communication-free LOS problem. The sensing variable is changed from a
leader's scalar separation or bearing to the two-dimensional relative
position measured on each locally visible LOS edge.

## Edge-local measurement

For an observer robot (i) and a locally visible robot (j), define

\[
r_{ij}=p_j-p_i, \qquad s_{ij}=\dot r_{ij}=v_j-v_i.
\]

The body-frame range and bearing measurement is transformed to the local
inertial frame by robot (i)'s own odometry,

\[
y_{ij}=r_{ij}+\epsilon_{ij},
\qquad \|\epsilon_{ij}\|\leq\bar\epsilon.
\]

No endpoint velocity, control command, global position, or communication
packet is used.

## URED-type observer

The observer state is \((\hat r_{ij},\hat s_{ij})\). Applied componentwise,

\[
\dot{\hat r}_{ij}
=-k_{d1}\Phi_1(\hat r_{ij}-y_{ij})+\hat s_{ij},
\]

\[
\dot{\hat s}_{ij}
=-k_{d2}\Phi_2(\hat r_{ij}-y_{ij}),
\]

where (k_{d1},k_{d2}>0), and for a scalar argument

\[
\Phi_1(z)=|z|^{1/2}\operatorname{sgn}(z)+\mu|z|^{3/2}\operatorname{sgn}(z),
\]

\[
\Phi_2(z)=\tfrac12\operatorname{sgn}(z)+2\mu z
 +\tfrac32\mu^2|z|^2\operatorname{sgn}(z).
\]

The continuous-time theorem uses the exact sign function. The sampled
implementation replaces it with a smooth sign approximation and treats the
resulting discretization and measurement terms as bounded disturbances.

## Error system

Let

\[
\tilde r_{ij}=\hat r_{ij}-r_{ij},
\qquad
\tilde s_{ij}=\hat s_{ij}-s_{ij},
\qquad
a_{ij}=\dot s_{ij}.
\]

Under exact measurements, the error dynamics are

\[
\dot{\tilde r}_{ij}
=-k_{d1}\Phi_1(\tilde r_{ij})+\tilde s_{ij},
\]

\[
\dot{\tilde s}_{ij}
=-k_{d2}\Phi_2(\tilde r_{ij})-a_{ij}.
\]

If (\|a_{ij}\|\leq\bar a), the URED result gives fixed-time exact
convergence for each component when the gains satisfy the corresponding
bounded-acceleration condition. Under bounded measurement noise and sampled
implementation, the same analysis gives a practical fixed-time neighborhood,
whose size increases with (\bar\epsilon), the smoothing width, and the
sampling residual.

## Controller interface

The nominal local transport command uses only the observer outputs,

\[
u_i^{\mathrm{nom}}
=k_p\sum_{j\in\mathcal N_i}w_{ij}\hat r_{ij}
 +k_v\sum_{j\in\mathcal N_i}w_{ij}\hat s_{ij}.
\]

The observer errors enter the transport proof through the perturbation

\[
\eta_{ij}^{\mathrm{obs}}
=k_p w_{ij}\tilde r_{ij}+k_v w_{ij}\tilde s_{ij}.
\]

Thus the observer contributes an explicit term to the ISS bound. When a new
edge becomes visible, the observer is initialized with

\[
\hat r_{ij}(t^+)=y_{ij}(t^+),
\qquad
\hat s_{ij}(t^+)=0,
\]

and the corresponding initialization error is included in the activation
reset bound.

## Scope

The observer does not create a fixed parent, a formation slot, or a
communication channel. It is maintained independently for each current LOS
measurement edge. The edge state is discarded when the edge leaves the local
sensing set and is reinitialized when the edge is observed again.
