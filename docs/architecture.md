# Architecture

This guide defines the filter behind the [Python API](standalone/standalone_usage.md) and [ROS node](ros2-usage.md). See [core tests](standalone/standalone_testing.md) and [ROS tests](testing.md).


---



## Table of Contents

- [Boundaries](#boundaries)
- [Prediction](#prediction)
- [Correction](#correction)
- [Important Notes](#important-notes)


---



## Boundaries

The message package generates the observation types. The estimator node handles frames, timestamps, QoS and publication. The NumPy filter owns the state and covariance. The motion and observation functions are pure and return analytical state Jacobians.


---



## Prediction

Let $s=(x,y,θ)^T$ denote map position in metres and yaw in radians. Hold forward velocity $v$ and yaw rate $ω$ constant over $Δt$. With $a=ωΔt/2$, the chord length is $d=vΔt\sin(a)/a$, using the limit $vΔt$ at zero turn rate.

$$
Δx=d\cos(θ+a),\qquad Δy=d\sin(θ+a),\qquad Δθ=2a
$$

The default `exact` scheme follows this arc. The original forward Euler option (`integration="euler"`) instead uses the initial heading for the entire translation and the same angular increment. Both schemes differentiate the displacement they actually apply.

Add these increments to the pose and wrap yaw into $[-π,π)$. The state Jacobian $F$ is the identity with its first two entries in the third column set to $-Δy,Δx$. Propagate $P$ as $FPF^T+QΔt$, where $Q$ is a configurable diagonal map-frame variance rate. This additive approximation does not propagate a wheel encoder covariance.


---



## Correction

For each known point let $u=x_L-x$, $w=y_L-y$, $r=\sqrt{u^2+w^2}$. Predict range $r$ and wrapped bearing $\operatorname{atan2}(w,u)-θ$. Skip points closer than one micrometre to avoid dividing by zero. The rows of $H$ are

$$
(-u/r,-w/r,0),\qquad (w/r^2,-u/r^2,-1).
$$

Form the residual $e$ as observed minus predicted and wrap its bearing. With diagonal measurement covariance $R$, compute $S=HPH^T+R$. Reject the observation when the enabled gate is below $e^TS^{-1}e$. Solve $SK^T=(PH^T)^T$ for gain $K$. Add $Ke$ to the pose and wrap yaw.

Use the Joseph covariance update with $A=I-KH$.

$$
P \leftarrow APA^T+KRK^T
$$

Average the result with its transpose to suppress roundoff. Recompute the geometry and residual at the corrected pose before processing the next independent observation.


---



> ## IMPORTANT NOTES
>
> The EKF is a local approximation. A poor prior, correlated detections or incorrect landmark identities can invalidate its uncertainty estimates.
