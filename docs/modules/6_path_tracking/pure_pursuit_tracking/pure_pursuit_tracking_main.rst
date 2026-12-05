Pure pursuit tracking
---------------------

Path tracking simulation with pure pursuit steering control and PID
speed control.

.. image:: https://github.com/AtsushiSakai/PythonRoboticsGifs/raw/master/PathTracking/pure_pursuit/animation.gif

The red line is a target course, the green cross means the target point
for pure pursuit control, the blue line is the tracking.

Geometry and steering law
~~~~~~~~~~~~~~~~~~~~~~~~~

The controller uses the vehicle's rear axle as its reference point. Let
``(x_r, y_r)`` be the rear-axle position, ``θ`` the vehicle yaw, and
``(x_t, y_t)`` the selected target point on the reference path. The signed
heading angle to the target is

.. math::

   \alpha = \operatorname{atan2}(y_t - y_r, x_t - x_r) - \theta.

The look-ahead distance increases with speed:

.. math::

   L_f = L_{fc} + k v,

where ``Lfc`` is the minimum look-ahead distance, ``k`` is the speed gain,
and ``v`` is the current forward speed.

For the circular path that passes through the rear axle and the target and
is tangent to the vehicle's heading, the target chord satisfies
:math:`L_f = 2R\sin\alpha`. Its curvature is therefore

.. math::

   \kappa = \frac{1}{R} = \frac{2\sin\alpha}{L_f}.

Using the bicycle model with wheelbase ``WB``, the corresponding steering
angle is

.. math::

   \delta = \operatorname{atan}(WB\kappa)
          = \operatorname{atan2}(2 WB\sin\alpha, L_f).

This is the steering law implemented in
``pure_pursuit_steer_control``. The steering angle is clipped to
``MAX_STEER`` and its sign is reversed in reverse mode.

At each control step, the implementation:

#. Reuses or advances the nearest-path index from the previous step.
#. Computes ``L_f`` and advances the target index until the rear axle is
   within the look-ahead distance of the target, or the path ends.
#. Prevents the target index from moving backward relative to the previous
   control step.
#. Calculates ``α`` and the steering angle, while a separate proportional
   controller adjusts speed.

Code Link
~~~~~~~~~~~~~~~

.. autofunction:: PathTracking.pure_pursuit.pure_pursuit.pure_pursuit_steer_control


Reference
~~~~~~~~~~~

-  `A Survey of Motion Planning and Control Techniques for Self-driving
   Urban Vehicles <https://arxiv.org/abs/1604.07446>`_
