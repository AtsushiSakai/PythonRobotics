Pure pursuit tracking
---------------------

Path tracking simulation with pure pursuit steering control and PID
speed control.

.. image:: https://github.com/AtsushiSakai/PythonRoboticsGifs/raw/master/PathTracking/pure_pursuit/animation.gif

The red line is a target course, the green cross means the target point
for pure pursuit control, the blue line is the tracking.

Geometry
~~~~~~~~

The controller measures the lookahead distance :math:`L_f` from the rear axle to a target point on the reference path. It aims the vehicle toward that point with steering angle :math:`\delta`.

.. code-block:: text

                 y
                 ^
                 |      T: lookahead target
                 |     *
                 |    /|
           L_f  / | L_f sin(alpha)
               /  |
             /alpha |
    rear axle O----+--------------------> x: vehicle heading
              L_f cos(alpha)

The heading error :math:`\alpha` is the angle between the vehicle heading and the line from the rear axle to the target. Since the controller treats :math:`L_f` as a chord, the circle through these two points has curvature

.. math::

   \kappa = \frac{1}{R} = \frac{2\sin(\alpha)}{L_f},

where :math:`R` is the circle radius. The bicycle model converts curvature into steering through :math:`\kappa = \tan(\delta) / WB`, where :math:`WB` is the wheelbase. Combining the two gives

.. math::

   \delta = \tan^{-1}\!\left(\frac{2 WB \sin(\alpha)}{L_f}\right).

The implementation computes the same relationship with ``atan2`` and clips the steering angle to ``MAX_STEER``. A target ahead of the rear axle on a straight path has :math:`\alpha = 0`, so the controller commands zero steering. A target to the left or right gives positive or negative curvature respectively.

In ``TargetCourse.search_target_index``, the controller starts at the nearest reference point and selects the first point whose distance from the rear axle is at least the lookahead distance. The lookahead distance is speed dependent, :math:`L_f = k v + L_{fc}`. Increasing speed therefore moves the target farther along the path and makes the steering response smoother. ``pure_pursuit_steer_control`` uses that target and the wheelbase to compute :math:`\delta`.

In reverse mode, ``State.direction`` reverses the steering sign. The forward geometry above still describes the controller because the code evaluates the target from the rear axle and applies the direction sign when calculating steering.

Code Link
~~~~~~~~~~~~~~~

.. autofunction:: PathTracking.pure_pursuit.pure_pursuit.pure_pursuit_steer_control


Reference
~~~~~~~~~~~

-  `A Survey of Motion Planning and Control Techniques for Self-driving
   Urban Vehicles <https://arxiv.org/abs/1604.07446>`_
