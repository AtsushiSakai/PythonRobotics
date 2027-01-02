Pure pursuit tracking
---------------------

Path tracking simulation with pure pursuit steering control and PID
speed control.

.. image:: https://github.com/AtsushiSakai/PythonRoboticsGifs/raw/master/PathTracking/pure_pursuit/animation.gif

The red line is a target course, the green cross means the target point
for pure pursuit control, the blue line is the tracking.

Geometry
~~~~~~~~

The diagram below shows the ideal forward-motion geometry. Let :math:`d > 0`
be the actual distance from the rear axle :math:`O` to the target waypoint
:math:`T`. The target bearing :math:`\alpha` is the angle from the vehicle
heading to the line from :math:`O` to :math:`T`.

.. code-block:: text

                 y
                 ^
                 |       T: target waypoint
                 |      *
                 |     /|
                 |  d / | d sin(alpha)
                 |   /  |
                 |  /   |
                 | /    |
                 |/alpha|
     rear axle O +------+--------------> x: vehicle heading
                   d cos(alpha)

Pure pursuit chooses the circular arc through :math:`O` and :math:`T` that
is tangent to the vehicle heading at :math:`O`. Its center therefore lies on
the vehicle's :math:`y` axis. For signed turning radius :math:`R`, the target
coordinates give :math:`d^2 = 2 R d \sin(\alpha)`, so the signed curvature is

.. math::

   \kappa = \frac{1}{R} = \frac{2\sin(\alpha)}{d}.

The bicycle model converts curvature into steering through
:math:`\kappa = \tan(\delta) / WB`, where :math:`WB` is the wheelbase.
Combining the two gives the ideal steering angle

.. math::

   \delta = \tan^{-1}\!\left(\frac{2 WB \sin(\alpha)}{d}\right).

A target directly ahead has :math:`\alpha = 0`, giving zero curvature and
zero steering in the straight-line limit. A target to the left or right gives
positive or negative curvature respectively.

The implementation computes a speed-dependent nominal lookahead distance
:math:`L_f = k v + L_{fc}`. ``TargetCourse.search_target_index`` starts at the
nearest reference waypoint and advances until the distance from the rear axle
is at least :math:`L_f`, or the final waypoint is reached. It returns the
selected index and the nominal :math:`L_f`. Discrete waypoint spacing and the
end of the path can make the actual target distance :math:`d` differ from
:math:`L_f`.

``pure_pursuit_steer_control`` substitutes the nominal :math:`L_f` for
:math:`d` in the steering equation and evaluates it with ``atan2``. The
resulting commanded circle can therefore miss the selected waypoint. The
function applies ``State.direction`` to reverse the steering sign in reverse
mode, then clips the angle to ``MAX_STEER``.

Code Link
~~~~~~~~~~~~~~~

.. autofunction:: PathTracking.pure_pursuit.pure_pursuit.pure_pursuit_steer_control


Reference
~~~~~~~~~~~

-  `A Survey of Motion Planning and Control Techniques for Self-driving
   Urban Vehicles <https://arxiv.org/abs/1604.07446>`_
