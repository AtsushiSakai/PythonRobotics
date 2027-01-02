Coverage path planner
---------------------

Grid based sweep
~~~~~~~~~~~~~~~~

This is a 2D grid based sweep coverage path planner simulation:

.. image:: https://github.com/AtsushiSakai/PythonRoboticsGifs/raw/master/PathPlanning/GridBasedSweepCPP/animation.gif

Code Link
+++++++++++++

.. autofunction:: PathPlanning.GridBasedSweepCPP.grid_based_sweep_coverage_path_planner.planning

Spiral Spanning Tree
~~~~~~~~~~~~~~~~~~~~

This is a 2D grid based spiral spanning tree coverage path planner simulation:

.. image:: https://github.com/AtsushiSakai/PythonRoboticsGifs/raw/master/PathPlanning/SpiralSpanningTreeCPP/animation1.gif
.. image:: https://github.com/AtsushiSakai/PythonRoboticsGifs/raw/master/PathPlanning/SpiralSpanningTreeCPP/animation2.gif
.. image:: https://github.com/AtsushiSakai/PythonRoboticsGifs/raw/master/PathPlanning/SpiralSpanningTreeCPP/animation3.gif

Code Link
+++++++++++++

.. autofunction:: PathPlanning.SpiralSpanningTreeCPP.spiral_spanning_tree_coverage_path_planner.main

Reference
+++++++++++++

- `Spiral-STC: An On-Line Coverage Algorithm of Grid Environments by a Mobile Robot <https://ieeexplore.ieee.org/abstract/document/1013479>`_


Wavefront path
~~~~~~~~~~~~~~

The wavefront planner assigns a cost to each free cell before choosing
a coverage order. On the eight-connected grid, ``distance_type="chessboard"``
counts every move as one. With ``distance_type="euclidean"``, an axial
move costs one and a diagonal move costs the square root of two.

In ``transform_type="path"`` mode, each step away from the source adds
``alpha`` times the distance from the departure cell to the nearest obstacle.
The weight must be nonnegative. A map without obstacles adds no penalty.
The transform expands the lowest cost first because a route with more steps
can cost less. Obstacles and unreachable cells keep infinite cost.

.. image:: https://github.com/AtsushiSakai/PythonRoboticsGifs/raw/master/PathPlanning/WavefrontCPP/animation1.gif
.. image:: https://github.com/AtsushiSakai/PythonRoboticsGifs/raw/master/PathPlanning/WavefrontCPP/animation2.gif
.. image:: https://github.com/AtsushiSakai/PythonRoboticsGifs/raw/master/PathPlanning/WavefrontCPP/animation3.gif

Code Link
+++++++++++++

.. autofunction:: PathPlanning.WavefrontCPP.wavefront_coverage_path_planner.wavefront

Reference
+++++++++++++

- `Planning paths of complete coverage of an unstructured environment by a mobile robot <https://pinkwink.kr/attachment/cfile3.uf@1354654A4E8945BD13FE77.pdf>`_


