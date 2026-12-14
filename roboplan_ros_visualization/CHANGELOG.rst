^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package roboplan_ros_visualization
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.9.0 (2026-12-14)
------------------
* Add q_reference to markerFromJointTrajectory (`#96 <https://github.com/open-planning/roboplan-ros/issues/96>`_)
* Export roboplan_ros_visualizer; add missing deps (`#98 <https://github.com/open-planning/roboplan-ros/issues/98>`_)
* Pull create_geometry_marker out of RoboplanVisualizer (`#97 <https://github.com/open-planning/roboplan-ros/issues/97>`_)
* Contributors: Andrew Hoelscher

0.8.0 (2026-10-31)
------------------
* Use the system tl-expected before the roboplan::tl_expected alias (`#85 <https://github.com/open-planning/roboplan-ros/issues/85>`_)
* Remove lingering roboplan_simple_ik references outside tests (`#82 <https://github.com/open-planning/roboplan-ros/issues/82>`_)
* Contributors: Sebastian Castro, Tobias Fischer

0.7.0 (2026-09-19)
------------------
* Update Scene Construction Post SRDF Changes (`#76 <https://github.com/open-planning/roboplan-ros/issues/76>`_)
* Use helper function to load descriptions for Scene construction (`#66 <https://github.com/open-planning/roboplan-ros/issues/66>`_)
* Remove roboplan_core vs. roboplan CMakeLists conditionals (`#74 <https://github.com/open-planning/roboplan-ros/issues/74>`_)
* Robot visualization improvements (`#72 <https://github.com/open-planning/roboplan-ros/issues/72>`_)
* Fix rosdeps after roboplan_core package transition (`#73 <https://github.com/open-planning/roboplan-ros/issues/73>`_)
* Add stable ABI modules for nanobind bindings to match core roboplan (`#69 <https://github.com/open-planning/roboplan-ros/issues/69>`_)
* Consolidate build jobs as per roboplan (`#67 <https://github.com/open-planning/roboplan-ros/issues/67>`_)
* Contributors: Erik Holum, Sebastian Castro

0.6.1 (2026-08-20)
------------------
* Depend on typing_extensions via rosdep (`#62 <https://github.com/open-planning/roboplan-ros/issues/62>`_)
* Contributors: Sebastian Castro

0.6.0 (2026-07-31)
------------------
* Support macOS and Windows through Pixi (`#58 <https://github.com/open-planning/roboplan-ros/issues/58>`_)
* Contributors: Sebastian Castro, Erik Holum

0.5.1 (2026-07-13)
------------------
* Add Lyrical and Rolling pixi environments and CI jobs (`#54 <https://github.com/open-planning/roboplan-ros/issues/54>`_)
* Generic solve function in interactive IK and OInK example (`#52 <https://github.com/open-planning/roboplan-ros/issues/52>`_)
* Preview trajectory as line list marker (`#51 <https://github.com/open-planning/roboplan-ros/issues/51>`_)
* Allow visualizing joint groups (`#50 <https://github.com/open-planning/roboplan-ros/issues/50>`_)
* Bring in IK base frame fixes and RRT pipeline improvements (`#47 <https://github.com/open-planning/roboplan-ros/issues/47>`_)
* Bumping RoboPlan, dependencies, and no more pixi-build-ros (`#42 <https://github.com/open-planning/roboplan-ros/issues/42>`_)
* Add bindings documentation and CI check (`#37 <https://github.com/open-planning/roboplan-ros/issues/37>`_)
* Update RTD Docs, add a design philosophy (`#34 <https://github.com/open-planning/roboplan-ros/issues/34>`_)
* Update iMarker IK Backend (`#33 <https://github.com/open-planning/roboplan-ros/issues/33>`_)
* Convert the visualizer to cpp and add bindings (`#30 <https://github.com/open-planning/roboplan-ros/issues/30>`_)
* Docs: Add ReadTheDocs pages for C++ and Python API (`#28 <https://github.com/open-planning/roboplan-ros/issues/28>`_)
* Add JointState Mapping and Bindings for Type Conversion Functions (`#19 <https://github.com/open-planning/roboplan-ros/issues/19>`_)
* IK solutions in RViz with All Built-Ins (`#14 <https://github.com/open-planning/roboplan-ros/issues/14>`_)
* Contributors: Erik Holum, Sanjeev, Sebastian Castro
