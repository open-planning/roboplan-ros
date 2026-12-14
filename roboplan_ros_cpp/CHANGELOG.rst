^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package roboplan_ros_cpp
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.9.0 (2026-12-14)
------------------
* Support multi-DOF joints in joint state conversion (`#100 <https://github.com/open-planning/roboplan-ros/issues/100>`_)
* Convert continuous, planar and floating joints in trajectory conversions (`#94 <https://github.com/open-planning/roboplan-ros/issues/94>`_)
* Keep joints missing from the JointState in fromJointState (`#93 <https://github.com/open-planning/roboplan-ros/issues/93>`_)
* Contributors: Ortisa Poci, Michela Cavuoto

0.8.0 (2026-10-31)
------------------
* Use the system tl-expected before the roboplan::tl_expected alias (`#85 <https://github.com/open-planning/roboplan-ros/issues/85>`_)
* Contributors: Tobias Fischer

0.7.0 (2026-09-19)
------------------
* Update Scene Construction Post SRDF Changes (`#76 <https://github.com/open-planning/roboplan-ros/issues/76>`_)
* Use helper function to load descriptions for Scene construction (`#66 <https://github.com/open-planning/roboplan-ros/issues/66>`_)
* Remove roboplan_core vs. roboplan CMakeLists conditionals (`#74 <https://github.com/open-planning/roboplan-ros/issues/74>`_)
* Fix rosdeps after roboplan_core package transition (`#73 <https://github.com/open-planning/roboplan-ros/issues/73>`_)
* Add stable ABI modules for nanobind bindings to match core roboplan (`#69 <https://github.com/open-planning/roboplan-ros/issues/69>`_)
* Consolidate build jobs as per roboplan (`#67 <https://github.com/open-planning/roboplan-ros/issues/67>`_)
* Include thread safety branch (`#63 <https://github.com/open-planning/roboplan-ros/issues/63>`_)
* Contributors: Erik Holum, Sebastian Castro

0.6.1 (2026-08-20)
------------------
* Depend on typing_extensions via rosdep (`#62 <https://github.com/open-planning/roboplan-ros/issues/62>`_)
* Contributors: Sebastian Castro

0.6.0 (2026-07-31)
------------------
* Support macOS and Windows through Pixi (`#58 <https://github.com/open-planning/roboplan-ros/issues/58>`_)
* Add mujoco_ros2_control option and gripper open/close to examples (`#57 <https://github.com/open-planning/roboplan-ros/issues/57>`_)
* Contributors: Sebastian Castro, Erik Holum

0.5.1 (2026-07-13)
------------------
* Add Lyrical and Rolling pixi environments and CI jobs (`#54 <https://github.com/open-planning/roboplan-ros/issues/54>`_)
* Update RoboPlan to 0.4.0 with additional fixes (`#46 <https://github.com/open-planning/roboplan-ros/issues/46>`_)
* Bumping RoboPlan, dependencies, and no more pixi-build-ros (`#42 <https://github.com/open-planning/roboplan-ros/issues/42>`_)
* Update type conversions for new RoboPlan mimic behavior (`#40 <https://github.com/open-planning/roboplan-ros/issues/40>`_)
* Add bindings documentation and CI check (`#37 <https://github.com/open-planning/roboplan-ros/issues/37>`_)
* Update RTD Docs, add a design philosophy (`#34 <https://github.com/open-planning/roboplan-ros/issues/34>`_)
* Update iMarker IK Backend (`#33 <https://github.com/open-planning/roboplan-ros/issues/33>`_)
* Convert the visualizer to cpp and add bindings (`#30 <https://github.com/open-planning/roboplan-ros/issues/30>`_)
* Docs: Add ReadTheDocs pages for C++ and Python API (`#28 <https://github.com/open-planning/roboplan-ros/issues/28>`_)
* Install nanobind from rosdep and pixi (`#26 <https://github.com/open-planning/roboplan-ros/issues/26>`_)
* Add missing rosdeps for controller installs (`#21 <https://github.com/open-planning/roboplan-ros/issues/21>`_)
* Add JointState Mapping and Bindings for Type Conversion Functions (`#19 <https://github.com/open-planning/roboplan-ros/issues/19>`_)
* IK solutions in RViz with All Built-Ins (`#14 <https://github.com/open-planning/roboplan-ros/issues/14>`_)
* Add Franka RViz + ros2_control mock hardware example (`#10 <https://github.com/open-planning/roboplan-ros/issues/10>`_)
* Add Docker builds and CI for remaining ROS distros (`#9 <https://github.com/open-planning/roboplan-ros/issues/9>`_)
* Initial workspace and base package setup (`#3 <https://github.com/open-planning/roboplan-ros/issues/3>`_)
* Contributors: Erik Holum, Ola Ghattas, Sanjeev, Sebastian Castro
