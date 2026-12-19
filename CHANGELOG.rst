^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for the kangaroo-x2-ros2 packages
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Unreleased
----------

Safety
~~~~~~
* The robot now stops when no ``cmd_vel`` message is received for
  ``general.cmd_vel_timeout_sec`` seconds (new parameter, default ``0.5``;
  ``0`` disables the timeout). Previously the last command was kept forever.
* The robot no longer resumes its previous speed when the node is
  reactivated: setpoints are reset on activation and deactivation.
* The motors are now powered down and the serial port released also on
  ``shutdown`` from the active state, on lifecycle errors and when the node
  is destroyed. On Ctrl+C a zero speed is commanded before exiting.
* ``cmd_vel`` messages containing NaN or infinite values are ignored;
  out-of-range values are clamped.

Fixes
~~~~~
* Fixed a crash of the whole component container on Ctrl+C.
* Activation and deactivation no longer hang forever when the controller
  does not answer (unpowered, wrong address, cable unplugged):
  ``comm.timeout_msec`` is now applied to every command. A failed activation
  returns ``FAILURE`` and can be retried.
* Unplugging the USB adapter no longer terminates the process.
* Communication errors are no longer reported as measured speeds.
* After a serial timeout or a power cycle of the controller, the channel is
  restarted automatically (at most once per second). Control errors are not
  cleared automatically.
* The ``cfg_path`` launch argument is now used: custom configuration files
  were ignored.
* The ``general.control_freq`` parameter is now read.
* The node can be reconnected to the serial port after a deactivation.
* The default serial port is ``/dev/ttyUSB0`` instead of ``/dev/tty0``
  (the Linux console).
* The default node name is ``kangaroo_x2`` instead of ``lidar_node``.

Changes
~~~~~~~
* All parameters are validated when the node is configured; invalid values
  make the ``configure`` transition fail with an explicit error message.
* ``diff_drive.max_drive_accel``, ``diff_drive.max_turn_accel`` and
  ``comm.timeout_msec`` are now read-only: changing them at runtime had no
  effect.
* Diagnostics now report controller errors for each channel and the
  ``cmd_vel`` timeout status.
* Communication error messages are throttled to one per second.
* The packages build on ROS 2 distributions other than Humble (with a
  warning), e.g. Jazzy.
* Requires C++17. Added the missing ``geometry_msgs`` and ``lifecycle_msgs``
  dependencies and the ``libserial-dev`` system dependency.
* Updated ``lib-kangaroo-x2-cpp`` (serial I/O and timeout hardening).

0.1.0 (2024-03-10)
------------------
* First version of the ``kangaroo_x2_component`` lifecycle component:
  configuration from parameters, Kangaroo x2 initialization in mixed mode
  (drive and turn channels), velocity control from ``cmd_vel``, speed
  feedback and diagnostics.
* ``kangaroo_x2_bringup`` package with the launch file and the default
  parameters.
* ``kangaroo_x2_ros2`` meta-package.
* Odometry calculation started (work in progress, not published yet).
