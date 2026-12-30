:github_url: https://github.com/ros-controls/ros2_control/blob/{REPOS_FILE_BRANCH}/controller_manager/doc/clocks.rst

.. _clocks:

Different Clocks used by Controller Manager
===========================================

The controller manager internally uses the following two different clocks for a non-simulation setup:

- ``RCL_ROS_TIME``: This clock is used mostly in the non-realtime loops.
- ``RCL_STEADY_TIME``: This clock is used mostly in the realtime loops for the ``read``, ``update``, and ``write`` loops. However, when the controller manager is used in a simulation environment, the ``RCL_ROS_TIME`` clock is used for triggering the ``read``, ``update``, and ``write`` loops.

The ``time`` argument in the ``read`` and ``write`` methods of the hardware components is of type ``RCL_STEADY_TIME``, as most of the hardware expects the time to be monotonic and not affected by the system time changes. However, the ``time`` argument in the ``update`` method of the controller is of type ``RCL_ROS_TIME`` as the controller is the one that interacts with other nodes or topics to receive the commands or publish the state. This ``time`` argument can be used by the controllers to validate the received commands or to publish the state at the correct timestamp.
The ``period`` argument in the ``read``, ``update`` and ``write`` methods is calculated using the trigger clock of type ``RCL_STEADY_TIME`` so it is always monotonic.

Each controller can choose the arguments of its ``update`` method with two :ref:`controller parameters <doc/ros2_control/controller_manager/doc/userdoc:controller parameters>`:

- ``update_time_source``: ``now`` (default) samples the clock right before the controller is triggered. ``cycle_start`` uses the time at which the controller manager's ``update`` started, so all the controllers using it get the same timestamp within a cycle.
- ``update_period_source``: ``measured`` (default) is the time since the previous update of the controller. ``nominal`` is the constant ``1 / update_rate``. It hides the jitter from the controller, but it does not account for missed cycles.

.. code-block:: yaml

  my_controller:
    ros__parameters:
      update_time_source: cycle_start
      update_period_source: nominal

The parameters only change what the controller receives. The controller manager still schedules the controllers and computes their periodicity statistics with the measured period.

The reason behind using different clocks is to avoid the issues related to the effect of system time changes in the realtime loops. The ``ros2_control_node`` now also detects the overruns caused by the system time changes and longer execution times of the controllers and hardware components. The controller manager will print a warning message if the controller or hardware component misses the update cycle due to the system time changes or longer execution times.
