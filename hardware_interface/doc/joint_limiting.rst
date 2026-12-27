:github_url: https://github.com/ros-controls/ros2_control/blob/{REPOS_FILE_BRANCH}/hardware_interface/doc/joint_limiting.rst

.. _joint_limiting:


Joint Limiting for ros2_control
---------------------------------------------------------

ros2_control provides several mechanisms to handle joint limits for different hardware interfaces.

Enable Joint Limits
#####################

There exists several ways in controlling the joint limits handling in ros2_control:

* globally for all interfaces of all hardware components via the ``ros2_control_node`` parameter ``enforce_command_limits``, for details see :ref:`here <doc/ros2_control/controller_manager/doc/userdoc:parameters>`.
* for all interfaces of a joint

  .. code-block:: xml

      <joint name="joint1">
        ...
        <limits enable="false"/>
        ...
      </joint>
* for a single interface of a joint

  .. code-block:: xml

      <joint name="joint1">
        ...
        <command_interface name="position">
          <limits enable="false"/>
        </command_interface>
        ...
      </joint>

If joint limits are active for a specific interface, the controller_manger will print a similar message on startup:

  .. code-block:: text

    [controller_manager]: Using JointLimiter for joint 'joint1' in hardware 'RRBot' : '  has position limits: true [-1, 1]
    [ros2_control_node-1]   has velocity limits: true [1]
    [ros2_control_node-1]   has acceleration limits: false [nan]
    [ros2_control_node-1]   has deceleration limits: false [nan]
    [ros2_control_node-1]   has jerk limits: false [nan]
    [ros2_control_node-1]   has effort limits: true [100]
    [ros2_control_node-1]   angle wraparound: true'

Configuration of Limits
########################
With ``enforce_command_limits`` enabled, the controller manager declares hard limit parameters for every joint with limiters:

* ``joint_limits.<joint>.has_position_limits``, ``min_position``, ``max_position``
* ``joint_limits.<joint>.has_velocity_limits``, ``max_velocity``
* ``joint_limits.<joint>.has_acceleration_limits``, ``max_acceleration``
* ``joint_limits.<joint>.has_deceleration_limits``, ``max_deceleration``
* ``joint_limits.<joint>.has_jerk_limits``, ``max_jerk``
* ``joint_limits.<joint>.has_effort_limits``, ``max_effort``
* ``joint_limits.<joint>.angle_wraparound``

Their defaults are the limits from the robot description. Parameters can only tighten those limits:
decreasing maximum values, moving position bounds inwards, or adding limits that were not present in the robot description.
Requests that would loosen a limit are clamped at startup and rejected by the parameter callback at runtime.
Values that cannot be used (non-finite position bounds, ``min_position >= max_position``, non-finite or negative enabled maxima) are rejected at runtime and ignored at startup.
Soft limits are not configurable through these parameters.

.. code-block:: yaml

  controller_manager:
    ros__parameters:
      joint_limits:
        joint1:
          has_position_limits: true
          min_position: -0.5
          max_position: 0.5
          max_velocity: 0.4

The ``joint_limits.<joint>.*`` parameters follow the same conventions as the parameters used by controllers, so an existing controller parameter block can be moved to the controller manager without changes, except that it cannot relax the robot description limits.

Description of the Limiter Algorithms
######################################
tba
