:github_url: https://github.com/ros-controls/ros2_control/blob/{REPOS_FILE_BRANCH}/doc/release_notes.rst

Release Notes: Kilted Kaiju to Lyrical Luth
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

This list summarizes important changes between Kilted Kaiju (previous) and Lyrical Luth (current) releases.

controller_interface
********************
* ``IMUSensor`` and ``PoseSensor`` now report NaN for each field until its first successful read. Later timeouts keep that field's last reading. (`#3902 <https://github.com/ros-controls/ros2_control/issues/3902>`__)
* The new ``MagneticFieldSensor`` semantic component provides an interface for reading data from magnetometers. (`#2627 <https://github.com/ros-controls/ros2_control/pull/2627>`__)
* The controller_manager will now deactivate the entire controller chain if a controller in the chain fails during the update cycle. `(#2681 <https://github.com/ros-controls/ros2_control/pull/2681>`__)
* The update rate of the controller will now be approximated to a closer achievable frequency, when its frequency is not achievable with the current controller manager update rate. (`#2828 <https://github.com/ros-controls/ros2_control/pull/2828>`__)
* The lifecycle ID is cached internally in the controller to avoid calls to get_lifecycle_state() in the real-time control loop. (`#2884 <https://github.com/ros-controls/ros2_control/pull/2884>`__)
* Added 2 new interface_configuration_types: ``INDIVIDUAL_BEST_EFFORT`` and ``REGEX``. These allow for more flexible controller interface configurations. (`#2902 <https://github.com/ros-controls/ros2_control/pull/2902>`__)
  ``REGEX`` entries may mix plain interface names with patterns, and an interface matched by several entries is claimed only once. (`#3810 <https://github.com/ros-controls/ros2_control/pull/3810>`__)
* Added new methods ``on_export_state_interfaces_list`` and ``on_export_reference_interfaces_list`` are added exporting the interface pointers for chainable controller. (`#2988 <https://github.com/ros-controls/ros2_control/pull/2988>`__)
* The controller parameters ``update_rate``, ``is_async`` and ``type`` are now declared via ``generate_parameter_library``, so they come with a description and are documented in the :ref:`controller_manager user doc <doc/ros2_control/controller_manager/doc/userdoc:controller parameters>`. The deprecated ``thread_priority`` controller parameter is removed. (`#3782 <https://github.com/ros-controls/ros2_control/pull/3782>`__)
* Raising a controller's ``update_rate`` again after lowering it now takes effect on cleanup and configure. The rate is capped to the controller manager's rate instead of the controller's previous rate. (`#3937 <https://github.com/ros-controls/ros2_control/pull/3937>`__)

controller_manager
******************
* The ``bcolors`` class now respects the ``RCUTILS_COLORIZED_OUTPUT`` environment
  variable to automatically disable colors in non-TTY and CI environments.
* New parameters ``diagnostics.controller_manager.window_duration``, ``diagnostics.controllers.window_duration`` and ``diagnostics.hardware_components.window_duration`` make the periodicity diagnostics (and the execution time diagnostics of the controllers and hardware components) judge the last ``window_duration`` seconds instead of all cycles since startup, so a single slow cycle at bring-up no longer holds the diagnostic in ``WARN`` or ``ERROR`` for the rest of the run. The since-startup statistics are still reported, and the recent ones are added as ``periodicity.recent`` and ``execution_time.recent``. The default ``-1.0`` keeps the previous behavior. (`#3749 <https://github.com/ros-controls/ros2_control/pull/3749>`__)
* The default strictness for ``switch_controller`` is changed to ``strict``. (`#2742 <https://github.com/ros-controls/ros2_control/pull/2742>`__)
* A new parameter ``handle_exceptions`` is added to the controller manager to control whether exceptions thrown by controllers during update are caught and handled internally or propagated. (`#2807 <https://github.com/ros-controls/ros2_control/pull/2807>`__)
* The ``spawner`` now supports per controller arguments, while parsing the arguments for multiple controllers using ``--controller`` option. (`#2895 <https://github.com/ros-controls/ros2_control/pull/2895>`__)
* Added new ``cleanup_controller`` service to the controller manager to allow cleaning up controllers from external clients. (`#2414 <https://github.com/ros-controls/ros2_control/pull/2414>`__)
* Removed forwarding of the controller manager's ros arguments to the controllers via NodeOptions. (`#3016 <https://github.com/ros-controls/ros2_control/pull/3016>`__)
* The ``spawner`` now forwards all the parameter files parsed to the spawner node to the spawned controllers. This would support ``allow_substs`` approach. (`#3136 <https://github.com/ros-controls/ros2_control/pull/3136>`__)
* ``configure_controller`` no longer implicitly cleans up an ``inactive`` controller before configuring; it now strictly requires the ``unconfigured`` state and returns an error otherwise. (`#3196 <https://github.com/ros-controls/ros2_control/pull/3196>`__)
* The ``spawner`` skips configuring an already configured controller. Use the new ``--reconfigure`` argument to cleanup and configure it again. (`#3196 <https://github.com/ros-controls/ros2_control/pull/3196>`__)
* The ``spawner`` now unloads a controller that fails to configure, so it can be spawned again with fixed parameters. Use ``--no-unload-on-configure-failure`` to leave it loaded in the ``unconfigured`` state. (`#3899 <https://github.com/ros-controls/ros2_control/pull/3899>`__)
* The ``spawner`` and ``ros2 control load_controller`` now accept parameter files with the controller namespace split across nested keys (e.g. ``/ns: {controller: {ros__parameters: ...}}``), with or without the leading slash, and match entries (including ``/*`` and ``/**`` wildcards anywhere in the name) and their precedence the same way as ``rclcpp``. (`#3719 <https://github.com/ros-controls/ros2_control/pull/3719>`__)
* The controller manager now resolves its clocks once per cycle instead of once per controller in the real-time update loop, reducing the per-controller overhead. (`#3754 <https://github.com/ros-controls/ros2_control/pull/3754>`__)
* The ``list_hardware_interfaces`` and ``list_hardware_components`` services now scale linearly with the number of interfaces, making them significantly faster on robots with many interfaces. (`#3755 <https://github.com/ros-controls/ros2_control/pull/3755>`__)
* The real-time fallback path no longer re-queries every controller's command interface configuration once per fallback interface when a controller fails. (`#3756 <https://github.com/ros-controls/ros2_control/pull/3756>`__)
* Controllers without chain relationships are now updated in the order they were loaded, instead of an unspecified order. (`#3781 <https://github.com/ros-controls/ros2_control/pull/3781>`__)
* Controllers can remap the interfaces they claim with the ``remap.command_interfaces`` and ``remap.state_interfaces`` parameters, e.g. ``"joint1/effort:=joint1/torque"``, without changes in the controller. See :ref:`controller_manager <controller_manager_userdoc>` for details. (`#3880 <https://github.com/ros-controls/ros2_control/pull/3880>`__)
* ``hardware_spawner`` now exits with a nonzero status if any requested component is missing or fails to reach the requested state.
  It still attempts the remaining components. (`#3779 <https://github.com/ros-controls/ros2_control/pull/3779>`__)
* With ``hardware_synchronization.expect_blocking_read_write``, the control loop now sleeps periodically at ``update_rate`` without warning when a cycle didn't block while no hardware component is ``active``, instead of spinning at ``minimum_cycle_time``. (`#3825 <https://github.com/ros-controls/ros2_control/pull/3825>`__)
* When a ``STRICT`` switch fails, the controllers that were active before it and were restarted successfully in it are activated again with ``BEST_EFFORT``, so some of them may stay inactive. A restarted controller that failed itself is not retried, and controllers the switch only deactivated stay inactive. A restored chainable controller is in chained mode only if a controller that stays active or another restored controller uses its reference interfaces, and a restored controller is deactivated again if its chained mode no longer matches or it uses a reference or state interface of a controller that did not come back. (`#3827 <https://github.com/ros-controls/ros2_control/pull/3827>`__)
* A controller's ``<controller_name>.stats/*`` statistics are now registered only once it is successfully added, so a failed or duplicate load no longer leaves stale or duplicate entries. Controllers added through ``add_controller`` now also get these statistics. (`#3879 <https://github.com/ros-controls/ros2_control/pull/3879>`__)
* The launch test helpers of ``controller_manager.test_utils`` moved to the new ``controller_manager_testing`` package. ``controller_manager.test_utils`` still re-exports them with a ``FutureWarning`` and will be removed after Lyrical. Then ``controller_manager`` also drops its runtime dependency on ``controller_manager_testing``, so installing it no longer pulls in ``launch_testing_ros`` and ``launch_testing``. See the migration guide. (`#3819 <https://github.com/ros-controls/ros2_control/issues/3819>`__)
* New parameters ``publish_introspection_data`` and ``publish_statistics`` turn off the publishing on the ``~/introspection_data`` and ``~/statistics`` topics, which saves time in the real-time loop and the CPU usage of the publisher threads. Both are ``true`` by default. (`#3953 <https://github.com/ros-controls/ros2_control/pull/3953>`__)

hardware_interface
******************
* The lifecycle ID is cached internally in the controller to avoid calls to get_lifecycle_state() in the real-time control loop. (`#2884 <https://github.com/ros-controls/ros2_control/pull/2884>`__)
* ``LoanedCommandInterface`` and ``LoanedStateInterface`` can be loaned under an alias name, and ``ResourceManager::claim_command_interface`` / ``claim_state_interface`` have overloads taking it. ``get_name()``, ``get_prefix_name()`` and ``get_interface_name()`` return the alias, and the new ``get_handle_name()`` returns the name of the underlying handle. This is used for interface remapping and breaks ABI. (`#3880 <https://github.com/ros-controls/ros2_control/pull/3880>`__)
* Handles now also support ``float32``, ``uint8``, ``int8``, ``uint16``, ``int16``, ``uint32``, ``int32`` data types in addition to double and bool. (`#2879 <https://github.com/ros-controls/ros2_control/pull/2879>`__)
* ``CommandInterface::is_limited()`` now returns ``bool`` by value instead of ``const bool &``, as the limited flag is now atomic to avoid a data race with the introspection sampler. (`#3618 <https://github.com/ros-controls/ros2_control/issues/3618>`__)
* The dependency on ``libstatistics_collector`` is removed, as it is no longer available from ROS 2 Rolling onwards. The ``StatisticData`` struct is now provided as ``ros2_control::StatisticData`` in ``hardware_interface/types/statistic_data.hpp``. (`#3772 <https://github.com/ros-controls/ros2_control/pull/3772>`__)
* Mock hardware (``mock_components/GenericSystem``) supports the ``self_paced`` scheduling policy of async components. Its ``read()`` waits one period of ``rw_rate``, the same as a real hardware with a blocking ``read()``.
* ``on_error()`` of a hardware component is no longer called a second time when it returns ``FAILURE`` or ``ERROR`` after a failed ``read()``/``write()``. (`#3791 <https://github.com/ros-controls/ros2_control/pull/3791>`__)
* Handles now also support ``uint64`` and ``int64`` data types. They are not castable to double and are therefore not included in the introspection. (`#3806 <https://github.com/ros-controls/ros2_control/issues/3806>`__)
* The new real-time safe ``ResourceManager::has_active_components()`` tells whether any hardware component is ``active``. (`#3825 <https://github.com/ros-controls/ros2_control/pull/3825>`__)
* A ``TimeWindowStatistics`` type is added next to ``MovingAverageStatistics``: average, minimum, maximum and standard deviation over the samples of the last ``window_duration`` seconds, in constant memory independent of the sample rate. The hardware components collect their read/write periodicity and execution time in it too, exposed as ``HardwareComponentStatisticsData::recent_periodicity`` and ``HardwareComponentStatisticsData::recent_execution_time`` and enabled through ``ResourceManagerParams::hardware_components_statistics_window_duration``. The read and write execution times of asynchronous components are now recorded once per completed read or write, instead of being repeated on every cycle while the async thread is busy or stalled (e.g. with the ``detached`` scheduling policy). (`#3749 <https://github.com/ros-controls/ros2_control/pull/3749>`__)
* ``sdformat_urdf`` is now a test dependency instead of a runtime dependency, so installs of ``hardware_interface`` no longer pull in SDFormat and the Gazebo libraries. If an SDF robot description fails to parse, the error now points to ``sdformat_urdf``. See the migration guide if you use SDF descriptions without ``gz_ros2_control``. (`#3820 <https://github.com/ros-controls/ros2_control/issues/3820>`__)
* ``ros2_control_node`` no longer aborts when loading the hardware fails after some interfaces were already imported. It keeps waiting for a corrected robot description. (`#3940 <https://github.com/ros-controls/ros2_control/issues/3940>`__)

joint_limits
************
* When a position command is beyond a soft limit, the ``JointSoftLimiter`` now moves it back towards the soft limit at no more than ``max_velocity`` instead of jumping straight to the soft limit in one update, so the hard velocity limit is always respected. (`#3798 <https://github.com/ros-controls/ros2_control/pull/3798>`__)

ros2controlcli
**************
* Added CLI support for invoking controller cleanup. (`#2414 <https://github.com/ros-controls/ros2_control/pull/2414>`__)
* Add option ``--all-inactive`` to ``unload_controller`` verb. (`#3466 <https://github.com/ros-controls/ros2_control/pull/3466>`__)
* ``ros2 control switch_controllers --switch-timeout`` now parses its argument as a float so passing a value no longer passes a string to ``rclpy.duration.Duration``.

rqt_controller_manager
**********************
* Service calls no longer block the GUI. A controller manager that stops responding is deselected automatically, and failed context-menu actions are logged instead of freezing the GUI. (`#3732 <https://github.com/ros-controls/ros2_control/pull/3732>`__)

transmission_interface
**********************
* The ``simple_transmission`` and ``differential_transmission`` now also support the ``force`` interface (`#2588 <https://github.com/ros-controls/ros2_control/pull/2588>`_).
