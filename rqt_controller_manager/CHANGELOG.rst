^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rqt_controller_manager
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

4.51.0 (2026-12-25)
-------------------
* Fix rqt_controller_manager test blocking on rmw_fastrtps response wait (backport `#3889 <https://github.com/ros-controls/ros2_control/issues/3889>`_) (`#3893 <https://github.com/ros-controls/ros2_control/issues/3893>`_)
* Make service calls of rqt_controller_manager asynchronous (backport `#3732 <https://github.com/ros-controls/ros2_control/issues/3732>`_) (`#3881 <https://github.com/ros-controls/ros2_control/issues/3881>`_)
* Contributors: mergify[bot]

4.50.0 (2026-11-02)
-------------------
* Deselect unreachable controller manager in rqt_controller_manager (`#3725 <https://github.com/ros-controls/ros2_control/issues/3725>`_) (`#3740 <https://github.com/ros-controls/ros2_control/issues/3740>`_)
* Fix controller type lookup in rqt_controller_manager (`#3723 <https://github.com/ros-controls/ros2_control/issues/3723>`_) (`#3737 <https://github.com/ros-controls/ros2_control/issues/3737>`_)
* Fix hang and client leak in rqt_controller_manager parameter calls (`#3722 <https://github.com/ros-controls/ros2_control/issues/3722>`_) (`#3734 <https://github.com/ros-controls/ros2_control/issues/3734>`_)
* refactor: replace deprecated ros2param API with native rclpy parameter clients (`#3210 <https://github.com/ros-controls/ros2_control/issues/3210>`_) (`#3742 <https://github.com/ros-controls/ros2_control/issues/3742>`_)
* Include what you use/review (backport `#3696 <https://github.com/ros-controls/ros2_control/issues/3696>`_) (`#3704 <https://github.com/ros-controls/ros2_control/issues/3704>`_)
* Contributors: mergify[bot]

4.49.0 (2026-10-05)
-------------------
* Wait for the rqt node instead of sleeping a fixed 2s (`#3592 <https://github.com/ros-controls/ros2_control/issues/3592>`_) (`#3607 <https://github.com/ros-controls/ros2_control/issues/3607>`_)
* Contributors: mergify[bot]

4.48.1 (2026-09-08)
-------------------

4.48.0 (2026-09-02)
-------------------

4.47.0 (2026-08-10)
-------------------
* rqt_cm: Robustify test and fix shutdown races (backport `#3396 <https://github.com/ros-controls/ros2_control/issues/3396>`_) (`#3464 <https://github.com/ros-controls/ros2_control/issues/3464>`_)
* Contributors: mergify[bot]

4.46.0 (2026-07-01)
-------------------

4.45.2 (2026-05-12)
-------------------

4.45.1 (2026-04-24)
-------------------

4.45.0 (2026-04-17)
-------------------

4.44.0 (2026-04-02)
-------------------
* [rqt_controller_manager] show update_rate and is_async in details window (`#3154 <https://github.com/ros-controls/ros2_control/issues/3154>`_) (`#3158 <https://github.com/ros-controls/ros2_control/issues/3158>`_)
* Contributors: mergify[bot]

4.43.0 (2026-02-03)
-------------------

4.42.2 (2026-01-10)
-------------------

4.42.1 (2025-12-30)
-------------------

4.42.0 (2025-12-29)
-------------------
* Use proper cleanup transition (`#2917 <https://github.com/ros-controls/ros2_control/issues/2917>`_) (`#2922 <https://github.com/ros-controls/ros2_control/issues/2922>`_)
* Contributors: mergify[bot]

4.41.0 (2025-12-10)
-------------------

4.40.0 (2025-12-01)
-------------------

4.39.2 (2025-11-09)
-------------------

4.39.1 (2025-11-03)
-------------------

4.39.0 (2025-10-27)
-------------------

4.38.0 (2025-10-03)
-------------------

4.37.0 (2025-09-12)
-------------------

4.36.0 (2025-08-26)
-------------------

4.35.0 (2025-07-31)
-------------------
* Fix wrong strict arg of switch_controllers method (`#2410 <https://github.com/ros-controls/ros2_control/issues/2410>`_) (`#2411 <https://github.com/ros-controls/ros2_control/issues/2411>`_)
* Contributors: mergify[bot]

4.34.0 (2025-07-21)
-------------------

4.33.0 (2025-07-02)
-------------------

4.32.0 (2025-06-06)
-------------------

4.31.0 (2025-05-24)
-------------------

4.30.0 (2025-05-21)
-------------------

4.29.0 (2025-05-04)
-------------------
* Add consistent transitions for controllers in rqt_controller_manager (`#2163 <https://github.com/ros-controls/ros2_control/issues/2163>`_)
* Contributors: Soham Patil

4.28.1 (2025-04-17)
-------------------

4.28.0 (2025-04-10)
-------------------
* Update `rqt_controller_manager` controller state color scheme to match list_controllers color scheme (`#2143 <https://github.com/ros-controls/ros2_control/issues/2143>`_)
* Improve package descriptions & update maintainers (`#2103 <https://github.com/ros-controls/ros2_control/issues/2103>`_)
* Contributors: Bence Magyar, Soham Patil

4.27.0 (2025-03-01)
-------------------

4.26.0 (2025-02-07)
-------------------

4.25.0 (2025-01-29)
-------------------

4.24.0 (2025-01-13)
-------------------

4.23.0 (2024-12-29)
-------------------

4.22.0 (2024-12-20)
-------------------

4.21.0 (2024-12-06)
-------------------

4.20.0 (2024-11-08)
-------------------

4.19.0 (2024-10-26)
-------------------
* fix: call configure_controller  on 'unconfigured' state instead load_controller (`#1794 <https://github.com/ros-controls/ros2_control/issues/1794>`_)
* Contributors: Santosh Govindaraj

4.18.0 (2024-10-07)
-------------------

4.17.0 (2024-09-11)
-------------------

4.16.1 (2024-08-24)
-------------------

4.16.0 (2024-08-22)
-------------------

4.15.0 (2024-08-05)
-------------------

4.14.0 (2024-07-23)
-------------------

4.13.0 (2024-07-08)
-------------------

4.12.0 (2024-07-01)
-------------------
* [rqt_controller_manager] Add hardware components (`#1455 <https://github.com/ros-controls/ros2_control/issues/1455>`_)
* Contributors: Christoph Fröhlich

4.11.0 (2024-05-14)
-------------------

4.10.0 (2024-05-08)
-------------------

4.9.0 (2024-04-30)
------------------

4.8.0 (2024-03-27)
------------------
* Fix rqt_controller_manager for non-humble (`#1454 <https://github.com/ros-controls/ros2_control/issues/1454>`_)
* Add cm as dependency to rqt_cm (`#1447 <https://github.com/ros-controls/ros2_control/issues/1447>`_)
* Contributors: Christoph Fröhlich

4.7.0 (2024-03-22)
------------------
* Codeformat from new pre-commit config (`#1433 <https://github.com/ros-controls/ros2_control/issues/1433>`_)
* rqt_controller_manager compatibility for humble (`#1429 <https://github.com/ros-controls/ros2_control/issues/1429>`_)
* Contributors: Christoph Fröhlich

4.6.0 (2024-03-02)
------------------
* [CI] Code coverage + pre-commit (`#1413 <https://github.com/ros-controls/ros2_control/issues/1413>`_)
* Contributors: Christoph Fröhlich

4.5.0 (2024-02-12)
------------------

4.4.0 (2024-01-31)
------------------

4.3.0 (2024-01-20)
------------------
* Fix rqt controller manager crash on ros2_control restart (`#1273 <https://github.com/ros-controls/ros2_control/issues/1273>`_)
* Contributors: Sai Kishor Kothakota

4.2.0 (2023-12-12)
------------------

4.1.0 (2023-11-30)
------------------

4.0.0 (2023-11-21)
------------------

3.21.0 (2023-11-06)
-------------------

3.20.0 (2023-10-31)
-------------------

3.19.1 (2023-10-04)
-------------------

3.19.0 (2023-10-03)
-------------------

3.18.0 (2023-08-17)
-------------------

3.17.0 (2023-08-07)
-------------------

3.16.0 (2023-07-09)
-------------------

3.15.0 (2023-06-23)
-------------------

3.14.0 (2023-06-14)
-------------------

3.13.0 (2023-05-18)
-------------------

3.12.2 (2023-04-29)
-------------------

3.12.1 (2023-04-14)
-------------------

3.12.0 (2023-04-02)
-------------------

3.11.0 (2023-03-22)
-------------------

3.10.0 (2023-03-16)
-------------------

3.9.1 (2023-03-09)
------------------

3.9.0 (2023-02-28)
------------------

3.8.0 (2023-02-10)
------------------
* 🖤 Add Black formatter for Python files. (`#936 <https://github.com/ros-controls/ros2_control/issues/936>`_)
* Contributors: Dr. Denis

3.7.0 (2023-01-24)
------------------

3.6.0 (2023-01-12)
------------------
* 🔧 Fixes and updated on pre-commit hooks and their action (`#890 <https://github.com/ros-controls/ros2_control/issues/890>`_)
* Contributors: Denis Štogl

3.5.1 (2023-01-06)
------------------

3.5.0 (2022-12-06)
------------------

3.4.0 (2022-11-27)
------------------
* rqt controller manager ros 2 port (`#813 <https://github.com/ros-controls/ros2_control/issues/813>`_)
* Contributors: Kenji Brameld

3.3.0 (2022-11-15)
------------------

3.2.0 (2022-10-15)
------------------

3.1.0 (2022-10-05)
------------------

3.0.0 (2022-09-19)
------------------

2.14.0 (2022-09-04)
-------------------

2.13.0 (2022-08-03)
-------------------

2.12.1 (2022-07-14)
-------------------

2.12.0 (2022-07-09)
-------------------

2.11.0 (2022-07-03)
-------------------

2.10.0 (2022-06-18)
-------------------

2.9.0 (2022-05-19)
------------------

2.8.0 (2022-05-13)
------------------

2.7.0 (2022-04-29)
------------------

2.6.0 (2022-04-20)
------------------

2.5.0 (2022-03-25)
------------------

2.4.0 (2022-02-23)
------------------

2.3.0 (2022-02-18)
------------------

2.2.0 (2022-01-24)
------------------

2.1.0 (2022-01-11)
------------------

2.0.0 (2021-12-29)
------------------

1.2.0 (2021-11-05)
------------------

1.1.0 (2021-10-25)
------------------

1.0.0 (2021-09-29)
------------------

0.8.0 (2021-08-28)
------------------

0.7.1 (2021-06-15)
------------------

0.7.0 (2021-06-06)
------------------

0.6.1 (2021-05-31)
------------------

0.6.0 (2021-05-23)
------------------

0.5.0 (2021-05-03)
------------------

0.4.0 (2021-04-07)
------------------

0.3.0 (2021-03-21)
------------------

0.2.1 (2021-03-02)
------------------

0.2.0 (2021-02-26)
------------------

0.1.6 (2021-02-05)
------------------

0.1.5 (2021-02-04)
------------------

0.1.4 (2021-02-03)
------------------

0.1.3 (2021-01-21)
------------------

0.1.2 (2021-01-06)
------------------

0.1.1 (2020-12-23)
------------------

0.1.0 (2020-12-22)
------------------
