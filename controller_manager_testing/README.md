# controller_manager_testing

This package contains Python helpers for launch tests of packages using the controller_manager,
e.g., to check that nodes and controllers are running and that joint states are published.
The tests using them have to start a controller_manager themselves, e.g., in their launch description.
