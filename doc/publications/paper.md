---
title: 'ros2_control: a hardware-agnostic control framework for ROS 2'
tags:
  - Robot Operating System
  - ROS 2
  - robot control
  - hardware abstraction
  - real-time
  - C++
authors:
  # TODO: every author must agree to be listed; discuss author order and corresponding author with all authors.
  - name: Christoph Froehlich
    orcid: 0000-0001-8629-2961
    affiliation: 1
    corresponding: true
    email: christoph.froehlich@ait.ac.at
  - name: Bence Magyar
    orcid: 0000-0001-8455-8674
    affiliation: 2
  - name: Denis Štogl
    orcid: 0000-0002-2546-6128
    affiliation: 3
  - name: Karsten Knese
    affiliation: 4
  - name: Sai Kishor Kothakota
    orcid: 0000-0001-9611-7729
    affiliation: 5
affiliations:
  - name: AIT Austrian Institute of Technology GmbH, Austria
    index: 1
    ror: 04knbh022
  # TODO: Magyar, Štogl and Knese to confirm their current affiliations (indices 2-4 are from 2025).
  - name: Locus Robotics
    index: 2
  - name: b-robotized
    index: 3
  - name: Intrinsic
    index: 4
  - name: PAL Robotics, Spain
    index: 5
date: 5 December 2026
bibliography: paper.bib
---

# Summary

Robots are built from motors, sensors and grippers that each come with their own vendor-specific software interface, while the algorithms that move them, such as trajectory followers or wheel-speed controllers, are in principle independent of the hardware.
`ros2_control` is an open-source C++ control framework for the Robot Operating System 2 (ROS 2) [@macenski2022], a widely used open-source software framework for robots, that separates these two worlds.
Vendors and researchers write a driver, called a *hardware component*, once per robot or simulator; it reports measurements and accepts commands, such as joint positions or velocities, under descriptive names.
Control engineers write *controllers* once against these names.
A *controller manager* connects both: it runs them in a periodic loop that can meet strict timing deadlines, starts, stops and exchanges them while the robot is running, and ensures that no two controllers command the same joint at the same time.
As a result, the same controllers and configuration run unchanged on a simulated robot and on the real one, and higher-level software can command any supported robot in the same way.
Together with the ready-to-use controllers in `ros2_controllers` [@ros2_controllers], `ros2_control` has become the de-facto standard control layer of the ROS 2 ecosystem: the motion planning framework MoveIt 2 [@moveit2] executes trajectories through its controllers, and the navigation framework Nav2 [@macenski2020] commonly commands mobile bases through them.

# Statement of need

Before ROS [@quigley2009], reproducing a robotics result usually meant re-implementing the control software for a specific robot.
The robot-specific control layer of the PR2 evolved into `ros_control` [@chitta2017], which made controllers exchangeable between research groups and robots in ROS 1, and was itself inspired by OROCOS [@bruyninckx2001].
With ROS 2, the ecosystem moved to a new middleware, a managed node lifecycle and a focus on industrial and real-time use, and `ros_control` could not follow without a redesign.

Two problems motivate `ros2_control`.
First, integrating robot hardware is laborious: manufacturers provide proprietary APIs, and without a common interface, each user has to write their own ROS wrapper around them.
`ros2_control` gives manufacturers and researchers one well-defined plugin interface to implement, after which their robot can use the existing controllers and the tools built on top of them without robot-specific integration code.
Second, robust controllers are rarely reusable: specialists tend to write them for one robot and one task, so each group ends up implementing and debugging similar algorithms again.
Shared, configurable and widely tested controllers let researchers focus on their actual contribution, while fixes and improvements made by one group benefit all users.

The target audience is robotics researchers and engineers who integrate robot hardware with ROS 2, develop new control algorithms, or need a reproducible path from simulation to the real robot.

# State of the field

Robot control frameworks such as OROCOS RTT [@soetens2005], YARP [@metta2006] and ArmarX [@vahrenkamp2015] provide real-time component models, middleware and, in the latter two cases, full robot software architectures, but they are standalone frameworks with their own component models; although bridges to ROS 2 exist for some of them, such as OROCOS, these frameworks do not provide a hardware abstraction and controller management built on ROS 2 and its tooling.
In ROS 1, `ros_control` [@chitta2017] filled the role of the hardware-agnostic control layer, complemented by real-time extensions such as RTCF [@fennel2021].
Studies of real-time ROS 2 show that bounded latencies require a real-time kernel and careful configuration [@barut2021; @puck2021], and that the default executor gives no timing guarantees [@casini2026].
ROS 2 itself also provides neither hardware abstraction nor arbitration between controllers that compete for the same hardware.
Robot control therefore needs a dedicated layer on top of it that adds both and runs the control loop independently of the default executor.

Porting `ros_control` was not sufficient, because its design had limitations that a ROS 2 framework needed to remove: interfaces were C++ types, so every new kind of interface required new classes in both hardware and controllers; hardware had no lifecycle, so components with different bring-up times could not be managed individually; all hardware shared a single control rate; and the framework relied on a deep hierarchy of templates.
Building on ROS 2 instead of contributing to a non-ROS framework lets `ros2_control` reuse the ROS 2 lifecycle, parameter, launch and introspection tools that its users already rely on.

# Software design

![Conceptual architecture of `ros2_control`: third-party applications use controllers, which access hardware or simulation through interfaces managed by the controller manager.\label{fig:overview}](figures/ros2_control_overview.png)

`ros2_control` consists of three logical units (\autoref{fig:overview}):

- **Controller and resource management.** The `controller_manager` loads hardware components and controllers as plugins, runs the read–update–write loop, and is the entry point for management and introspection over ROS 2 topics, services and the command line. It enforces that each command interface is claimed by at most one active controller.
- **Hardware abstraction.** Hardware components are plugins of three kinds with different semantics: *sensors* (read-only), *actuators* (single joint) and *systems* (multi-DoF). Each exports an arbitrary number of state and command interfaces identified by string names, so custom interfaces beyond position, velocity and effort need no framework changes. The robot's hardware is described in its URDF, so robots can be composed from independent components, such as a mobile base, an arm and a gripper from different vendors, without code changes. Simulators and a mock hardware component for testing are integrated as hardware components as well.
- **Controllers.** Controllers implement control algorithms against claimed interfaces and expose standard ROS 2 topics and actions to applications. Broadcasters are controllers that only read state interfaces and publish them.

Both hardware components and controllers follow the ROS 2 lifecycle state machine, so they can be configured, activated and exchanged at runtime. When a controller switch changes which command interfaces are in use, the controller manager delegates the change of control mode, for example from position to effort, to the affected hardware components, which can reject unsupported combinations before the switch takes place.

![A mobile manipulator controlled with `ros2_control`: MoveIt 2, Nav2 and a custom application command standard controllers, which access the interfaces of independent arm, gripper and mobile-base hardware components or their simulated equivalent.\label{fig:mobile-manipulator}](figures/ros2_control_mobile_manipulator_control_arch_independent_hardware.png)

\autoref{fig:mobile-manipulator} shows a typical setup.
Motion planning in MoveIt 2 sends trajectories to the `joint_trajectory_controller`, Nav2 sends velocity commands to the `diff_drive_controller`, and broadcasters publish joint states and wrenches for visualization.
None of these applications know whether the commands are executed by a real robot or a simulation.

The main design trade-off is between flexibility and real-time safety.
Controllers and hardware exchange data through interface handles shared within the controller manager process rather than through ROS 2 messages.
This keeps the control loop free of middleware latency and is designed to avoid memory allocation in steady-state operation.
The cost is that all real-time code is loaded as plugins into one process, so a plugin that crashes stops the whole control system, and one that blocks can delay the other controllers and hardware components.
Similarly, interfaces are identified by name rather than by C++ type.
Any robot can therefore define its own interfaces without framework changes, but a misspelled or missing interface is no longer caught by the compiler.
The framework instead checks, when a controller is activated, that every interface it requests exists and is available.
To keep this model expressive, later releases added *controller chaining*, where controllers export reference interfaces that other controllers command, so complex controllers can be built from simple ones; individual update rates for controllers and hardware components; asynchronous execution for slow optimization-based controllers or hardware with blocking communication; joint limiters; and built-in introspection of the control loop.
For error handling, the controllers using a hardware component that fails to read or write are deactivated, and the component processes the error in its error callback, after which it is unconfigured and can be configured again, or finalized if the error handling fails.
A controller whose update fails deactivates its whole chain, after which the controller manager tries to activate the configured fallback controllers in its place.

# Research impact statement

Users of `ros2_control` currently have no publication to cite and instead cite the ROS 1 paper [@chitta2017], the documentation [@ros2_control_documentation] or the repository; this paper closes that gap.
<!-- TODO: re-run the literature search before submission; numbers from the 2026-12-05 review. -->
Nevertheless, a literature search identified about 50 works, 28 of them peer-reviewed, by research groups across robotics that use, extend or evaluate `ros2_control`, most of them published since 2025.

In legged locomotion, the real-world deployments of MuJoCo Playground run on `ros2_control` hardware interfaces [@zakka2025].
In manipulation, it is the basis of real-time multi-arm frameworks [@skerlj2026multipanda], compliant controllers for learning-based policies [@sanjosepro2026], whole-body control [@mronga2024], and hardware interfaces for industrial robots evaluated in research [@franceschi2026; @huber2024; @terei2024; @witucki2025].
Researchers extend the framework itself, for example with chained reference generators [@risi2026] or an asynchronous hardware component that makes the position interface of a collaborative robot reliable [@langella2026].
Medical and assistive robots built on it include an assistive feeding system [@nanavati2025; @gordon2024], a vascular-intervention robot [@chowdhury2025], a knee orthosis [@just2026] and a voice-commanded assistive manipulator [@pallav2026].
Further applications range from mobile robots [@chicaiza2026; @abaza2025] and underwater multi-robot simulation [@agrawal2025] to autonomous manipulation at NASA [@cresta2024].
The framework is also a subject of software-engineering research, such as runtime verification [@paltrinieri2026] and studies of bugs in ROS-based software [@chen2025bugs].

![Examples of commercial robots with `ros2_control` drivers: a Universal Robots arm, the Clearpath Robotics Husky mobile base, the PAL Robotics TIAGo Pro mobile manipulator and the PAL Robotics Kangaroo humanoid (TIAGo Pro and Kangaroo images © PAL Robotics).\label{fig:robots}](figures/robots-collage.png)

`ros2_control` drivers exist for robots from Universal Robots, Franka Robotics, KUKA, ABB, Kinova, FANUC, Doosan, DENSO, PAL Robotics, Clearpath Robotics, ROBOTIS and others, many of them maintained by the manufacturers themselves (\autoref{fig:robots}); further robots are listed on the documentation's supported-robots page [@ros2_control_documentation].
The simulators Gazebo [@koenig2004], Webots [@michel2004], MuJoCo [@todorov2012] and NVIDIA Isaac Sim [@isaacsim_ros2_control] integrate with it as hardware components.
After a first release for ROS 2 Dashing in early 2020, `ros2_control` has been released for every ROS 2 distribution since Foxy, and new features are released continuously into the Rolling distribution.
Documentation for all supported distributions is available online [@ros2_control_documentation], and a set of reference robots is maintained as tutorials and integration tests [@ros2_control_demos].

# AI usage disclosure

<!-- TODO: authors to confirm this proposal; JOSS requires tools/models with versions, scope, and how correctness was verified, covering software, documentation and paper. -->
The architecture and core implementation of `ros2_control` predate generative AI coding tools.
Contributors have since used AI coding assistants for parts of their contributions.
Since April 2026, the pull-request template asks them to name the tool, model and generated parts, and since November 2026 the repository's `AGENTS.md`, following the [OSRF policy on the use of generative tools in contributions](https://osralliance.org/osrf-policy-on-the-use-of-generative-tools-in-contributions/), requires that contributors understand, test and can defend every line.
GitHub Copilot and CodeRabbit serve as additional automated pull-request reviewers; every change still requires the approval of two human maintainers.
Claude Opus 5.5 (Anthropic) assisted with restructuring this paper and the literature search for the research impact statement; all authors reviewed and edited the text, and all DOIs were checked against their records.

# Conflicts of interest

<!-- TODO: all authors to confirm their current employers and any other financial interests (consulting, shares) related to ros2_control. See https://joss.readthedocs.io/en/latest/submitting.html#conflict-of-interest-policy-for-authors -->
Sai Kishor Kothakota is employed by PAL Robotics, and Denis Štogl is affiliated with b-robotized; both companies build robots and offer services using `ros2_control`. The remaining authors declare no competing interests.

# Acknowledgements

The authors thank the ROS and `ros2_control` communities and all contributors, in particular b-robotized (formerly Stogl Robotics Consulting), AIT Austrian Institute of Technology, PAL Robotics and PickNik Robotics for their major contributions.
Development was supported by ROSIN (ROS-Industrial Quality-Assured Robot Software Components), which received funding from the European Union's Horizon 2020 research and innovation programme under grant agreement no. 732287.
<!-- TODO: add further grants or funding, and state whether the sponsors were involved in the work (JOSS requires this statement). -->

# References
