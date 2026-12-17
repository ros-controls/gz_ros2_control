:github_url: https://github.com/ros-controls/gz_ros2_control/blob/{REPOS_FILE_BRANCH}/doc/index.rst

.. _gz_ros2_control:

=====================
gz_ros2_control
=====================

This is a ROS 2 package for integrating the *ros2_control* controller architecture with the `Gazebo <https://gazebosim.org/home>`__ simulator.

This package provides a Gazebo-Sim system plugin which instantiates a *ros2_control* controller manager and connects it to a Gazebo model.

Installation
============

Binary packages
---------------
``gz_ros2_control`` is released for ROS 2 {DISTRO} on Ubuntu. To use it, you have to install ``ros-{DISTRO}-gz-ros2-control`` package, e.g., by running the following command:

.. code-block:: shell

  sudo apt install ros-{DISTRO}-gz-ros2-control ros-{DISTRO}-gz-ros2-control-demos

Building from source
--------------------
To use latest yet-to-be-released features or use a non-default Gazebo combination (see the compatibility matrix in the `README <https://github.com/ros-controls/gz_ros2_control/tree/humble?tab=readme-ov-file#compatibility-matrix>`__ for currently supported combinations), you have to build the package from source.

Note that ``gz_ros2_control`` depends on the version of Gazebo that is provided by the Gazebo Vendor packages `gz_plugin_vendor <https://github.com/gazebo-release/gz_plugin_vendor>`__ and `gz_sim_vendor <https://github.com/gazebo-release/gz_sim_vendor>`__.
Currently, for ROS 2 Jazzy and Rolling, the Gazebo version is Harmonic.

To compile ``gz_ros2_control`` from source, create a workspace, clone the correct branch of this repo and compile it:

.. code-block:: shell

  mkdir -p ~/gz_ros2_control_ws/src
  cd ~/gz_ros2_control_ws/src
  git clone https://github.com/ros-controls/gz_ros2_control -b $ROS_DISTRO
  rosdep install -r --from-paths . --ignore-src --rosdistro $ROS_DISTRO -y
  cd ~/gz_ros2_control_ws
  colcon build

Using docker
---------------------------------
Build the docker image

.. code-block:: shell

  cd Dockerfile
  docker build -t gz_ros2_control .

and run the demo

1. Using Docker

  Docker allows us to run the demo without the GUI if configured properly. The following command runs the demo without the GUI:

  .. code-block:: shell

    docker run -it --rm --name gz_ros2_control_demo --net host gz_ros2_control ros2 launch gz_ros2_control_demos cart_example_position.launch.py gui:=false

  Then on your local machine, you can run the Gazebo client:

  .. code-block:: shell

    gz sim -g


2. Using Rocker

  To run the demo with GUI we are going to use `rocker <https://github.com/osrf/rocker/>`__ which is a tool to run docker
  images with customized local support injected for things like nvidia support. Rocker also supports user id specific files for cleaner
  mounting file permissions. You can install this tool with the following `instructions <https://github.com/osrf/rocker/#installation>`__. (make sure you meet all of the `prerequisites <https://github.com/osrf/rocker/#prerequisites>`__.

  The following command will launch Gazebo:

  .. code-block:: xml

    rocker --x11 --nvidia --name gz_ros2_control_demo gz_ros2_control:latest

  The following commands allow the cart to be moved along the rail:

  .. code-block:: xml

    docker exec -it gz_ros2_control_demo bash
    source /home/ros2_ws/install/setup.bash
    ros2 run gz_ros2_control_demos example_position


Add ros2_control tag to a URDF or SDF
==========================================

Simple setup
-----------------------------------------------------------

To use *ros2_control* with your robot, you need to add some additional elements to your URDF or SDF.
You should include the tag ``<ros2_control>`` to access and control the robot interfaces. We should
include:

* a specific ``<plugin>`` for our robot
* ``<joint>`` tag including the robot controllers: commands and states.

.. code-block:: xml

  <ros2_control name="GazeboSimSystem" type="system">
    <hardware>
      <plugin>gz_ros2_control/GazeboSimSystem</plugin>
    </hardware>
    <joint name="slider_to_cart">
      <command_interface name="effort">
        <param name="min">-1000</param>
        <param name="max">1000</param>
      </command_interface>
      <state_interface name="position">
        <param name="initial_value">1.0</param>
      </state_interface>
      <state_interface name="velocity"/>
      <state_interface name="effort"/>
    </joint>
  </ros2_control>

Using mimic joints in simulation
-----------------------------------------------------------

To use ``mimic`` joints in *gz_ros2_control* you should define its parameters in your URDF or SDF, i.e, set the ``<mimic>`` tag to the mimicked joint (see the `URDF specification <https://wiki.ros.org/urdf/XML/joint>`__ or the `SDF specification <https://sdformat.org/spec/1.11/joint/#axis_mimic>`__)

.. code-block:: xml

  <joint name="right_finger_joint" type="prismatic">
    <axis xyz="0 1 0"/>
    <origin xyz="0.0 -0.48 1" rpy="0.0 0.0 0.0"/>
    <parent link="base"/>
    <child link="finger_right"/>
    <limit effort="1000.0" lower="0" upper="0.38" velocity="10"/>
  </joint>
  <joint name="left_finger_joint" type="prismatic">
    <mimic joint="right_finger_joint" multiplier="1" offset="0"/>
    <axis xyz="0 1 0"/>
    <origin xyz="0.0 0.48 1" rpy="0.0 0.0 3.1415926535"/>
    <parent link="base"/>
    <child link="finger_left"/>
    <limit effort="1000.0" lower="0" upper="0.38" velocity="10"/>
  </joint>

The mimic joint must not have command interfaces configured in the ``<ros2_control>`` tag, but state interfaces can be configured.

Using force-torque sensors in simulation
-----------------------------------------------------------

To use ``force-torque`` sensors in *gz_ros2_control* you should define its parameters in your URDF or SDF (see the `SDF specification <https://sdformat.org/spec/1.12/sensor/#sensor_force_torque>`__)

An example in SDF is shown here:

.. code-block:: xml

  <sensor name="force_torque_sensor" type="force_torque">
    <update_rate>10.0</update_rate>
    <always_on>true</always_on>
    <visualize>true</visualize>
    <topic>force_torque_sensor</topic>
  </sensor>

It is important to add this as ``reference`` sensor in the ``<gazebo>`` tag in your URDF file where the reference is the joint you will be attaching the force torque sensor to:

.. code-block:: xml

  <gazebo reference="attached_joint">
    <!-- If 'attached_joint' is of 'fixed' type,
    setting 'preserveFixedJoint' to true will prevent the
    links from being lumped together during the URDF to
    SDF conversion. Otherwise, it can be omitted. -->
    <preserveFixedJoint>true</preserveFixedJoint>
    <sensor name="force_torque_sensor" type="force_torque">
      <update_rate>10.0</update_rate>
      <always_on>true</always_on>
      <visualize>true</visualize>
      <topic>force_torque_sensor</topic>
    </sensor>
  </gazebo>

Using a simulated battery
-----------------------------------------------------------

*gz_ros2_control* can simulate a battery. Add a ``<gpio>`` with the parameter ``type`` set to ``battery`` to the ``<ros2_control>`` tag.
The battery model and its parameter names follow the Gazebo `LinearBatteryPlugin <https://gazebosim.org/api/sim/8/battery.html>`__.
The Gazebo plugin is not used, the battery is simulated in the hardware component.

.. code-block:: xml

  <ros2_control name="GazeboSimSystem" type="system">
    ...
    <gpio name="battery">
      <param name="type">battery</param>
      <param name="open_circuit_voltage_constant_coef">22.0</param>
      <param name="open_circuit_voltage_linear_coef">3.0</param>
      <param name="capacity">10.0</param>
      <param name="initial_charge">8.0</param>
      <param name="resistance">0.05</param>
      <param name="power_load">20.0</param>
      <state_interface name="voltage"/>
      <state_interface name="current"/>
      <state_interface name="charge"/>
      <state_interface name="percentage"/>
      <command_interface name="charge"/>
    </gpio>
  </ros2_control>

Parameters:

* ``open_circuit_voltage_constant_coef`` (required): open-circuit voltage of the empty battery in V.
* ``open_circuit_voltage_linear_coef`` (default ``0.0``): open-circuit voltage change from empty to full charge in V.
* ``capacity`` (required): capacity in Ah.
* ``initial_charge`` (default ``capacity``): charge at start in Ah.
* ``resistance`` (default ``0.0``): internal resistance in Ohm.
* ``power_load`` (default ``0.0``): constant power load in W. A negative value charges the battery.
* ``include_joint_power`` (default ``true``): if true, the mechanical power of all joints, ``|effort * velocity|``, also drains the battery.
  The full joint power drains each battery with this parameter set. With several batteries, set it to ``true`` only for the battery that supplies the joints.

State interfaces:

* ``voltage``: terminal voltage in V, ``0`` when the battery is empty.
* ``current``: current in A, positive when the battery discharges.
* ``charge``: charge in Ah.
* ``percentage``: charge divided by capacity, from ``0`` to ``1``.

Command interfaces:

* ``charge``: sets the charge in Ah, limited to the capacity. Each value is applied once, then the command is reset to NaN and the battery continues to drain.
  To keep the charge constant, a controller must write the value in every cycle.
  Use this interface to test the behavior of the robot at a specific charge.

All interfaces are optional. The battery does not stop the joints when it is empty.
The battery does not change during the first control cycle after the robot is spawned.

Add the gz_ros2_control plugin
==========================================

In addition to the *ros2_control* tags, a Gazebo plugin needs to be added to your URDF or SDF that
actually parses the *ros2_control* tags and loads the appropriate hardware interfaces and
controller manager. By default the *gz_ros2_control* plugin is very simple, though it is also
extensible via an additional plugin architecture to allow power users to create their own custom
robot hardware interfaces between *ros2_control* and Gazebo.

.. tabs::

  .. group-tab:: URDF

    .. code-block:: xml

      <gazebo>
        <plugin filename="libgz_ros2_control-system.so" name="gz_ros2_control::GazeboSimROS2ControlPlugin">
          <parameters>$(find gz_ros2_control_demos)/config/cart_controller.yaml</parameters>
        </plugin>
      </gazebo>

  .. group-tab:: SDF

    .. code-block:: xml

      <plugin filename="libgz_ros2_control-system.so" name="gz_ros2_control::GazeboSimROS2ControlPlugin">
        <parameters>$(find gz_ros2_control_demos)/config/cart_controller.yaml</parameters>
      </plugin>

The *gz_ros2_control* ``<plugin>`` tag also has the following optional child elements:

* ``<parameters>``: A YAML file with the configuration of the controllers. This element can be given multiple times to load multiple files.
* ``<controller_manager_name>``: Set controller manager name (default: ``controller_manager``)
* ``<hardware_init_timeout>``: Maximum time in seconds to wait for the controller manager to receive the ``robot_description`` and initialize the hardware.
  If it expires, the plugin logs an error and the robot is not controlled. (default: ``0``, wait forever)

The following additional parameters can be set via child elements in the URDF/SDF or via ROS parameters in the YAML file above:

* ``<hold_joints>``: if set to true (default), it will hold the joints' position if their interface was not claimed, e.g., the controller hasn't been activated yet.
* ``<position_proportional_gain>``: Set the proportional gain used by the position command interface. (default: 0.1) It determines the joint velocity setpoint as
  ``joint_velocity = position_proportional_gain * joint_position_error * controller_manager_update_rate``.
  See `Notes on the command interface`_ for the resulting closed-loop behavior and for the
  stability bounds on this value.

or via ROS parameters:

.. code-block:: yaml

  gz_ros_control:
    ros__parameters:
      hold_joints: false
      position_proportional_gain: 0.5

Additionally, one can specify a namespace and remapping rules, which will be forwarded to the controller_manager, the hardware component nodes and loaded controllers. Add the following ``<ros>`` section:

.. tabs::

  .. group-tab:: URDF

    .. code-block:: xml

      <gazebo>
        <plugin filename="libgz_ros2_control-system.so" name="gz_ros2_control::GazeboSimROS2ControlPlugin">
          ...
          <ros>
            <namespace>my_namespace</namespace>
            <remapping>robot_description:=/robot_description_full</remapping>
          </ros>
        </plugin>
      </gazebo>

  .. group-tab:: SDF

    .. code-block:: xml

      <plugin filename="libgz_ros2_control-system.so" name="gz_ros2_control::GazeboSimROS2ControlPlugin">
        ...
        <ros>
          <namespace>my_namespace</namespace>
          <remapping>robot_description:=/robot_description_full</remapping>
        </ros>
      </plugin>

Advanced: custom gz_ros2_control Simulation Plugins
-----------------------------------------------------------

The *gz_ros2_control* Gazebo plugin also provides a pluginlib-based interface to implement custom interfaces between
Gazebo and *ros2_control* for simulating more complex mechanisms (nonlinear springs, linkages, etc) or actuator dynamics.

These plugins must inherit the ``gz_ros2_control::GazeboSimSystemInterface``, which implements a simulated *ros2_control*
``hardware_interface::SystemInterface``.

The respective GazeboSimSystemInterface is specified in a URDF or SDF model and is loaded when the
robot model is loaded. For example, the following XML will load a custom plugin instead:

.. tabs::

  .. group-tab:: URDF

    .. code-block:: xml

      <ros2_control name="GazeboSimSystem" type="system">
        <hardware>
          <plugin>gz_ros2_control_demos/GazeboCustomSimSystem</plugin>
        </hardware>
        ...
      <ros2_control>
      <gazebo>
        <plugin name="gz_ros2_control::GazeboSimROS2ControlPlugin" filename="libgz_ros2_control-system">
          ...
        </plugin>
      </gazebo>

  .. group-tab:: SDF

    .. code-block:: xml

      <ros2_control name="GazeboSimSystem" type="system">
        <hardware>
          <plugin>gz_ros2_control_demos/GazeboCustomSimSystem</plugin>
        </hardware>
        ...
      <ros2_control>
      <plugin name="gz_ros2_control::GazeboSimROS2ControlPlugin" filename="libgz_ros2_control-system">
        ...
      </plugin>

The ``gz_ros2_control_demos/GazeboCustomSimSystem`` demonstrates how to implement actuator dynamics for a joint with
velocity command interface by using a configurable low pass filter. Run

.. code-block:: shell

  ros2 launch gz_ros2_control_demos cart_example_velocity_custom_plugin.launch.py

and compare it with the behavior of ``cart_example_velocity.launch.py`` using any plotting tool like plotjuggler.

Set up controllers
-----------------------------------------------------------

Use the tag ``<parameters>`` inside ``<plugin>`` to set the YAML file with the controller configuration
and use the tag ``<controller_manager_prefix_node_name>`` to set the controller manager node name.

.. tabs::

  .. group-tab:: URDF

    .. code-block:: xml

      <gazebo>
        <plugin name="gz_ros2_control::GazeboSimROS2ControlPlugin" filename="libgz_ros2_control-system">
          <parameters>$(find gz_ros2_control_demos)/config/cart_controller.yaml</parameters>
          <controller_manager_prefix_node_name>controller_manager</controller_manager_prefix_node_name>
        </plugin>
      <gazebo>

  .. group-tab:: SDF

    .. code-block:: xml

      <plugin name="gz_ros2_control::GazeboSimROS2ControlPlugin" filename="libgz_ros2_control-system">
        <parameters>$(find gz_ros2_control_demos)/config/cart_controller.yaml</parameters>
        <controller_manager_prefix_node_name>controller_manager</controller_manager_prefix_node_name>
      </plugin>

The following is a basic configuration of the controllers:

- ``joint_state_broadcaster``: This controller publishes the state of all resources registered to a ``hardware_interface::StateInterface`` to a topic of type ``sensor_msgs/msg/JointState``.
- ``joint_trajectory_controller``: This controller creates an action called ``/joint_trajectory_controller/follow_joint_trajectory`` of type ``control_msgs::action::FollowJointTrajectory``.

.. literalinclude:: ../gz_ros2_control_demos/config/cart_controller_position.yaml
   :language: yaml


gz_ros2_control_demos
==========================================

There are some examples in the *gz_ros2_control_demos* package.
To specify whether to use URDF or SDF, you can launch the demo in the following way (the default is URDF):

.. code-block:: shell

  ros2 launch gz_ros2_control_demos <launch file> description_format:=sdf

Cart on rail
-----------------------------------------------------------

These examples allow to launch a cart in a 30 meter rail.

.. image:: img/gz_ros2_control.gif
  :alt: Cart

You can run some of the example configurations by running the following commands:

.. code-block:: shell

  ros2 launch gz_ros2_control_demos cart_example_position.launch.py
  ros2 launch gz_ros2_control_demos cart_example_velocity.launch.py
  ros2 launch gz_ros2_control_demos cart_example_effort.launch.py

When the Gazebo world is launched, you can run some of the following commands to move the cart.

.. code-block:: shell

  ros2 run gz_ros2_control_demos example_position
  ros2 run gz_ros2_control_demos example_velocity
  ros2 run gz_ros2_control_demos example_effort

Mobile robots
-----------------------------------------------------------

.. image:: img/diff_drive.gif
  :alt: DiffBot

You can run some of the mobile robots running the following commands:

.. code-block:: shell

  ros2 launch gz_ros2_control_demos diff_drive_example.launch.py
  ros2 launch gz_ros2_control_demos tricycle_drive_example.launch.py
  ros2 launch gz_ros2_control_demos ackermann_drive_example.launch.py
  ros2 launch gz_ros2_control_demos mecanum_drive_example.launch.py

When the Gazebo world is launched you can run the following command to move the robots.

.. code-block:: shell

  ros2 run gz_ros2_control_demos example_mobile_robots

You can also drive the robots from the keyboard using the following command:

.. code-block:: shell

  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true

You can also manually publish on the ``/cmd_vel`` topic to drive the robots:

.. code-block:: shell

  ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/TwistStamped "
  twist:
    linear:
      x: 0.7
      y: 0.0
      z: 0.0
    angular:
      x: 0.0
      y: 0.0
      z: 1.0"

Gripper
-----------------------------------------------------------

The following example shows a parallel gripper with a mimic joint:

.. code-block:: shell

  ros2 launch gz_ros2_control_demos gripper_mimic_joint_example_position.launch.py

.. image:: img/gz_gripper.gif
  :alt: Gripper

To demonstrate the setup of the initial position and a position-mimicked joint in
case of an effort command interface of the joint to be mimicked, run

.. code-block:: shell

  ros2 launch gz_ros2_control_demos gripper_mimic_joint_example_effort.launch.py

instead.

Send example commands:

.. code-block:: shell

  ros2 run gz_ros2_control_demos example_gripper


Pendulum with passive joints (cart-pole)
-----------------------------------------------------------

The following example shows a cart with a pendulum arm:

.. code-block:: shell

  ros2 launch gz_ros2_control_demos pendulum_example_effort.launch.py
  ros2 run gz_ros2_control_demos example_effort

This uses the effort command interface for the cart's degree of freedom on the rail. To demonstrate that the physics of the passive joint of the pendulum is solved correctly even with the position command interface, run

.. code-block:: shell

  ros2 launch gz_ros2_control_demos pendulum_example_position.launch.py
  ros2 run gz_ros2_control_demos example_position

Notes on the command interface
==============================

The *gz_ros2_control* plugin receives commands from the ROS2 Control controllers through various command interfaces
and applies them to Gazebo simulated joints. Specifically, there are three types of command interfaces.
Their current behavior is described below:

* **Effort Command Interface**: The force or torque requested by the controller is applied directly to the joint as is.
* **Velocity Command Interface**: The velocity requested by the controller is applied directly to the joint as is.
  Note that on some vehicle models, using the velocity command interface to drive the wheels may cause slippage and odometer errors.
  This is because the wheels are accelerated to the required speed instantaneously, but the chassis cannot reach the same speed immediately.
* **Position Command Interface**: The *gz_ros2_control* plugin controls the velocity of the joints to make them reach the position required by the controller.
  The velocity is calculated as ``joint_velocity = position_proportional_gain * joint_position_error * controller_manager_update_rate``,
  where ``position_proportional_gain`` is configurable as described above.
  For those who are designing control systems: This means that the response of the joint is equivalent to a discrete-time first-order system.
  The system's time constant is ``T = 1 / (position_proportional_gain * controller_manager_update_rate)``.
  In theory, ``position_proportional_gain`` cannot be greater than 2 to maintain system stability, and cannot be greater than 1 to avoid oscillations.

Notes on the controller update rate
===================================

``gz_ros2_control`` reads state and updates the ``controller_manager`` on the first Gazebo physics
step at which at least one controller period (``1 / update_rate``) has elapsed since the previous
update.

For the controllers to run at the configured ``update_rate``:

* The physics step size (``<max_step_size>`` in the world's ``<physics>`` tag) must be less than or
  equal to the controller update period.
* The controller period should be an **integer multiple** of ``<max_step_size>`` (equivalently, the
  physics update frequency ``1 / max_step_size`` should be an integer multiple of ``update_rate``).

If the controller period is not an integer multiple of the physics step, every update waits until
the next physics step, rounding the effective period up to
``ceil(control_period / max_step_size) * max_step_size`` and lowering the actual loop rate. For
example, with ``update_rate: 750`` (period ``1.333333 ms``) and Gazebo's default
``<max_step_size>0.001</max_step_size>`` (``1 ms``), the plugin updates every 2 steps
(``2 ms``), yielding an effective rate of **500 Hz** instead of 750 Hz.

To match a non-divisor controller rate such as ``750 Hz``, configure a smaller world physics step
in your world SDF whose reciprocal is a multiple of ``update_rate`` (e.g., ``1500 Hz``):

.. code-block:: xml

  <physics name="1500hz" type="ignored">
    <max_step_size>0.000666667</max_step_size>
    <real_time_factor>1.0</real_time_factor>
  </physics>

.. note::

  Because Gazebo and ``rclcpp`` store durations in integer nanoseconds, avoid truncating repeating
  decimal step sizes: for ``750 Hz`` (``1,333,333 ns``), ``0.000666667`` (``666,667 ns``) triggers
  updates every 2 steps (``~750 Hz``), whereas ``0.000666`` or ``0.000666666`` falls short at 2
  steps and drops to 3 steps (``500 Hz``).
