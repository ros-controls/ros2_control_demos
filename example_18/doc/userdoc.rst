:github_url: https://github.com/ros-controls/ros2_control_demos/blob/{REPOS_FILE_BRANCH}/example_18/doc/userdoc.rst

.. _ros2_control_demos_example_18_userdoc:

ros2_control_demo_example_18
================================

.. image:: open_duck_mini.png
   :align: center
   :alt: Open Duck Mini in MuJoCo
   :width: 400

This demo runs a policy-driven `Open Duck Mini v2 <https://github.com/apirrone/Open_Duck_Mini/tree/v2/mini_bdx/robots/open_duck_mini_v2>`_ in MuJoCo, using ONNX inference for locomotion and streaming observations via ``state_interfaces_broadcaster``. The policy can also run with ExecuTorch, see `Running the policy with ExecuTorch`_.

You need: ``mujoco_ros2_control``, the `onnxruntime_vendor <https://index.ros.org/p/onnxruntime_vendor/>`_ package (vendors ONNX Runtime for ROS 2), a trained ONNX model, and ROS 2 (tested on Jazzy).

Robot description
------------------

The demo uses URDF, MuJoCo XML models, and ros2_control configuration from ``description/``.

* The meshes come from `Open_Duck_Mini <https://github.com/apirrone/Open_Duck_Mini/tree/v2/mini_bdx/robots/open_duck_mini_v2>`__.
* The MuJoCo model (open_duck_mini_v2.xml, scene.xml) is adapted from Open_Duck_Playground with BAM-tuned actuator parameters.

A custom hardware interface adds foot contact detection via ``mjData->contact[]``.

See `ros2_control_demo_description/openduckmini/README.md <https://github.com/ros-controls/ros2_control_demos/tree/{REPOS_FILE_BRANCH}/ros2_control_demo_description/openduckmini/README.md>`_ for sources, structure, and modifications.

Prerequisites
-------------

Dependencies
~~~~~~~~~~~~

Install MuJoCo and onnxruntime_vendor packages from apt:

.. code-block:: bash

   sudo apt update
   sudo apt install ros-$ROS_DISTRO-mujoco-ros2-control ros-$ROS_DISTRO-mujoco-ros2-control-msgs ros-$ROS_DISTRO-onnxruntime-vendor

or simply

.. code-block:: bash

   sudo apt update
   cd ~/ros2_ws # where your ROS 2 workspace is located
   rosdep install --from-paths src --ignore-src -r -y


Model and workspace
~~~~~~~~~~~~~~~~~~~

The ONNX model from ``model_path`` in ``bringup/config/open_duck_mini_controllers.yaml`` (Default: ``onnx_model/open_duck_mini_policy.onnx``) will be used. There are several options:

* ``onnx_model/open_duck_mini_policy.onnx``: The bundled model was trained via `Open_Duck_Playground <https://github.com/apirrone/Open_Duck_Playground>`_ for MuJoCo-to-MuJoCo+ros2_control transfer. we have validated the model trained in MuJoCo via Python reference (direct ONNX inference in MuJoCo) walks forward successfully.
* A custom policy. Place your ONNX model in ``onnx_model/``, then build and source your ROS 2 workspace before running.

   * You can use a baseline model from `Open_Duck_Mini <https://github.com/apirrone/Open_Duck_Mini>`_ (e.g. ``BEST_WALK_ONNX_2.onnx``).
   * If you want to create your own: clone `Open_Duck_Playground <https://github.com/apirrone/Open_Duck_Playground>`_, run ``uv run playground/open_duck_mini_v2/runner.py``. The ``policy_params_fn`` in ``playground/common/runner.py`` exports ONNX at each checkpoint.

Build
-----

1. Install the dependencies described above and source your ROS 2 underlay and workspace.

2. Build example_18:

.. code-block:: bash

   cd ~/ros2_ws
   colcon build --symlink-install --packages-select ros2_control_demo_description ros2_control_demo_example_18
   source install/setup.bash

3. (Optional) Verify the URDF in RViz:

.. code-block:: bash

   ros2 launch ros2_control_demo_example_18 view_robot.launch.py gui:=true

Run
---

.. code-block:: bash

   ros2 launch ros2_control_demo_example_18 example_18_mujoco.launch.py

In another terminal (source your workspace first):

.. code-block:: bash

   ros2 control list_controllers
   python3 $(ros2 pkg prefix ros2_control_demo_example_18)/share/ros2_control_demo_example_18/launch/test_motions.py

The test script publishes ``VelocityCommandWithHead`` messages (``base_velocity`` + ``neck_pitch``, ``head_pitch``, ``head_yaw``, ``head_roll``) to ``/onnx_policy_controller/cmd_velocity_with_head`` at 50 Hz. You should see the duck walk forward.

Timing: 0.002s sim timestep in ``scene.xml``, 50 Hz controller. Each control update spans 10 simulation steps, matching the reference training setup.

Design overview
---------------

At a high level, the demo uses the following control structure.

* Control pipeline: (1) Observation formatter — sensor data (IMU, joint states, velocity commands, foot contacts) into the model's observation vector; (2) ONNX inference — policy outputs raw actions; (3) Action formatter — scale, clamp to joint limits, rate limit, then write to hardware.

* Data flow: MuJoCo → hardware interface (joint states, IMU, contact sensors) → state_interfaces_broadcaster → ``/state_interfaces_broadcaster/values`` → OnnxPolicyController (subscribes and runs ONNX) → command interfaces → hardware → MuJoCo. User commands: ``/onnx_policy_controller/cmd_velocity_with_head`` (VelocityCommandWithHead: ``base_velocity`` + head joint positions).

* Hardware: ``DuckMiniMujocoSystemInterface`` adds foot contact detection via ``mjData->contact[]``; sensors with ``mujoco_type="contact"`` expose ``contact_raw``. MuJoCo model uses BAM-tuned actuator parameters and built-in position actuators.

* Observation vector (matches training): gyro, accelerometer, velocity commands (7D), joint positions/velocities, last three actions, motor targets, feet contacts (2), imitation phase (cos/sin). Total size 17 + 6*N (N=14). Imitation phase must match training (e.g. period 27 steps).

ONNX integration
----------------

``OnnxPolicyController`` uses ONNX Runtime (via the ``onnxruntime_vendor`` package) to turn the observation vector into joint commands. The observation (floats) is wrapped into an ``Ort::Value`` tensor and passed to the ONNX session, which returns an output tensor. The model outputs relative joint positions as floats; these are converted to doubles, then ActionProcessor scales them by ``action_scale`` (default 0.25), adds default joint positions, and sends the resulting absolute positions to the hardware. Default positions are taken from the first sensor read, or from ``default_joint_positions`` in the controller configuration.

Running the policy with ExecuTorch
----------------------------------

The controller can also run the policy with `ExecuTorch <https://github.com/pytorch/executorch>`_,
PyTorch's solution for deploying models on devices. A policy trained in PyTorch is then exported
straight to a ``.pte`` file, without an ONNX step. The controller parameter ``inference_backend``
picks how the model at ``model_path`` runs: ``onnxruntime`` (default) or ``executorch``.

ExecuTorch support is optional. It is built only when the ``executorch_vendor`` package, which
provides the ExecuTorch C++ libraries, is found. Until it is released, build it in a workspace of
its own from `rosidl_buffer_backends <https://github.com/ros2/rosidl_buffer_backends>`_, so that
the CUDA and LibTorch packages of that repository stay out of your demos workspace, and source it
before building example_18. If example_18 was already built, ``--cmake-clean-cache`` makes CMake
look for ExecuTorch again:

.. code-block:: bash

   mkdir -p ~/executorch_ws/src && cd ~/executorch_ws/src
   git clone https://github.com/ros2/rosidl_buffer_backends.git
   cd ~/executorch_ws
   colcon build --packages-select executorch_vendor
   source install/setup.bash
   cd ~/ros2_ws
   colcon build --symlink-install --packages-select ros2_control_demo_description ros2_control_demo_example_18 \
     --cmake-clean-cache

Then start the demo with the bundled ExecuTorch program:

.. code-block:: bash

   ros2 launch ros2_control_demo_example_18 example_18_mujoco.launch.py use_executorch:=true

This loads ``bringup/config/open_duck_mini_executorch.yaml`` on top of the usual configuration. It
sets ``inference_backend: executorch`` and points ``model_path`` at
``executorch_model/open_duck_mini_policy.pte``.

The bundled program has the weights of the bundled ONNX model, copied into a PyTorch module by
``executorch_model/export_open_duck_mini_policy.py``, so both backends drive the robot the same way.
To export your own policy trained in PyTorch, install ``executorch==1.6.0`` with pip and pass your
module to ``export_policy()`` from that script (run Python in the ``executorch_model`` directory):

.. code-block:: python

   from export_open_duck_mini_policy import export_policy

   export_policy(my_policy, 101, "my_policy.pte")  # 101 is the observation size

The policy must use the observation and action layout described above. The controller links only
the XNNPACK backend of ExecuTorch, so every operator of the policy must be delegated to XNNPACK, as
it is for this one.

With ExecuTorch, the memory of the policy is planned at export time. ``on_configure()`` allocates
it and runs the policy once. After that, ``ExecuTorchPolicy::run()`` starts no worker threads and
allocates no heap memory when its output vector already has room, which tests check. In this
controller, ``update()`` still allocates with either backend. For example, it creates a new output
vector on every call.

Current Limitations
-------------------
Occasionally, the robot may fall over. Further model fine-tuning or domain randomization can help improve robustness.
