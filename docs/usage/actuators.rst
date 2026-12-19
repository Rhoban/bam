Identified actuators
====================

Each motor below ships with pre-identified friction parameters. Click a motor
to browse its JSON parameters, or use the **Use in MuJoCo** / **Use in mjlab**
buttons to jump to the integration guide with the code examples pre-filled for
that motor.

.. list-table::
    :header-rows: 1
    :widths: 14 14 18 28 26
    :class: actuators-table

    * - Actuator
      - Image
      - Name
      - Description
      - Use in simulation

    * - **MX-64**
      - .. image:: ../_static/actuator_mx64.png
            :width: 120px

      - ``mx64``
      - ROBOTIS Dynamixel MX-64 servo-actuator
        (`Parameters <https://github.com/Rhoban/bam/tree/main/bam/params/mx64>`__,
        `model <https://github.com/Rhoban/bam/blob/main/bam/dynamixel/actuator.py>`__,
        `raw data <https://huggingface.co/buckets/Gregwar/bam_data/resolve/mx64_raw.tgz?download=true>`__)
      - .. raw:: html

           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mujoco_cpu.html?motor=mx64">Use in MuJoCo</a>
           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mjlab_gpu.html?motor=mx64">Use in mjlab</a>

    * - **MX-106**
      - .. image:: ../_static/actuator_mx106.png
            :width: 120px

      - ``mx106``
      - ROBOTIS Dynamixel MX-106 servo-actuator
        (`Parameters <https://github.com/Rhoban/bam/tree/main/bam/params/mx106>`__,
        `model <https://github.com/Rhoban/bam/blob/main/bam/dynamixel/actuator.py>`__,
        `raw data <https://huggingface.co/buckets/Gregwar/bam_data/resolve/mx106_raw.tgz?download=true>`__)
      - .. raw:: html

           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mujoco_cpu.html?motor=mx106">Use in MuJoCo</a>
           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mjlab_gpu.html?motor=mx106">Use in mjlab</a>

    * - **XL-320**
      - .. image:: ../_static/actuator_xl320.png
            :width: 120px

      - ``xl320``
      - ROBOTIS Dynamixel XL-320 servo-actuator
        (`Parameters <https://github.com/Rhoban/bam/tree/main/bam/params/xl320>`__,
        `model <https://github.com/Rhoban/bam/blob/main/bam/dynamixel/actuator.py>`__)
      - .. raw:: html

           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mujoco_cpu.html?motor=xl320">Use in MuJoCo</a>
           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mjlab_gpu.html?motor=xl320">Use in mjlab</a>

    * - **XL-330**
      - .. image:: ../_static/actuator_xl330.png
            :width: 120px

      - ``xl330``
      - ROBOTIS Dynamixel XL-330 servo-actuator
        (`Parameters <https://github.com/Rhoban/bam/tree/main/bam/params/xl330>`__,
        `model <https://github.com/Rhoban/bam/blob/main/bam/dynamixel/actuator.py>`__,
        `raw data <https://huggingface.co/buckets/Gregwar/bam_data/resolve/xl330_raw.zip?download=true>`__)
      - .. raw:: html

           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mujoco_cpu.html?motor=xl330">Use in MuJoCo</a>
           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mjlab_gpu.html?motor=xl330">Use in mjlab</a>

    * - **STS3215 (7.4V)**
      - .. image:: ../_static/actuator_feetech_sts3215_7_4V.png
            :width: 120px

      - ``feetech_sts3215_7_4V``
      - Feetech STS3215 servo-actuator (7.4V version)
        (`Parameters <https://github.com/Rhoban/bam/tree/main/bam/params/feetech_sts3215_7_4V>`__,
        `model <https://github.com/Rhoban/bam/blob/main/bam/feetech/actuator.py>`__,
        `raw data <https://huggingface.co/buckets/Gregwar/bam_data/resolve/feetech_sts3215_raw.zip?download=true>`__)
      - .. raw:: html

           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mujoco_cpu.html?motor=feetech_sts3215_7_4V">Use in MuJoCo</a>
           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mjlab_gpu.html?motor=feetech_sts3215_7_4V">Use in mjlab</a>

    * - **STS3215 (12V)**
      - .. image:: ../_static/actuator_feetech_sts3215_12V.png
            :width: 120px

      - ``feetech_sts3215_12V``
      - Feetech STS3215 servo-actuator (12V version)
        (`Parameters <https://github.com/Rhoban/bam/tree/main/bam/params/feetech_sts3215_12V>`__,
        `model <https://github.com/Rhoban/bam/blob/main/bam/feetech/actuator.py>`__,
        `raw data <https://github.com/T-K-233/bam/releases/download/sts3215-12v-bam-data-v1/feetech_sts3215_12V_raw.zip>`__).
        Identified with the firmware acceleration profile disabled (register 85,
        then register 41, set to 0 after each power-up). Some software, such as
        LeRobot, enables it by default, which this model does not account for
        unless the profile is enabled, see :ref:`sts3215-acceleration-profile`.
      - .. raw:: html

           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mujoco_cpu.html?motor=feetech_sts3215_12V">Use in MuJoCo</a>
           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mjlab_gpu.html?motor=feetech_sts3215_12V">Use in mjlab</a>

    * - **ST3025**
      - .. image:: ../_static/actuator_waveshare_st3025.png
            :width: 120px

      - ``waveshare_st3025``
      - Waveshare ST3025 12 V serial bus servo-actuator
        (`Parameters <https://github.com/Rhoban/bam/tree/main/bam/params/waveshare_st3025>`__,
        `model <https://github.com/Rhoban/bam/blob/main/bam/waveshare/actuator.py>`__,
        `raw data <https://github.com/i1Cps/duck_mini_pro_headless/releases/download/st3025-bam-data-v1/waveshare_st3025_raw.zip>`__)
      - .. raw:: html

           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mujoco_cpu.html?motor=waveshare_st3025">Use in MuJoCo</a>
           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mjlab_gpu.html?motor=waveshare_st3025">Use in mjlab</a>

    * - **MD-300-150**
      - .. image:: ../_static/actuator_mangdang_md300.jpg
            :width: 120px

      - | ``mangdang_md300_id_1``
        | ``mangdang_md300_id_2``
        | ``mangdang_md300_id_3``
      - MangDang MD-300-150 three-output leg module,
        voltage (PWM) position control at 12 V.
        id_1: side output (abduction on Mini Pupper v4); id_2: outer coaxial
        output (hip); id_3: inner coaxial output, through a rod (knee).
        (Parameters: `id_1 <https://github.com/Rhoban/bam/tree/main/bam/params/mangdang_md300_id_1>`__,
        `id_2 <https://github.com/Rhoban/bam/tree/main/bam/params/mangdang_md300_id_2>`__,
        `id_3 <https://github.com/Rhoban/bam/tree/main/bam/params/mangdang_md300_id_3>`__;
        `model <https://github.com/Rhoban/bam/blob/main/bam/mangdang/actuator.py>`__,
        `notes <https://github.com/Rhoban/bam/blob/main/bam/mangdang/README.md>`__,
        `raw data <https://github.com/mangdangroboticsclub/bam/releases/download/md300-data-v1/md300_logs.zip>`__)
      - .. raw:: html

           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mujoco_cpu.html?motor=mangdang_md300_id_1">MuJoCo: id_1</a>
           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mujoco_cpu.html?motor=mangdang_md300_id_2">MuJoCo: id_2</a>
           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mujoco_cpu.html?motor=mangdang_md300_id_3">MuJoCo: id_3</a>
           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mjlab_gpu.html?motor=mangdang_md300_id_1">mjlab: id_1</a>
           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mjlab_gpu.html?motor=mangdang_md300_id_2">mjlab: id_2</a>
           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mjlab_gpu.html?motor=mangdang_md300_id_3">mjlab: id_3</a>

    * - **J288**
      - .. image:: ../_static/actuator_unitree_j288.png
            :width: 120px

      - ``unitree_j288``
      - Unitree J288 digital servo (FOC current control with a hybrid PD law in
        firmware). On mjlab it has its own actuator, see
        :ref:`unitree-j288-mjlab`.
        (`Parameters <https://github.com/Rhoban/bam/tree/main/bam/params/unitree_j288>`__,
        `model <https://github.com/Rhoban/bam/blob/main/bam/unitree/actuator.py>`__,
        `raw data <https://github.com/lachlanhurst/bam/releases/download/unitree-j288-v1.0.0/unitree_j288_raw.zip>`__)
      - .. raw:: html

           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mujoco_cpu.html?motor=unitree_j288">Use in MuJoCo</a>
           <a class="sd-btn sd-btn-outline-primary motor-btn" href="mjlab_gpu.html#unitree-j288-mjlab">Use in mjlab</a>

.. _sts3215-acceleration-profile:

STS3215 acceleration profile
----------------------------

The Feetech STS3215 firmware can limit the acceleration of the internal target
its position loop follows: the target then reaches the goal in minimum time at
constant acceleration, braking in time to stop on it, at a velocity that stays
within the maximum velocity of the model. The acceleration is set by the
registers of the servo, one register unit being 100 steps/s² (with 4096 steps
per turn, about 0.153 rad/s²):

- ``Acceleration`` (address 41), limited to ``Maximum_Acceleration`` (address
  85) when the latter is not 0. The firmware applies this limit when
  ``Acceleration`` is written, so write 85 first, then 41.
- An ``Acceleration`` of 0 stands for ``Acceleration_Multiplier`` (address 86)
  times ``Maximum_Acceleration``. If that is 0 as well, the profile is disabled.

For instance, the factory values (0, 50 and 1) give 50 units, about 7.7 rad/s²,
and LeRobot writes 254 to registers 85 and 41 on the SO-101, which gives about
39 rad/s². This was measured on firmware 3.10 at 12 V, for effective values of
25, 50 and 254 units and for the disabled case; check it on your servo if its
firmware differs.

The bundled STS3215 parameters do not include the profile, and it is not
modelled by default. It is a setting of the servo, like ``kp`` and ``vin``, and
not an identified parameter: nothing is fitted. To enable it, set
``profile_acceleration`` [rad/s²] on the actuator, using
:meth:`bam.feetech.actuator.STS3215Actuator.register_acceleration` to convert
the register values (see :doc:`mujoco_cpu` and :doc:`mjlab_gpu`). During
identification it is read from each log that provides the register values (see
:doc:`../identification/acquisition`).

It matters for fast motions (steps, fast sines), where the internal target lags
the goal. For slow motions the profile changes little.
