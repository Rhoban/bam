mjlab (MuJoCo GPU)
==================

This page explains how to integrate BAM friction models into an mjlab
pipeline running on GPU with MuJoCo Warp. The entry point is
:class:`bam.mjlab.BamActuatorCfg`.

Installation
------------

BAM is available on PyPI. Install it with the ``mjlab`` extra, which pulls in
mjlab together with mujoco, mujoco-warp and torch:

.. code-block:: text

   pip install better-actuator-models[mjlab]

Or, with `uv <https://docs.astral.sh/uv/>`_:

.. code-block:: text

   uv add "better-actuator-models[mjlab]"

BAM is compatible with mjlab 1.6.

BAM uses the fused Warp path by default for supported CUDA tensors. It
combines the DOF-friction constraint scan with the external torque calculation
for load-dependent models. CPU tensors and Warp failures use a PyTorch
fallback.

The kernel uses the current PyTorch CUDA stream and supports CUDA Graph
capture after warm-up. mjlab manages graph capture for the physics step
automatically on supported CUDA installations.

Registering the BAM init event
------------------------------

First, be sure to register the ``bam_init`` function as a startup event in your environment:

.. code-block:: python

    from bam.mjlab import bam_init

    # cfg is your mjlab task configuration
    cfg.events["bam_init"] = EventTermCfg(func=bam_init, mode="startup")



Instantiating the config
------------------------

:class:`~bam.mjlab.BamActuatorCfg` is a dataclass that plugs into mjlab's
actuator system. When an ``Entity`` is built, it instantiates a
:class:`~bam.mjlab.BamActuator` that runs the full BAM pipeline — voltage
control law, DC motor torque, and BAM friction budget — fully vectorized
over all parallel environments via PyTorch tensors.

Two approaches are available, mutually exclusive:

**Bundled motor:**

.. code-block:: python

   from bam.mjlab import BamActuatorCfg

   actuator_cfg = BamActuatorCfg(
      motor_name="{actuator}",
      model="m6",
      target_names_expr=(r".*",),
   )

**Custom JSON** (parameters produced by ``bam.fit``):

.. code-block:: python

   actuator_cfg = BamActuatorCfg(
      json_path="params/my_motor/m6.json",
      target_names_expr=(r".*",),
   )

The ``target_names_expr`` field is a tuple of regex patterns that select
which actuated joints this config controls.

- Supported bundled motors: see the :doc:`list of identified actuators <actuators>`.
- Supported model variants: ``"m1"`` through ``"m6"`` (see :doc:`../theory/models`).

Voltage and P-gain overrides
-----------------------------

The parameter JSON does not store the supply voltage and firmware P-gain: by
default, the actuator class defaults are used (for instance 12 V and a P-gain
of 32 for ``feetech_sts3215_12V``). Set them to the values of your robot at
config level:

.. code-block:: python

   actuator_cfg = BamActuatorCfg(
      motor_name="{actuator}",
      model="m6",
      target_names_expr=(r".*",),
      vin=7.5,      # supply voltage [V]
      kp_fw=125.0,  # firmware P-gain
   )

For a servo with a firmware D gain, such as ``xl330i`` (an XL330 in current-based
position mode), set it with ``kd_fw``. The per-environment ``kd_scale`` of
:meth:`~bam.mjlab.BamActuator.set_gains` then scales that gain, as it does for the
J288; without one, it scales the back-EMF damping.

For the Feetech STS3215, the firmware acceleration profile can be enabled the
same way with ``profile_acceleration`` [rad/s²] (see
:ref:`sts3215-acceleration-profile`):

.. code-block:: python

   from bam.feetech.actuator import STS3215Actuator

   actuator_cfg = BamActuatorCfg(
      motor_name="feetech_sts3215_12V",
      model="m6",
      target_names_expr=(r".*",),
      profile_acceleration=STS3215Actuator.register_acceleration(254, 254),
   )

Domain randomization
--------------------

:class:`~bam.mjlab.BamActuatorCfg` supports per-environment randomization
of physical quantities that are naturally variable across hardware units,
wear or charge states.

**Battery voltage** — sample a different supply voltage for each environment
at startup:

.. code-block:: python

   actuator_cfg = BamActuatorCfg(
      motor_name="{actuator}",
      model="m6",
      target_names_expr=(r".*",),
      vin_range=(7.0, 8.0),   # sampled uniformly at startup [V]
   )

``vin_range`` takes precedence over ``vin`` when both are set.

**Voltage drop resistance** — model battery + cable resistance with a per-env
equivalent resistor between the battery and the motors:

.. math::

   V_\text{eff} = V_\text{in} - R_\text{drop} \, I,
   \qquad
   I = \max\left(0, \; \frac{1}{K_t} \sum_i d_i \, \tau_i \right)

where :math:`R_\text{drop}` (``vin_drop_resistance_range``) is the combined
battery + wire resistance in ohms, :math:`\tau_i` is the actuator torque on
joint :math:`i`, :math:`d_i` its PWM duty cycle, and :math:`K_t` the torque
constant. Randomizing this resistance captures variability in cable length or
connector quality across units:

.. code-block:: python

   actuator_cfg = BamActuatorCfg(
      motor_name="{actuator}",
      model="m6",
      target_names_expr=(r".*",),
      vin_range=(7.0, 8.0),
      vin_drop_resistance_range=(0.05, 0.15),  # [Ohm] ~100 mOhms of wire & battery resistance
      vin_min=6.0,                             # hard lower bound [V]
   )

**Friction scale** — scale the whole friction budget per environment, capturing
unit-to-unit spread in gearbox friction (wear, lubrication, assembly):

.. math::

   \tau_\text{frictionloss} \;\leftarrow\; s \, \tau_\text{frictionloss}

where :math:`s` (``friction_scale_range``) is sampled uniformly per environment.
It multiplies the friction budget written into ``dof_frictionloss``, so all
friction terms (Coulomb, Stribeck, load-dependent) are scaled together:

.. code-block:: python

   actuator_cfg = BamActuatorCfg(
      motor_name="{actuator}",
      model="m6",
      target_names_expr=(r".*",),
      friction_scale_range=(0.8, 1.2),  # ±20% on the friction budget
   )

``None`` (default) disables the randomization, i.e. a scale of 1.0. The viscous
term (``dof_damping``) is left untouched.

All these ranges are sampled once at initialization and held constant across
episode resets.

:math:`I` is the current drawn from the **battery**, not the motor current: an
H-bridge in PWM behaves like a buck stage, so the motor draws
:math:`\tau_i / K_t` continuously while the battery only sources it during the
PWM on-time, giving :math:`I_\text{bat} = d \, I_\text{motor}`. The product is
signed — a joint whose duty cycle and torque disagree in sign is braking and
returning current to the bus — and because all joints of a
:class:`~bam.mjlab.BamActuator` share one supply, the per-joint currents are
summed **before** the :math:`\max(0, \cdot)`. That clamp deliberately discards
regeneration raising the bus voltage, so the model stays conservative during
aggressive decelerations. Both the duty cycle and the torque are taken from the
previous solve, so the drop lags the load by one timestep.

This matches :class:`~bam.mujoco.MujocoController` exactly, so a policy trained
here sees the same battery behaviour as the CPU rollout — see
:doc:`mujoco_cpu` for the same derivation.

.. warning::

   The voltage drop is computed independently by each
   :class:`~bam.mjlab.BamActuator` from its own joints' current draw. If several
   actuator configs share the same physical battery, their currents are **not**
   summed together, so the modeled drop underestimates the real one. Group all
   joints powered by the same battery under a single :class:`~bam.mjlab.BamActuatorCfg`
   if you need the shared-supply behavior. In the current implementation, only one model
   can be used per actuator config, voltage drop will not function properly if different motors
   are mixed in the same config.

Command delay
-------------

BAM inherits mjlab's command delay system, which models the latency between
policy output and motor response (e.g. communication bus latency, firmware
scheduling). The lag is expressed in simulation steps and can be randomized
per environment:

.. code-block:: python

   actuator_cfg = BamActuatorCfg(
      motor_name="{actuator}",
      model="m6",
      target_names_expr=(r".*",),
      delay_min_lag=1,    # always at least 1 step of delay
                          # = 5ms with mjlab's default 200Hz control loop
      delay_max_lag=3,    # up to 3 steps, randomized per env
                          # = 15ms with mjlab's default 200Hz control loop
   )

Setting ``delay_min_lag == delay_max_lag`` gives a fixed, deterministic delay.
Leave both at ``0`` (default) to disable delay entirely.

Passing the config to an Entity
--------------------------------

Pass the config to the actuators of an mjlab entity:

.. code-block:: python

   import mujoco
   from mjlab.entity import EntityArticulationInfoCfg, EntityCfg

   actuator_cfg = BamActuatorCfg(
      motor_name="{actuator}",
      model="m6",
      target_names_expr=(r".*",),
      kp_fw=125,
      vin_range=(7.0, 8.0),
      vin_drop_resistance_range=(0.05, 0.15),  # [Ohm]
      vin_min=6.0,
      delay_min_lag=1,
      delay_max_lag=3,
   )

   entity_cfg = EntityCfg(
      spec_fn=lambda: mujoco.MjSpec.from_file("robot.xml"),
      articulation=EntityArticulationInfoCfg(actuators=(actuator_cfg,)),
   )

mjlab calls :meth:`~bam.mjlab.BamActuatorCfg.build` internally to create the
:class:`~bam.mjlab.BamActuator` and wire it into the simulation graph.

.. _unitree-j288-mjlab:

Unitree J288
------------

The firmware of the Unitree J288 runs a hybrid control law: each command
carries a target position, a target speed and a feedforward torque, with a
position gain and a damping gain. :class:`~bam.mjlab.BamActuatorCfg` only sends
the target position and cannot set the damping gain, so do not use it for the
J288. Use :class:`bam.unitree.mjlab.J288BamActuatorCfg` instead. It takes every
option described on this page, needs the same ``bam_init`` event, and adds the
damping gain ``kd_fw``:

.. code-block:: python

   from bam.unitree.mjlab import J288BamActuatorCfg

   actuator_cfg = J288BamActuatorCfg(
      motor_name="unitree_j288",
      model="m6",
      target_names_expr=(r".*",),
      kp_fw=0.97,  # position gain [N.m/rad], output side
      kd_fw=0.02,  # damping gain [N.m.s/rad], output side
      vin=24.0,    # supply voltage [V]
   )

With the resulting :class:`~bam.unitree.mjlab.J288BamActuator`:

- the position, velocity and effort targets of mjlab are the target position,
  the target speed and the feedforward torque of the firmware;
- :meth:`~bam.unitree.mjlab.J288BamActuator.set_joint_gains` sets the gains per
  environment and per joint, at any step (the per-environment ``kp_scale`` and
  ``kd_scale`` still multiply them);
- :meth:`~bam.unitree.mjlab.J288BamActuator.set_enabled` switches joints to
  mode 0, in which the servo shorts its windings: the joint is braked, not free.
  The per-environment ``torque_enable`` of :class:`~bam.mjlab.BamActuator` does
  the same for every joint of an environment;
- ``reported_torque`` and ``reported_speed`` are the motor torque and the
  filtered speed that the servo sends back, for observations.

The firmware controls the motor torque, so the supply voltage only bounds the
torque at high speed: the voltage options above have little effect below that.

To check a fit on mjlab, :class:`bam.unitree.mjlab.J288Simulator` rolls out logs
recorded with ``bam.unitree.record``, replaying their commands at each step. It
has the interface of :class:`bam.mjlab.Simulator`.

API reference
-------------

- :class:`bam.mjlab.BamActuatorCfg`
- :class:`bam.mjlab.BamActuator`
- :class:`bam.unitree.mjlab.J288BamActuatorCfg`
- :class:`bam.unitree.mjlab.J288BamActuator`
- :func:`bam.model.load_model`
