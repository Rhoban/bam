Friction Models (M1-M6)
=======================

BAM supports six friction models of increasing expressiveness, denoted
:math:`\mathcal{M}_1` to :math:`\mathcal{M}_6`.

They are ordered from the simplest Coulomb-Viscous approximation to a richer
directional and quadratic formulation that better captures gearbox behavior.

- :math:`\mathcal{M}_1`: Coulomb-Viscous
- :math:`\mathcal{M}_2`: Stribeck
- :math:`\mathcal{M}_3`: Load-dependent
- :math:`\mathcal{M}_4`: Stribeck + load-dependent
- :math:`\mathcal{M}_5`: Directional load-dependent
- :math:`\mathcal{M}_6`: Quadratic directional variant

Notation
--------

In the equations below:

- :math:`\dot{\theta}` is joint velocity
- :math:`\tau_m` is motor torque
- :math:`\tau_e` is external/load torque
- :math:`\tau_{fm}` is the maximum resistive friction torque (friction budget)

The simulation then applies friction by clipping the stopping torque in
:math:`[-\tau_{fm},\tau_{fm}]`.

Drive/backdrive diagrams
------------------------

The drive/backdrive diagrams help to visualize the effect of friction. Let's for example consider the :math:`\mathcal{M}_6` model:

.. image:: ../_static/drive_backdrive_m6.png
    :alt: Drive/backdrive diagram
    :width: 500
    :align: center

Here:

- Below the blue line, the motor is driving the system
- Above the red line, the system is backdriving the motor
- On the black dashed line, motor torque and external torque exactly cancel out
- In the middle, the friction budget is preventing motion in the system
- The lines with less opacity depict what happens when the system is moving (1 rad/s per step). As you can notice, the faster the system is moving, the less friction appears here.

They can be obtained using the ``bam.drive_backdrive`` command from the repository:

.. code-block:: bash

    uv run -m bam.drive_backdrive --params bam/params/erob80_100/m1.json --max_torque 100

.. list-table::
   :header-rows: 1
   :widths: 25 15 60

   * - Argument
     - Default
     - Description
   * - ``--params``
     - ``params.json``
     - Identified parameters file to plot, as written by ``bam.fit``. The files shipped with BAM are in
       ``bam/params/<actuator>/<model>.json``.
   * - ``--max_torque``
     - required
     - Upper bound of both axes, in N.m. Both the motor torque :math:`\tau_m` and the external torque
       :math:`-\tau_e` are swept from 0 to this value, so it should be of the order of the actuator's maximum torque.

The script draws one pair of curves for each joint velocity from 0 to 9 rad/s; the opacity decreases as the
velocity increases. The plot title is the model name (:math:`\mathcal{M}_1` to :math:`\mathcal{M}_6`), read from
the parameters file.

Model :math:`\mathcal{M}_1`: Coulomb-Viscous
--------------------------------------------

.. image:: ../_static/drive_backdrive_m1.png
    :alt: Drive/backdrive diagram
    :width: 500
    :align: center

.. math::

   \mathcal{M}_1:\quad
   \tau_{fm} = K_v|\dot{\theta}| + K_c

This is the baseline model used in most physics simulators.
It keeps only viscous damping and a constant Coulomb term.

Model :math:`\mathcal{M}_2`: Stribeck
-------------------------------------

.. image:: ../_static/drive_backdrive_m2.png
    :alt: Drive/backdrive diagram
    :width: 500
    :align: center

.. math::

   \mathcal{M}_2:\quad
   \tau_{fm} = K_v|\dot{\theta}| + K_c +
   \exp\left(-\left|\frac{\dot{\theta}}{\dot{\theta}_s}\right|^{\alpha}\right)K_{cs}

This adds higher friction near zero speed and smooth transition to sliding.
It models the fact that static friction is usually stronger than sliding friction.

Model :math:`\mathcal{M}_3`: Load-dependent
-------------------------------------------

.. image:: ../_static/drive_backdrive_m3.png
    :alt: Drive/backdrive diagram
    :width: 500
    :align: center

.. math::

   \mathcal{M}_3:\quad
   \tau_{fm} = K_v|\dot{\theta}| + K_c + K_l|\tau_m - \tau_e|

This captures the increase of friction with transmitted gearbox load.
It is useful when the apparent resistance depends on how hard the transmission is loaded.

Model :math:`\mathcal{M}_4`: Stribeck + load-dependent
------------------------------------------------------

.. image:: ../_static/drive_backdrive_m4.png
    :alt: Drive/backdrive diagram
    :width: 500
    :align: center

.. math::

   \mathcal{M}_4:\quad
   \tau_{fm} = K_v|\dot{\theta}| + K_c + K_l|\tau_m-\tau_e|
   + \exp\left(-\left|\frac{\dot{\theta}}{\dot{\theta}_s}\right|^{\alpha}\right)
   \left(K_{cs} + K_{ls}|\tau_m-\tau_e|\right)

This combines presliding dynamics with load dependence.
It adds Stribeck smoothing on top of a load-sensitive friction budget.

Model :math:`\mathcal{M}_5`: Directional load-dependent
-------------------------------------------------------

.. image:: ../_static/drive_backdrive_m5.png
    :alt: Drive/backdrive diagram
    :width: 500
    :align: center

.. math::

   \mathcal{M}_5:\quad
   \tau_{fm} = K_v|\dot{\theta}| + K_c + |K_m\tau_m - K_e\tau_e|
   + \exp\left(-\left|\frac{\dot{\theta}}{\dot{\theta}_s}\right|^{\alpha}\right)
   \left(K_{cs} + |K_{ms}\tau_m - K_{es}\tau_e|\right)

This separates motor-side and external-side contributions, which helps model
directional efficiency/backdrivability asymmetry.
It is appropriate when the gearbox behaves differently depending on the torque direction.

Model :math:`\mathcal{M}_6`: Quadratic directional
--------------------------------------------------

.. image:: ../_static/drive_backdrive_m6.png
    :alt: Drive/backdrive diagram
    :width: 500
    :align: center

.. math::

   \mathcal{M}_6:\quad
   \tau_{fm} = K_v|\dot{\theta}| + K_c + |K_m\tau_m - K_e\tau_e|
   + \exp\left(-\left|\frac{\dot{\theta}}{\dot{\theta}_s}\right|^{\alpha}\right)
   \left(K_{cs} + |K_{ms}\tau_m - K_{es}\tau_e| + Q\right)

with piecewise quadratic contribution, only when the motor and external torques
oppose each other:

.. math::

   Q =
   \begin{cases}
   K_{eq}\tau_e^2 & \text{if } |\tau_m| > |\tau_e| \\
   K_{mq}\tau_m^2 & \text{if } |\tau_m| < |\tau_e| \\
   0 & \text{if } |\tau_m| = |\tau_e|
   \end{cases}
   \qquad \text{when } \operatorname{sign}(\tau_m) \neq \operatorname{sign}(\tau_e),
   \text{ and } Q = 0 \text{ otherwise.}

.. note::

   The paper (Eq. 10 of arXiv 2410.08650) selects :math:`Q` on the magnitudes
   only, and applies it whatever the signs of :math:`\tau_m` and
   :math:`\tau_e`. BAM only applies it when they oppose each other (with
   :math:`\tau_e` the external torque, e.g. :math:`-mgl\sin\theta` for the
   pendulum), and :math:`Q = 0` when their magnitudes are equal, a case the
   paper leaves undefined. The bundled :math:`\mathcal{M}_6` parameters were
   identified with this implementation.

This is useful for actuators where harmonic-drive-like effects create nonlinear
load-friction coupling.
It extends the directional model with a quadratic load term.

Modeling hierarchy
------------------

The sequence :math:`\mathcal{M}_1 \rightarrow \mathcal{M}_6` reflects increasing
expressiveness and parameter count. In practice, BAM fits all candidates and
selects the best trade-off from validation error.

Implementation in BAM
---------------------

Model behaviors are implemented in :mod:`bam.model`, notably:

- :class:`bam.model.Model`
- :func:`bam.model.load_model`
- :func:`bam.model.load_model_from_dict`
