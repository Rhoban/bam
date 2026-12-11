"""Warp implementation of the MuJoCo DOF-friction constraint scan."""

import torch
import warp as wp

wp.init()

_THREADS_PER_WORLD = wp.constant(128)
MAX_FUSED_DOFS = wp.constant(128)


@wp.kernel(enable_backward=False)
def _scan(
    types: wp.array2d(dtype=wp.int32),
    ids: wp.array2d(dtype=wp.int32),
    forces: wp.array2d(dtype=wp.float32),
    counts: wp.array(dtype=wp.int32),
    friction_type: int,
    output: wp.array2d(dtype=wp.float32),
):
    thread = wp.tid()
    world = thread // _THREADS_PER_WORLD
    lane = thread % _THREADS_PER_WORLD
    # One block per world. Visit only rows from the previous solve.
    active_rows = wp.min(counts[world], types.shape[1])
    for row in range(lane, active_rows, _THREADS_PER_WORLD):
        if types[world, row] == friction_type:
            dof = ids[world, row]
            # MuJoCo supplies an in-range DOF ID for every active DOF-friction row.
            if 0 <= dof < output.shape[1]:
                wp.atomic_add(output, world, dof, forces[world, row])


def friction_force(types, ids, forces, counts, nv, friction_type):
    """Accumulate float32 constraint forces on the current Torch CUDA stream."""
    output = forces.new_zeros((types.shape[0], nv))
    if not types.numel() or not nv:
        return output

    wp.launch(
        _scan,
        dim=types.shape[0] * _THREADS_PER_WORLD,
        block_dim=_THREADS_PER_WORLD,
        inputs=[
            wp.from_torch(types, return_ctype=True),
            wp.from_torch(ids, return_ctype=True),
            wp.from_torch(forces, requires_grad=False, return_ctype=True),
            wp.from_torch(counts, return_ctype=True),
            friction_type,
        ],
        outputs=[wp.from_torch(output, return_ctype=True)],
        stream=wp.stream_from_torch(torch.cuda.current_stream(forces.device)),
    )
    return output


@wp.kernel(enable_backward=False)
def _external_torque(
    types: wp.array2d(dtype=wp.int32),
    ids: wp.array2d(dtype=wp.int32),
    forces: wp.array2d(dtype=wp.float32),
    counts: wp.array(dtype=wp.int32),
    friction_type: int,
    bias: wp.array2d(dtype=wp.float32),
    constraint: wp.array2d(dtype=wp.float32),
    dofs: wp.array(dtype=wp.int64),
    output: wp.array2d(dtype=wp.float32),
):
    world, lane = wp.tid()
    sums = wp.tile_zeros(shape=MAX_FUSED_DOFS, dtype=wp.float32, storage="shared")
    active_rows = wp.min(counts[world], types.shape[1])
    # All lanes participate in the scatter and its block-wide barrier.
    for base in range(0, active_rows, _THREADS_PER_WORLD):
        row = base + lane
        dof = int(0)
        force = float(0.0)
        keep = bool(False)
        if row < active_rows and types[world, row] == friction_type:
            dof = ids[world, row]
            if 0 <= dof < bias.shape[1]:
                force = forces[world, row]
                keep = True
        wp.tile_scatter_add(sums, dof, force, keep)

    if lane < dofs.shape[0]:
        dof = int(dofs[lane])
        output[world, lane] = (constraint[world, dof] - bias[world, dof]) - sums[dof]


def external_torque(types, ids, forces, counts, friction_type, bias, constraint, dofs):
    """Compute external torque for selected DOFs using one Warp launch."""
    output = forces.new_empty((types.shape[0], dofs.numel()))
    if not output.numel():
        return output

    wp.launch_tiled(
        _external_torque,
        dim=types.shape[0],
        block_dim=_THREADS_PER_WORLD,
        inputs=[
            wp.from_torch(types, return_ctype=True),
            wp.from_torch(ids, return_ctype=True),
            wp.from_torch(forces, requires_grad=False, return_ctype=True),
            wp.from_torch(counts, return_ctype=True),
            friction_type,
            wp.from_torch(bias, requires_grad=False, return_ctype=True),
            wp.from_torch(constraint, requires_grad=False, return_ctype=True),
            wp.from_torch(dofs, return_ctype=True),
        ],
        outputs=[wp.from_torch(output, return_ctype=True)],
        stream=wp.stream_from_torch(torch.cuda.current_stream(forces.device)),
    )
    return output
