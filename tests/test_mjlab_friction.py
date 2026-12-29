"""Check the fused friction scan and the actuator's Torch fallback."""

from types import SimpleNamespace

import pytest

torch = pytest.importorskip("torch")
CUDA = pytest.mark.skipif(not torch.cuda.is_available(), reason="Requires CUDA")
FRICTION = 1


@pytest.mark.parametrize("capacity", [0, 17, 257, 1504])
@CUDA
def test_warp_friction_scan(capacity):
    pytest.importorskip("warp")
    from bam._mjlab_friction import friction_force

    types = torch.full((3, capacity), FRICTION, dtype=torch.int32, device="cuda")
    ids = torch.full_like(types, -1)
    forces = torch.full(types.shape, float("nan"), device="cuda")
    counts = torch.tensor([0, capacity, capacity // 2], dtype=torch.int32, device="cuda")
    expected = torch.zeros(3, 4, device="cuda")
    for world, count in ((1, capacity), (2, capacity // 2)):
        ids[world, :count] = 2
        forces[world, :count] = 1
        if count:
            # An active, non-friction row may contain an unrelated ID and force.
            types[world, 0] = 6
            ids[world, 0] = -1
            forces[world, 0] = float("nan")
            expected[world, 2] = count - 1

    actual = friction_force(types, ids, forces, counts, 4, FRICTION)
    torch.testing.assert_close(actual, expected, rtol=0, atol=0)


@CUDA
def test_warp_friction_scan_captures_on_torch_stream():
    pytest.importorskip("warp")
    from bam._mjlab_friction import external_torque, friction_force

    stream = torch.cuda.Stream()
    with torch.cuda.stream(stream):
        types = torch.full((2, 3), FRICTION, dtype=torch.int32, device="cuda")
        ids = torch.zeros_like(types)
        forces = torch.ones_like(types, dtype=torch.float32)
        counts = torch.full((2,), 3, dtype=torch.int32, device="cuda")
        friction_force(types, ids, forces, counts, 1, FRICTION)  # Warm the Warp JIT.
        graph = torch.cuda.CUDAGraph()
        with torch.cuda.graph(graph, stream=stream):
            result = friction_force(types, ids, forces, counts, 1, FRICTION) + 1
        forces.fill_(2)
        graph.replay()
        torch.testing.assert_close(result, torch.full_like(result, 7))

        bias = torch.ones((2, 1), device="cuda")
        constraint = torch.full_like(bias, 5)
        dofs = torch.zeros(1, dtype=torch.int64, device="cuda")
        external_torque(types, ids, forces, counts, FRICTION, bias, constraint, dofs)
        graph = torch.cuda.CUDAGraph()
        with torch.cuda.graph(graph, stream=stream):
            result = external_torque(
                types, ids, forces, counts, FRICTION, bias, constraint, dofs
            )
        forces.fill_(3)
        graph.replay()
        torch.testing.assert_close(result, torch.full_like(result, -5))


@pytest.mark.parametrize("device", ["cpu", pytest.param("cuda", marks=CUDA)])
def test_actuator_friction_scan_fallback(device, monkeypatch):
    pytest.importorskip("mjlab")
    from bam import _mjlab_friction
    from bam.mjlab import BamActuator

    calls = 0

    def fail(*args):
        nonlocal calls
        calls += 1
        raise RuntimeError("Warp launch failed")

    monkeypatch.setattr(_mjlab_friction, "friction_force", fail)
    actuator = BamActuator.__new__(BamActuator)
    actuator._warp_friction_failed = False
    actuator._data = SimpleNamespace(
        efc=SimpleNamespace(
            type=torch.tensor([[FRICTION, FRICTION]], dtype=torch.int32, device=device),
            id=torch.tensor([[1, -1]], dtype=torch.int32, device=device),
            force=torch.tensor([[2.0, float("nan")]], device=device),
        ),
        nefc=torch.tensor([1], dtype=torch.int32, device=device),
    )
    expected = torch.tensor([[0.0, 2.0]], device=device)
    for _ in range(2):
        torch.testing.assert_close(actuator._dof_friction_force(2), expected)
    assert calls == int(device == "cuda")



@pytest.mark.parametrize("nv", [3, 128, 129])
@CUDA
def test_actuator_external_torque_matches_torch(nv, monkeypatch):
    pytest.importorskip("mjlab")
    from bam import _mjlab_friction
    from bam.mjlab import BamActuator

    fused = _mjlab_friction.external_torque
    calls = 0

    def record(*args):
        nonlocal calls
        result = fused(*args)
        calls += 1
        return result

    monkeypatch.setattr(_mjlab_friction, "external_torque", record)
    actuator = BamActuator.__new__(BamActuator)
    actuator._warp_friction_failed = False
    actuator._dof_ids = torch.tensor([nv - 1, 0, nv - 1], device="cuda")
    types = torch.full((2, 259), FRICTION, dtype=torch.int32, device="cuda")
    ids = torch.full_like(types, nv - 1)
    forces = torch.ones_like(types, dtype=torch.float32)
    counts = torch.tensor([0, 257], dtype=torch.int32, device="cuda")
    ids[1, 257:] = -1
    forces[1, 257:] = float("nan")
    actuator._data = SimpleNamespace(
        efc=SimpleNamespace(type=types, id=ids, force=forces),
        nefc=counts,
        qfrc_bias=torch.randn((nv, 2), device="cuda").T,
        qfrc_constraint=torch.randn((2, nv), device="cuda"),
    )
    actual = actuator._external_torque()
    assert calls == int(nv <= 128)
    assert not actuator._warp_friction_failed
    actuator._warp_friction_failed = True
    torch.testing.assert_close(actual, actuator._external_torque(), rtol=0, atol=0)

