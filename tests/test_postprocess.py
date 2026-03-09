from leibniz.dynamics.models import ModelExecution
from leibniz.dynamics.postprocess import to_simulation_result


def _make_execution():
    return ModelExecution(
        kind="builtin",
        is_cr3bp=False,
        cr3bp_system_id=None,
        nbody_body_names=None,
        raw_result=(
            [0.0, 10.0],
            [[1.0, 2.0, 3.0, 0.1, 0.2, 0.3], [4.0, 5.0, 6.0, 0.4, 0.5, 0.6]],
            [[0.0] * 6, [0.0] * 6],
            12,
            0,
        ),
    )


def test_two_body_postprocess_only_fetches_sun_and_central_body(monkeypatch):
    requested = {}

    def fake_load_kernels():
        return None

    def fake_epoch_to_et(epoch):
        assert epoch == "2026-01-01T00:00:00"
        return 123.0

    def fake_get_body_positions(body_names, epoch_et, t0, tf, n_samples):
        requested["body_names"] = list(body_names)
        requested["epoch_et"] = epoch_et
        requested["span"] = (t0, tf, n_samples)
        return {
            "bodies": {
                "sun": {"positions": [[10.0, 0.0, 0.0], [20.0, 0.0, 0.0]]},
                "earth": {"positions": [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]},
            }
        }

    monkeypatch.setattr("leibniz.dynamics.postprocess.load_kernels", fake_load_kernels)
    monkeypatch.setattr("leibniz.dynamics.postprocess.epoch_to_et", fake_epoch_to_et)
    monkeypatch.setattr("leibniz.dynamics.postprocess.get_body_positions", fake_get_body_positions)

    result = to_simulation_result(
        req={
            "central_body": "earth",
            "epoch": "2026-01-01T00:00:00",
        },
        dynamics={
            "type": "builtin",
            "model_id": "two_body",
            "params": {"mu": 398600.4418},
        },
        execution=_make_execution(),
    )

    assert requested["body_names"] == ["sun", "earth"]
    assert requested["epoch_et"] == 123.0
    assert requested["span"] == (0.0, 10.0, 2)
    assert set(result.body_ephemeris.keys()) == {"sun", "earth"}


def test_two_body_postprocess_keeps_spacecraft_offset_by_central_body(monkeypatch):
    def fake_load_kernels():
        return None

    def fake_epoch_to_et(_epoch):
        return 0.0

    def fake_get_body_positions(_body_names, _epoch_et, _t0, _tf, _n_samples):
        return {
            "bodies": {
                "sun": {"positions": [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]},
                "earth": {"positions": [[100.0, 200.0, 300.0], [110.0, 220.0, 330.0]]},
            }
        }

    monkeypatch.setattr("leibniz.dynamics.postprocess.load_kernels", fake_load_kernels)
    monkeypatch.setattr("leibniz.dynamics.postprocess.epoch_to_et", fake_epoch_to_et)
    monkeypatch.setattr("leibniz.dynamics.postprocess.get_body_positions", fake_get_body_positions)

    result = to_simulation_result(
        req={
            "central_body": "earth",
            "epoch": "2026-01-01T00:00:00",
        },
        dynamics={
            "type": "builtin",
            "model_id": "two_body",
            "params": {"mu": 398600.4418},
        },
        execution=_make_execution(),
    )

    assert result.states[0][:3] == [101.0, 202.0, 303.0]
    assert result.states[1][:3] == [114.0, 225.0, 336.0]
    assert result.states[0][3:] == [1.1, 2.2, 3.3]
    assert result.states[1][3:] == [1.4, 2.5, 3.6]
