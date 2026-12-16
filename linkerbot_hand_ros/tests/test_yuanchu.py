"""Yuanchu xyz vectors retain axes, local validity and low-rate layout."""

from math import isnan
from struct import pack

import pytest
from linkerbot_hand import ForceFieldSample
from linkerbot_hand.api.sensor_info import sensor_info_from_profile
from linkerbot_hand.capabilities.registry import get_declared_capabilities
from linkerbot_hand_ros.conversion import (
    device_description_to_message,
)
from linkerbot_hand_ros.conversion.state import force_field_to_message
from sample_data import build_force, meta, sensor_sample


def test_yuanchu_xyz_is_one_axis_major_vector_with_no_fabricated_fn():
    caps = get_declared_capabilities("O30", side="left")
    raw = pack("<" + ("h" * 57), *range(57))
    sensor = sensor_sample(
        "thumb", 1, "xyz_I16_19", raw, sensor_type="TSSP_YC", rows=0, columns=0
    )
    caps, sample = build_force(caps, sensors=(sensor,))
    assert sample.fn is None
    layout = sensor_info_from_profile(caps)["thumb"].layout
    message = force_field_to_message(sample.xyz, layout=layout)
    assert (message.rows, message.cols, len(message.layout), sum(message.layout)) == (
        3,
        19,
        35,
        19,
    )
    assert list(message.sensors[0].raw) == [
        float(v) for axis in range(3) for v in range(axis, 57, 3)
    ]
    layout = next(
        f
        for f in device_description_to_message(caps).sensors[0].fields
        if f.semantic == "xyz"
    )
    assert layout.component_count == 3 and layout.element_count == 19
    assert layout.rows == layout.columns == 0


def test_xyz_missing_and_invalid_points_keep_structure():
    sample = ForceFieldSample(
        "xyz",
        (((0, 2, 3),) + ((4, 5, 6),) * 18, None),
        meta(),
        ((True,) + (False,) * 18, None),
    )
    message = force_field_to_message(sample)
    values = message.sensors[0].raw
    assert [values[i] for i in (0, 19, 38)] == [0.0, 2.0, 3.0]
    assert all(isnan(values[i]) for i in (1, 20, 39))
    assert list(message.sensors[0].get_fields_and_field_types()) == ["raw"]
    assert not message.sensors[1].raw


def test_normal_field_keeps_zero_invalid_and_missing_values_without_status_flags():
    sample = ForceFieldSample("fn", ((0, 99), None), meta(), ((True, False), None))
    message = force_field_to_message(sample)
    assert message.sensors[0].raw[0] == 0.0
    assert isnan(message.sensors[0].raw[1])
    assert not message.sensors[1].raw
    assert all(
        list(sensor.get_fields_and_field_types()) == ["raw"]
        for sensor in message.sensors
    )


def test_yc_rates_share_one_physical_query_and_update_at_runtime():
    from linkerbot_hand import PollingPlan, TelemetrySemantic, UnsupportedOperationError
    from linkerbot_hand.capabilities.polling import resolve_poll_rates
    from linkerbot_hand_ros.driver_config import read_driver_configuration
    from linkerbot_hand_ros.parameter_updates import PARAMETER_DEFAULTS
    from test_force_fields import o30_tashan_sample

    params = dict(
        PARAMETER_DEFAULTS,
        model="O30",
        angles_hz=0.0,
        force_xyz_hz=10.0,
        force_xs_hz=10.0,
        force_ys_hz=10.0,
        force_zs_hz=10.0,
        force_t_hz=1.0,
    )
    config = read_driver_configuration(params.__getitem__)
    caps = get_declared_capabilities("O30", side="left")
    sensor = sensor_sample(
        "thumb",
        1,
        "xyz_I16_19;xS_I16_1;yS_I16_1;zS_I16_1;T_I16_1",
        bytes(122),
        sensor_type="TSSP_YC",
        rows=0,
        columns=0,
    )
    caps, _ = build_force(caps, sensors=(sensor,))
    assert resolve_poll_rates(config.polling_plan, caps) == {
        TelemetrySemantic.FORCE: 10
    }
    updated = config.with_runtime_rates({"force_xyz_hz": 20.0})
    assert resolve_poll_rates(updated.polling_plan, caps) == {
        TelemetrySemantic.FORCE: 20
    }
    tashan, _ = o30_tashan_sample()
    with pytest.raises(UnsupportedOperationError):
        resolve_poll_rates(PollingPlan(force_xyz_hz=10), tashan)
