"""Readable device identity without duplicate raw wire representations."""

from linkerbot_hand import DeviceInfo

from linkerbot_hand_msgs import msg as ros_messages


def device_info_to_message(info: DeviceInfo):
    values = {}
    for name in ros_messages.HandDeviceInfo.get_fields_and_field_types():
        value = getattr(info, name)
        if name.endswith("_version") and name != "protocol_version":
            values[name] = ros_messages.VersionField(
                text="" if value is None else value.text
            )
        else:
            values[name] = "" if value is None else getattr(value, "value", value)
    return ros_messages.HandDeviceInfo(**values)
