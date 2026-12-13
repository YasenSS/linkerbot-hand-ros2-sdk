"""The ROS representation of the SDK's cached static sensor information."""

from linkerbot_hand_msgs.msg import SensorInfo


def sensor_info_to_messages(information):
    return [
        SensorInfo(
            sensor_name=name,
            sensor_type=info.sensor_type or "",
            rows=len(info.layout) if info.layout else 0,
            columns=len(info.layout[0]) if info.layout else 0,
            layout=[value for row in info.layout for value in row]
            if info.layout
            else [],
            fields=list(info.fields),
            units=[unit or "" for unit in info.units],
        )
        for name, info in information.items()
    ]
