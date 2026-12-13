# 传感器槽位名称，例如 thumb/index/middle/ring/pinky。
string sensor_name
# 未知型号为空字符串；NO_SENSOR 表示设备明确报告无传感器。
string sensor_type
# 静态触点分布，按行展开。1=有触点，0=无触点。
# 未知布局为 rows=columns=0 且 layout 为空，不代表当前无受力。
uint16 rows
uint16 columns
uint8[] layout
# 当前 SDK 已支持读取的物理量名称，不随本次读取选择变化。
string[] fields
# One SDK unit per fields entry, in the same order; empty means unknown.
string[] units
