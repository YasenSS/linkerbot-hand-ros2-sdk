# 配套客户端/Web 使用的内部设备描述，不是用户能力目录。
uint64 connection_generation
bool verified
string model
string side
string protocol
string transport
bool angle_command_feedback
bool enable
bool disable
JointControl[] joints
RawCommandSpec[] commands
StreamPolicy[] streams
string tactile_state
TactileSensorLayout[] sensors
