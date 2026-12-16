std_msgs/Header header
# Matrix dimensions; for xyz, axes x touchpoints (3 x 19 for TSSP_YC).
# 0 x 0 when no common dimensions are known.
uint16 rows
uint16 cols
# One SDK unit per sensors entry, in the same order; empty means unknown.
string[] units
# Optional common physical occupancy, row-major (5 x 7 for TSSP_YC xyz).
uint8[] layout
string[] fields
ForceSensorValue[] sensors
