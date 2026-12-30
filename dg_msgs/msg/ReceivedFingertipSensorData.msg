# ReceivedFingertipSensorData message
# Struct for Viewing Gripper Fingertip Sensor Data

# Attached sensor type (DG_SENSOR_TYPE enum value; numbers changed with SDK 3.0.0)
# 0 none
# 1 M 6-axis F/T, 2 M 3-axis force, 41 S 6-axis F/T
# 21 M tactile, 22 M tactile high, 23 M tactile 3D, 24 M tactile type 2
# 61 S tactile, 62 S tactile 3D
int32 sensor_type

# Index of finger that each sensor is attached to (MAX_FINGER_COUNT = 5)
int32[5] attached_finger

# Force/Torque data for gripper fingertips
# 6 values per finger (fx, fy, fz, tx, ty, tz) * 5 fingers max
float32[30] force_torque

# Tactile sensor data, one finger after the other. Values per finger by sensor type:
# 1 and 41: 3 (contact point x, y, z), only with firmware 4.0 and later
# 21: 15   22: 96   23 and 62: 159 (total x, y, z, then x, y, z of 52 cells)
# 24: 19   61: 18
int16[795] tactile
