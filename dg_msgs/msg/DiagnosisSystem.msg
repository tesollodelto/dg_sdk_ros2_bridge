# DiagnosisSystem message
# Progress and result of the gripper self-diagnosis

# Current step (DG_DIAGNOSIS_STEP enum value)
# 0 none, 1 summary, 10 joint range, 20 current, 30 temperature,
# 40 communication, 50 last error, 60 init
int32 step

# Diagnostic status (DG_DIAGNOSIS_STATE enum value)
# 0 idle, 1 diagnosing, 2 complete, 3 error
int32 state

# Joint currently being diagnosed
int32 current_joint

# Diagnosis report
string report
