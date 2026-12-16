uint64 timestamp # time since system start (microseconds)

uint32 seq_id
bool armed
bool autoland_active
float32[3] pos_ned
float32[3] att_rad
float32[3] vel_ned
float32[3] rates_rad_s
float32[6] cmd
float32[8] throttles
float32[4] rc_axes
float32 v_batt_used
