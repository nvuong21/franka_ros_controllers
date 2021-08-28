float64 stamp
float64[7] q
float64[7] dq
float64[7] qd
float64[7] dqd
# float64[16] Tee
float64[7] tau
float64[7] tau_d  # command torque without coriolis and gravity compensation
float64[7] coriolis
float64[7] gravity
# float64[7] tau_d_processed  # tau_d after being processed by the internal controller
# float64[42] jacobian
# float64[49] mass