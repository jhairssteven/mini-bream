# One control-tick sample for live / offline-compatible controller plots.
# Field set mirrors ground_speed_mpc_ilos log.csv (extra fields may be NaN).

std_msgs/Header header

float32 t
float32 x
float32 y
float32 psi
float32 u
float32 v
float32 r
float32 xte
float32 u_cmd
float32 r_ref
float32 v_ref
float32 kappa
string approach
float32 thrust_l_n
float32 thrust_r_n
float32 u_g
float32 u_mpc
float32 psi_d
float32 x_force
float32 n_moment
# Optional H0 / velocity-MPC refs (NaN if unused)
float32 u_mpc_ref
float32 v_mpc_ref
float32 r_mpc_ref
