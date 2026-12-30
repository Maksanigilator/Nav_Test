# Остаток до цели Nav2 по двум источникам позы, всё в кадре map.
# Цель — последняя точка /plan. Значения ext_cam_* равны NaN, пока поза от
# внешней камеры не получена или устарела.
std_msgs/Header header

float64 goal_x_m
float64 goal_y_m
float64 goal_yaw_deg

# По собственной локализации робота (SLAM).
float64 slam_m
float64 slam_yaw_deg

# По внешней камере и доске на роботе.
float64 ext_cam_m
float64 ext_cam_yaw_deg
