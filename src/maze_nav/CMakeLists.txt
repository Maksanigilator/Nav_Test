cmake_minimum_required(VERSION 3.8)
project(maze_nav)

find_package(ament_cmake REQUIRED)

# Пакет без кода: только данные. Их надо положить в share/,
# чтобы launch-файлы находили их через get_package_share_directory().
install(
  DIRECTORY launch worlds models maps params scripts behavior_trees rviz urdf meshes
  DESTINATION share/${PROJECT_NAME}
)

# Узлы, которые запускаются из launch через Node(executable=...), должны
# лежать в lib/, а не только в share/: ros2 ищет исполняемые файлы именно там.
# Остальные скрипты в scripts/ запускаются по полному пути (см. RUN.md),
# им это не нужно.
install(PROGRAMS
  scripts/imu_noise.py
  scripts/depth_noise.py
  scripts/twist_to_stamped.py
  scripts/dropoff_detector.py
  scripts/rail_oracle.py
  scripts/rail_server.py
  scripts/cmd_sign.py
  scripts/imu_axes.py
  scripts/imu_watch.py
  scripts/imu_bias.py
  scripts/imu_level.py
  scripts/cam_level.py
  scripts/cam_pitch.py
  scripts/wt901_node.py
  scripts/rail_entry_monitor.py
  scripts/ext_cam_pose.py
  scripts/ext_cam_anchor.py
  scripts/ext_cam_grid.py
  scripts/ext_cam_tracks.py
  scripts/ext_cam_plot.py
  scripts/ext_cam_map.py
  scripts/ext_cam_step.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
