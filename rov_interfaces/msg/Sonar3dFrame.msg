# One Water Linked Sonar 3D-15 shot (its RangeImage, plus the matching signal-strength
# image when one arrives).
#
# distance_m and strength are row-major, height rows x width columns. Pixel (row, col)
# looks along yaw = col / (width - 1) * fov_horizontal_deg - fov_horizontal_deg / 2 and
# pitch = row / (height - 1) * fov_vertical_deg - fov_vertical_deg / 2 (sonar axes:
# x forward, y right, z down). distance_m is 0 where the sonar saw no echo.

std_msgs/Header header        # stamp: host time the shot was received; frame_id: transducer frame

uint32 sequence_id            # counts shots; wraps to 0
float32 speed_of_sound        # m/s
float32 range_max_m           # range setting (the farthest distance the sonar reports)
uint32 frequency_hz           # as reported by the sonar
float32 fov_horizontal_deg    # 90 in low-frequency mode, 40 in high-frequency mode
float32 fov_vertical_deg      # 40

uint32 width                  # columns: 256
uint32 height                 # rows: 64
float32[] distance_m          # distance to the strongest echo per pixel, 0 = no data
uint8[] strength              # signal strength per pixel 0-255; empty if none arrived for this shot
