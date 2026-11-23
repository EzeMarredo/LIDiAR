  idf_component_register(
      SRCS "main.c" "arm.c" "motor_driver.c"
           "imu.c" "imu_filter.c" "ultrasonic.c" "safety.c"
      INCLUDE_DIRS "include"
  )