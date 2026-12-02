  idf_component_register(
      SRCS "main.c" "arm.c" "motor_driver.c"
           "encoder.c" "ultrasonic.c" "safety.c" "imu.c" "motion.c" "odom.c"
      INCLUDE_DIRS "include"
  )