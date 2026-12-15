#if !defined(IMU_H)
#define IMU_H

void imu_init(void);
float imu_read_acceleration_x(void);
float imu_read_acceleration_y(void);
float imu_read_acceleration_z(void);
float imu_read_rotation_x(void);
float imu_read_rotation_y(void);
float imu_read_rotation_z(void);

#endif // !defined(IMU_H)