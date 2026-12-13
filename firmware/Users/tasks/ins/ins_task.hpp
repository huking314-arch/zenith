#ifndef INC_4PI_INS_TASK_HPP
#define INC_4PI_INS_TASK_HPP

#ifdef __cplusplus
extern "C" {
#endif

void StartInsTask(void *argument);

#ifdef __cplusplus
}

// 请求一次陀螺零偏重标定（供 Shell 的 imu_cal 使用）。
// 真正执行在 ins 任务里，避免两个任务并发访问 BMI088 的 SPI。
void RequestImuCalibration();

#endif

#endif //INC_4PI_INS_TASK_HPP
