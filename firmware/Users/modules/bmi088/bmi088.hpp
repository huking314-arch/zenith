#ifndef INC_4PI_BMI088_HPP
#define INC_4PI_BMI088_HPP

#include <cstdint>

namespace bmi088 {

struct ImuData {
    float accel[3];
    float gyro[3];
    float temp_when_cali;
    float temperature;
    float accel_scale;
    float gyro_offset[3];
    float g_norm;
};

enum Error : uint8_t {
    NO_ERROR = 0x00,
    ACC_PWR_CTRL_ERROR = 0x01,
    ACC_PWR_CONF_ERROR = 0x02,
    ACC_CONF_ERROR = 0x03,
    ACC_SELF_TEST_ERROR = 0x04,
    ACC_RANGE_ERROR = 0x05,
    INT1_IO_CTRL_ERROR = 0x06,
    INT_MAP_DATA_ERROR = 0x07,
    GYRO_RANGE_ERROR = 0x08,
    GYRO_BANDWIDTH_ERROR = 0x09,
    GYRO_LPM1_ERROR = 0x0A,
    GYRO_CTRL_ERROR = 0x0B,
    GYRO_INT3_INT4_IO_CONF_ERROR = 0x0C,
    GYRO_INT3_INT4_IO_MAP_ERROR = 0x0D,
    NO_SENSOR = 0xFF,
};

uint8_t init(bool calibrate = false);
void read();
const ImuData& data();

// 静止零偏重标定：重新采 400 次陀螺并刷新 gyro_offset（含温漂）。
// 会阻塞约 10~20 ms，只能在车确实静止时调用（ins 任务负责判断）。
void calibrate_offset();

} // namespace bmi088

#endif //INC_4PI_BMI088_HPP
