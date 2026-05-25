#ifndef GLOBAL_H
#define GLOBAL_H

#include <atomic>
#include <string>
#include "PwmController.h"
#include "PIDController.h"
#include "parking_module.h"

const std::string kp_file = "./kp";
const std::string ki_file = "./ki";
const std::string kd_file = "./kd";

const std::string mortor_kp_file = "./mortor_kp";
const std::string mortor_ki_file = "./mortor_ki";
const std::string mortor_kd_file = "./mortor_kd";
const std::string parking_mortor_kp_file = "./parking_mortor_kp";
const std::string parking_mortor_ki_file = "./parking_mortor_ki";
const std::string parking_mortor_kd_file = "./parking_mortor_kd";
const std::string kp_high_file = "./kp_high";
const std::string ki_high_file = "./ki_high";
const std::string kd_high_file = "./kd_high";

const std::string start_file = "./start";
const std::string showImg_file = "./showImg";
const std::string destfps_file = "./destfps";
const std::string foresee_file = "./foresee";
const std::string saveImg_file = "./saveImg";
const std::string speed_file = "./speed";
const std::string speed_high_file = "./speed_high";
const std::string servo_mid_file = "./servoMid";

extern double speed_diff_k; // 差速系数
const std::string speed_diff_k_file = "./speed_diff_k";

extern int TURN_DURATION; // 0.3s / 0.008s ≈ 37.5，取38
const std::string turn_duration_file = "./turn_duration";
extern int RIGHT_TURN_DURATION;
const std::string right_turn_duration_file = "./right_turn_duration";

extern ParkingModule g_parking;

// 从文件读取双精度值
double readDoubleFromFile(const std::string& filename);

// 从文件中读取标志
bool readFlag(const std::string& filename);

/** 文件不存在或无法打开时直接返回 false，不向 stderr 打日志（用于可选功能开关）。 */
bool readFlagQuiet(const std::string& filename);

extern std::atomic<double> PID_rotate;
extern std::atomic<bool> pause_flag;   

extern double target_speed;
extern double target_speed_high;
extern double kp_high;
extern double ki_high;
extern double kd_high;
extern int servo_mid;
extern PwmController servo;

extern PIDController ServoControl;
extern double servo_error_temp;

extern int trigger_count;
extern bool trigger1_fired;
extern bool trigger2_fired;
extern bool trigger3_fired;
extern bool trigger4_fired;
extern bool trigger5_fired;
extern bool trigger6_fired;
extern bool trigger7_fired;

#endif
