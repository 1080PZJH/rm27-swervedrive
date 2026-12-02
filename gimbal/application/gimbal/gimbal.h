#ifndef GIMBAL_H
#define GIMBAL_H

/**
 * @brief 初始化云台,会被RobotInit()调用
 * 
 */
void GimbalInit();

/**
 * @brief 云台任务
 *
 */
void GimbalTask();

/**
 * @brief 云台前馈统一更新(pitch重力前馈+大yaw→小yaw解耦前馈),1kHz调用
 *        须在MotorControlTask()(DMMotorControl)之后调用,否则使用上一拍数据
 */
void GimbalFeedforwardUpdate();

#endif // GIMBAL_H