#ifndef ROBOT_CMD_H
#define ROBOT_CMD_H


/**
 * @brief 机器人核心控制任务初始化,会被RobotInit()调用
 * 
 */
void RobotCMDInit();

/**
 * @brief 机器人核心控制任务,200Hz频率运行
 *
 */
void RobotCMDTask();

/**
 * @brief 视觉发送任务,1kHz频率运行(挂在INS任务后,姿态取INS 1kHz解算结果)
 *
 */
void VisionTask();

#endif // !ROBOT_CMD_H