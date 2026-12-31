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

/**
 * @brief 折叠状态机对底盘/云台控制量的覆盖(底盘跟随/云台锁定/小yaw顶左限位/pitch强制水平)
 * @param yaw_small_prev 模式分发前的小yaw参考,锁定期间用于丢弃本周期手动/视觉修改
 */
void FoldCmdOverride(float yaw_small_prev);

/**
 * @brief 上电自动运动:先pitch后yaw依次在宏设定范围内往返,覆盖手动/视觉参考
 */
void AutoMotionUpdate(void);

#endif // !ROBOT_CMD_H