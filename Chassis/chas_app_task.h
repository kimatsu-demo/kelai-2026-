#ifndef CHAS_APP_TASK_H                    // 防止头文件重复包含
#define CHAS_APP_TASK_H                    // 定义包含守卫宏

void ChasApp_Init(void);                   // 初始化底盘所有模块
void ChasApp_Task(void);                   // 主循环任务，内部做时间分频
void ChasApp_SetPIDGains(float kp, float ki, float kd); // VOFA 在线修改四路 PID
void ChasApp_GetPIDGains(float *kp, float *ki, float *kd); // 读取当前四路 PID 增益

#endif                                     // 结束 CHAS_APP_TASK_H
