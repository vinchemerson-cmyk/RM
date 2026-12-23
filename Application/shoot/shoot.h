/** @file shoot.h @brief 云台板摩擦轮初始化入口。 */
#pragma once
namespace shoot
{
	/** @brief 注册两台 M3508，创建 1ms 摩擦轮任务。 */
	void Init();
	/** @brief 双轮实时就绪状态，仅供诊断。 */
	bool WheelsReady();
	/** @brief 本次使能已完成起转，双轮仍在线、正转且输出允许。 */
	bool FeedPermitted();
}
