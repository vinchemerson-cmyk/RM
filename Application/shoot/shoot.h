/** @file shoot.h @brief 云台板摩擦轮初始化入口。 */
#pragma once
namespace shoot
{
	/** @brief 注册两台 M3508，创建 1ms 摩擦轮任务。 */
	void Init();
	/** @brief 返回最近一次摩擦轮就绪状态，供云台板发布拨弹触发意图。 */
	bool WheelsReady();
}
