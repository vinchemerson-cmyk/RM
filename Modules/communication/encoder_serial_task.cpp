/** @file encoder_serial_task.cpp @brief UART7 DMA 每 10ms 输出最新云台 pitch 或底盘四轮诊断。 */
#include "encoder_serial_task.h"
#include "cmsis_os2.h"
#include "main.h"
#include "imu/ExamenPitch.h"
#include "usart.h"
#include "usart/usart.hpp"

namespace
{
	osThreadId_t                 taskHandle       = nullptr;
	serialTasks::AxisSnapshotProvider feedbackProvider = nullptr;
	serialTasks::ChassisSnapshotProvider chassisProvider = nullptr;
	enum class ImuTelemetry { Disabled, Euler, EulerAndGyro };
	ImuTelemetry imuTelemetry{};
	constexpr osThreadAttr_t     taskAttrs{
		.name = "EncoderSerialTask", .stack_size = 2048U, .priority = osPriorityNormal,
	};
	constexpr uint32_t kPrintPeriodMs = 10U;//串口打印周期
	static_assert(usartConfig::TX_BUF_SIZE >= 256U, "UART control telemetry requires a 256-byte buffer");

	/** @brief 在任务中注册 UART7；BSP 将临时文本复制至 AXI SRAM 长期 DMA 缓冲。 */
	void Task(void*)
	{
		constexpr usartConfig::Config config{
			.usart_handle        = &huart7,
			.tx_mode             = usartConfig::TRANSFER_DMA,
			.rx_data_len         = 0U,
			.usart_callback_func = nullptr,
			.module_instance     = &taskHandle,
		};
		auto* uart = usart::Register(config);
		for (;;)
		{
			usartConfig::Input tx{};
			const uint32_t     now = osKernelGetTickCount();
			if (chassisProvider != nullptr)
			{
				const auto snapshot = chassisProvider();
				tx.tx_len = static_cast<uint32_t>(serialTasks::FormatChassisTelemetryLine(
					reinterpret_cast<char*>(tx.tx_buffer.data()), tx.tx_buffer.size(), snapshot, now));
			}
			else if (feedbackProvider != nullptr)
			{
				const auto snapshot = feedbackProvider();
				tx.tx_len = static_cast<uint32_t>(serialTasks::FormatAxisTelemetryLine(
					reinterpret_cast<char*>(tx.tx_buffer.data()), tx.tx_buffer.size(), snapshot, now));
			}
			else if (imuTelemetry != ImuTelemetry::Disabled)
			{
				imu::examen::EulerSample euler{};
				imu::examen::AngularRateSample gyro{};
				const bool withGyro = imuTelemetry == ImuTelemetry::EulerAndGyro;
				const bool eulerValid = imu::examen::LatestEuler(euler);
				const bool gyroValid = withGyro && imu::examen::LatestAngularRate(gyro);
				const serialTasks::ImuTelemetrySample sample{
					.euler = {euler.roll_deg, euler.pitch_deg, euler.yaw_deg, euler.heading_rate_dps},
					.gyro_dps = gyro.body_dps,
					.euler_valid = eulerValid,
					.gyro_valid = gyroValid,
				};
				tx.tx_len = static_cast<uint32_t>(serialTasks::FormatImuTelemetryLine(
					reinterpret_cast<char*>(tx.tx_buffer.data()), tx.tx_buffer.size(), sample, withGyro));
			}
			if (tx.tx_len != 0U)
				(void)uart->Transmit(tx); // BUSY/ERROR 不阻塞，下一周期发送最新快照。
			osDelay(kPrintPeriodMs);
		}
	}
}

void serialTasks::CreateImuSerialTask(bool withGyro)
{
	if (taskHandle != nullptr) return;
	imuTelemetry = withGyro ? ImuTelemetry::EulerAndGyro : ImuTelemetry::Euler;
	taskHandle = osThreadNew(Task, nullptr, &taskAttrs);
	if (taskHandle == nullptr)
		Error_Handler();
}

void serialTasks::CreateAxisSerialTask(AxisSnapshotProvider provider)
{
	if (taskHandle != nullptr) return;
	if (provider == nullptr)
		Error_Handler();
	feedbackProvider = provider;
	taskHandle       = osThreadNew(Task, nullptr, &taskAttrs);
	if (taskHandle == nullptr)
		Error_Handler();
}

void serialTasks::CreateChassisSerialTask(ChassisSnapshotProvider provider)
{
	if (taskHandle != nullptr) return;
	if (provider == nullptr) Error_Handler();
	chassisProvider = provider;
	taskHandle      = osThreadNew(Task, nullptr, &taskAttrs);
	if (taskHandle == nullptr) Error_Handler();
}
