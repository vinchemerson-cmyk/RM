#include "ExamenPitch.h"
#include "ExamenProtocol.hpp"

#include <algorithm>

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"
#include "usart.h"
#include "usart/usart.hpp"

namespace imu::examen
{
    namespace
    {
        constexpr std::uint16_t kEulerRateHz = 200U;
        constexpr auto kStop = Command(0x91U, std::array<std::uint8_t, 1>{0x02U});
        constexpr auto kSubscribeEuler = Command(0x90U, std::array<std::uint8_t, 4>{
            kEulerType, kEulerRateHz & 0xFFU, kEulerRateHz >> 8U, 0x01U});
        constexpr auto kSubscribeAngularRate = Command(0x90U, std::array<std::uint8_t, 4>{
            kAngularRateType, kEulerRateHz & 0xFFU, kEulerRateHz >> 8U, 0x01U});
        constexpr auto kStart = Command(0x91U, std::array<std::uint8_t, 1>{0x01U});

        usart* uart{};
        osThreadId_t taskHandle{};
        EulerParser parser{};
        HeadingTracker headingTracker{};
        EulerSample latest{};
        AngularRateSample latestAngularRate{};
        bool streamAngularRate{};
        std::uint32_t lastReceiveTick{};
        std::uint32_t lastEulerTick{};

        //IMU串口接收回调
        void Receive(usart* instance)
        {
            const auto& rx = instance->Receive();
            const std::uint32_t now = osKernelGetTickCount();
            if (now - lastReceiveTick > kEulerTimeoutMs)
                parser.Reset();
            lastReceiveTick = now;

            EulerFrame frame{};
            AngularRateFrame angularRate{};
            bool gotFrame = false;
            const auto size = std::min<std::size_t>(rx.rx_size, rx.rx_buffer.size());
            for (std::size_t i = 0; i < size; ++i)
                if (parser.Push(rx.rx_buffer[i], frame, streamAngularRate ? &angularRate : nullptr))
                    gotFrame = true;
            if (angularRate.valid)
            {
                const auto mask = taskENTER_CRITICAL_FROM_ISR();
                latestAngularRate = {angularRate.body_dps, now, true};
                taskEXIT_CRITICAL_FROM_ISR(mask);
            }
            if (!gotFrame)
                return;

            // 帧率固定为 200Hz；同一 DMA 回调内多帧时 tick 差为 0，回退到标称周期。
            const std::uint32_t frequency = osKernelGetTickFreq();
            float dt_s = lastEulerTick == 0U
                             ? 0.0F
                             : static_cast<float>(now - lastEulerTick) / static_cast<float>(frequency);
            if (!(dt_s > 0.0F) || dt_s > 0.05F)
                dt_s = 1.0F / static_cast<float>(kEulerRateHz);
            const bool reanchor = lastEulerTick != 0U && now - lastEulerTick > kEulerTimeoutMs;
            lastEulerTick = now;

            const auto heading = headingTracker.Update(frame.yaw_deg, dt_s, reanchor);
            EulerSample sample;
            sample.roll_deg = frame.roll_deg;
            sample.pitch_deg = frame.pitch_deg;
            sample.yaw_deg = frame.yaw_deg;
            sample.heading_deg = heading.heading_deg;
            sample.heading_rate_dps = heading.rate_dps;
            sample.reference_epoch = heading.reference_epoch;
            sample.tick = now;
            sample.valid = true;

            const auto mask = taskENTER_CRITICAL_FROM_ISR();
            latest = sample;
            taskEXIT_CRITICAL_FROM_ISR(mask);
        }

        template <std::size_t N>
        bool Send(const std::array<std::uint8_t, N>& frame)
        {
            usartConfig::Input packet{.tx_len = N};
            std::copy(frame.begin(), frame.end(), packet.tx_buffer.begin());
            return uart->Transmit(packet) == HAL_OK;
        }

        void Task(void*)
        {
            for (;;)
            {
                if (uart->Receive().rx_start_status != HAL_OK)
                    uart->restartRx();

                EulerSample sample{};
                AngularRateSample angularRate{};//样本角速度
                const bool healthy = LatestEuler(sample) && (!streamAngularRate || LatestAngularRate(angularRate));
                // UART 订阅在 EXAMEN 重启后丢失，收不到有效帧时重新订阅。
                if (!healthy && uart->Receive().rx_start_status == HAL_OK && Send(kStop))
                {
                    osDelay(2U);
                    bool subscribed = true;
                    if (streamAngularRate)
                    {
                        subscribed = Send(kSubscribeAngularRate);
                        osDelay(2U);
                    }
                    if (subscribed && Send(kSubscribeEuler))
                    {
                        osDelay(2U);
                        (void)Send(kStart);
                    }
                }
                osDelay(500U);
            }
        }
    } // namespace

    void CreateTask(bool subscribeAngularRate)
    {
        if (taskHandle != nullptr)
            return;
        streamAngularRate = subscribeAngularRate;
        uart = usart::Register({
            .usart_handle = &huart10,
            .tx_mode = usartConfig::TRANSFER_BLOCKING,
            .rx_data_len = usartConfig::RX_BUF_SIZE,
            .usart_callback_func = Receive,
            .module_instance = &uart,
        });
        if (uart == nullptr)
            Error_Handler();

        constexpr osThreadAttr_t attrs{
            .name = "ExamenPitch",
            .stack_size = 1536U,
            .priority = osPriorityNormal,
        };
        taskHandle = osThreadNew(Task, nullptr, &attrs);
        if (taskHandle == nullptr)
            Error_Handler();
    }

    bool LatestEuler(EulerSample& sample)
    {
        taskENTER_CRITICAL();
        sample = latest;
        const std::uint32_t now = osKernelGetTickCount();
        taskEXIT_CRITICAL();
        return sample.valid && now - sample.tick <= kEulerTimeoutMs;
    }

    bool LatestAngularRate(AngularRateSample& sample)
    {
        taskENTER_CRITICAL();
        sample = latestAngularRate;
        const std::uint32_t now = osKernelGetTickCount();
        taskEXIT_CRITICAL();
        return sample.valid && now - sample.tick <= kEulerTimeoutMs;
    }

    bool LatestPitch(PitchSample& sample)
    {
        EulerSample euler{};
        const bool fresh = LatestEuler(euler);
        sample.pitch_deg = euler.pitch_deg;
        sample.tick = euler.tick;
        sample.valid = euler.valid;
        return fresh;
    }
}
