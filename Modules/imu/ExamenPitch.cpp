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
        constexpr std::uint16_t kPitchRateHz = 200U;
        constexpr auto kStop = Command(0x91U, std::array<std::uint8_t, 1>{0x02U});
        constexpr auto kSubscribe = Command(0x90U, std::array<std::uint8_t, 4>{
            kEulerType, kPitchRateHz & 0xFFU, kPitchRateHz >> 8U, 0x01U});
        constexpr auto kStart = Command(0x91U, std::array<std::uint8_t, 1>{0x01U});

        usart* uart{};
        osThreadId_t taskHandle{};
        PitchParser parser{};
        PitchSample latest{};
        std::uint32_t lastReceiveTick{};

        void Receive(usart* instance)
        {
            const auto& rx = instance->Receive();
            const std::uint32_t now = osKernelGetTickCount();
            if (now - lastReceiveTick > kPitchTimeoutMs)
                parser.Reset();
            lastReceiveTick = now;

            PitchSample sample{.tick = now};
            const auto size = std::min<std::size_t>(rx.rx_size, rx.rx_buffer.size());
            for (std::size_t i = 0; i < size; ++i)
                if (parser.Push(rx.rx_buffer[i], sample.pitch_deg))
                    sample.valid = true;
            if (sample.valid)
            {
                const auto mask = taskENTER_CRITICAL_FROM_ISR();
                latest = sample;
                taskEXIT_CRITICAL_FROM_ISR(mask);
            }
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
                PitchSample sample{};
                // UART 订阅在 EXAMEN 重启后丢失，收不到有效帧时重新订阅。
                if (!LatestPitch(sample) && Send(kStop))
                {
                    osDelay(2U);
                    if (Send(kSubscribe))
                    {
                        osDelay(2U);
                        (void)Send(kStart);
                    }
                }
                osDelay(500U);
            }
        }
    }

    void CreateTask()
    {
        if (taskHandle != nullptr)
            return;
        uart = usart::Register({
            .usart_handle = &huart1,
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

    bool LatestPitch(PitchSample& sample)
    {
        taskENTER_CRITICAL();
        sample = latest;
        const std::uint32_t now = osKernelGetTickCount();
        taskEXIT_CRITICAL();
        return sample.valid && now - sample.tick <= kPitchTimeoutMs;
    }
}
