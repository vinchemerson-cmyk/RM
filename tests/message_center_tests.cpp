#include <cstdio>
#include <cstdlib>
#include "message_center/message_center.h"
#include "algorithm/angle_math.h"

namespace { uint32_t now; }
extern "C" uint32_t osKernelGetTickCount() { return now; }
extern "C" void Error_Handler() { std::abort(); }
static void Check(bool condition, const char* message)
{
    if (!condition) { std::fprintf(stderr, "%s\n", message); std::exit(1); }
}

int main()
{
    char topic[] = "test/timestamp";
    auto* pub = PubRegister(topic, sizeof(uint32_t));
    auto* first = SubRegister(topic, sizeof(uint32_t));
    auto* second = SubRegister(topic, sizeof(uint32_t));
    uint32_t input = 1, value = 0, tick = 0;
    now = 10;
    PubPushMessage(pub, &input);
    now = 100;
    Check(SubGetMessageWithTick(first, &value, &tick) && value == 1 && tick == 10,
          "Delayed consumer preserves publication tick");
    Check(!angleMath::Fresh(now, tick, 30, 1000), "Queued state is stale at consumption");
    Check(SubGetMessage(second, &value) && value == 1, "Legacy consumer reads same payload independently");
    input = 2;
    PubPushMessageAt(pub, &input, 90); // Original ISR arrival, not bridge processing time.
    input = 3;
    PubPushMessageAt(pub, &input, 95);
    Check(SubGetMessageWithTick(first, &value, &tick) && value == 3 && tick == 95,
          "Overwrite replaces timestamp and payload together");
    Check(SubGetMessageWithTick(second, &value, &tick) && value == 3 && tick == 95,
          "Each subscriber keeps original ISR timestamp");
    Check(!SubGetMessageWithTick(first, &value, &tick), "Consumed queue stays empty");
    now = 3;
    PubPushMessageAt(pub, &input, UINT32_MAX - 2);
    Check(SubGetMessageWithTick(first, &value, &tick) && angleMath::AgeMs(now, tick, 1000) == 6,
          "Preserved timestamp survives tick wrap");
    std::puts("message center timestamps passed");
}
