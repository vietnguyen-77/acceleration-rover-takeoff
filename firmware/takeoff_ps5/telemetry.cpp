#include "telemetry.h"
#include <esp_system.h>
#include "tuning.h"

Telemetry telem; 

void formatStatus(char* buf, size_t size) {
  snprintf(buf, size,
           "link=%s pad=%d armed=%d acc=%d L=%.2f R=%.2f "
           "base=%.1f elbow=%.1f claw=%.1f preset=%s heap=%lu reset=%s",
           tuningState(), telem.connected, telem.armed, telem.accuracy, telem.left, telem.right,
           telem.base, telem.elbow, telem.claw, telem.preset,
           (unsigned long)ESP.getFreeHeap(), telem.resetReason);
}

const char* describeResetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:
      return "power-on";
    case ESP_RST_EXT:
      return "reset-pin";
    case ESP_RST_SW:
      return "software";
    case ESP_RST_PANIC:
      return "crash";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:
      return "watchdog";
    case ESP_RST_BROWNOUT:
      return "BROWNOUT";
    case ESP_RST_DEEPSLEEP:
      return "deep-sleep";
    default:
      return "other";
  }
}