#include "params.h"
#include <Preferences.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

Params tune;   // the actual variable that "extern Params tune;" promised

namespace {

// Everything we know about one setting
struct ParamInfo {
  const char* name;        // "max_speed": what you type
  float Params::*field;    // which field of Params it is
  float def, lo, hi;       // default, min, max
  const char* help;
};

// The same table again, this time as a list of ParamInfo
const ParamInfo TABLE[] = {
#define PARAM(name, def, lo, hi, help) {#name, &Params::name, def, lo, hi, help},
#include "params_table.h"
#undef PARAM
};

const char* NVS_NAMESPACE = "rover3";   // where the settings live in flash (your tuned values are here: keep it)
SemaphoreHandle_t nvsLock = nullptr;    // flash is touched from two tasks (the Wi-Fi tuner, later)

void lockNvs() {
  if (!nvsLock) nvsLock = xSemaphoreCreateMutex();
  xSemaphoreTake(nvsLock, portMAX_DELAY);
}
void unlockNvs() { xSemaphoreGive(nvsLock); }

// Keep v inside the setting's [min, max] range
float clampTo(const ParamInfo& p, float v) {
  if (v < p.lo) return p.lo;
  if (v > p.hi) return p.hi;
  return v;
}

}  // namespace

bool paramFlag(float v) { return v >= 0.5f; }

void defaultParams() {
  for (const auto& p : TABLE) tune.*(p.field) = p.def;
}

void loadParams() {
  defaultParams();
  lockNvs();
  Preferences prefs;
  if (prefs.begin(NVS_NAMESPACE, true)) {   // true = read-only
    for (const auto& p : TABLE) tune.*(p.field) = clampTo(p, prefs.getFloat(p.name, p.def));
    prefs.end();
  }
  unlockNvs();
}

bool saveParams() {
  lockNvs();
  Preferences prefs;
  bool ok = prefs.begin(NVS_NAMESPACE, false);
  if (ok) {
    // Only write what changed: each write is a flash commit that briefly stalls both cores
    for (const auto& p : TABLE) {
      float v = tune.*(p.field);
      float stored = prefs.getFloat(p.name, NAN);
      if (!(stored == v)) ok = prefs.putFloat(p.name, v) > 0 && ok;
    }
    prefs.end();
  }
  unlockNvs();
  return ok;
}