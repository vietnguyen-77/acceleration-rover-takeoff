#include "params.h"
#include <Preferences.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

Params tune; // the actual variable that extern Params tune promised

// everything about one setting
struct ParamInfo {
    const char* name;   // "max_speed": what you type
    float* value;       // points at that setting inside tune
    float def, lo, hi;  // default, min, max
    const char* help;
};

// same table, this time as a list of ParamInfo
static const ParamInfo TABLE[] = {
    #define PARAM(name, def, lo, hi, help) {#name, &tune.name, def, lo, hi, help},
    #include "params_table.h"
    #undef PARAM
};

static const char* NVS_NAMESPACE = "rover3";   // where the settings live in flash
static SemaphoreHandle_t nvsLock = nullptr;    // flash is touched from two tasks later

static void lockNvs() {
  if (!nvsLock) nvsLock = xSemaphoreCreateMutex();
  xSemaphoreTake(nvsLock, portMAX_DELAY);
}

static void unlockNvs() {
  xSemaphoreGive(nvsLock);
}

static float clampTo(const ParamInfo& p, float v) {
  if (v < p.lo) return p.lo;
  if (v > p.hi) return p.hi;
  return v;
}

bool paramFlag(float v) {
  return v >= 0.5f;
}

void defaultParams() {
  for (const auto& p : TABLE) {
    *p.value = p.def;
  }
}

void loadParams() {
  defaultParams();
  lockNvs();
  Preferences prefs;
  if (prefs.begin(NVS_NAMESPACE, true)) {   // true = read-only
    for (const auto& p : TABLE) {
      *p.value = clampTo(p, prefs.getFloat(p.name, p.def));
    }
    prefs.end();
  }
  unlockNvs();
}

bool saveParams() {
  lockNvs();
  Preferences prefs;
  bool ok = prefs.begin(NVS_NAMESPACE, false);   // false = we want to write
  if (ok) {
    // only write what changed: each flash write briefly stalls both cores
    for (const auto& p : TABLE) {
      bool changed = !prefs.isKey(p.name) || prefs.getFloat(p.name, 0.0f) != *p.value;
      if (changed) {
        if (prefs.putFloat(p.name, *p.value) == 0) ok = false;
      }
    }
    prefs.end();
  }
  unlockNvs();
  return ok;
}