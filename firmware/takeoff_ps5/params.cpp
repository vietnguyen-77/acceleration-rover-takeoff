#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include "params.h"
#include "telemetry.h"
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

static const size_t COUNT = sizeof(TABLE) / sizeof(TABLE[0]);   // how many entries?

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

/// find setting by name, return nullptr if no such name
static const ParamInfo* findParam(const char* name) {
  for (const auto& p : TABLE) {
    if (strcmp(p.name, name) == 0) return &p;
  }
  return nullptr;
}

// printf, but hands finished line to reply()
static void say(Reply reply, void* ctx, const char* fmt, ...) {
  char line[160];
  va_list args;
  va_start(args, fmt);
  vsnprintf(line, sizeof line, fmt, args);
  va_end(args);
  reply(line, ctx);
}

// print one setting: name, value, range, help
static void showParam(const ParamInfo& p, Reply reply, void* ctx) {
  say(reply, ctx, "%s=%.3f  [%.2f..%.2f]  %s", p.name, *p.value, p.lo, p.hi, p.help);
}

// Turn text into number, clamp, store
static void setParam(const ParamInfo& p, const char* text, Reply reply, void* ctx) {
  char* end = nullptr;
  float v = strtof(text, &end);
  if (end == text) {
    say(reply, ctx, "not a number: '%s'", text);
    return;
  }
  float c = clampTo(p, v);
  *p.value = c;
  if (c!= v) {
    say(reply, ctx, "%s=%.3f (clamped from %.3f)", p.name, c, v);
  } else {
    say (reply, ctx, "%s=%.3f", p.name, c);
  }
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

void handleCommand(const char* input, Reply reply, void* ctx) {
  // copy the line into buffer, trimming spaces off both ends
  char line[128];
  size_t n = 0;
  while (*input && isspace((unsigned char)*input)) {
    input++;
  }
  while (*input && n < sizeof line - 1) {
    line[n++] = *input++;
  }
  while (n > 0 && isspace((unsigned char)line[n - 1])) {
    n--;
  }
  line[n] = '\0';
  if (n == 0) return;   // empty line, ignore

  // check for "name=value" or "name value"
  char* sep = strpbrk(line, "= ");
  if (sep) {
    *sep = '\0';   // split into two strings
    const ParamInfo* p = findParam(line);
    if (!p) {
      say(reply, ctx, "unknown setting: %s (send dump for list)", line);
      return;
    }
    char* text = sep + 1;                      // the part after the = or space
    while (*text == ' ' || *text == '=') {     // allows "name = value"
      text++;
    }
    setParam(*p, text, reply, ctx);
    return;
  }

  // one-word commands
  if (strcmp(line, "dump") == 0) {
    for (const auto& p : TABLE) {
      showParam(p, reply, ctx);
    }
    say(reply, ctx, "end of list (%u settings)", (unsigned)COUNT);
  } else if (strcmp(line, "save") == 0) {
    if (saveParams()) {
      say(reply, ctx, "saved %u settings to flash", (unsigned)COUNT);
    } else {
      say(reply, ctx, "save FAILED");
    }
  } else if (strcmp(line, "load") == 0) {
    loadParams();
    say(reply, ctx, "loaded saved settings (send dump to see them)");
  } else if (strcmp(line, "defaults") == 0) {
    defaultParams();
    say(reply, ctx, "defaults restored live; send save to keep them");
  } else if (strcmp(line, "status") == 0) {
    char buf[200];
    formatStatus(buf, sizeof buf);
    say(reply, ctx, "%s", buf);
  } else if (strcmp(line, "help") == 0) {
    say(reply, ctx, "name=value | name | dump | save | load | defaults | status | help");
  } else {
    // just a setting name: show that one setting
    const ParamInfo* p = findParam(line);
    if (p) {
      showParam(*p, reply, ctx);
    } else {
      say(reply, ctx, "unknown command: %s (send help)", line);
    }
  }
}