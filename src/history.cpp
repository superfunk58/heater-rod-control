// Power-history ring buffer for the Heizstabsteuerung. See history.h.
// Three-tier: 30s (4h) + 1min (12h) + 30min (14d) with downsampling

#include "history.h"
#include "webserver.h"
#include "tee_print.h"
#include <Preferences.h>
#include <nvs_flash.h>
#include <time.h>
#include <sys/time.h>
#include <cstring>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

namespace History {

// ----- Static state: Ultra-short (30s, 4h) -----
// Heap-allocated to save DRAM (9.6 KB). Allocated in begin().
static Sample       *s_buf_ultra = nullptr;
static size_t        s_count_ultra = 0;
static size_t        s_index_ultra = 0;
static uint32_t      s_lastSampleEpoch_ultra = 0;

// ----- Static state: Short-term (1min, 12h) -----
static Sample        s_buf_short[CAPACITY_SHORT];
static size_t        s_count_short = 0;
static size_t        s_index_short = 0;
static uint32_t      s_lastSampleEpoch_short = 0;

// ----- Static state: Long-term (30min, 14d) -----
static Sample        s_buf_long[CAPACITY_LONG];
static size_t        s_count_long = 0;
static size_t        s_index_long = 0;
static uint32_t      s_lastSampleEpoch_long = 0;

// ----- Common state -----
static unsigned long s_lastSaveMs = 0;
// Guards the ring buffers + indices. A FreeRTOS mutex (not a portMUX spinlock)
// so longer hold times never disable interrupts (which would starve WiFi and
// trip the watchdog). Only ever taken from task context (loop + httpd tasks).
static SemaphoreHandle_t s_mux = nullptr;

static inline void histLock()   { if (s_mux) xSemaphoreTake(s_mux, portMAX_DELAY); }
static inline void histUnlock() { if (s_mux) xSemaphoreGive(s_mux); }

// Separate mutex to serialize concurrent saveNow() calls. The static scratch
// buffers in saveNow() are shared; without this, an httpd-task saveNow() (from
// handleConfig netChanged) could overwrite the loop task's scratch mid-save.
// This mutex is held for the entire save while s_mux is only held briefly per
// chunk copy — so tickSample() still runs during NVS flash writes.
static SemaphoreHandle_t s_saveMutex = nullptr;

// Zeit-gewichtetes Mitteln an/aus. Bei false: Momentanwert-Snapshot pro Intervall.
static bool s_averaging = true;
void setAveragingEnabled(bool enabled) { s_averaging = enabled; }

// Accumulator for 30s average (ultra-short, time-weighted)
static int32_t       s_accumPowerdraw_ultra = 0;
static int32_t       s_accumWattneeded_ultra = 0;
static int32_t       s_accumSolarpower_ultra = 0;
static int32_t       s_accumHeaterPower_ultra = 0;
static int32_t       s_accumTBoiler_ultra = 0;
static int32_t       s_accumTInlet_ultra  = 0;
static int32_t       s_accumTOutlet_ultra = 0;
static int32_t       s_accumTHrod_ultra   = 0;
static uint32_t      s_accumDuration_ultra = 0;
static uint32_t      s_accumCountTBoiler_ultra = 0;
static uint32_t      s_accumCountTInlet_ultra  = 0;
static uint32_t      s_accumCountTOutlet_ultra = 0;
static uint32_t      s_accumCountTHrod_ultra   = 0;
static uint32_t      s_accumStartEpoch_ultra = 0;
static uint32_t      s_lastSampleEpoch_ultra_acc = 0;

// Accumulator for 1min average (short-term, time-weighted)
static int32_t       s_accumPowerdraw = 0;      // sum(value * duration)
static int32_t       s_accumWattneeded = 0;     // sum(value * duration)
static int32_t       s_accumSolarpower = 0;     // sum(value * duration)
static int32_t       s_accumHeaterPower = 0;    // Daily energy counter (kWh * 1000 for int16)
static int32_t       s_accumTBoiler = 0;        // sum(value * duration) in 0.1°C
static int32_t       s_accumTInlet  = 0;        // sum(value * duration) in 0.1°C
static int32_t       s_accumTOutlet = 0;        // sum(value * duration) in 0.1°C
static int32_t       s_accumTHrod   = 0;        // sum(value * duration) in 0.1°C
static uint32_t      s_accumDuration = 0;       // total duration in seconds
static uint32_t      s_accumCountTBoiler = 0;   // separate Counter (Sensor optional)
static uint32_t      s_accumCountTInlet  = 0;   // separate Counter (Sensor optional)
static uint32_t      s_accumCountTOutlet = 0;   // separate Counter (Sensor optional)
static uint32_t      s_accumCountTHrod   = 0;   // separate Counter (Sensor optional)
static uint32_t      s_accumStartEpoch = 0;
static uint32_t      s_lastSampleEpoch = 0;     // for time-weighted calculation
static uint32_t      s_lastDayEpoch = 0;        // Last day when energy was stored

// Accumulator for 30min downsampling (long-term)
static int32_t       s_accumPowerdraw_long = 0;
static int32_t       s_accumWattneeded_long = 0;
static int32_t       s_accumSolarpower_long = 0;
static int32_t       s_accumHeaterPower_long = 0;
static int32_t       s_accumTBoiler_long = 0;
static int32_t       s_accumTInlet_long  = 0;
static int32_t       s_accumTOutlet_long = 0;
static int32_t       s_accumTHrod_long   = 0;
static uint32_t      s_accumDuration_long = 0;  // total duration in seconds
static uint32_t      s_accumCountTBoiler_long = 0;
static uint32_t      s_accumCountTInlet_long  = 0;
static uint32_t      s_accumCountTOutlet_long = 0;
static uint32_t      s_accumCountTHrod_long   = 0;
static uint32_t      s_accumCount_long = 0;
static uint32_t      s_accumStartEpoch_long = 0;

static constexpr const char *NVS_PARTITION  = "histdata";
static constexpr const char *NVS_NAMESPACE  = "hist";
static constexpr unsigned long SAVE_INTERVAL_MS = 5UL * 60UL * 1000UL;

// Ultra-short: 480 samples / 10 chunks = 48 samples per chunk
static constexpr size_t CHUNK_SAMPLES_ULTRA = 48;
static constexpr size_t NUM_CHUNKS_ULTRA    = CAPACITY_ULTRA / CHUNK_SAMPLES_ULTRA;
static_assert(CAPACITY_ULTRA % CHUNK_SAMPLES_ULTRA == 0, "CAPACITY_ULTRA %% CHUNK_SAMPLES_ULTRA");

// Short-term: 720 samples / 10 chunks = 72 samples per chunk
static constexpr size_t CHUNK_SAMPLES_SHORT = 72;
static constexpr size_t NUM_CHUNKS_SHORT    = CAPACITY_SHORT / CHUNK_SAMPLES_SHORT;
static_assert(CAPACITY_SHORT % CHUNK_SAMPLES_SHORT == 0, "CAPACITY_SHORT %% CHUNK_SAMPLES_SHORT");

// Long-term: 672 samples / 7 chunks = 96 samples per chunk
static constexpr size_t CHUNK_SAMPLES_LONG = 96;
static constexpr size_t NUM_CHUNKS_LONG    = CAPACITY_LONG / CHUNK_SAMPLES_LONG;
static_assert(CAPACITY_LONG % CHUNK_SAMPLES_LONG == 0, "CAPACITY_LONG %% CHUNK_SAMPLES_LONG");
// Schema 11 used 14 long-term chunks and schema 12 used 10. Remove those
// stale keys after migration so they do not consume the small histdata NVS.
static constexpr size_t MAX_CHUNKS_LONG_LEGACY = 14;

static constexpr uint32_t SCHEMA_VERSION = 13;  // three-tier: 30s/4h + 1min/12h + 30min/14d

static void ensurePartition() {
  static bool done = false;
  if (done) return;
  esp_err_t err = nvs_flash_init_partition(NVS_PARTITION);
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase_partition(NVS_PARTITION);
    err = nvs_flash_init_partition(NVS_PARTITION);
  }
  if (err != ESP_OK) Log.printf("[HIST] init failed: %d\n", (int)err);
  done = true;
}

static bool isValidEpoch(uint32_t epoch, uint32_t nowEpoch) {
  return epoch >= 1600000000 && epoch <= nowEpoch + 86400;
}

void begin() {
  if (!s_mux) s_mux = xSemaphoreCreateMutex();
  if (!s_saveMutex) s_saveMutex = xSemaphoreCreateMutex();
  if (!s_buf_ultra) s_buf_ultra = (Sample*)malloc(CAPACITY_ULTRA * sizeof(Sample));
  if (!s_buf_ultra) { Log.println("[HIST] malloc ultra buffer failed!"); }
  ensurePartition();
  Preferences p;
  if (!p.begin(NVS_NAMESPACE, /*ro*/ true, NVS_PARTITION)) return;

  time_t now;
  time(&now);
  const uint32_t nowEpoch = (now >= 1600000000) ? (uint32_t)now : 0;

  const uint32_t schema = p.getUInt("schema", 0);
  // Schema 12 -> 13: ultra/short layout unchanged, long-term changes from
  // 15min/10d (960 samples, 10 chunks) to 30min/14d (672 samples, 7 chunks).
  const bool migrateFrom12 = (schema == 12);
  // Schema 11 -> 13: short 576→720 (chunk 72, 8→10 chunks), long 1344→672
  // (chunk 96, 14→7 chunks), ultra-short tier added in schema 12.
  const bool migrateFrom11 = (schema == 11);
  // Schema 10 -> 13: short 576→720; long chunk layout already matches (672/7).
  const bool migrateFrom10 = (schema == 10);
  if (schema != SCHEMA_VERSION && !migrateFrom10 && !migrateFrom11 && !migrateFrom12) {
    Log.printf("[HIST] schema %lu incompatible with %lu, resetting history\n",
                  (unsigned long)schema, (unsigned long)SCHEMA_VERSION);
    webLog("[HIST] schema %lu incompatible with %lu, resetting history",
           (unsigned long)schema, (unsigned long)SCHEMA_VERSION);
    p.end();
    // Wipe the namespace so the next boot starts with the new layout
    Preferences pw;
    if (pw.begin(NVS_NAMESPACE, /*ro*/ false, NVS_PARTITION)) {
      pw.clear();
      pw.end();
    }
    ensurePartition();  // re-init after clear
    return;
  }
  if (migrateFrom10 || migrateFrom11 || migrateFrom12) {
    Log.printf("[HIST] migrating schema %lu -> 13 (data preserved)\n", (unsigned long)schema);
    webLog("[HIST] migrating history schema %lu -> 13 (data preserved)", (unsigned long)schema);
  }

  // --- Load ultra-short data (new in schema 12, no migration needed) ---
  const uint32_t cnt_ultra = p.getUInt("cnt_u", 0);
  const uint32_t idx_ultra = p.getUInt("idx_u", 0);
  if (s_buf_ultra && cnt_ultra <= CAPACITY_ULTRA && idx_ultra < CAPACITY_ULTRA) {
    for (size_t c = 0; c < NUM_CHUNKS_ULTRA; c++) {
      char key[8];
      snprintf(key, sizeof(key), "du%u", (unsigned)c);
      p.getBytes(key, &s_buf_ultra[c * CHUNK_SAMPLES_ULTRA], CHUNK_SAMPLES_ULTRA * sizeof(Sample));
    }
    s_count_ultra = cnt_ultra;
    s_index_ultra = idx_ultra;
    if (s_count_ultra > 0) {
      const size_t lastSlot = (s_index_ultra + CAPACITY_ULTRA - 1) % CAPACITY_ULTRA;
      if (s_buf_ultra[lastSlot].epoch >= 1600000000) {
        s_lastSampleEpoch_ultra = s_buf_ultra[lastSlot].epoch;
      }
    }
    if (s_count_ultra > 0 && nowEpoch > 0) {
      const size_t startIdx = (s_index_ultra + CAPACITY_ULTRA - s_count_ultra) % CAPACITY_ULTRA;
      size_t valid = 0;
      for (size_t k = 0; k < s_count_ultra; k++) {
        const size_t i = (startIdx + k) % CAPACITY_ULTRA;
        if (!isValidEpoch(s_buf_ultra[i].epoch, nowEpoch)) {
          s_buf_ultra[i].epoch = 0;
        } else {
          valid++;
        }
      }
      if (valid == 0) {
        s_count_ultra = 0;
        s_index_ultra = 0;
        s_lastSampleEpoch_ultra = 0;
      } else {
        const size_t lastSlot = (s_index_ultra + CAPACITY_ULTRA - 1) % CAPACITY_ULTRA;
        s_lastSampleEpoch_ultra = s_buf_ultra[lastSlot].epoch;
      }
    }
  }

  // --- Load short-term data ---
  // Schema 11: 576 samples / 8 chunks of 72. Schema 12: 720 / 10 chunks of 72.
  // Schema 10: 576 samples / 8 chunks of 72 (same short layout as 11).
  const uint32_t cnt_short = p.getUInt("cnt_s", 0);
  const uint32_t idx_short = p.getUInt("idx_s", 0);
  const size_t   oldCapShort    = (migrateFrom10 || migrateFrom11) ? 576 : CAPACITY_SHORT;
  const size_t   oldChunksShort = (migrateFrom10 || migrateFrom11) ? 8 : NUM_CHUNKS_SHORT;
  if (cnt_short <= oldCapShort && idx_short < oldCapShort) {
    // Load old chunks into the front of the new (larger) buffer
    for (size_t c = 0; c < oldChunksShort; c++) {
      char key[8];
      snprintf(key, sizeof(key), "ds%u", (unsigned)c);
      p.getBytes(key, &s_buf_short[c * CHUNK_SAMPLES_SHORT], CHUNK_SAMPLES_SHORT * sizeof(Sample));
    }
    if (migrateFrom10 || migrateFrom11) {
      // Re-linearize old ring (mod 576) into chronological order at front of new buffer (mod 720)
      if (cnt_short > 0) {
        const size_t startIdx = (idx_short + oldCapShort - cnt_short) % oldCapShort;
        // Use heap buffer to avoid aliasing (in-buffer scratch overlaps source data)
        Sample *linBuf = (Sample*)malloc(cnt_short * sizeof(Sample));
        if (linBuf) {
          for (size_t k = 0; k < cnt_short; k++)
            linBuf[k] = s_buf_short[(startIdx + k) % oldCapShort];
          for (size_t k = 0; k < cnt_short; k++)
            s_buf_short[k] = linBuf[k];
          for (size_t k = cnt_short; k < CAPACITY_SHORT; k++)
            s_buf_short[k].epoch = 0;
          free(linBuf);
          s_count_short = cnt_short;
          s_index_short = cnt_short % CAPACITY_SHORT;
        } else {
          Log.println("[HIST] migration: short linBuf malloc failed, skipping short load");
          s_count_short = 0;
          s_index_short = 0;
        }
      } else {
        s_count_short = 0;
        s_index_short = 0;
      }
    } else {
      s_count_short = cnt_short;
      s_index_short = idx_short;
    }
    if (s_count_short > 0) {
      const size_t lastSlot = (s_index_short + CAPACITY_SHORT - 1) % CAPACITY_SHORT;
      if (s_buf_short[lastSlot].epoch >= 1600000000) {
        s_lastSampleEpoch_short = s_buf_short[lastSlot].epoch;
      }
    }
    if (s_count_short > 0 && nowEpoch > 0) {
      const size_t startIdx = (s_index_short + CAPACITY_SHORT - s_count_short) % CAPACITY_SHORT;
      size_t valid = 0;
      for (size_t k = 0; k < s_count_short; k++) {
        const size_t i = (startIdx + k) % CAPACITY_SHORT;
        if (!isValidEpoch(s_buf_short[i].epoch, nowEpoch)) {
          s_buf_short[i].epoch = 0;
        } else {
          valid++;
        }
      }
      if (valid == 0) {
        s_count_short = 0;
        s_index_short = 0;
        s_lastSampleEpoch_short = 0;
      } else {
        const size_t lastSlot = (s_index_short + CAPACITY_SHORT - 1) % CAPACITY_SHORT;
        s_lastSampleEpoch_short = s_buf_short[lastSlot].epoch;
      }
    }
  }

  // --- Load long-term data ---
  // Schema 11: 1344 samples / 14 chunks of 96. Schema 12: 960 / 10 chunks of 96.
  // Schema 10 and schema 13+: 672 samples / 7 chunks of 96.
  const uint32_t cnt_long = p.getUInt("cnt_l", 0);
  const uint32_t idx_long = p.getUInt("idx_l", 0);
  const bool migrateLongLayout = migrateFrom11 || migrateFrom12;
  const size_t oldCapLong    = migrateFrom11 ? 1344 : (migrateFrom12 ? 960 : CAPACITY_LONG);
  const size_t oldChunksLong = migrateFrom11 ? 14 : (migrateFrom12 ? 10 : NUM_CHUNKS_LONG);
  if (cnt_long <= oldCapLong && idx_long < oldCapLong) {
    // Load old chunks into a heap buffer. Since oldChunksLong may be >
    // NUM_CHUNKS_LONG, use a temporary buffer for this one-time boot migration.
    Sample *scratchLong = (Sample*)malloc(oldChunksLong * CHUNK_SAMPLES_LONG * sizeof(Sample));
    if (!scratchLong) {
      Log.println("[HIST] migration: malloc failed, skipping long-term load");
      s_count_long = 0;
      s_index_long = 0;
    } else {
      for (size_t c = 0; c < oldChunksLong; c++) {
        char key[8];
        snprintf(key, sizeof(key), "dl%u", (unsigned)c);
        p.getBytes(key, &scratchLong[c * CHUNK_SAMPLES_LONG], CHUNK_SAMPLES_LONG * sizeof(Sample));
      }
      if (migrateLongLayout) {
        // Convert contiguous pairs of the old 15min stream into the new 30min
        // stream. Samples separated by an outage are kept separate; merging
        // them would fabricate a measurement in the middle of the gap. If the
        // gap-aware conversion needs more entries than the new ring has, the
        // oldest converted entries are dropped (never the newest ones).
        if (cnt_long > 0) {
          const size_t startIdx = (idx_long + oldCapLong - cnt_long) % oldCapLong;
          auto avgTemp = [](int16_t a, int16_t b) -> int16_t {
            const bool va = (a != INT16_MIN);
            const bool vb = (b != INT16_MIN);
            if (va && vb) return (int16_t)(((int32_t)a + (int32_t)b) / 2);
            if (va) return a;
            if (vb) return b;
            return INT16_MIN;
          };

          Sample *mergedBuf = (Sample*)malloc(cnt_long * sizeof(Sample));
          if (!mergedBuf) {
            // Fallback without the second temporary buffer: keep the newest
            // unmodified samples rather than inventing merged values.
            const size_t keep = (cnt_long > CAPACITY_LONG) ? CAPACITY_LONG : cnt_long;
            const size_t skip = cnt_long - keep;
            for (size_t k = 0; k < keep; k++)
              s_buf_long[k] = scratchLong[(startIdx + skip + k) % oldCapLong];
            for (size_t k = keep; k < CAPACITY_LONG; k++)
              s_buf_long[k].epoch = 0;
            s_count_long = keep;
            s_index_long = keep % CAPACITY_LONG;
            Log.println("[HIST] migration: mergedBuf malloc failed, keeping newest unmerged samples");
          } else {
            size_t out = 0;
            size_t pos = 0;
            while (pos < cnt_long) {
              const Sample &a = scratchLong[(startIdx + pos) % oldCapLong];
              Sample merged = a;
              bool didMerge = false;
              if (pos + 1 < cnt_long) {
                const Sample &b = scratchLong[(startIdx + pos + 1) % oldCapLong];
                const uint32_t delta = (b.epoch > a.epoch) ? (b.epoch - a.epoch) : UINT32_MAX;
                // schema 11 spacing is 15min; schema 12 could drift to about
                // 22.5min. Above 25min it is an outage/gap, not one 30min pair.
                if (delta <= 1500) {
                  merged.epoch      = (uint32_t)(((uint64_t)a.epoch + (uint64_t)b.epoch) / 2);
                  merged.powerdraw  = (int16_t)(((int32_t)a.powerdraw  + (int32_t)b.powerdraw)  / 2);
                  merged.wattneeded = (int16_t)(((int32_t)a.wattneeded + (int32_t)b.wattneeded) / 2);
                  merged.solarpower = (int16_t)(((int32_t)a.solarpower + (int32_t)b.solarpower) / 2);
                  // heater_power is an energy counter, not an average: keep the newer value.
                  merged.heater_power = b.heater_power;
                  merged.t_boiler = avgTemp(a.t_boiler, b.t_boiler);
                  merged.t_inlet  = avgTemp(a.t_inlet,  b.t_inlet);
                  merged.t_outlet = avgTemp(a.t_outlet, b.t_outlet);
                  merged.t_hrod   = avgTemp(a.t_hrod,   b.t_hrod);
                  didMerge = true;
                }
              }
              mergedBuf[out++] = merged;
              pos += didMerge ? 2 : 1;
            }

            const size_t keep = (out > CAPACITY_LONG) ? CAPACITY_LONG : out;
            const size_t skip = out - keep;
            for (size_t k = 0; k < keep; k++)
              s_buf_long[k] = mergedBuf[skip + k];
            for (size_t k = keep; k < CAPACITY_LONG; k++)
              s_buf_long[k].epoch = 0;
            s_count_long = keep;
            s_index_long = keep % CAPACITY_LONG;
            free(mergedBuf);
          }
        } else {
          s_count_long = 0;
          s_index_long = 0;
        }
      } else {
        // No layout migration: load directly (chunks match).
        for (size_t c = 0; c < NUM_CHUNKS_LONG; c++)
          memcpy(&s_buf_long[c * CHUNK_SAMPLES_LONG], &scratchLong[c * CHUNK_SAMPLES_LONG],
                 CHUNK_SAMPLES_LONG * sizeof(Sample));
        s_count_long = cnt_long;
        s_index_long = idx_long;
      }
      free(scratchLong);
    }
    if (s_count_long > 0) {
      const size_t lastSlot = (s_index_long + CAPACITY_LONG - 1) % CAPACITY_LONG;
      if (s_buf_long[lastSlot].epoch >= 1600000000) {
        s_lastSampleEpoch_long = s_buf_long[lastSlot].epoch;
      }
    }
    if (s_count_long > 0 && nowEpoch > 0) {
      const size_t startIdx = (s_index_long + CAPACITY_LONG - s_count_long) % CAPACITY_LONG;
      size_t valid = 0;
      for (size_t k = 0; k < s_count_long; k++) {
        const size_t i = (startIdx + k) % CAPACITY_LONG;
        if (!isValidEpoch(s_buf_long[i].epoch, nowEpoch)) {
          s_buf_long[i].epoch = 0;
        } else {
          valid++;
        }
      }
      if (valid == 0) {
        s_count_long = 0;
        s_index_long = 0;
        s_lastSampleEpoch_long = 0;
      } else {
        const size_t lastSlot = (s_index_long + CAPACITY_LONG - 1) % CAPACITY_LONG;
        s_lastSampleEpoch_long = s_buf_long[lastSlot].epoch;
      }
    }
  }

  p.end();

  // Clock seeding: after a reboot WITHOUT WiFi the RTC starts at 0 and NTP
  // cannot sync. Seed the system clock from the newest saved sample so that
  // time() is approximately valid and History/Energy recording continues.
  // NTP overwrites the clock as soon as WiFi returns.
  if (nowEpoch == 0) {
    uint32_t seed = 0;
    if (s_lastSampleEpoch_ultra > seed) seed = s_lastSampleEpoch_ultra;
    if (s_lastSampleEpoch_short > seed) seed = s_lastSampleEpoch_short;
    if (s_lastSampleEpoch_long > seed) seed = s_lastSampleEpoch_long;
    if (seed >= 1600000000) {
      struct timeval tv = { .tv_sec = (time_t)(seed + INTERVAL_ULTRA_SEC), .tv_usec = 0 };
      settimeofday(&tv, nullptr);
      Log.printf("[HIST] no NTP at boot - clock seeded from last sample (epoch %u)\n",
                    (unsigned)seed);
    }
  }

  // Initialize accumulators
  s_accumDuration_ultra = 0;
  s_accumStartEpoch_ultra = 0;
  s_lastSampleEpoch_ultra_acc = 0;
  s_accumDuration = 0;
  s_accumStartEpoch = 0;
  s_lastSampleEpoch = 0;
  s_accumDuration_long = 0;
  s_accumStartEpoch_long = 0;
  s_accumCount_long = 0;
  s_lastDayEpoch = 0;
}

void tickSample(int powerdraw, int wattneeded, int solarpower,
                float t_boiler_c, float t_inlet_c, float heater_power, float t_outlet_c, float t_hrod_c) {
  // Obtain current epoch.  When NTP is synced the RTC keeps ticking even
  // without WiFi.  After a cold reboot without WiFi the RTC starts at 0;
  // in that case we extrapolate from the last known-good epoch + millis()
  // so history recording continues with approximate timestamps.
  static uint32_t s_lastGoodEpoch = 0;
  static unsigned long s_lastGoodMs = 0;

  time_t now;
  time(&now);

  uint32_t epoch;
  if (now >= 1700000000) {
    epoch = (uint32_t)now;
    s_lastGoodEpoch = epoch;
    s_lastGoodMs    = millis();
  } else if (s_lastGoodEpoch != 0) {
    epoch = s_lastGoodEpoch + (millis() - s_lastGoodMs) / 1000;
    static unsigned long s_lastFallbackLogMs = 0;
    if (millis() - s_lastFallbackLogMs > 300000) {
      webLog("[Hist] NTP unavailable, using millis() extrapolation");
      s_lastFallbackLogMs = millis();
    }
  } else {
    static unsigned long s_lastSkipLogMs = 0;
    if (millis() - s_lastSkipLogMs > 300000) {
      webLog("[Hist] No NTP reference yet, skipping sample");
      s_lastSkipLogMs = millis();
    }
    return;
  }

  auto validT = [](float v) { return v > -50.0f && v < 150.0f; };

  // ---- Ultra-short accumulator (30s) ----
  if (s_accumDuration_ultra == 0) {
    s_accumStartEpoch_ultra = epoch;
    s_lastSampleEpoch_ultra_acc = epoch;
  }
  uint32_t dt_u = (epoch > s_lastSampleEpoch_ultra_acc) ? (epoch - s_lastSampleEpoch_ultra_acc) : 1;
  if (dt_u > INTERVAL_ULTRA_SEC) dt_u = INTERVAL_ULTRA_SEC;
  s_lastSampleEpoch_ultra_acc = epoch;

  s_accumPowerdraw_ultra += powerdraw * (int32_t)dt_u;
  s_accumWattneeded_ultra += wattneeded * (int32_t)dt_u;
  s_accumSolarpower_ultra += solarpower * (int32_t)dt_u;
  if (heater_power >= 0.0f) s_accumHeaterPower_ultra = (int32_t)heater_power;
  if (validT(t_boiler_c))  { s_accumTBoiler_ultra += (int32_t)roundf(t_boiler_c * 10.0f) * (int32_t)dt_u; s_accumCountTBoiler_ultra++; }
  if (validT(t_inlet_c))   { s_accumTInlet_ultra  += (int32_t)roundf(t_inlet_c  * 10.0f) * (int32_t)dt_u; s_accumCountTInlet_ultra++; }
  if (validT(t_outlet_c))  { s_accumTOutlet_ultra += (int32_t)roundf(t_outlet_c * 10.0f) * (int32_t)dt_u; s_accumCountTOutlet_ultra++; }
  if (validT(t_hrod_c))    { s_accumTHrod_ultra   += (int32_t)roundf(t_hrod_c   * 10.0f) * (int32_t)dt_u; s_accumCountTHrod_ultra++; }
  s_accumDuration_ultra += dt_u;

  // Check if 30 seconds have passed
  if (epoch - s_accumStartEpoch_ultra < INTERVAL_ULTRA_SEC) return;

  // Build ultra-short sample (30s time-weighted average)
  Sample s_ultra{};
  s_ultra.epoch      = s_accumStartEpoch_ultra + INTERVAL_ULTRA_SEC / 2;
  s_ultra.powerdraw  = (int16_t)constrain(s_accumPowerdraw_ultra / (int32_t)s_accumDuration_ultra, -32767, 32767);
  s_ultra.wattneeded = (int16_t)constrain(s_accumWattneeded_ultra / (int32_t)s_accumDuration_ultra, -32767, 32767);
  s_ultra.solarpower = (int16_t)constrain(s_accumSolarpower_ultra / (int32_t)s_accumDuration_ultra, -32767, 32767);
  s_ultra.heater_power = (int16_t)constrain(s_accumHeaterPower_ultra * 10, -32767, 32767);
  s_ultra.t_boiler   = (s_accumCountTBoiler_ultra > 0)
                       ? (int16_t)constrain(s_accumTBoiler_ultra / (int32_t)s_accumDuration_ultra, -32767, 32767) : INT16_MIN;
  s_ultra.t_inlet    = (s_accumCountTInlet_ultra > 0)
                       ? (int16_t)constrain(s_accumTInlet_ultra  / (int32_t)s_accumDuration_ultra,  -32767, 32767) : INT16_MIN;
  s_ultra.t_outlet   = (s_accumCountTOutlet_ultra > 0)
                       ? (int16_t)constrain(s_accumTOutlet_ultra / (int32_t)s_accumDuration_ultra,  -32767, 32767) : INT16_MIN;
  s_ultra.t_hrod     = (s_accumCountTHrod_ultra > 0)
                       ? (int16_t)constrain(s_accumTHrod_ultra   / (int32_t)s_accumDuration_ultra,  -32767, 32767) : INT16_MIN;

  if (!s_averaging) {
    s_ultra.powerdraw  = (int16_t)constrain(powerdraw,  -32767, 32767);
    s_ultra.wattneeded = (int16_t)constrain(wattneeded, -32767, 32767);
    s_ultra.solarpower = (int16_t)constrain(solarpower, -32767, 32767);
    s_ultra.t_boiler   = validT(t_boiler_c) ? (int16_t)roundf(t_boiler_c * 10.0f) : INT16_MIN;
    s_ultra.t_inlet    = validT(t_inlet_c)  ? (int16_t)roundf(t_inlet_c  * 10.0f) : INT16_MIN;
    s_ultra.t_outlet   = validT(t_outlet_c) ? (int16_t)roundf(t_outlet_c * 10.0f) : INT16_MIN;
    s_ultra.t_hrod     = validT(t_hrod_c)   ? (int16_t)roundf(t_hrod_c   * 10.0f) : INT16_MIN;
  }

  // Reset ultra-short accumulator
  s_accumPowerdraw_ultra = 0;
  s_accumWattneeded_ultra = 0;
  s_accumSolarpower_ultra = 0;
  s_accumHeaterPower_ultra = 0;
  s_accumTBoiler_ultra = 0;
  s_accumTInlet_ultra  = 0;
  s_accumTOutlet_ultra = 0;
  s_accumTHrod_ultra   = 0;
  s_accumDuration_ultra = 0;
  s_accumCountTBoiler_ultra = 0;
  s_accumCountTInlet_ultra  = 0;
  s_accumCountTOutlet_ultra = 0;
  s_accumCountTHrod_ultra   = 0;
  s_accumStartEpoch_ultra = 0;

  // ---- Feed ultra sample into short-term accumulator (1min) ----
  if (s_accumDuration == 0) {
    // s_ultra.epoch is the midpoint of its 30s window; the aggregate window
    // starts half an ultra interval earlier.
    s_accumStartEpoch = s_ultra.epoch - INTERVAL_ULTRA_SEC / 2;
    s_lastSampleEpoch = s_ultra.epoch;
  }
  s_accumPowerdraw  += s_ultra.powerdraw  * (int32_t)INTERVAL_ULTRA_SEC;
  s_accumWattneeded += s_ultra.wattneeded * (int32_t)INTERVAL_ULTRA_SEC;
  s_accumSolarpower += s_ultra.solarpower * (int32_t)INTERVAL_ULTRA_SEC;
  s_accumHeaterPower = s_ultra.heater_power;
  if (s_ultra.t_boiler != INT16_MIN) { s_accumTBoiler += s_ultra.t_boiler * (int32_t)INTERVAL_ULTRA_SEC; s_accumCountTBoiler++; }
  if (s_ultra.t_inlet  != INT16_MIN) { s_accumTInlet  += s_ultra.t_inlet  * (int32_t)INTERVAL_ULTRA_SEC; s_accumCountTInlet++; }
  if (s_ultra.t_outlet != INT16_MIN) { s_accumTOutlet += s_ultra.t_outlet * (int32_t)INTERVAL_ULTRA_SEC; s_accumCountTOutlet++; }
  if (s_ultra.t_hrod   != INT16_MIN) { s_accumTHrod   += s_ultra.t_hrod   * (int32_t)INTERVAL_ULTRA_SEC; s_accumCountTHrod++; }
  s_accumDuration += INTERVAL_ULTRA_SEC;

  // Store ultra-short sample under lock
  if (s_buf_ultra) {
    histLock();
    s_buf_ultra[s_index_ultra] = s_ultra;
    s_index_ultra = (s_index_ultra + 1) % CAPACITY_ULTRA;
    if (s_count_ultra < CAPACITY_ULTRA) s_count_ultra++;
    s_lastSampleEpoch_ultra = s_ultra.epoch;
    histUnlock();
  }

  // Check if two 30s ultra samples (1 minute) have been accumulated.  Using
  // the accumulated represented duration avoids the previous off-by-one-sample
  // cadence caused by comparing midpoint timestamps.
  if (s_accumDuration < INTERVAL_SHORT_SEC) return;

  // Build short-term sample (1min time-weighted average from ultra samples)
  Sample s_short{};
  s_short.epoch      = s_accumStartEpoch + INTERVAL_SHORT_SEC / 2;
  s_short.powerdraw  = (int16_t)constrain(s_accumPowerdraw / (int32_t)s_accumDuration, -32767, 32767);
  s_short.wattneeded = (int16_t)constrain(s_accumWattneeded / (int32_t)s_accumDuration, -32767, 32767);
  s_short.solarpower = (int16_t)constrain(s_accumSolarpower / (int32_t)s_accumDuration, -32767, 32767);
  s_short.heater_power = (int16_t)constrain(s_accumHeaterPower * 10, -32767, 32767);
  s_short.t_boiler   = (s_accumCountTBoiler > 0)
                       ? (int16_t)constrain(s_accumTBoiler / (int32_t)s_accumDuration, -32767, 32767) : INT16_MIN;
  s_short.t_inlet    = (s_accumCountTInlet > 0)
                       ? (int16_t)constrain(s_accumTInlet  / (int32_t)s_accumDuration,  -32767, 32767) : INT16_MIN;
  s_short.t_outlet   = (s_accumCountTOutlet > 0)
                       ? (int16_t)constrain(s_accumTOutlet / (int32_t)s_accumDuration,  -32767, 32767) : INT16_MIN;
  s_short.t_hrod     = (s_accumCountTHrod > 0)
                       ? (int16_t)constrain(s_accumTHrod   / (int32_t)s_accumDuration,  -32767, 32767) : INT16_MIN;

  if (!s_averaging) {
    s_short.powerdraw  = s_ultra.powerdraw;
    s_short.wattneeded = s_ultra.wattneeded;
    s_short.solarpower = s_ultra.solarpower;
    s_short.t_boiler   = s_ultra.t_boiler;
    s_short.t_inlet    = s_ultra.t_inlet;
    s_short.t_outlet   = s_ultra.t_outlet;
    s_short.t_hrod     = s_ultra.t_hrod;
  }

  // Reset short-term accumulator
  s_accumPowerdraw = 0;
  s_accumWattneeded = 0;
  s_accumSolarpower = 0;
  s_accumHeaterPower = 0;
  s_accumTBoiler = 0;
  s_accumTInlet  = 0;
  s_accumTOutlet = 0;
  s_accumTHrod   = 0;
  s_accumDuration = 0;
  s_accumCountTBoiler = 0;
  s_accumCountTInlet  = 0;
  s_accumCountTOutlet = 0;
  s_accumCountTHrod   = 0;
  s_accumStartEpoch = 0;
  s_lastSampleEpoch = 0;

  // ---- Feed short sample into long-term accumulator (30min) ----
  if (s_accumDuration_long == 0) {
    // s_short.epoch is the midpoint of its 1min window; the aggregate window
    // starts half a short interval earlier.
    s_accumStartEpoch_long = s_short.epoch - INTERVAL_SHORT_SEC / 2;
  }
  s_accumPowerdraw_long += s_short.powerdraw * (int32_t)INTERVAL_SHORT_SEC;
  s_accumWattneeded_long += s_short.wattneeded * (int32_t)INTERVAL_SHORT_SEC;
  s_accumSolarpower_long += s_short.solarpower * (int32_t)INTERVAL_SHORT_SEC;
  s_accumHeaterPower_long = s_short.heater_power;
  if (s_short.t_boiler != INT16_MIN) { s_accumTBoiler_long += s_short.t_boiler * (int32_t)INTERVAL_SHORT_SEC; s_accumCountTBoiler_long++; }
  if (s_short.t_inlet  != INT16_MIN) { s_accumTInlet_long  += s_short.t_inlet  * (int32_t)INTERVAL_SHORT_SEC; s_accumCountTInlet_long++; }
  if (s_short.t_outlet != INT16_MIN) { s_accumTOutlet_long += s_short.t_outlet * (int32_t)INTERVAL_SHORT_SEC; s_accumCountTOutlet_long++; }
  if (s_short.t_hrod   != INT16_MIN) { s_accumTHrod_long   += s_short.t_hrod   * (int32_t)INTERVAL_SHORT_SEC; s_accumCountTHrod_long++; }
  s_accumDuration_long += (uint32_t)INTERVAL_SHORT_SEC;
  s_accumCount_long++;

  histLock();

  // Store short-term sample
  s_buf_short[s_index_short] = s_short;
  s_index_short = (s_index_short + 1) % CAPACITY_SHORT;
  if (s_count_short < CAPACITY_SHORT) s_count_short++;
  s_lastSampleEpoch_short = s_short.epoch;

  // Check if 30 one-minute samples (30 minutes) have been accumulated
  if (s_accumDuration_long >= INTERVAL_LONG_SEC) {
    Sample s_long{};
    s_long.epoch      = s_accumStartEpoch_long + INTERVAL_LONG_SEC / 2;
    s_long.powerdraw  = (int16_t)constrain(s_accumPowerdraw_long / (int32_t)s_accumDuration_long, -32767, 32767);
    s_long.wattneeded = (int16_t)constrain(s_accumWattneeded_long / (int32_t)s_accumDuration_long, -32767, 32767);
    s_long.solarpower = (int16_t)constrain(s_accumSolarpower_long / (int32_t)s_accumDuration_long, -32767, 32767);
    s_long.heater_power = (int16_t)s_accumHeaterPower_long;
    s_long.t_boiler   = (s_accumCountTBoiler_long > 0)
                        ? (int16_t)constrain(s_accumTBoiler_long / (int32_t)s_accumDuration_long, -32767, 32767) : INT16_MIN;
    s_long.t_inlet    = (s_accumCountTInlet_long > 0)
                        ? (int16_t)constrain(s_accumTInlet_long  / (int32_t)s_accumDuration_long,  -32767, 32767) : INT16_MIN;
    s_long.t_outlet   = (s_accumCountTOutlet_long > 0)
                        ? (int16_t)constrain(s_accumTOutlet_long / (int32_t)s_accumDuration_long,  -32767, 32767) : INT16_MIN;
    s_long.t_hrod     = (s_accumCountTHrod_long > 0)
                        ? (int16_t)constrain(s_accumTHrod_long   / (int32_t)s_accumDuration_long,  -32767, 32767) : INT16_MIN;

    if (!s_averaging) {
      s_long.powerdraw  = s_short.powerdraw;
      s_long.wattneeded = s_short.wattneeded;
      s_long.solarpower = s_short.solarpower;
      s_long.t_boiler   = s_short.t_boiler;
      s_long.t_inlet    = s_short.t_inlet;
      s_long.t_outlet   = s_short.t_outlet;
      s_long.t_hrod     = s_short.t_hrod;
    }

    s_buf_long[s_index_long] = s_long;
    s_index_long = (s_index_long + 1) % CAPACITY_LONG;
    if (s_count_long < CAPACITY_LONG) s_count_long++;
    s_lastSampleEpoch_long = s_long.epoch;

    // Reset long-term accumulator
    s_accumPowerdraw_long = 0;
    s_accumWattneeded_long = 0;
    s_accumSolarpower_long = 0;
    s_accumHeaterPower_long = 0;
    s_accumTBoiler_long = 0;
    s_accumTInlet_long  = 0;
    s_accumTOutlet_long = 0;
    s_accumTHrod_long   = 0;
    s_accumCountTBoiler_long = 0;
    s_accumCountTInlet_long  = 0;
    s_accumCountTOutlet_long = 0;
    s_accumCountTHrod_long   = 0;
    s_accumCount_long = 0;
    s_accumDuration_long = 0;
    s_accumStartEpoch_long = 0;
  }

  histUnlock();
}

size_t saveNow() {
  // Scratch buffers are static: saveNow() is also called from the
  // esp_http_server task (reboot/config/OTA handlers) whose stack is only
  // 4 KB — large stack arrays would overflow it.
  static uint8_t scratch_ultra[CHUNK_SAMPLES_ULTRA * sizeof(Sample)];
  static uint8_t scratch_short[CHUNK_SAMPLES_SHORT * sizeof(Sample)];
  static uint8_t scratch_long[CHUNK_SAMPLES_LONG * sizeof(Sample)];

  // Serialize concurrent saveNow() calls (loop task vs httpd task) to protect
  // the shared static scratch buffers. s_mux is only held briefly per chunk
  // copy, so tickSample() still runs during NVS flash writes.
  if (!s_saveMutex || xSemaphoreTake(s_saveMutex, pdMS_TO_TICKS(500)) != pdTRUE) {
    return 0;  // another save in progress; skip this one
  }

  // Snapshot metadata under a brief lock, then release. NVS flash writes
  // (especially garbage collection) can take hundreds of ms; holding the
  // mutex that long blocks tickSample() on the loop task and risks a
  // watchdog timeout. Each chunk is copied to scratch under a brief re-lock,
  // then written to NVS without holding the mutex.
  size_t snap_count_ultra, snap_index_ultra;
  size_t snap_count_short, snap_index_short;
  size_t snap_count_long, snap_index_long;

  histLock();
  snap_count_ultra  = s_count_ultra;
  snap_index_ultra  = s_index_ultra;
  snap_count_short  = s_count_short;
  snap_index_short  = s_index_short;
  snap_count_long   = s_count_long;
  snap_index_long   = s_index_long;
  histUnlock();

  size_t total = 0;
  if (snap_count_ultra == 0 && snap_count_short == 0 && snap_count_long == 0) {
    xSemaphoreGive(s_saveMutex);
    return 0;
  }

  ensurePartition();
  Preferences p;
  if (!p.begin(NVS_NAMESPACE, /*ro*/ false, NVS_PARTITION)) {
    xSemaphoreGive(s_saveMutex);
    return 0;
  }

  p.putUInt("schema", SCHEMA_VERSION);
  p.putUInt("cnt_u", (uint32_t)snap_count_ultra);
  p.putUInt("idx_u", (uint32_t)snap_index_ultra);
  p.putUInt("cnt_s", (uint32_t)snap_count_short);
  p.putUInt("idx_s", (uint32_t)snap_index_short);
  p.putUInt("cnt_l", (uint32_t)snap_count_long);
  p.putUInt("idx_l", (uint32_t)snap_index_long);

  // Save ultra-short data: brief lock per chunk to copy, then write without lock
  if (s_buf_ultra) {
    for (size_t c = 0; c < NUM_CHUNKS_ULTRA; c++) {
      histLock();
      memcpy(scratch_ultra, &s_buf_ultra[c * CHUNK_SAMPLES_ULTRA], sizeof(scratch_ultra));
      histUnlock();
      char key[8];
      snprintf(key, sizeof(key), "du%u", (unsigned)c);
      total += p.putBytes(key, scratch_ultra, sizeof(scratch_ultra));
    }
  }

  // Save short-term data: brief lock per chunk to copy, then write without lock
  for (size_t c = 0; c < NUM_CHUNKS_SHORT; c++) {
    histLock();
    memcpy(scratch_short, &s_buf_short[c * CHUNK_SAMPLES_SHORT], sizeof(scratch_short));
    histUnlock();
    char key[8];
    snprintf(key, sizeof(key), "ds%u", (unsigned)c);
    total += p.putBytes(key, scratch_short, sizeof(scratch_short));
  }

  // Remove long-term chunks left behind by schemas 11/12. Without this the
  // obsolete blobs would remain active in the small dedicated NVS partition.
  for (size_t c = NUM_CHUNKS_LONG; c < MAX_CHUNKS_LONG_LEGACY; c++) {
    char key[8];
    snprintf(key, sizeof(key), "dl%u", (unsigned)c);
    p.remove(key);
  }

  // Save long-term data: same pattern
  for (size_t c = 0; c < NUM_CHUNKS_LONG; c++) {
    histLock();
    memcpy(scratch_long, &s_buf_long[c * CHUNK_SAMPLES_LONG], sizeof(scratch_long));
    histUnlock();
    char key[8];
    snprintf(key, sizeof(key), "dl%u", (unsigned)c);
    total += p.putBytes(key, scratch_long, sizeof(scratch_long));
  }

  p.end();
  xSemaphoreGive(s_saveMutex);
  webLog("[History] saved %u bytes (ultra=%u short=%u long=%u)", (unsigned)total,
         (unsigned)snap_count_ultra, (unsigned)snap_count_short, (unsigned)snap_count_long);
  return total;
}

void tickSave() {
  const unsigned long now = millis();
  if (s_lastSaveMs != 0 && now - s_lastSaveMs < SAVE_INTERVAL_MS) return;
  s_lastSaveMs = now;
  saveNow();
}

size_t count()       { return s_count_ultra + s_count_short + s_count_long; }
uint32_t lastEpoch() {
  uint32_t e = s_lastSampleEpoch_ultra;
  if (s_lastSampleEpoch_short > e) e = s_lastSampleEpoch_short;
  if (s_lastSampleEpoch_long  > e) e = s_lastSampleEpoch_long;
  return e;
}

// ---- HTTP handlers ----------------------------------------------------
// Parse range parameters from query string
static void parseRangeParams(PsychicRequest* req, uint32_t& startEpoch, uint32_t& endEpoch) {
  time_t now; time(&now);
  const uint32_t nowEpoch = (now >= 1700000000) ? (uint32_t)now : 0;
  
  // Default: last 24 hours
  startEpoch = nowEpoch > 86400 ? nowEpoch - 86400 : 0;
  endEpoch = nowEpoch;
  
  // Check for 'range' parameter (1h, 24h, 7d, 30d, 3m)
  // c_str() view instead of a String copy — no heap allocation.
  if (req->hasParam("range")) {
    const char *range = req->getParam("range")->value().c_str();
    if (!strcmp(range, "1h")) {
      startEpoch = nowEpoch > 3600      ? nowEpoch - 3600      : 0;
    } else if (!strcmp(range, "6h")) {
      startEpoch = nowEpoch > 21600     ? nowEpoch - 21600     : 0;
    } else if (!strcmp(range, "12h")) {
      startEpoch = nowEpoch > 43200     ? nowEpoch - 43200     : 0;
    } else if (!strcmp(range, "24h") || !strcmp(range, "1d")) {
      startEpoch = nowEpoch > 86400     ? nowEpoch - 86400     : 0;
    } else if (!strcmp(range, "2d")) {
      startEpoch = nowEpoch > 172800    ? nowEpoch - 172800    : 0;
    } else if (!strcmp(range, "7d")) {
      startEpoch = nowEpoch > 604800    ? nowEpoch - 604800    : 0;
    } else if (!strcmp(range, "14d")) {
      startEpoch = nowEpoch > 1209600   ? nowEpoch - 1209600   : 0;
    } else if (!strcmp(range, "30d")) {
      startEpoch = nowEpoch > 2592000   ? nowEpoch - 2592000   : 0;
    } else if (!strcmp(range, "90d") || !strcmp(range, "3m")) {
      startEpoch = nowEpoch > 7776000   ? nowEpoch - 7776000   : 0;
    }
  }
  
  // Override with explicit timestamps if provided
  if (req->hasParam("start")) {
    startEpoch = req->getParam("start")->value().toInt();
  }
  if (req->hasParam("end")) {
    endEpoch = req->getParam("end")->value().toInt();
  }
}

// Helper: format a raw 0.1°C value into a JSON value string ("null" or "%.1f")
static void fmtTempJson(char buf[16], int16_t raw) {
  if (raw == INT16_MIN) { strcpy(buf, "null"); }
  else { snprintf(buf, 16, "%.1f", raw / 10.0f); }
}

// GET /api/history?range=24h
// Returns combined data: ultra-short (30s) for recent + short-term (1min) + long-term (30min) for older.
static esp_err_t handleHistoryJson(PsychicRequest *req) {
  time_t now; time(&now);
  const uint32_t nowEpoch = (now >= 1700000000) ? (uint32_t)now : 0;

  uint32_t startEpoch, endEpoch;
  parseRangeParams(req, startEpoch, endEpoch);

  PsychicStreamResponse res(req, "application/json");
  res.beginSend();
  res.printf("{\"now_epoch\":%lu,\"interval_sec\":%u,\"points\":[",
             (unsigned long)nowEpoch, (unsigned)INTERVAL_ULTRA_SEC);

  // Snapshot ring-buffer state under lock, then stream directly.
  size_t totalUltra = 0, startIdxUltra = 0, totalShort, startIdxShort, totalLong, startIdxLong;
  uint32_t oldestUltraEpoch = UINT32_MAX;
  uint32_t oldestShortEpoch = UINT32_MAX;
  histLock();
  if (s_buf_ultra) {
    totalUltra     = s_count_ultra;
    startIdxUltra  = (s_index_ultra + CAPACITY_ULTRA - s_count_ultra) % CAPACITY_ULTRA;
    for (size_t k = 0; k < totalUltra; k++) {
      const size_t i = (startIdxUltra + k) % CAPACITY_ULTRA;
      const uint32_t e = s_buf_ultra[i].epoch;
      if (e != 0 && e >= startEpoch && e <= endEpoch && e < oldestUltraEpoch) oldestUltraEpoch = e;
    }
  }
  totalShort     = s_count_short;
  startIdxShort  = (s_index_short + CAPACITY_SHORT - s_count_short) % CAPACITY_SHORT;
  totalLong      = s_count_long;
  startIdxLong   = (s_index_long + CAPACITY_LONG - s_count_long) % CAPACITY_LONG;
  for (size_t k = 0; k < totalShort; k++) {
    const size_t i = (startIdxShort + k) % CAPACITY_SHORT;
    const uint32_t e = s_buf_short[i].epoch;
    if (e != 0 && e >= startEpoch && e <= endEpoch && e < oldestShortEpoch) oldestShortEpoch = e;
  }
  histUnlock();

  bool first = true;
  auto emit = [&](const Sample &s) {
    if (s.epoch == 0) return;
    if (s.epoch < startEpoch || s.epoch > endEpoch) return;
    long age = nowEpoch ? ((long)nowEpoch - (long)s.epoch) : 0;
    char tb[16], ti[16], to[16], th[16];
    fmtTempJson(tb, s.t_boiler);
    fmtTempJson(ti, s.t_inlet);
    fmtTempJson(to, s.t_outlet);
    fmtTempJson(th, s.t_hrod);
    res.printf("%s{\"dt_sec\":%ld,\"pd\":%d,\"wn\":%d,\"sp\":%d,\"hp\":%d,\"tb\":%s,\"ti\":%s,\"to\":%s,\"th\":%s}",
               first ? "" : ",", -age, (int)s.powerdraw, (int)s.wattneeded,
               (int)s.solarpower, (int)s.heater_power, tb, ti, to, th);
    first = false;
  };

  // Long-term (oldest) first, skipping overlaps with short-term
  for (size_t k = 0; k < totalLong; k++) {
    const size_t i = (startIdxLong + k) % CAPACITY_LONG;
    const Sample &s = s_buf_long[i];
    if (oldestShortEpoch != UINT32_MAX && s.epoch >= oldestShortEpoch) continue;
    emit(s);
  }
  // Short-term, skipping overlaps with ultra-short
  for (size_t k = 0; k < totalShort; k++) {
    const size_t i = (startIdxShort + k) % CAPACITY_SHORT;
    const Sample &s = s_buf_short[i];
    if (oldestUltraEpoch != UINT32_MAX && s.epoch >= oldestUltraEpoch) continue;
    emit(s);
  }
  // Ultra-short (newest)
  for (size_t k = 0; k < totalUltra; k++) {
    const size_t i = (startIdxUltra + k) % CAPACITY_ULTRA;
    emit(s_buf_ultra[i]);
  }

  res.print("]}");
  return res.endSend();
}

// Helper: format a raw 0.1°C value into a CSV cell string ("" or "%.1f")
static void fmtTempCsv(char buf[16], int16_t raw) {
  if (raw == INT16_MIN) { buf[0] = '\0'; }
  else { snprintf(buf, 16, "%.1f", raw / 10.0f); }
}

// GET /api/history.csv?range=7d
// Returns combined ultra-short, short-term and long-term data as CSV
static esp_err_t handleHistoryCsv(PsychicRequest *req) {
  uint32_t startEpoch, endEpoch;
  parseRangeParams(req, startEpoch, endEpoch);

  PsychicStreamResponse res(req, "text/csv");
  res.addHeader("Content-Type", "text/csv");
  res.addHeader("Content-Disposition", "attachment; filename=\"power-history.csv\"");
  res.beginSend();
  res.print("Zeitstempel;Powerdraw_W;Wattneeded_W;SolarPower_W;HeaterPower_W;T_Speicher_C;T_Inlet_C;T_Outlet_C;T_Heizstab_C\r\n");

  // Snapshot ring-buffer state under lock, then stream directly.
  size_t totalUltra = 0, startIdxUltra = 0, totalShort, startIdxShort, totalLong, startIdxLong;
  uint32_t oldestUltraEpoch = UINT32_MAX;
  uint32_t oldestShortEpoch = UINT32_MAX;
  histLock();
  if (s_buf_ultra) {
    totalUltra     = s_count_ultra;
    startIdxUltra  = (s_index_ultra + CAPACITY_ULTRA - s_count_ultra) % CAPACITY_ULTRA;
    for (size_t k = 0; k < totalUltra; k++) {
      const size_t i = (startIdxUltra + k) % CAPACITY_ULTRA;
      const uint32_t e = s_buf_ultra[i].epoch;
      if (e != 0 && e >= startEpoch && e <= endEpoch && e < oldestUltraEpoch) oldestUltraEpoch = e;
    }
  }
  totalShort     = s_count_short;
  startIdxShort  = (s_index_short + CAPACITY_SHORT - s_count_short) % CAPACITY_SHORT;
  totalLong      = s_count_long;
  startIdxLong   = (s_index_long + CAPACITY_LONG - s_count_long) % CAPACITY_LONG;
  for (size_t k = 0; k < totalShort; k++) {
    const size_t i = (startIdxShort + k) % CAPACITY_SHORT;
    const uint32_t e = s_buf_short[i].epoch;
    if (e != 0 && e >= startEpoch && e <= endEpoch && e < oldestShortEpoch) oldestShortEpoch = e;
  }
  histUnlock();

  auto emitRow = [&](const Sample &s) {
    if (s.epoch == 0) return;
    if (s.epoch < startEpoch || s.epoch > endEpoch) return;
    time_t t = (time_t)s.epoch;
    struct tm tm;
    localtime_r(&t, &tm);
    char tb[16], ti[16], to[16], th[16];
    fmtTempCsv(tb, s.t_boiler);
    fmtTempCsv(ti, s.t_inlet);
    fmtTempCsv(to, s.t_outlet);
    fmtTempCsv(th, s.t_hrod);
    res.printf("%04d-%02d-%02d %02d:%02d:%02d;%d;%d;%d;%d;%s;%s;%s;%s\r\n",
               tm.tm_year+1900,tm.tm_mon+1,tm.tm_mday,
               tm.tm_hour,tm.tm_min,tm.tm_sec,
               (int)s.powerdraw,(int)s.wattneeded,(int)s.solarpower,(int)s.heater_power,tb,ti,to,th);
  };

  // Long-term (oldest) first, skipping overlaps with short-term
  for (size_t k = 0; k < totalLong; k++) {
    const size_t i = (startIdxLong + k) % CAPACITY_LONG;
    const Sample &s = s_buf_long[i];
    if (oldestShortEpoch != UINT32_MAX && s.epoch >= oldestShortEpoch) continue;
    emitRow(s);
  }
  // Short-term, skipping overlaps with ultra-short
  for (size_t k = 0; k < totalShort; k++) {
    const size_t i = (startIdxShort + k) % CAPACITY_SHORT;
    const Sample &s = s_buf_short[i];
    if (oldestUltraEpoch != UINT32_MAX && s.epoch >= oldestUltraEpoch) continue;
    emitRow(s);
  }
  // Ultra-short (newest)
  for (size_t k = 0; k < totalUltra; k++) {
    const size_t i = (startIdxUltra + k) % CAPACITY_ULTRA;
    emitRow(s_buf_ultra[i]);
  }

  return res.endSend();
}

// GET /api/history/info - returns storage statistics
static esp_err_t handleHistoryInfo(PsychicRequest *req) {
  time_t now; time(&now);
  const uint32_t nowEpoch = (now >= 1700000000) ? (uint32_t)now : 0;

  histLock();
  const size_t countUltra = s_count_ultra;
  const size_t countShort = s_count_short;
  const size_t countLong  = s_count_long;
  histUnlock();

  char json[384];
  snprintf(json, sizeof(json),
           "{\"now_epoch\":%lu,"
           "\"ultra_short\":{\"capacity\":%u,\"count\":%u,\"interval_sec\":%u,\"retention_hours\":%u},"
           "\"short_term\":{\"capacity\":%u,\"count\":%u,\"interval_sec\":%u,\"retention_hours\":%u},"
           "\"long_term\":{\"capacity\":%u,\"count\":%u,\"interval_sec\":%u,\"retention_days\":%u},"
           "\"total_count\":%u}",
           (unsigned long)nowEpoch,
           (unsigned)CAPACITY_ULTRA, (unsigned)countUltra,
           (unsigned)INTERVAL_ULTRA_SEC,
           (unsigned)((CAPACITY_ULTRA * INTERVAL_ULTRA_SEC) / 3600),
           (unsigned)CAPACITY_SHORT, (unsigned)countShort,
           (unsigned)INTERVAL_SHORT_SEC,
           (unsigned)((CAPACITY_SHORT * INTERVAL_SHORT_SEC) / 3600),
           (unsigned)CAPACITY_LONG, (unsigned)countLong,
           (unsigned)INTERVAL_LONG_SEC,
           (unsigned)((CAPACITY_LONG * INTERVAL_LONG_SEC) / 86400),
           (unsigned)(countUltra + countShort + countLong));
  return req->reply(200, "application/json", json);
}

void registerRoutes(PsychicHttpServer &srv) {
  srv.on("/api/history",     HTTP_GET, handleHistoryJson);
  srv.on("/api/history.csv", HTTP_GET, handleHistoryCsv);
  srv.on("/api/history/info", HTTP_GET, handleHistoryInfo);
}

}  // namespace History
