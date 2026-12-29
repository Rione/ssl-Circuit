#include "wheel_table_cal.h"

#include <stddef.h>
#include <stdio.h>

#include "flash.h"

_Static_assert(sizeof(WheelTableCalFlashBlock) == 108, "the saved wheel table must be 108 bytes");
_Static_assert(WHEEL_TABLE_CAL_FLASH_OFFSET + sizeof(WheelTableCalFlashBlock) <= 0x200U,
               "the saved wheel table must stay inside the first 0x200 bytes of sector 7");

// 電圧の刻み [V]。wheel_voltage.c の kTableVolt と同じ
static const float kVolt[WHEEL_VOLT_TABLE_N] = {0.5f, 1.0f, 1.5f, 2.0f, 3.0f, 4.0f};

static WheelVoltTable loaded;

uint32_t WheelTableCal_Checksum(const WheelTableCalFlashBlock* b) {
  const uint8_t* p = (const uint8_t*)b;
  uint32_t sum = 0x5A5A5A5AU;
  for (size_t i = 0; i < offsetof(WheelTableCalFlashBlock, checksum); i += 4) {
    const uint32_t w = (uint32_t)p[i] | ((uint32_t)p[i + 1] << 8) | ((uint32_t)p[i + 2] << 16) | ((uint32_t)p[i + 3] << 24);
    sum = ((sum << 7) | (sum >> 25)) ^ w;
  }
  return sum;
}

bool WheelTableCal_Parse(const WheelTableCalFlashBlock* b, const float* volt, WheelVoltTable* out) {
  if (b->magic != WHEEL_TABLE_CAL_MAGIC || b->version != WHEEL_TABLE_CAL_VERSION) return false;
  if (b->checksum != WheelTableCal_Checksum(b)) return false;
  for (int wheel = 0; wheel < 4; wheel++) {
    for (int dir = 0; dir < 2; dir++) {
      int prev = 0;
      for (int i = 0; i < WHEEL_VOLT_TABLE_N; i++) {
        const int raw = b->omega[wheel][dir][i];
        const float omega = (float)raw * WHEEL_TABLE_CAL_SCALE;
        // 電圧の順に増えること (0 で割らない) と、1 V あたりの回転数の範囲
        if (raw <= prev || raw > WHEEL_TABLE_CAL_MAX_RAW) return false;
        if (!(omega >= WHEEL_TABLE_CAL_MIN_RADPS_PER_VOLT * volt[i] && omega <= WHEEL_TABLE_CAL_MAX_RADPS_PER_VOLT * volt[i])) {
          return false;
        }
        prev = raw;
      }
    }
  }
  for (int wheel = 0; wheel < 4; wheel++) {
    for (int i = 0; i < WHEEL_VOLT_TABLE_N; i++) {
      out->pos[wheel][i] = (float)b->omega[wheel][0][i] * WHEEL_TABLE_CAL_SCALE;
      out->neg[wheel][i] = (float)b->omega[wheel][1][i] * WHEEL_TABLE_CAL_SCALE;
    }
  }
  return true;
}

const WheelVoltTable* WheelTableCal_Load(void) {
  WheelTableCalFlashBlock b;
  Flash_ReadData(FLASH_USER_START_ADDR + WHEEL_TABLE_CAL_FLASH_OFFSET, &b, sizeof(b));
  if (!WheelTableCal_Parse(&b, kVolt, &loaded)) {
    printf("Wheel table: none saved (calibration gen 2 wheels use the common gen 2 table)\n");
    return NULL;
  }
  printf("Wheel table: loaded from flash (4V: %.1f/%.1f %.1f/%.1f %.1f/%.1f %.1f/%.1f rad/s)\n", loaded.pos[0][5], loaded.neg[0][5],
         loaded.pos[1][5], loaded.neg[1][5], loaded.pos[2][5], loaded.neg[2][5], loaded.pos[3][5], loaded.neg[3][5]);
  return &loaded;
}
