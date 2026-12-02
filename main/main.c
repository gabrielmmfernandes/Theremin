#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "vl53l5cx_api.h"

#include "definitions.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define DEG_TO_RAD_F (0.01745329251994329577f)
#define RAD_TO_DEG_F (57.295779513082320876f)

/*
 * ESP32 DEVKITV1    VL53L5CX 1    VL53L5CX 2    PCM5102A
 * 3v3               VIN           VIN           VIN, XSMT
 * GND               GND           GND           GND, SCK, FMT, DEMP, FLT
 * D21               SDA
 * D22               SCL
 * D18                             SDA
 * D19                             SCL
 * D27                                           DIN
 * D26                                           BCK
 * D25                                           LCK / WS
 *
 * PCM5102A XSMT mutes on LOW. Keep XSMT HIGH for audio output.
 * Use suitable external I2C pull-ups; internal ESP32 pull-ups are not a
 * substitute for properly sized pull-ups at 1 MHz.
 */

static int tof_ready[NUM_TOF] = {0};

static vec3f_t zone_direction_table[NUM_TOF][TOF_GRID_DIM*TOF_GRID_DIM];
static volatile uint8_t note_active[NUM_PITCHES] = {0};
static uint32_t note_last_seen_ms[NUM_PITCHES];
static float sine_table[SINE_TABLE_SIZE + 1];
static float tanh_table[TANH_TABLE_SIZE + 1];
static float note_frequency[NUM_PITCHES];

static vl53l5cx_platform_t tof1_platform = {
  .id = 0,
  .sda_gpio = TOF1_I2C_SDA_GPIO,
  .scl_gpio = TOF1_I2C_SCL_GPIO,
  .i2c_port = TOF1_I2C_PORT,
  .i2c_frequency_hz = TOF1_I2C_FREQUENCY_HZ,
  .origin_x_mm = TOF1_ORIGIN_X_MM,
  .name = "TOF1"
};

static vl53l5cx_platform_t tof2_platform = {
  .id = 1,
  .sda_gpio = TOF2_I2C_SDA_GPIO,
  .scl_gpio = TOF2_I2C_SCL_GPIO,
  .i2c_port = TOF2_I2C_PORT,
  .i2c_frequency_hz = TOF2_I2C_FREQUENCY_HZ,
  .origin_x_mm = TOF2_ORIGIN_X_MM,
  .name = "TOF2"
};

static inline float fast_tanh(float x) {
  if(x >=  TANH_RANGE) return  1.0f;
  if(x <= -TANH_RANGE) return -1.0f;
  const float pos = (x + TANH_RANGE) * ((float)TANH_TABLE_SIZE / (2.0f * TANH_RANGE));
  int i = (int)pos;
  if(i >= TANH_TABLE_SIZE) i = TANH_TABLE_SIZE - 1;   // guard against float rounding
  const float frac = pos - (float)i;
  return tanh_table[i] + frac * (tanh_table[i + 1] - tanh_table[i]);
}

static inline uint32_t now_ms(void) {
  return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

/*
 * Return the unit direction vector through the CENTER of one VL53L5CX zone.
 *
 * Sensor-local coordinates:
 *   local +X = optical forward
 *   local +Y = horizontal image direction (columns)
 *   local +Z = image up (row 0 is at the top)
 *
 * The optical axis is rotated in the XZ plane. Row 7 therefore points toward
 * the lower part of the image, as indicated by the printed grid (row 0 on top).
 */
static vec3f_t zone_direction(int row, int col) {
  const float half_h = tanf(0.5f * TOF_FOV_H_DEG * DEG_TO_RAD_F);
  const float half_v = tanf(0.5f * TOF_FOV_V_DEG * DEG_TO_RAD_F);

  const float h = (((float)col + 0.5f) * (2.0f / (float)TOF_GRID_DIM) - 1.0f) * half_h;
  const float v = (1.0f - ((float)row + 0.5f) * (2.0f / (float)TOF_GRID_DIM)) * half_v;

  const float pitch = atan2f(TOF_AXIS_Z_COMPONENT, TOF_AXIS_X_COMPONENT);
  const float cp = cosf(pitch);
  const float sp = sinf(pitch);

  // Rotate the forward/up components by pitch; preserve the horizontal component.
  const float dx_unscaled = cp - v * sp;
  const float dy_unscaled = h;
  const float dz_unscaled = sp + v * cp;

  const float norm = sqrtf(
    dx_unscaled * dx_unscaled +
    dy_unscaled * dy_unscaled +
    dz_unscaled * dz_unscaled
  );

  vec3f_t ray = {
    .x = dx_unscaled / norm,
    .y = dy_unscaled / norm,
    .z = dz_unscaled / norm
  };
  return ray;
}

/*
 * Convert one zone's measured radial range into an estimated world point.
 * distance_mm is the sensor-to-target range along that zone's ray.
 */
static int target_in_detection_volume(
  const vl53l5cx_platform_t *platform, int row, int col,
  int16_t distance_mm, float z_max_mm, float *x_out, float *z_out
) {
  if(distance_mm <= 0) return 0;
  const vec3f_t ray = zone_direction_table[platform->id][row * TOF_GRID_DIM + col];
  const float x = platform->origin_x_mm + (float)distance_mm * ray.x;
  const float z = TOF_SENSOR_HEIGHT_MM + (float)distance_mm * ray.z;
  if(x_out) *x_out = x;
  if(z_out) *z_out = z;
  return (x >= DETECT_X_MIN_MM) && (x <= DETECT_X_MAX_MM)
      && (z >  DETECT_Z_MIN_MM) && (z <= z_max_mm) ? 1 : 0;
}

/* Print a quick geometry check before starting the sensor. */
static void print_geometry_diagnostic(const vl53l5cx_platform_t *platform) {
  const float pitch = atan2f(TOF_AXIS_Z_COMPONENT, TOF_AXIS_X_COMPONENT);
  const float half_fov = 0.5f * TOF_FOV_V_DEG * DEG_TO_RAD_F;
  const float axis_deg = pitch * RAD_TO_DEG_F;
  const float fov_low_deg = axis_deg - half_fov * RAD_TO_DEG_F;
  const float fov_high_deg = axis_deg + half_fov * RAD_TO_DEG_F;

  // Most extreme elevation angles from the sensor to the requested X/Z box.
  const float target_angles[4] = {
    atan2f(DETECT_Z_MIN_MM-TOF_SENSOR_HEIGHT_MM, DETECT_X_MIN_MM)*RAD_TO_DEG_F,
    atan2f(DETECT_Z_MIN_MM-TOF_SENSOR_HEIGHT_MM, DETECT_X_MAX_MM)*RAD_TO_DEG_F,
    atan2f(DETECT_Z_MAX_MM-TOF_SENSOR_HEIGHT_MM, DETECT_X_MIN_MM)*RAD_TO_DEG_F,
    atan2f(DETECT_Z_MAX_MM-TOF_SENSOR_HEIGHT_MM, DETECT_X_MAX_MM)*RAD_TO_DEG_F
  };

  float target_low = target_angles[0];
  float target_high = target_angles[0];
  for(int i = 1; i < 4; ++i) {
    if(target_angles[i] < target_low) target_low = target_angles[i];
    if(target_angles[i] > target_high) target_high = target_angles[i];
  }

  const bool vertical_overlap = !(target_high < fov_low_deg || target_low > fov_high_deg);

  printf("[%s] optical-axis pitch: %.2f deg\n", platform->name, axis_deg);
  printf(
    "[%s] vertical FoV: [%.2f, %.2f] deg\n",
    platform->name, fov_low_deg, fov_high_deg
  );
  printf(
    "[%s] requested region elevation: [%.2f, %.2f] deg\n",
    platform->name, target_low, target_high
  );

  if(!vertical_overlap) printf(
    "[%s] WARNING: requested x/z region is OUTSIDE the vertical FoV. "
    "No code can detect it with this orientation.\n", platform->name
  ); else printf(
    "[%s] requested region overlaps the vertical FoV.\n", platform->name
  );

  if(platform->origin_x_mm != 0.0f) printf(
    "[%s] using sensor x-origin %.1f mm\n",
    platform->name, platform->origin_x_mm
  );
}

static void clear_sensor_notes(uint8_t sensor_id) {
  for(int col = 0; col < TOF_GRID_DIM; ++col) {
    note_active[sensor_id * TOF_GRID_DIM + col] = 0;
  }
}

static void dump_grid(const VL53L5CX_ResultsData *results, const char *name) {
  printf("[%s] distance_mm (row 0 top; * = invalid status/no target)\n", name);

  for(int row = 0; row < TOF_GRID_DIM; ++row) {
    for(int col = 0; col < TOF_GRID_DIM; ++col) {
      const int zone = row * TOF_GRID_DIM + col;
      const uint8_t count = results->nb_target_detected[zone];
      const uint16_t idx = (uint16_t)(zone * VL53L5CX_NB_TARGET_PER_ZONE);
      const uint8_t status = results->target_status[idx];
      const int16_t distance = results->distance_mm[idx];
      const char mark = (count > 0 && TOF_STATUS_OK(status) && distance > 0) ? ' ' : '*';
      printf("%5d%c", (int)distance, mark);
    }
    printf("\n");
  }
}

static void update_notes_from_frame(
  const vl53l5cx_platform_t *platform, const VL53L5CX_ResultsData *results
) {
  const uint32_t now = now_ms();
  const int row = TOF_NOTE_ROW;

  for(int col = 0; col < TOF_GRID_DIM; ++col) {
    const int note = platform->id * TOF_GRID_DIM + col;
    const int zone = row * TOF_GRID_DIM + col;
    // Hysteresis: a sounding note tolerates a wider band.
    const float z_max = note_active[note] ? DETECT_Z_MAX_HOLD_MM : DETECT_Z_MAX_MM;

    uint8_t count = results->nb_target_detected[zone];
    if(count > VL53L5CX_NB_TARGET_PER_ZONE) count = VL53L5CX_NB_TARGET_PER_ZONE;

    int detected = 0;
    for(uint8_t t = 0; t < count; ++t) {
      const uint16_t idx = (uint16_t)(zone * VL53L5CX_NB_TARGET_PER_ZONE + t);
      if(!TOF_STATUS_OK(results->target_status[idx])) continue;
      if(target_in_detection_volume(
        platform, row, col, results->distance_mm[idx], z_max, NULL, NULL
      )) { detected = 1; break; }
    }

    if(detected) {
      note_last_seen_ms[note] = now;
      note_active[note] = 1;
    }
    #if TOF_DEBUG_DROPOUTS
    else if(note_active[note]) {
      const uint16_t idx = (uint16_t)(zone * VL53L5CX_NB_TARGET_PER_ZONE);
      float x = 0, z = 0;
      target_in_detection_volume(platform, row, col, results->distance_mm[idx], z_max, &x, &z);
      printf("[%s] col%d miss: n=%u status=%u d=%d x=%.0f z=%.1f\n",
        platform->name, col, results->nb_target_detected[zone],
        results->target_status[idx], results->distance_mm[idx], x, z);
    }
    #endif
  }
}

// Called every loop iteration (2 ms), so release timing isn't tied to the 67 ms frame period.
static void expire_notes(const vl53l5cx_platform_t *platform) {
  const uint32_t now = now_ms();
  for(int col = 0; col < TOF_GRID_DIM; ++col) {
    const int note = platform->id * TOF_GRID_DIM + col;
    if(note_active[note] && (uint32_t)(now - note_last_seen_ms[note]) >= NOTE_HOLD_MS)
      note_active[note] = 0;
  }
}

static void sensor_task(void *pvParameters) {
  vl53l5cx_platform_t *platform = (vl53l5cx_platform_t *)pvParameters;
  VL53L5CX_Configuration *dev = NULL;
  VL53L5CX_ResultsData *results = NULL;
  i2c_master_bus_handle_t bus_handle = NULL;
  int device_added = 0;
  uint8_t is_alive = 0;
  uint8_t is_ready = 0;
  uint8_t status = 0;
  uint8_t err_count = 0;

  printf("\n[%s] starting VL53L5CX task\n", platform->name);
  print_geometry_diagnostic(platform);

  dev = (VL53L5CX_Configuration *)calloc(1, sizeof(*dev));
  results = (VL53L5CX_ResultsData *)calloc(1, sizeof(*results));
  if(dev == NULL || results == NULL) {
    printf("[%s] ERROR: memory allocation failed\n", platform->name);
    goto fail;
  }

  i2c_master_bus_config_t i2c_config = {
    .clk_source = I2C_CLK_SRC_DEFAULT,
    .i2c_port = platform->i2c_port,
    .scl_io_num = platform->scl_gpio,
    .sda_io_num = platform->sda_gpio,
    .glitch_ignore_cnt = 7,
    .flags.enable_internal_pullup = true
  };

  esp_err_t err = i2c_new_master_bus(&i2c_config, &bus_handle);
  if(err != ESP_OK) {
    printf(
      "[%s] ERROR creating I2C bus: %s\n",
      platform->name, esp_err_to_name(err)
    );
    goto fail;
  }

  i2c_device_config_t device_config = {
    .dev_addr_length = I2C_ADDR_BIT_LEN_7,
    .device_address = (VL53L5CX_DEFAULT_I2C_ADDRESS >> 1),
    .scl_speed_hz = platform->i2c_frequency_hz
  };

  err = i2c_master_bus_add_device(
    bus_handle, &device_config, &dev->platform.handle
  );
  if(err != ESP_OK) {
    printf(
      "[%s] ERROR adding I2C device: %s\n",
      platform->name, esp_err_to_name(err)
    );
    goto fail;
  }
  device_added = 1;

  dev->platform.bus_config = i2c_config;
  dev->platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;
  dev->platform.reset_gpio = GPIO_NUM_NC;

  status = vl53l5cx_is_alive(dev, &is_alive);
  if(status != VL53L5CX_STATUS_OK || !is_alive) {
    printf(
      "[%s] ERROR: VL53L5CX not detected (status=%u, alive=%u)\n",
      platform->name, status, is_alive
    );
    goto fail;
  }

  status = vl53l5cx_init(dev);
  if(status != VL53L5CX_STATUS_OK) {
    printf(
      "[%s] ERROR: sensor initialization failed (status=%u)\n",
      platform->name, status
    );
    goto fail;
  }

  status = vl53l5cx_set_resolution(dev, TOF_RESOLUTION);
  if(status != VL53L5CX_STATUS_OK) {
    printf(
      "[%s] ERROR: setting 8x8 resolution failed (status=%u)\n",
      platform->name, status
    );
    goto fail;
  }

  status = vl53l5cx_set_sharpener_percent(dev, 0);
  if(status != VL53L5CX_STATUS_OK) {
    printf(
      "[%s] WARNING: setting sharpener to 0 failed (status=%u)\n",
      platform->name, status
    );
  }

  status = vl53l5cx_set_ranging_frequency_hz(dev, TOF_RANGING_FREQUENCY_HZ);
  if(status != VL53L5CX_STATUS_OK) {
    printf(
      "[%s] ERROR: setting ranging frequency failed (status=%u)\n",
      platform->name, status
    );
    goto fail;
  }

  status = vl53l5cx_start_ranging(dev);
  if(status != VL53L5CX_STATUS_OK) {
    printf(
      "[%s] ERROR: start ranging failed (status=%u)\n",
      platform->name, status
    );
    goto fail;
  }

  printf(
    "[%s] sensor started: %dx%d at %d Hz\n",
    platform->name, TOF_GRID_DIM, TOF_GRID_DIM,
    TOF_RANGING_FREQUENCY_HZ
  );

  // build the the for normal vectors for each column once
  for(int i = 0; i < TOF_GRID_DIM; ++i)
  for(int j = 0; j < TOF_GRID_DIM; ++j)
    zone_direction_table[platform->id][
      i * TOF_GRID_DIM + j
    ] = zone_direction(i, j);

  is_ready = 0;
  printf("[%s] waiting for first valid frame...\n", platform->name);
  while(
    vl53l5cx_check_data_ready(dev, &is_ready) != VL53L5CX_STATUS_OK
    || vl53l5cx_get_ranging_data(dev, results) != VL53L5CX_STATUS_OK
    || !is_ready
  ) vTaskDelay(pdMS_TO_TICKS(5));

  dump_grid(results, platform->name);
  tof_ready[platform->id] = 1;
  while(1) {
    is_ready = 0;
    status = vl53l5cx_check_data_ready(dev, &is_ready);

    if(status != VL53L5CX_STATUS_OK) {
      printf("[%s] ERROR checking data-ready: %u\n", platform->name, status);
      if(++err_count >= TOF_MAX_ERRORS) clear_sensor_notes(platform->id);
    } else if(is_ready) {
      status = vl53l5cx_get_ranging_data(dev, results);
      if(status == VL53L5CX_STATUS_OK) {
        err_count = 0;

        update_notes_from_frame(platform, results);
      } else {
        printf("[%s] ERROR getting ranging data: %u\n", platform->name, status);
        if(++err_count >= TOF_MAX_ERRORS) clear_sensor_notes(platform->id);
      }
    }

    expire_notes(platform);
    vTaskDelay(1);
  }

fail:
  clear_sensor_notes(platform->id);
  if(device_added && dev != NULL)
    (void)i2c_master_bus_rm_device(dev->platform.handle);
  if(bus_handle != NULL)
    (void)i2c_del_master_bus(bus_handle);

  free(results);
  free(dev);
  vTaskDelete(NULL);
}

static void audio_task(void *pvParameters) {
  (void)pvParameters;

  // build the sine interpolation table once
  for(int i = 0; i <= SINE_TABLE_SIZE; ++i) sine_table[i] = sinf
    (2.0f * (float)M_PI * (float)i / (float)SINE_TABLE_SIZE
  );

  // build the tanh interpolation table once
  for(int i = 0; i <= TANH_TABLE_SIZE; ++i) tanh_table[i] = tanhf(
    -TANH_RANGE + 2.0f * TANH_RANGE * (float)i / (float)TANH_TABLE_SIZE
  );

  i2s_chan_config_t channel_config = I2S_CHANNEL_DEFAULT_CONFIG(
    I2S_NUM_0, I2S_ROLE_MASTER
  );
  channel_config.dma_desc_num = 8;
  channel_config.dma_frame_num = AUDIO_FRAMES_PER_BLOCK;
  channel_config.auto_clear = true;

  i2s_std_config_t std_config = {
    .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
    .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
      I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO
    ),
    .gpio_cfg = {
      .mclk = I2S_GPIO_UNUSED,
      .bclk = I2S_BCK_GPIO,
      .ws = I2S_LCK_GPIO,
      .dout = I2S_DIN_GPIO,
      .din = I2S_GPIO_UNUSED,
      .invert_flags = {
        .mclk_inv = false,
        .bclk_inv = false,
        .ws_inv = false
      }
    }
  };

  // The PCM5102A (SCK tied to GND) derives its clock from BCK. The default
  // 160 MHz PLL source has a fractional divider that jitters BCK; the audio
  // PLL gives a clean 44.1 kHz family clock.
  std_config.clk_cfg.clk_src = I2S_CLK_SRC_APLL;

  i2s_chan_handle_t tx_channel = NULL;
  static int16_t audio_buffer[AUDIO_BUFFER_SAMPLES] = {0};
  size_t bytes_written = 0;

  esp_err_t err = i2s_new_channel(&channel_config, &tx_channel, NULL);
  if(err != ESP_OK) {
    printf("[I2S] ERROR creating channel: %s\n", esp_err_to_name(err));
    vTaskDelete(NULL);
    return;
  }

  err = i2s_channel_init_std_mode(tx_channel, &std_config);
  if(err != ESP_OK) {
    printf("[I2S] ERROR initializing standard mode: %s\n", esp_err_to_name(err));
    vTaskDelete(NULL);
    return;
  }

  err = i2s_channel_preload_data(
    tx_channel, audio_buffer, sizeof(audio_buffer), &bytes_written
  );
  if(err != ESP_OK) {
    printf("[I2S] ERROR preloading DMA data: %s\n", esp_err_to_name(err));
    vTaskDelete(NULL);
    return;
  }

  err = i2s_channel_enable(tx_channel);
  if(err != ESP_OK) {
    printf("[I2S] ERROR enabling channel: %s\n", esp_err_to_name(err));
    vTaskDelete(NULL);
    return;
  }

  // 32-bit phase accumulators: exact, no float drift, wrap is free.
  uint32_t phase[NUM_PITCHES] = {0};
  uint32_t step[NUM_PITCHES];
  float gain[NUM_PITCHES] = {0.0f};
  for(int n = 0; n < NUM_PITCHES; ++n) step[n] = (uint32_t)(
    (double)note_frequency[n] * 4294967296.0 /
    (double)SAMPLE_RATE + 0.5
  );

  const float attack_step  = 1.0f / (
    AUDIO_ATTACK_MS  * 0.001f * (float)SAMPLE_RATE
  );
  const float release_step = 1.0f / (
    AUDIO_RELEASE_MS * 0.001f * (float)SAMPLE_RATE
  );

  // wait until both sensors have produced a valid frame
  while(!tof_ready[0] || !tof_ready[1])
    vTaskDelay(pdMS_TO_TICKS(10));

  { // startup jingle: every note once, low to high
    const int note_frames = GREETING_NOTE_MS * SAMPLE_RATE / 1000;
    const int fade_frames = GREETING_FADE_MS * SAMPLE_RATE / 1000;
    const int total_frames = note_frames * NUM_PITCHES;
    const float level = (float)AMPLITUDE * AUDIO_VOICE_GAIN; // same loudness as one live note

    uint32_t gphase = 0;
    for(int pos = 0; pos < total_frames; pos += AUDIO_FRAMES_PER_BLOCK) {
      for(int i = 0; i < AUDIO_FRAMES_PER_BLOCK; ++i) {
        const int p = pos + i;
        float s = 0.0f;

        if(p < total_frames) {
          const int n = NUM_PITCHES - 1 - (p / note_frames); // array is high->low, so reverse
          const int local = p % note_frames;
          const int edge = (local < note_frames - 1 - local) ? local : note_frames - 1 - local;

          float env = (edge >= fade_frames) ? 1.0f : (float)edge / (float)fade_frames;
          env = env * env * (3.0f - 2.0f * env);             // smoothstep, no corners

          gphase += step[n];
          const uint32_t idx = gphase >> 22;
          const float frac = (float)(gphase & 0x3FFFFFu) * (1.0f / 4194304.0f);
          s = (sine_table[idx] + frac * (sine_table[idx + 1] - sine_table[idx])) * env;
        }

        const int16_t out = (int16_t)lrintf(level * s);
        audio_buffer[2 * i]     = out;
        audio_buffer[2 * i + 1] = out;
      }

      err = i2s_channel_write(
        tx_channel, audio_buffer, sizeof(audio_buffer),
        &bytes_written, portMAX_DELAY
      );
      if(err != ESP_OK) {
        printf("[I2S] ERROR writing greeting block: %s\n", esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(10));
      }
    }
  }

  printf("[I2S] PCM5102A audio started at %d Hz\n", SAMPLE_RATE);
  while(1) {
    float target_gain[NUM_PITCHES];
    for(int n = 0; n < NUM_PITCHES; ++n)
      target_gain[n] = note_active[n] ? 1.0f : 0.0f;

    for(int frame = 0; frame < AUDIO_FRAMES_PER_BLOCK; ++frame) {
      float mix = 0.0f;

      for(int n = 0; n < NUM_PITCHES; ++n) {
        if(gain[n] == 0.0f && target_gain[n] == 0.0f)
          continue;

        if(gain[n] < target_gain[n]) {
          gain[n] += attack_step;
          if(gain[n] > target_gain[n])
            gain[n] = target_gain[n];
        } else if(gain[n] > target_gain[n]) {
          gain[n] -= release_step;
          if(gain[n] < target_gain[n])
            gain[n] = target_gain[n];
        }

        phase[n] += step[n];
        const uint32_t idx = phase[n] >> 22;                   // 0..1023
        const float frac = (float)(phase[n] & 0x3FFFFFu) * (1.0f / 4194304.0f);
        const float sample = sine_table[idx] + frac * (
          sine_table[idx + 1] - sine_table[idx]
        );

        mix += gain[n] * sample;
      }

      const float out = (float)AMPLITUDE * fast_tanh(AUDIO_VOICE_GAIN * mix);
      const int16_t sample_out = (int16_t)lrintf(out);
      audio_buffer[2 * frame] = sample_out;
      audio_buffer[2 * frame + 1] = sample_out;
    }

    err = i2s_channel_write(
      tx_channel, audio_buffer, sizeof(audio_buffer),
      &bytes_written, portMAX_DELAY
    );
    if(err != ESP_OK) {
      printf("[I2S] ERROR writing audio block: %s\n", esp_err_to_name(err));
      vTaskDelay(pdMS_TO_TICKS(10));
    }
  }
}

void app_main(void) {
  BaseType_t task_result;

  if(TOF_GRID_DIM == 8) {
    note_frequency[0]  = Ds5;
    note_frequency[1]  = D5;
    note_frequency[2]  = Cs5;
    note_frequency[3]  = C5;
    note_frequency[4]  = B4;
    note_frequency[5]  = As4;
    note_frequency[6]  = A4;
    note_frequency[7]  = Gs4;
    note_frequency[8]  = G4;
    note_frequency[9]  = Fs4;
    note_frequency[10] = F4;
    note_frequency[11] = E4;
    note_frequency[12] = Ds4;
    note_frequency[13] = D4;
    note_frequency[14] = Cs4;
    note_frequency[15] = C4;
  } else if(TOF_GRID_DIM == 4) {
    note_frequency[0] = Ds5;
    note_frequency[1] = D5;
    note_frequency[2] = Cs5;
    note_frequency[3] = C5;
    note_frequency[4] = B4;
    note_frequency[5] = As4;
    note_frequency[6] = A4;
    note_frequency[7] = Gs4;
  } else {
    printf("[MAIN] ERROR: unsupported TOF_GRID_DIM=%d\n", TOF_GRID_DIM);
    return;
  }

  task_result = xTaskCreatePinnedToCore(
    sensor_task,
    "TOF1",
    8192,
    &tof1_platform,
    2,
    NULL,
    0
  );
  if(task_result != pdPASS)
  printf("[MAIN] ERROR creating TOF1 task\n");

  task_result = xTaskCreatePinnedToCore(
    sensor_task,
    "TOF2",
    8192,
    &tof2_platform,
    2,
    NULL,
    0
  );
  if(task_result != pdPASS)
  printf("[MAIN] ERROR creating TOF2 task\n");

  task_result = xTaskCreatePinnedToCore(
    audio_task,
    "PCM5102A",
    4096,
    NULL,
    5,
    NULL,
    1
  );
  if(task_result != pdPASS)
  printf("[MAIN] ERROR creating audio task\n");
}
