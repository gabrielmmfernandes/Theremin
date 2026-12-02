#pragma once

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "vl53l5cx_api.h"

/////////////////////////////////////////////////////////////////////// NOTES
#define C4  261.63f
#define Cs4 277.18f
#define D4  293.66f
#define Ds4 311.13f
#define E4  329.63f
#define F4  349.23f
#define Fs4 369.99f
#define G4  392.00f
#define Gs4 415.30f
#define A4  440.00f
#define As4 466.16f
#define B4  493.88f

#define C5  523.25f
#define Cs5 554.37f
#define D5  587.33f
#define Ds5 622.25f
#define E5  659.25f
#define F5  698.46f
#define Fs5 739.99f
#define G5  783.99f
#define Gs5 830.61f
#define A5  880.00f
#define As5 932.33f
#define B5  987.77f

/////////////////////////////////////////////////////////////////////// VL53L5CX
#define NUM_TOF                 2
#define TOF_GRID_DIM            8
#define TOF_RESOLUTION          VL53L5CX_RESOLUTION_8X8

// 8x8 ranging tops out at 15 Hz on the VL53L5CX (30 Hz is for 4x4).
#define TOF_RANGING_FREQUENCY_HZ 15

// VL53L5CX #1
#define TOF1_I2C_SDA_GPIO       GPIO_NUM_21
#define TOF1_I2C_SCL_GPIO       GPIO_NUM_22
#define TOF1_I2C_PORT           I2C_NUM_0
#define TOF1_I2C_FREQUENCY_HZ   400000

// VL53L5CX #2
#define TOF2_I2C_SDA_GPIO       GPIO_NUM_18
#define TOF2_I2C_SCL_GPIO       GPIO_NUM_19
#define TOF2_I2C_PORT           I2C_NUM_1
#define TOF2_I2C_FREQUENCY_HZ   400000

// about TOF2_I2C_FREQUENCY_HZ:
// 400 kHz: with only the ESP32 internal pull-ups, 1 MHz is marginal and causes
// read errors, which cut the notes (heard as clicks).

/////////////////////////////////////////////////////////////////////// PCM5102A
#define I2S_LCK_GPIO            GPIO_NUM_25
#define I2S_BCK_GPIO            GPIO_NUM_26
#define I2S_DIN_GPIO            GPIO_NUM_27
#define SAMPLE_RATE             44100
#define AMPLITUDE               10000   // peak of the limiter (full scale = 32767)
#define AUDIO_VOICE_GAIN        0.30f   // level of one note before the limiter
#define AUDIO_ATTACK_MS         8.0f
#define AUDIO_RELEASE_MS        60.0f
#define AUDIO_USE_APLL          0       // clean BCK clock for the PCM5102A
#define AUDIO_FRAMES_PER_BLOCK  256
#define AUDIO_BUFFER_SAMPLES    (AUDIO_FRAMES_PER_BLOCK * 2) // stereo int16 samples

/////////////////////////////////////////////////////////////////////// GEOMETRY
// Coordinate convention used by this program:
//   - world ground is z = 0;
//   - sensor optical center is (sensor_origin_x, sensor_origin_y, 100) mm;
//   - +x is the forward direction on the landing surface;
//   - x is measured from the sensor's x-coordinate.
// If the sensor centers are not at x=0, set the per-sensor origins below.
#define TOF_SENSOR_HEIGHT_MM     100.0f
#define TOF1_ORIGIN_X_MM         0.0f
#define TOF2_ORIGIN_X_MM         0.0f

// IMPORTANT:
// The direction vector in the request, (2 + sqrt(3), 0, +1), points UP by 15 deg.
// It cannot see a target at x=150..160 mm, z=7..30 mm from z=100 mm with a 45-deg FoV.
// For the intended ground-facing arrangement, the axis must point DOWN:
//     (2 + sqrt(3), 0, -1)
// Set this to +1 only if the hardware truly points upward; then the region is outside
// the sensor FoV and this program will correctly report that at startup.
#define TOF_AXIS_X_COMPONENT     3.73205080757f  // 2 + sqrt(3)
#define TOF_AXIS_Z_COMPONENT    -1.0f            // -1 = 15 deg downward; +1 = 15 deg upward

// VL53L5CX detection-volume FoV (not its larger collector exclusion zone).
#define TOF_FOV_H_DEG            45.0f
#define TOF_FOV_V_DEG            45.0f

// Requested target volume. y is unrestricted.
#define DETECT_X_MIN_MM          0//110.0f
#define DETECT_X_MAX_MM          250.0f
#define DETECT_Z_MIN_MM          1.0f  // strict lower bound: z > 1 mm
#define DETECT_Z_MAX_MM          5.0f  // inclusive upper bound: z <= 8 mm

// Each horizontal column maps to one note. All eight rows are examined because
// the requested target volume occupies more than one vertical row of the FoV.
#define NOTE_DEBOUNCE_FRAMES     2
#define NOTE_RELEASE_FRAMES      1
#define TOF_MAX_ERRORS           3
#define TOF_STATUS_OK(s)         ((s) == 5 || (s) == 6 || (s) == 9 || (s) == 12)

/////////////////////////////////////////////////////////////////////// AUDIO
#define NUM_PITCHES              (NUM_TOF * TOF_GRID_DIM)
#define SINE_TABLE_SIZE          1024
#define TANH_RANGE               4.0f     // tanh(4) = 0.9993, clamp beyond
#define TANH_TABLE_SIZE          1024

/////////////////////////////////////////////////////////////////////// USAGE
#define TOF_NOTE_ROW             7
#define NOTE_HOLD_MS             150   // keep a note this long after its last detection
#define DETECT_Z_MAX_HOLD_MM     14.0f // wider upper bound for notes already sounding
#define TOF_DEBUG_DROPOUTS       1     // print why a sounding note was lost

#define GREETING_NOTE_MS  90
#define GREETING_FADE_MS  6

/////////////////////////////////////////////////////////////////////// TYPES
typedef struct {
  uint8_t id;
  gpio_num_t sda_gpio;
  gpio_num_t scl_gpio;
  i2c_port_t i2c_port;
  uint32_t i2c_frequency_hz;
  float origin_x_mm;
  const char *name;
} vl53l5cx_platform_t;

typedef struct {
  float x;
  float y;
  float z;
} vec3f_t;
