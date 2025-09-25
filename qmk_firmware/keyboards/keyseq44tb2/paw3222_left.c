/* Copyright 2021 Gompa (@Gompa)
 * Modifications Copyright 2025 sekigon-gonnoc
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

// https://github.com/shinoaliceKabocha/choco60_track/tree/master/keymaps/default
// Virtual encoder implementation for left-hand PAW3222 pointing device

#include "pointing_device.h"
#include "quantum.h"

#include "debug.h"
#include "gpio.h"
#include "paw3222.h"
#include "pointing_device_internal.h"
#include "wait.h"
#include "mousekey.h"

// Virtual encoder matrix positions - override if needed
#ifndef VENC1_CW_ROW
#    define VENC1_CW_ROW 3     // X positive (clockwise)
#endif
#ifndef VENC1_CW_COL
#    define VENC1_CW_COL 1
#endif
#ifndef VENC1_CCW_ROW
#    define VENC1_CCW_ROW 3    // X negative (counter-clockwise)
#endif
#ifndef VENC1_CCW_COL
#    define VENC1_CCW_COL 2
#endif
#ifndef VENC2_CW_ROW
#    define VENC2_CW_ROW 4     // Y positive (clockwise)
#endif
#ifndef VENC2_CW_COL
#    define VENC2_CW_COL 5
#endif
#ifndef VENC2_CCW_ROW
#    define VENC2_CCW_ROW 5    // Y negative (counter-clockwise)
#endif
#ifndef VENC2_CCW_COL
#    define VENC2_CCW_COL 5
#endif

// PAW3222 sensor register definitions
#define REG_PID1 0x00
#define REG_PID2 0x01
#define REG_STAT 0x02
#define REG_X 0x03
#define REG_Y 0x04
#define REG_CONFIGURATION 0x06
#define REG_CPI_X 0x0D
#define REG_CPI_Y 0x0E

#define REG_PROTECT 0x09

#define VAL_PROTECT_DISABLE 0x5A
#define VAL_PROTECT_ENABLE 0x00

#define constrain(amt, low, high)                                              \
  ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))

// CPI values
enum cpi_values {
  CPI400,  // 0b000
  CPI500,  // 0b001
  CPI600,  // 0b010
  CPI800,  // 0b011
  CPI1000, // 0b100
  CPI1200, // 0b101
  CPI1600, // 0b110
};

#define CPI_STEP 38
#define CPI_MIN (16 * CPI_STEP)
#define CPI_MAX (127 * CPI_STEP)

// Virtual encoder state
static int32_t x_accumulator = 0;
static int32_t y_accumulator = 0;

// Scroll mode state - separate from virtual encoder accumulators
static int16_t scroll_x_accumulator = 0;
static int16_t scroll_y_accumulator = 0;

// Forward declarations
uint8_t paw3222_serial_read(void);
void paw3222_serial_write(uint8_t reg_addr);
uint8_t paw3222_read_reg(uint8_t reg_addr);
void paw3222_write_reg(uint8_t reg_addr, uint8_t data);

// Virtual encoder helper functions
static uint16_t resolve_keycode_for_position(uint8_t row, uint8_t col);
static uint16_t extract_tap_keycode(uint16_t keycode);
static void emit_virtual_encoder_pulse(uint8_t row, uint8_t col);

const pointing_device_driver_t paw3222_pointing_device_driver = {
    .init = paw3222_init,
    .get_report = paw3222_get_report,
    .set_cpi = paw3222_set_cpi,
    .get_cpi = paw3222_get_cpi,
};

void paw3222_init(void) {
  gpio_write_pin_high(PAW3222_CS_PIN);       // set cs pin high
  gpio_set_pin_output(PAW3222_CS_PIN);       // set cs pin to output
  gpio_write_pin_high(PAW3222_SCLK_PIN);     // set clock pin high
  gpio_set_pin_output(PAW3222_SCLK_PIN);     // setclockpin to output
  gpio_set_pin_input_high(PAW3222_SDIO_PIN); // set datapin input high

  paw3222_write_reg(REG_CONFIGURATION, 0x80); // reset sensor
  wait_ms(2);

  paw3222_read_reg(0x00); // read id
  paw3222_read_reg(0x01); // read id2
  paw3222_read_reg(0x02);
  paw3222_read_reg(0x03);
  paw3222_read_reg(0x04);
  paw3222_read_reg(0x12);
}

uint8_t paw3222_serial_read(void) {
  gpio_set_pin_input(PAW3222_SDIO_PIN);
  uint8_t byte = 0;

  for (uint8_t i = 0; i < 8; ++i) {
    gpio_write_pin_low(PAW3222_SCLK_PIN);
    wait_us(1);

    byte = (byte << 1) | gpio_read_pin(PAW3222_SDIO_PIN);

    gpio_write_pin_high(PAW3222_SCLK_PIN);
    wait_us(1);
  }

  return byte;
}

void paw3222_serial_write(uint8_t data) {
  gpio_write_pin_low(PAW3222_SDIO_PIN);
  gpio_set_pin_output(PAW3222_SDIO_PIN);

  for (int8_t b = 7; b >= 0; b--) {
    gpio_write_pin_low(PAW3222_SCLK_PIN);
    if (data & (1 << b)) {
      gpio_write_pin_high(PAW3222_SDIO_PIN);
    } else {
      gpio_write_pin_low(PAW3222_SDIO_PIN);
    }
    gpio_write_pin_high(PAW3222_SCLK_PIN);
  }

  wait_us(4);
}

report_paw3222_t paw3222_read(void) {
  report_paw3222_t data = {0};

  data.isMotion = paw3222_read_reg(REG_STAT) &
                  (1 << 7); // check for motion only (bit 7 in field)
  data.x = (int8_t)paw3222_read_reg(REG_X);
  data.y = (int8_t)paw3222_read_reg(REG_Y);

  return data;
}

void paw3222_write_reg(uint8_t reg_addr, uint8_t data) {
  gpio_write_pin_low(PAW3222_CS_PIN); // set cs pin low
  paw3222_serial_write(0b10000000 | reg_addr);
  paw3222_serial_write(data);
  gpio_write_pin_high(PAW3222_CS_PIN); // set cs pin high
}

uint8_t paw3222_read_reg(uint8_t reg_addr) {
  gpio_write_pin_low(PAW3222_CS_PIN); // set cs pin low
  paw3222_serial_write(reg_addr);
  wait_us(5);
  uint8_t reg = paw3222_serial_read();
  gpio_write_pin_high(PAW3222_CS_PIN); // set cs pin high

  return reg;
}

void paw3222_set_cpi(uint16_t cpi) {
  if (cpi < CPI_MIN) {
    cpi = CPI_MIN;
  } else if (cpi > CPI_MAX) {
    cpi = CPI_MAX;
  }
  uint8_t cpival = (cpi + (CPI_STEP >> 1)) / CPI_STEP;

  paw3222_write_reg(REG_PROTECT, VAL_PROTECT_DISABLE);
  paw3222_write_reg(REG_CPI_X, cpival);
  paw3222_write_reg(REG_CPI_Y, cpival);
  paw3222_write_reg(REG_PROTECT, VAL_PROTECT_ENABLE);
}

uint16_t paw3222_get_cpi(void) {
  return paw3222_read_reg(REG_CPI_X) * CPI_STEP;
}

uint8_t read_pid_paw3222(void) { return paw3222_read_reg(REG_PID1); }

/**
 * @brief Resolve keycode for a given matrix position using layer-aware resolution
 * 
 * Traverses active layers from highest to lowest priority, skipping transparent
 * keys until a concrete keycode is found.
 * 
 * @param row Matrix row position
 * @param col Matrix column position
 * @return uint16_t Resolved keycode, or KC_NO if not found
 */
static uint16_t resolve_keycode_for_position(uint8_t row, uint8_t col) {
    keypos_t key = {.row = row, .col = col};
    layer_state_t active_layers = layer_state | default_layer_state;
    
    // Search from highest layer (31) down to lowest (0)
    for (int8_t layer = 31; layer >= 0; layer--) {
        if (active_layers & (1UL << layer)) {
            uint16_t keycode = keymap_key_to_keycode(layer, key);
            
            // Skip transparent keycodes
            if (keycode != KC_TRNS && keycode != KC_TRANSPARENT && keycode != KC_NO) {
                return keycode;
            }
        }
    }
    
    return KC_NO;
}

/**
 * @brief Extract the tap (base) keycode from mod-tap and layer-tap keycodes
 * 
 * For mod-tap (MT) and layer-tap (LT) keycodes, extracts the base keycode
 * by masking the lower 8 bits.
 * 
 * @param keycode Original keycode
 * @return uint16_t Tap keycode for mod-tap/layer-tap, or original keycode
 */
static uint16_t extract_tap_keycode(uint16_t keycode) {
    // Check if it's a mod-tap or layer-tap keycode
    if ((keycode >= QK_MOD_TAP && keycode <= QK_MOD_TAP_MAX) ||
        (keycode >= QK_LAYER_TAP && keycode <= QK_LAYER_TAP_MAX)) {
        // Extract the tap keycode (lower 8 bits)
        return keycode & 0xFF;
    }
    
    return keycode;
}

/**
 * @brief Emit a virtual encoder pulse for the specified matrix position
 * 
 * Resolves the keycode for the given position and emits a tap event.
 * Handles mod-tap and layer-tap keycodes by extracting their tap component.
 * 
 * @param row Matrix row position
 * @param col Matrix column position
 */
static void emit_virtual_encoder_pulse(uint8_t row, uint8_t col) {
    uint16_t keycode = resolve_keycode_for_position(row, col);
    
    if (keycode != KC_NO) {
        // Extract tap keycode for mod-tap/layer-tap
        uint16_t tap_keycode = extract_tap_keycode(keycode);
        
        pd_dprintf("Virtual encoder pulse: row=%d, col=%d, keycode=0x%04X, tap=0x%04X\n", 
                   row, col, keycode, tap_keycode);
        
        // Emit the tap event
        tap_code16(tap_keycode);
    }
}

/**
 * @brief Virtual encoder report function - converts PAW3222 motion to key events
 * 
 * Accumulates raw X/Y delta values from the PAW3222 sensor and emits virtual
 * encoder key events when motion thresholds are exceeded. Suppresses mouse
 * cursor movement by zeroing the mouse report coordinates.
 * 
 * @param mouse_report Input mouse report (coordinates will be zeroed)
 * @return report_mouse_t Mouse report with coordinates set to zero
 */
report_mouse_t paw3222_get_report(report_mouse_t mouse_report) {
    report_paw3222_t data = paw3222_read();
    
    // Always suppress mouse movement from left device
    mouse_report.x = 0;
    mouse_report.y = 0;
    
    // Get dynamic settings from QMK standard mousekey constants
    uint16_t step_threshold = MOUSEKEY_MOVE_DELTA;
    uint8_t max_events = MOUSEKEY_WHEEL_MAX_SPEED;
    
    // Safety guards for zero values
    if (step_threshold == 0) step_threshold = 10; // fallback to reasonable default
    if (max_events == 0) max_events = 8; // fallback to reasonable default
    
    if (data.isMotion) {
        pd_dprintf("Raw motion] X: %d, Y: %d\n", data.x, data.y);
        
        // Check each axis independently for scroll vs virtual encoder mode
        bool x_axis_scroll = (resolve_keycode_for_position(VENC1_CW_ROW,  VENC1_CW_COL) == KC_NO &&
                              resolve_keycode_for_position(VENC1_CCW_ROW, VENC1_CCW_COL) == KC_NO);
        bool y_axis_scroll = (resolve_keycode_for_position(VENC2_CW_ROW,  VENC2_CW_COL) == KC_NO &&
                              resolve_keycode_for_position(VENC2_CCW_ROW, VENC2_CCW_COL) == KC_NO);
        
        // If either axis is in scroll mode, handle scroll processing
        if (x_axis_scroll || y_axis_scroll) {
            int8_t steps_h = 0;
            int8_t steps_v = 0;
            uint8_t emitted = 0;
            
            // Process horizontal scroll only if X-axis is in scroll mode
            if (x_axis_scroll) {
                scroll_x_accumulator += data.x;
                while (abs(scroll_x_accumulator) >= step_threshold && emitted < max_events) {
                    steps_h += (scroll_x_accumulator > 0) ? 1 : -1;
                    scroll_x_accumulator += (scroll_x_accumulator > 0) ? -step_threshold : step_threshold;
                    emitted++;
                }
            } else {
                // Reset X scroll accumulator when not in X scroll mode
                scroll_x_accumulator = 0;
            }
            
            // Process vertical scroll only if Y-axis is in scroll mode
            if (y_axis_scroll) {
                scroll_y_accumulator += data.y;
                while (abs(scroll_y_accumulator) >= step_threshold && emitted < max_events) {
                    steps_v += (scroll_y_accumulator > 0) ? 1 : -1;
                    scroll_y_accumulator += (scroll_y_accumulator > 0) ? -step_threshold : step_threshold;
                    emitted++;
                }
            } else {
                // Reset Y scroll accumulator when not in Y scroll mode
                scroll_y_accumulator = 0;
            }
            
            mouse_report.h = steps_h;
            mouse_report.v = steps_v;
            
            if (emitted) {
                pd_dprintf("Scroll mixed] v=%d h=%d remX=%d remY=%d x_scroll=%d y_scroll=%d\n", 
                           mouse_report.v, mouse_report.h, scroll_x_accumulator, scroll_y_accumulator, 
                           x_axis_scroll, y_axis_scroll);
            }
            
            // If both axes are in scroll mode, return here (original behavior)
            if (x_axis_scroll && y_axis_scroll) {
                return mouse_report;
            }
        } else {
            // Reset scroll accumulators when no axis is in scroll mode
            scroll_x_accumulator = 0;
            scroll_y_accumulator = 0;
        }
        
        // Accumulate raw deltas for virtual encoder processing
        // Only accumulate for axes that are NOT in scroll mode
        if (!x_axis_scroll) {
            x_accumulator += data.x;
        } else {
            // Reset X accumulator when in scroll mode to prevent interference
            x_accumulator = 0;
        }
        
        if (!y_axis_scroll) {
            y_accumulator += data.y;
        } else {
            // Reset Y accumulator when in scroll mode to prevent interference
            y_accumulator = 0;
        }
        
        uint8_t pulses_emitted = 0;
        
        // Process X axis virtual encoder only if not in scroll mode
        if (!x_axis_scroll) {
            while (abs(x_accumulator) >= step_threshold && pulses_emitted < max_events) {
                if (x_accumulator > 0) {
                    // X positive -> VENC1_CW
                    emit_virtual_encoder_pulse(VENC1_CW_ROW, VENC1_CW_COL);
                    x_accumulator -= step_threshold;
                } else {
                    // X negative -> VENC1_CCW
                    emit_virtual_encoder_pulse(VENC1_CCW_ROW, VENC1_CCW_COL);
                    x_accumulator += step_threshold;
                }
                pulses_emitted++;
            }
        }
        
        // Process Y axis virtual encoder only if not in scroll mode
        if (!y_axis_scroll) {
            while (abs(y_accumulator) >= step_threshold && pulses_emitted < max_events) {
                if (y_accumulator > 0) {
                    // Y positive -> VENC2_CW
                    emit_virtual_encoder_pulse(VENC2_CW_ROW, VENC2_CW_COL);
                    y_accumulator -= step_threshold;
                } else {
                    // Y negative -> VENC2_CCW
                    emit_virtual_encoder_pulse(VENC2_CCW_ROW, VENC2_CCW_COL);
                    y_accumulator += step_threshold;
                }
                pulses_emitted++;
            }
        }
        
        // Clip accumulators if we hit the pulse limit (only for virtual encoder axes)
        if (pulses_emitted >= max_events) {
            if (!x_axis_scroll && abs(x_accumulator) >= step_threshold) {
                x_accumulator = x_accumulator > 0 ? step_threshold - 1 : -(step_threshold - 1);
            }
            if (!y_axis_scroll && abs(y_accumulator) >= step_threshold) {
                y_accumulator = y_accumulator > 0 ? step_threshold - 1 : -(step_threshold - 1);
            }
        }
        
        if (pulses_emitted > 0) {
            pd_dprintf("Encoder pulses] %d emitted, accumulators: X=%ld, Y=%ld, x_scroll=%d, y_scroll=%d\n", 
                       pulses_emitted, (long)x_accumulator, (long)y_accumulator, x_axis_scroll, y_axis_scroll);
        }
    }
    
    return mouse_report;
}

void pointing_device_driver_init(void) { paw3222_init(); }

report_mouse_t pointing_device_driver_get_report(report_mouse_t mouse_report) {
  return paw3222_get_report(mouse_report);
}

uint16_t pointing_device_driver_get_cpi(void) { return paw3222_get_cpi(); }

void pointing_device_driver_set_cpi(uint16_t cpi) { paw3222_set_cpi(cpi); }
