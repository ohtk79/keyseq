#include QMK_KEYBOARD_H
#include "print.h"
#include "qmk_midi.h"
#include "midi.h"

// Custom keycode for MIDI functionality  
#define KC_MIDI_NOTE 0x7E40

const uint16_t PROGMEM keymaps[][MATRIX_ROWS][MATRIX_COLS] = {};

bool process_record_user(uint16_t keycode, keyrecord_t *record) {
    if (keycode == KC_MIDI_NOTE) {
        if (record->event.pressed) {
            // Key pressed - send MIDI Note On (channel 1, note 60, velocity 127)
            midi_send_noteon(&midi_device, 0, 60, 127);
        } else {
            // Key released - send MIDI Note Off (channel 1, note 60, velocity 0)
            midi_send_noteoff(&midi_device, 0, 60, 0);
        }
        return false; // Don't process this keycode further
    }
    return true;
}

void keyboard_post_init_user(void) {
    // Display welcome message after initialization
    uprintf("Welcome to KeySEQ 44/Tb2 !!!\n");
}
