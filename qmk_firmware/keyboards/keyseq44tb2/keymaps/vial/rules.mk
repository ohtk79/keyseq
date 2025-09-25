VIA_ENABLE = yes
VIAL_ENABLE = yes
VIAL_INSECURE = yes

POINTING_DEVICE_DRIVER = custom

# Conditionally include left or right PAW3222 implementation based on EXTRAFLAGS
ifneq ($(findstring -DINIT_EE_HANDS_LEFT,$(EXTRAFLAGS)),)
    SRC += paw3222_left.c
endif

ifneq ($(findstring -DINIT_EE_HANDS_RIGHT,$(EXTRAFLAGS)),)
    SRC += paw3222_right.c
endif

# MIDI
MIDI_ENABLE = yes
