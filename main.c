#include "bsp/board_api.h"
#include "hardware/adc.h"
#include "hardware/gpio.h"
#include "tusb.h"
#include "tusb_config.h"
#include <stdint.h>
#include <stdlib.h>
#include <sys/types.h>

/* This MIDI example send sequence of note (on/off) repeatedly. To test on PC,
 * you need to install synth software and midi connection management software.
 * On
 * - Linux (Ubuntu): install qsynth, qjackctl. Then connect TinyUSB output port
 * to FLUID Synth input port
 * - Windows: install MIDI-OX
 * - MacOS: SimpleSynth
 */

#define MOTOR_ENABLE 38
#define FADER_0_PIN 41
#define FADER_1_PIN 42
#define FADER_2_PIN 43
#define FADER_3_PIN 44
#define FADER_4_PIN 45

#define FADER_0_ADC 1
#define FADER_1_ADC 2
#define FADER_2_ADC 3
#define FADER_3_ADC 4
#define FADER_4_ADC 5
//--------------------------------------------------------------------+
// MACRO CONSTANT TYPEDEF PROTYPES
//--------------------------------------------------------------------+

void midi_task(void);

void init_motor_pins() {
  gpio_init(MOTOR_ENABLE);
  gpio_set_dir(MOTOR_ENABLE, GPIO_OUT);
  gpio_put(MOTOR_ENABLE, false);
}

void init_adc_pins() {
  adc_gpio_init(FADER_0_PIN);
  adc_gpio_init(FADER_1_PIN);
  adc_gpio_init(FADER_2_PIN);
  adc_gpio_init(FADER_3_PIN);
}

/*------------- MAIN -------------*/
int main(void) {
  board_init();

  adc_init();

  init_adc_pins();
  init_motor_pins();
  // init device stack on configured roothub port
  tusb_rhport_init_t dev_init = {.role = TUSB_ROLE_DEVICE,
                                 .speed = TUSB_SPEED_AUTO};
  tusb_init(BOARD_TUD_RHPORT, &dev_init);

  if (board_init_after_tusb) {
    board_init_after_tusb();
  }

  while (1) {
    tud_task(); // tinyusb device task
    midi_task();
  }
}

//--------------------------------------------------------------------+
// Device callbacks
//--------------------------------------------------------------------+

// Invoked when device is mounted
void tud_mount_cb(void) {}

// Invoked when device is unmounted
void tud_umount_cb(void) {}

// Invoked when usb bus is suspended
// remote_wakeup_en : if host allow us  to perform remote wakeup
// Within 7ms, device must draw an average of current less than 2.5 mA from bus
void tud_suspend_cb(bool remote_wakeup_en) { (void)remote_wakeup_en; }

// Invoked when usb bus is resumed
void tud_resume_cb(void) {}

uint8_t scale_12bit_to_midi(uint16_t input12bit) {
  if (input12bit > 4095)
    input12bit = 4095; // clamp just in case
  return (uint8_t)((input12bit * 127UL) / 4095UL);
}

volatile uint16_t adc_values[5] = {0, 0, 0, 0, 0};
volatile uint8_t motor_moving = 0;

//--------------------------------------------------------------------+
// MIDI Task
//--------------------------------------------------------------------+

void midi_task(void) {
  static uint32_t start_ms = 0;
  static u_int32_t adc_buffer = 0;
  static uint16_t prev_values[4] = {0, 0, 0, 0};

  uint8_t const cable_num = 0; // MIDI jack associated with USB endpoint
  uint8_t const channel = 0;   // 0 for channel 1

  // The MIDI interface always creates input and output port/jack descriptors
  // regardless of these being used or not. Therefore incoming traffic should be
  // read (possibly just discarded) to avoid the sender blocking in IO
  while (tud_midi_available()) {
    uint8_t packet[4];
    tud_midi_packet_read(packet);
  }

  // send note periodically
  if (board_millis() - start_ms < 20) {
    return; // not enough time
  }
  start_ms += 20;

  u_int16_t fader_result;
  for (int i = 0; i < 4; i++) {
    fader_result = adc_values[i];
    if (abs(fader_result - prev_values[i]) < 32) {
      continue;
    }
    prev_values[i] = fader_result;
    // Send Note On for current position at full velocity (127) on channel 1.
    uint8_t note_on[3] = {0xB0 | channel, 0x01 + i,
                          scale_12bit_to_midi(fader_result)};
    tud_midi_stream_write(cable_num, note_on, 3);
  }
}

void core1_task() {
  u_int32_t adc_buffer;
  while (1) {
    // ADC update loop
    for (int i = 0; i < 4; i++) {
      adc_select_input(i + 1);
      adc_buffer = 0;
      adc_buffer += adc_read();
      adc_buffer += adc_read();
      adc_values[i] = adc_buffer / 2;
    }

    // Motor updates
    for (int i = 0; i < 4; i++) {
      if (motor_moving & (1 << i)) {
        // motor control loop
      }
    }
  }
}
