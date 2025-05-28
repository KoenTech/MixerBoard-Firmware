#include "bsp/board_api.h"
#include "hardware/adc.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"
#include "pico/multicore.h"
#include "tusb.h"
#include "tusb_config.h"
#include <hardware/structs/io_bank0.h>
#include <hardware/sync/spin_lock.h>
#include <pico/time.h>
#include <stdint.h>
#include <stdlib.h>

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

#define FADER_0_MOTOR_IN1 36 // down
#define FADER_0_MOTOR_IN2 37 // up

#define FADER_1_MOTOR_IN1 34
#define FADER_1_MOTOR_IN2 35

#define FADER_2_MOTOR_IN1 32
#define FADER_2_MOTOR_IN2 33

#define FADER_3_MOTOR_IN1 30
#define FADER_3_MOTOR_IN2 31

#define FADER_4_MOTOR_IN1 28
#define FADER_4_MOTOR_IN2 29

#define FADER_MOTOR_OFFSET 36 // first PWM pin

volatile uint16_t adc_values[5] = {0, 0, 0, 0, 0};
volatile uint16_t motor_targets[5] = {0, 0, 0, 0, 0};
volatile uint8_t motor_moving = 0;

static spin_lock_t *motor_lock;

// Motor functions
static inline void set_motor_moving(uint8_t index, bool is_moving) {
  uint32_t flags = spin_lock_blocking(motor_lock);
  if (is_moving) {
    motor_moving |= (1 << index);
  } else {
    motor_moving &= ~(1 << index);
  }
  spin_unlock(motor_lock, flags);
}

static inline bool is_motor_moving(uint8_t index) {
  return ((motor_moving & (1 << index)) != 0);
}

static inline void set_fader_target(uint8_t index, uint16_t target) {
  uint32_t flags = spin_lock_blocking(motor_lock);
  motor_targets[index] = target;
  motor_moving |= (1 << index);
  spin_unlock(motor_lock, flags);
}

static inline uint get_first_motor_pin(uint8_t index) {
  return FADER_MOTOR_OFFSET - 2 * index;
}

static inline uint16_t velocity_curve(int16_t delta) {
  if (delta > 1 << 12) {
    delta = 1 << 12;
  } else if (delta < -(1 << 12)) {
    delta = -(1 << 12);
  }

  uint32_t square = delta * delta / 50;
  if (square > 16000) {
    square = 16000;
  }
  uint16_t level = 48000 + square;
  return level >> 6;
}

static inline void set_motors_enabled(bool enabled) {
  gpio_put(MOTOR_ENABLE, enabled);
}
static void drive_motor(uint8_t index, int16_t velocity) {
  uint slice_num = pwm_gpio_to_slice_num(get_first_motor_pin(index));

  if (velocity == 0) {
    pwm_set_chan_level(slice_num, PWM_CHAN_A, 0);
    pwm_set_chan_level(slice_num, PWM_CHAN_B, 0);
    return;
  }

  uint16_t level = velocity_curve(velocity); // 50%
  // uint16_t level = 50000;

  if (velocity > 0) {
    pwm_set_chan_level(slice_num, PWM_CHAN_A, 0);
    pwm_set_chan_level(slice_num, PWM_CHAN_B, level);
  } else {

    pwm_set_chan_level(slice_num, PWM_CHAN_A, level);
    pwm_set_chan_level(slice_num, PWM_CHAN_B, 0);
  }
}

//--------------------------------------------------------------------+
// MACRO CONSTANT TYPEDEF PROTYPES
//--------------------------------------------------------------------+

void midi_task(void);
void core1_task();

void init_motor_pins() {
  gpio_init(MOTOR_ENABLE);
  gpio_set_dir(MOTOR_ENABLE, GPIO_OUT);
  gpio_put(MOTOR_ENABLE, false);

  for (int i = 0; i < 4; i++) {
    uint pin1 = get_first_motor_pin(i);
    uint pin2 = pin1 + 1;

    gpio_init(pin1);
    gpio_init(pin2);
    gpio_set_function(pin1, GPIO_FUNC_PWM);
    gpio_set_function(pin2, GPIO_FUNC_PWM);

    uint slice_num =
        pwm_gpio_to_slice_num(pin1); // assumes same slice for one motor

    pwm_config config = pwm_get_default_config();

    pwm_config_set_wrap(&config, 1024);
    pwm_config_set_clkdiv(&config, 2.f);

    pwm_set_chan_level(slice_num, PWM_CHAN_A, 0);
    pwm_set_chan_level(slice_num, PWM_CHAN_B, 0);

    pwm_init(slice_num, &config, true);
  }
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

  motor_lock = spin_lock_instance(spin_lock_claim_unused(true));
  multicore_launch_core1(core1_task);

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

//--------------------------------------------------------------------+
// MIDI Task
//--------------------------------------------------------------------+

void midi_task(void) {
  static uint32_t start_ms = 0;
  static uint32_t adc_buffer = 0;
  static uint16_t prev_values[4] = {0, 0, 0, 0};

  uint8_t const cable_num = 0; // MIDI jack associated with USB endpoint
  uint8_t const channel = 0;   // 0 for channel 1

  // The MIDI interface always creates input and output port/jack descriptors
  // regardless of these being used or not. Therefore incoming traffic should be
  // read (possibly just discarded) to avoid the sender blocking in IO
  while (tud_midi_available()) {
    uint8_t packet[4];
    tud_midi_packet_read(packet);
    if (packet[1] == (0xB0 | channel) && packet[2] > 101 && packet[2] < 106) {
      set_fader_target(packet[2] - 102, (uint16_t)(packet[3] << 5));
    }
  }

  // send note periodically
  if (board_millis() - start_ms < 20) {
    return; // not enough time
  }
  start_ms += 20;

  uint16_t fader_result;
  for (int i = 0; i < 4; i++) {
    fader_result = adc_values[i];
    if (abs(fader_result - prev_values[i]) < 32) {
      continue;
    } else if (is_motor_moving(i)) {
      prev_values[i] = fader_result;
      continue;
    }
    prev_values[i] = fader_result;
    // Send Note On for current position at full velocity (127) on channel 1.
    uint8_t note_on[3] = {0xB0 | channel, 102 + i,
                          scale_12bit_to_midi(fader_result)};
    tud_midi_stream_write(cable_num, note_on, 3);
  }

  // DEMO: bind fader 0 to fader 1
  // if (abs(adc_values[0] - adc_values[1]) > 450) {
  //  set_fader_target(0, adc_values[1]);
  //}
}

void core1_task() {
  uint32_t adc_buffer;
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
      if (is_motor_moving(i)) {
        set_motors_enabled(true); // enable motor drivers
        uint16_t target = motor_targets[i];

        int16_t delta = (int16_t)target - (int16_t)adc_values[i];
        if (abs(delta) > 40) {
          drive_motor(i, delta);
        } else {
          // Motor reached target
          drive_motor(i, 0);
          set_motor_moving(i, false);
        }
      } else {
        drive_motor(i, 0);
      }
    }

    if (motor_moving == 0) {
      set_motors_enabled(false);
    }

    sleep_ms(1);
  }
}
