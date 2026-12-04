#include <stdint.h>
/*
Set processor to raspberry pi pico 2 for RP2350-LCD-1.47-A

Pins:
SCL 5
SDA 4

SERVO_PIN 3
latchServo pin 2
switch PIN 8

11/01 Changed dc converter to matek 5v BEC, servos not causing brownouts now.

10/23 - problems:
brownouts, set HPA before zero calib. (default was 1017), not logging after launch detect
*/

/* 
have to add this to the library and call to disable lpf

//     @brief Sets the accelerometer's DLPF to 0.
    

void Adafruit_ICM20649::setAccelDLPF() {
  _setBank(2);

  Adafruit_BusIO_Register accel_config_1 = Adafruit_BusIO_Register(
      i2c_dev, spi_dev, ADDRBIT8_HIGH_TOREAD, ICM20649_ACCEL_CONFIG_1);

  Adafruit_BusIO_RegisterBits accel_dlpf =
      Adafruit_BusIO_RegisterBits(&accel_config_1, 1, 0);

  accel_dlpf.write(0);
  _setBank(0);
}

encoder lib:
encoder from paul stoffregen
must use included version patched for 2350 pin interrupt definitions

battery lib:
https://github.com/rlogiacco/BatterySense#double-cell-li-ion-2p-on-demand-for-33v-mcu-with-12-bits-adc

running average lib
*/