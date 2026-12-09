#include <stdint.h>
#define LATCH_SERVO_PIN 2
#define BRAKE_SERVO_PIN 3
#define SWITCH_PIN 8       //encoder button switch
#define LED_DATA_PIN 22    // rgb led
#define BATT_SENSE_PIN 26  // voltage divider resistors: (10.41 + 6.55) / 6.55 = 2.589 ratio
#define NUM_LEDS 1         // led

#define TFT_GREY 0x5AEB  // New colour grey
#define PIXELPERLINE 24  //line height on lcd for font 4

#define SERIAL_DEBUG 0  // print serial monitor data  toggle

#define M2FEET 3.28084    // meter to feet conversion factor
#define DM2FEET 0.328084  // decimeter to feet conversion factor
#define FEET2M 0.3048     // foot to meter conversion factor
#define FEET2DM 3.048     // feet to decimeter conversion factor

#define LAUNCH_THRESHOLD_MpS 10.0  // Launch detection threshold in meters/second
#define SAMPLE_WINDOW 20           // Number of samples to check for rate calculation
#define DRIFT_THRESHOLD_M 0.01     // 10mm in meters - threshold for resetting gnd_alt
#define APOGEE_THRESHOLD_M 20.0    // when max is this different from diff_alt, apogee happened. in M

unsigned long currentTime;


char rocketLog[20];    // log file path name, numered by FN
char dataString[100];  // SD line logging string
char buffer[10000];    // ram buffer to hold log before SD

struct rocket_t {
  sensors_event_t accel;  //accelerometer readings obj
  sensors_event_t gyro;
  sensors_event_t temp;
  uint32_t millisec;              // time in milliseconds, set at sensor reads
  float altitudeGroundLevel = 0;  // altitude above ground level in m, set in sensor reads
  float smoothAlt = 0;            // filtered altitude above ground in m
  float altitudeSeaLevel = 0;     // altutude above sea level in M, set in sensor reads
  int brakeServoPosition = 1500;  // airbrake servo
  int latchServoPosition = 1500;  // dual deploy latch servo
  float TARGET_ALT_M = 246;       // goal altitude in m
  int FLIGHT_NUM;                 // number of flights
  int LATCH_OPEN = 1000;          // latch open
  int LATCH_CLOSE = 2000;         // latch shut
  int BRAKE_OPEN = 1220;          // full braking
  int BRAKE_CLOSE = 1925;         // brakes closed
  int HPA = 1017;
  int DEPLOY_DELAY = 4900;       // dual deploy in milliseconds
  volatile int bufferIndex = 0;  // log buffer index
  bool latch = true;             // latch closed
  bool launch = false;           // launch detected
  bool apogee1 = false;          // apogee1 occurred (difference of averages)
  bool apogee2 = false;          // apogee2 occurred (maximum notincreasing)
  bool maxInflected = false;     // max has stopped increasing
  float rate = 0.0;              // calculated velocity m/s
  unsigned long apogeeTime;      // time (ms) of apogee happened
  unsigned long deployTime = 0;  // time (ms) dual deployment happened
  unsigned long maxInflectTime;  // time (ms) max stopped increading
  float gnd_alt = 0;             // ground level altitude in m, reset before launch then static
  float triggered_alt = 0;       // alt trigger occurred in m
  float deltaT = 0.1;            // time step of maintask, in seconds
};

struct flight_t {  // data for each flight
  int number;      // flight number
  float groundAltitude;
  int HPA;
  float targetAlt;
  float targetDuration;
  int DEPLOY_DELAY;  // delay setting
  int LATCH_OPEN;    // open position
  int LATCH_CLOSE;   // shut
  int BRAKE_OPEN;    // full brake
  int BRAKE_CLOSE;   // brakes off
};

struct log_t {         //log each main task loop (units commented)
  uint32_t millisec;   // milliseconds
  float altitude_m;    // meters
  float smaltitude_m;  // meters
  float accelX_mpss;   // meters per sec^2
  float accelY_mpss;   // meters per sec^2
  float accelZ_mpss;   // meters per sec^2
  float rate_mps;      // meters per sec
  int brakePosition;   // int
  bool apogee1;        // bool
  bool apogee2;        // bool
  bool launch;         // bool
  bool latch;          // bool
  int millivolts;      // millivolts
};