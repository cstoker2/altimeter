// needed for SD card to work, pins card is wired to SPI1
int sck = 10;   //
int miso = 12;  //
int mosi = 11;  //
int cs = 15;    //
bool SDinit;

#define LATCH_SERVO_PIN 2
#define BRAKE_SERVO_PIN 3
#define SWITCH_PIN 8       //encoder button switch
#define DATA_PIN 22        // rgb led
#define BATT_SENSE_PIN 26  // voltage divider resistors: (10.41 + 6.55) / 6.55 = 2.589 ratio
#define NUM_LEDS 1         // led

#define TFT_GREY 0x5AEB  // New colour grey
#define PIXELPERLINE 24  //line height on lcd for font 4

#define SERIAL_DEBUG 0    // print serial monitor data  toggle
#define M2FEET 3.28084    // meter to feet conversion factor
#define DM2FEET 0.328084  // decimeter to feet conversion factor
#define FEET2M 0.3048     // foot to meter conversion factor
#define FEET2DM 3.048     // feet to decimeter conversion factor

#define LAUNCH_THRESHOLD_MpS 10.0  // Launch detection threshold in meters/second
#define SAMPLE_WINDOW 20           // Number of samples to check for rate calculation
#define DRIFT_THRESHOLD_M 0.00635  // 0.25 inches in meters - threshold for resetting gnd_alt
#define APOGEE_THRESHOLD_M 20.0    // when max is this different from diff_alt, apogee happened. in M

// #define loopms 20     // how many milliseconds per measurement loop 20ms = 50hz 10ms = 100hZ 15ms = 66hz
// #define serialms 200  // milliseconds per serial print loop
// #define menums 250    // milliseconds permenu loop
// #define lcdms 1000    // milliseconds per lcd re-draw

// unsigned long lastloop = millis();    // loop timer
// unsigned long serialLoop = millis();  // longer serial output loop
// unsigned long menuLoop = millis();    // menu update loop
// unsigned long lcdLoop = millis();     // lcd display update loop

unsigned long currentTime;

char numString[5];    // short string for loggin fn
char battString[8];   // short battery "7.55v" string
char rocketLog[20];   // numbered rocket log file path name
char dataString[75];  // holds SD logging string
char buffer[10000];

struct rocket_t {
  sensors_event_t accel;
  sensors_event_t gyro;
  sensors_event_t temp;
  int brakeServoPosition = 1500;  //start middle
  int latchServoPosition = 2000;  //start open
  float TARGET_ALT_M = 200;       // trigger height in m
  int FLIGHT_NUM;                 // number of flights or boots of the arduino
  int LATCH_OPEN = 1000;          // open
  int LATCH_CLOSE = 2000;         // shut
  int BRAKE_OPEN = 1220;          // full brake
  int BRAKE_CLOSE = 1925;         // brakes off
  int HPA = 1017;
  int deployDelay = 4900;  //4.9sec
  int i = 0;
  bool launch_detected = false;   // New flag for launch detection
  bool apogee1_detected = false;  // apogee method 1 has occured
  bool apogee2_detected = false;  // apogee method 2has occured
  bool maxInflected = false;      // max has stopped increasing
  float rate = 0.0;
  unsigned long apogeeTime = millis();  // time when apogee happened
  unsigned long deployTime = 0;         // dual deploy time ms
  unsigned long maxInflectTime;         // time max stopped increading
  float ini_alt = 0;                    // initial averaged alt
  float dif_alt = 0;                    // altitude difference from initial in m
  float gnd_alt = 0;                    // percieved ground level altitude in m
  float prevMax_alt = 0;                // previous max alt value for apogee detect method 2
  float triggered_alt = 0;              // alt trigger occurred in m
  float current_alt = 0;                // live reading of alt
  float deltaT = 0.1;                   // time step, initial set small to avoid divide by zero
}

struct menu_t {
  int menuState = 0;
  int prevMenuState = 0;
  int knobInc = 0;
  bool lcdUpdate = 1;
  bool switchClick = 0;     // store encoder switch state
  long oldPosition = -999;  // for encoder
}

struct log_t {
}