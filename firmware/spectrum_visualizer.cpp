#include <ESP32-HUB75-MatrixPanel-I2S-DMA.h>
#include <arduinoFFT.h>

#include <WiFi.h>
#include <Preferences.h>
#include <WebServer.h>
#include <DNSServer.h>
#include "cJSON.h"
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <time.h>

#include <stdlib.h>
#include <math.h>
#include <string.h>
#include <atomic>
#include "freertos/semphr.h"

#include "esp_adc/adc_continuous.h"
#include "esp_err.h"
#include "esp_wifi.h"
#include "esp_random.h"
#include "driver/gpio.h"
#include "soc/soc_caps.h"
#include "hal/adc_types.h"


// ============================================================
// GLOBAL OPTIONS
// ============================================================

// Set to false for full brightness at all times, including Wi-Fi setup.
const bool ENABLE_DISPLAY_DIMMING = true;

// Set to false to completely bypass dynamic compression.
const bool ENABLE_DYNAMIC_COMPRESSION =
  true;


// Set to false to keep the spectrum visible at all times.
const bool ENABLE_CLOCK_SCREEN =
  true;


// Dynamic compression settings.
const float COMP_PIVOT_DB =
  -30.0f;


const float COMP_RATIO =
  4.0f;


// Use only the compressor's calculated gain, capped at +5 dB below.
const float COMP_EXTRA_QUIET_BOOST_DB =
  0.0f;


const float COMP_MAX_BOOST_DB =
  5.0f;


const float COMP_MAX_CUT_DB =
  -18.0f;


const float PROGRAM_LEVEL_SMOOTH_MS =
  350.0f;


const float COMP_ATTACK_MS =
  1500.0f;


const float COMP_RELEASE_MS =
  600.0f;


// Noise protection settings used by the compressor.
// Two 40% amplitude reductions, then a 40% increase: 20 * log10(0.6 * 0.6 * 1.4).
const float NOISE_GATE_DB =
  -47.0f - 2.0f * 4.436975f + 2.922561f;


const float FULL_BOOST_FROM_DB =
  NOISE_GATE_DB + 1.0f;


const float NOISE_GAIN_RELEASE_MS =
  250.0f;


// ============================================================
// WIFI
// ============================================================

// V5 has no network credentials in source. Load a single record from NVS;
// new credentials replace it only after a successful station connection.
String wifiSsid;
String wifiPassword;
bool wifiStationConfigured = false;
std::atomic<bool> wifiPortalActive{false};
enum WiFiSetupState { WIFI_SETUP_IDLE, WIFI_SETUP_TESTING, WIFI_SETUP_FAILED,
                      WIFI_SETUP_SAVED, WIFI_SETUP_STORAGE_ERROR, WIFI_SETUP_LOCATION };
std::atomic<int> wifiSetupState{WIFI_SETUP_IDLE};
char wifiSetupName[10] = {};
char wifiSetupKey[9] = {};
char wifiSetupToken[17] = {};
const IPAddress WIFI_SETUP_IP(192, 168, 4, 1);
WebServer wifiSetupServer(WIFI_SETUP_IP, 80);
DNSServer wifiSetupDns;
String pendingWiFiSsid;
String pendingWiFiPassword;
String previousWiFiSsid;
String previousWiFiPassword;
bool wifiSetupRequested = false;
uint32_t wifiSetupAttemptMs = 0;
uint32_t wifiSetupCloseMs = 0;

// Local clock offset is loaded from the chosen location and refreshed with weather.

char activeTimezone[24] = "UTC0";


volatile bool internetTimeValid =
  false;


// Once the clock is synchronized, weather updates pause in spectrum mode.
// Wi-Fi stays active and reconnects independently of the display mode.
volatile bool auxiliaryServicesPaused =
  true;


TaskHandle_t weatherTaskHandle =
  nullptr;


const uint32_t WIFI_RETRY_INTERVAL_MS =
  10000;

const uint32_t WIFI_CONNECT_TIMEOUT_MS = 12000;
// Shared between the recovery task and the display loop.
std::atomic<bool> wifiConnectionAttemptActive{false};


// ============================================================
// LOCATION WEATHER
// ============================================================
// No default location. Country/city are selected through the setup portal.
struct WeatherLocation
{
  uint32_t version;
  double latitude;
  double longitude;
  int32_t utcOffsetSeconds;
  char countryCode[3];
  char city[96];
  char region[96];
  char timezone[64];
};
WeatherLocation weatherLocation = {};
portMUX_TYPE locationMux = portMUX_INITIALIZER_UNLOCKED;
std::atomic<bool> locationConfigured{false};
std::atomic<bool> locationNeedsWeatherRefresh{false};
std::atomic<bool> setupPortalRequested{false};
constexpr uint8_t BOOT_BUTTON_PIN = 0;
constexpr uint32_t BOOT_RESET_HOLD_MS = 6000;
constexpr uint32_t BOOT_RESET_RELEASE_MS = 60;
enum FactoryResetState { RESET_IDLE, RESET_ERASING, RESET_RELEASE_BOOT, RESET_FAILED };
std::atomic<int> factoryResetState{RESET_IDLE};
std::atomic<bool> preferencesResetRequested{false};
SemaphoreHandle_t preferencesMutex = nullptr;
bool wifiPortalHoldOpen = false;
WeatherLocation locationChoices[8] = {};
size_t locationChoiceCount = 0;
uint32_t locationSearchGeneration = 0;


// Refresh every 10 minutes

const uint32_t WEATHER_UPDATE_INTERVAL_MS =
  10UL * 60UL * 1000UL;


// Retry faster if an update failed

const uint32_t WEATHER_RETRY_INTERVAL_MS =
  60UL * 1000UL;


volatile float outsideTemperatureC =
  NAN;


volatile bool weatherValid =
  false;


// Increment whenever new weather arrives.
// Clock code uses it to know that it must redraw.

volatile uint32_t weatherVersion =
  0;


uint32_t displayedWeatherVersion =
  0;


struct DailyForecast
{
  float maximumC;
  int conditionCode;
  char date[11];
};

struct WeatherReading
{
  float currentC;
  DailyForecast forecasts[2];
};

WeatherReading latestWeather = {NAN, {{NAN, -1, ""}, {NAN, -1, ""}}};
portMUX_TYPE weatherMux = portMUX_INITIALIZER_UNLOCKED;

void publishWeather(const WeatherReading &reading)
{
  portENTER_CRITICAL(&weatherMux);
  latestWeather = reading;
  outsideTemperatureC = reading.currentC;
  weatherValid = true;
  weatherVersion++;
  portEXIT_CRITICAL(&weatherMux);
}


// ============================================================
// CLOCK MODE LEVEL DETECTION
// ============================================================

const float CLOCK_ENTER_DB =
  NOISE_GATE_DB;


// Raise the previous exit amplitude by 40%: add 20 * log10(1.4) dB.
// Total exit threshold is 2.1 times the noise-gate RMS amplitude.
const float CLOCK_EXIT_DB =
  NOISE_GATE_DB + 3.521825f + 2.922561f;


// Must remain quiet for 30 seconds after audio ends.

const uint32_t CLOCK_ENTER_DELAY_MS =
  30000;


// Require two uninterrupted seconds of sustained audio to reject noise spikes.
const uint32_t CLOCK_EXIT_CONFIRM_MS =
  2000;


bool clockMode =
  false;


bool clockDisplayStarted = false;
uint32_t clockDisplayedSinceMs = 0;


// Give the startup clock screen three seconds before evaluating GPIO1 audio.
const uint32_t STARTUP_AUDIO_DELAY_MS =
  3000;


bool startupAudioDelayActive = false;


uint32_t lowSignalStartMs =
  0;


const float CLOCK_EXIT_MIN_HEIGHT = 3.0f;
// A normal hop takes 12.8 ms. Reject stalls beyond about three hops.
const uint32_t CLOCK_EXIT_MAX_GAP_MS = 40;
uint32_t audioReturnStartMs = 0;
uint32_t lastAudioFrameMs = 0;
uint32_t confirmedSamples = 0;


int lastClockMinute =
  -1;


// ============================================================
// MATRIX
// ============================================================

#define PANEL_RES_X 64
#define PANEL_RES_Y 32
#define PANEL_CHAIN 1

// Values are ESP32 GPIO numbers; comments identify the J2 HUB75 pins.
#define R1_PIN   6  // J2 pin 1
#define G1_PIN   7  // J2 pin 2
#define B1_PIN   5  // J2 pin 3

#define R2_PIN   4  // J2 pin 5
#define G2_PIN   15 // J2 pin 6
#define B2_PIN   12 // J2 pin 7

#define A_PIN    11 // J2 pin 9
#define B_PIN    16 // J2 pin 10
#define C_PIN    21 // J2 pin 11
#define D_PIN    17 // J2 pin 12
#define E_PIN   -1

#define CLK_PIN  9  // J2 pin 13
#define LAT_PIN  18 // J2 pin 14
#define OE_PIN   8  // J2 pin 15: matrix OE, controlled by DMA
// Connector pins 4, 8 and 16 are GND.

// Separate active-low SN74HCT245N /OE, pulled up to 3.3 V with 10 kohm.
constexpr gpio_num_t BUFFER_OE_PIN = GPIO_NUM_13;

#define AUDIO_PIN 1

MatrixPanel_I2S_DMA *display =
  nullptr;


// ============================================================
// MAIN FFT
//
// 1024 @ 40 kHz
//
// resolution = 39.0625 Hz/bin
// hop        = 512 samples = 12.8 ms
// ============================================================

#define HIGH_FFT_SIZE 1024
#define HIGH_HOP_SIZE 512

#define HIGH_SAMPLE_RATE 40000.0f

float highWindow[HIGH_FFT_SIZE];

float highReal[HIGH_FFT_SIZE];

float highImag[HIGH_FFT_SIZE];


ArduinoFFT<float> highFFT(
  highReal,
  highImag,
  HIGH_FFT_SIZE,
  HIGH_SAMPLE_RATE,
  true // Cache window coefficients instead of recomputing cosines each frame.
);


// ============================================================
// LOW FFT
//
// 40 kHz / 10 = 4 kHz
//
// 512 @ 4 kHz (128 ms window)
//
// resolution = 7.8125 Hz/bin; blend detected peaks between bass columns
// ============================================================

#define LOW_DECIMATION 10

#define LOW_SAMPLE_RATE \
  (HIGH_SAMPLE_RATE / LOW_DECIMATION)

#define LOW_FFT_SIZE 512


float lowRing[LOW_FFT_SIZE];

float lowReal[LOW_FFT_SIZE];

float lowImag[LOW_FFT_SIZE];


ArduinoFFT<float> lowFFT(
  lowReal,
  lowImag,
  LOW_FFT_SIZE,
  LOW_SAMPLE_RATE,
  true // Reuse window coefficients on subsequent frames.
);


uint16_t lowWriteIndex =
  0;


uint16_t lowSampleCount =
  0;


// ============================================================
// DECIMATION FIR
// ============================================================

#define FIR_TAPS 127


const float FIR_CUTOFF_HZ =
  1500.0f;


float firCoeff[FIR_TAPS];

float firHistory[FIR_TAPS];


int firWriteIndex =
  0;


int decimationCounter =
  0;


const float PI_F =
  3.14159265358979323846f;


// ============================================================
// INPUT HIGH-PASS FILTER
// ============================================================

// Fourth-order Butterworth high-pass filter. Its cutoff is -3 dB at 30 Hz
// and frequencies below that point are attenuated at 24 dB per octave.
const float INPUT_HIGH_PASS_CUTOFF_HZ =
  30.0f;


#define INPUT_HIGH_PASS_STAGES 2


const float inputHighPassQ[INPUT_HIGH_PASS_STAGES] =
{
  0.5411961f,
  1.3065630f
};


struct HighPassBiquad
{
  float b0;
  float b1;
  float b2;
  float a1;
  float a2;
  float x1;
  float x2;
  float y1;
  float y2;
};


HighPassBiquad inputHighPass[INPUT_HIGH_PASS_STAGES];


// ============================================================
// ADC DMA
// ============================================================

adc_continuous_handle_t adcHandle =
  nullptr;


adc_unit_t adcUnit;

adc_channel_t adcChannel;


const uint8_t MATRIX_BRIGHTNESS_DARK =
  20;


const uint8_t MATRIX_BRIGHTNESS_LIGHT =
  255;


uint8_t matrixBrightness =
  MATRIX_BRIGHTNESS_LIGHT;

// Use 20% brightness during setup when dimming is enabled.
const uint8_t WIFI_CONNECTION_BRIGHTNESS = ENABLE_DISPLAY_DIMMING ? 51 : MATRIX_BRIGHTNESS_LIGHT;
bool wifiConnectionBrightnessActive = false;


#define ADC_FRAME_BYTES \
  (HIGH_HOP_SIZE * SOC_ADC_DIGI_RESULT_BYTES)


uint8_t adcRawBuffer[ADC_FRAME_BYTES]
  __attribute__((aligned(4)));


float newRawHop[HIGH_HOP_SIZE];


// ============================================================
// SPECTRUM
// ============================================================

#define NUM_BANDS 64
#define LOW_BANDS 32


// ============================================================
// FREQUENCY MAPPING
//
// column 0             column 32             column 63
//
// 40 Hz                  1 kHz                 16 kHz
// ============================================================

const float MIN_FREQ =
  40.0f;


const float CENTER_FREQ =
  1000.0f;


const float MAX_FREQ =
  16000.0f;


// ============================================================
// ADC REFERENCE
// ============================================================

const float ADC_REFERENCE_AMPLITUDE =
  2048.0f;


// ============================================================
// DISPLAY RANGE
// ============================================================

const float DB_MIN =
  -55.0f;


// Reference level before vertical scaling, without changing audio processing.
const float DB_MAX =
  -30.0f;


// Scale before clamping so strong frequencies can still fill all 32 rows.
const float DISPLAY_HEIGHT_SCALE =
  0.75f;


// ============================================================
// STATIC HIGH-FREQUENCY VISUAL BOOST
// ============================================================

const float HIGH_FREQ_BOOST_DB =
  0.0f;


float bandBoostDb[NUM_BANDS];


// ============================================================
// LOW FFT CALIBRATION
// ============================================================

const float LOW_BRANCH_GAIN_DB =
  0.0f;


// ============================================================
// FAST BASS ATTACK ASSIST
// ============================================================

const float FAST_ATTACK_ASSIST =
  0.0f;


// ============================================================
// COMPRESSOR STATE
// ============================================================

float frameRmsDb =
  -120.0f;


float programLevelDb =
  -120.0f;


float globalGainDb =
  0.0f;


float desiredGlobalGainDb =
  0.0f;


bool programLevelInitialized =
  false;


uint32_t lastDynamicsTimeMs =
  0;


// ============================================================
// BAND DATA
// ============================================================

float bandTargetFrequency[NUM_BANDS];


float lowBandEdges[LOW_BANDS + 1];

// Frequency hysteresis only: no extra audio window or frame confirmation.
const float LOW_PEAK_HYSTERESIS = 0.15f; // Fraction of the assigned band's width.
const float LOW_PEAK_RELATIVE_FLOOR = 0.025f; // -32 dB; reject Hamming sidelobes.
int16_t previousLowPeakBand[LOW_FFT_SIZE / 2];
float previousLowPeakPosition[LOW_FFT_SIZE / 2];
bool lowPeakTrackingReady = false;
float lowPeakMagnitude[LOW_BANDS];


uint16_t fastAssistBin[LOW_BANDS];


bool fastAssistEnabled[LOW_BANDS];


uint16_t highBandStart[NUM_BANDS];


uint16_t highBandEnd[NUM_BANDS];


float rawBandDb[NUM_BANDS];


float fastBassDb[LOW_BANDS];


// ============================================================
// COLORS
// ============================================================

uint8_t bandR[NUM_BANDS];

uint8_t bandG[NUM_BANDS];

uint8_t bandB[NUM_BANDS];


// ============================================================
// DISPLAY LEVELS
// ============================================================

float bandLevel[NUM_BANDS];

float peakLevel[NUM_BANDS];


// ============================================================
// DISPLAY STATE
// ============================================================

int oldHeight[NUM_BANDS];

int oldPeakY[NUM_BANDS];


// ============================================================
// WIFI CONNECTION
// ============================================================

// FACTORY RESET BUTTON BEGIN
enum BootResetEvent { BOOT_RESET_NONE, BOOT_RESET_TRIGGER, BOOT_RESET_RELEASE };
struct BootResetButton
{
  bool tracking = false;
  bool triggered = false;
  bool releasing = false;
  uint32_t pressedSince = 0;
  uint32_t releasedSince = 0;

  constexpr BootResetEvent update(bool pressed, uint32_t now)
  {
    if (triggered)
    {
      if (pressed) releasing = false;
      else if (!releasing) { releasing = true; releasedSince = now; }
      else if ((uint32_t)(now - releasedSince) >= BOOT_RESET_RELEASE_MS)
      {
        *this = BootResetButton{};
        return BOOT_RESET_RELEASE;
      }
      return BOOT_RESET_NONE;
    }
    if (!pressed) { tracking = false; return BOOT_RESET_NONE; }
    if (!tracking) { tracking = true; pressedSince = now; }
    if ((uint32_t)(now - pressedSince) >= BOOT_RESET_HOLD_MS)
    {
      triggered = true;
      return BOOT_RESET_TRIGGER;
    }
    return BOOT_RESET_NONE;
  }
};
// FACTORY RESET BUTTON END

// Serialize flash access with the reset task. After reset is requested,
// writers check the flag while holding this lock, so a late HTTP/weather
// response cannot restore settings after the namespace has been cleared.
class PreferencesGuard
{
  bool locked;
public:
  PreferencesGuard() : locked(preferencesMutex
    && xSemaphoreTake(preferencesMutex, portMAX_DELAY) == pdTRUE) {}
  ~PreferencesGuard() { if (locked) xSemaphoreGive(preferencesMutex); }
  bool acquired() const { return locked; }
};

bool eraseAllPreferences()
{
  PreferencesGuard guard;
  if (!guard.acquired()) return false;
  Preferences settings;
  if (!settings.begin("spectrum", false)) return false;
  // Clear the entire app namespace, including any future settings keys.
  // Do not erase the NVS partition containing radio calibration/system data.
  const bool erased = settings.clear();
  settings.end();
  return erased;
}

void bootResetTask(void *)
{
  BootResetButton button;
  bool erased = false;
  while (true)
  {
    const BootResetEvent event = button.update(digitalRead(BOOT_BUTTON_PIN) == LOW, millis());
    if (event == BOOT_RESET_TRIGGER)
    {
      factoryResetState.store(RESET_ERASING);
      preferencesResetRequested.store(true);
      erased = eraseAllPreferences();
      factoryResetState.store(erased ? RESET_RELEASE_BOOT : RESET_FAILED);
      Serial.println(erased ? "All saved settings erased. Release BOOT to restart into setup."
                            : "Could not erase settings. Release BOOT and hold again to retry.");
    }
    else if (event == BOOT_RESET_RELEASE)
    {
      // GPIO0 must be released before restart to avoid download mode.
      if (erased) ESP.restart();
      factoryResetState.store(RESET_IDLE);
      preferencesResetRequested.store(false);
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void drawFactoryResetStatus(int state)
{
  display->clearScreen();
  wifiConnectionBrightnessActive = true;
  matrixBrightness = WIFI_CONNECTION_BRIGHTNESS;
  display->setBrightness8(matrixBrightness);
  display->setFont(nullptr);
  display->setTextSize(1);
  display->setTextWrap(false);
  display->setTextColor(display->color565(255, 255, 255));
  const char *lines[] = {state == RESET_ERASING ? "Erasing..."
    : state == RESET_FAILED ? "Reset fail" : "Erased!", "Release", "BOOT"};
  for (int row = 0; row < 3; ++row)
  {
    display->setCursor((PANEL_RES_X - strlen(lines[row]) * 6) / 2, 4 + row * 8);
    display->print(lines[row]);
  }
}

// Only setup()/loop() draw. Service a hold during startup's connection/NTP
// waits too, instead of making the button wait for internet setup to finish.
void waitForFactoryResetIfRequested()
{
  int shownState = -1;
  while (preferencesResetRequested.load())
  {
    const int state = factoryResetState.load();
    if (state != shownState) { drawFactoryResetStatus(state); shownState = state; }
    delay(20);
  }
}

// WIFI SETTINGS BEGIN
struct StoredWiFiSettings
{
  uint32_t version;
  char ssid[33];
  char password[65];
};

bool validWiFiSettings(const String &ssid, const String &password)
{
  if (ssid.length() == 0 || ssid.length() > 32
      || strlen(ssid.c_str()) != ssid.length()
      || strlen(password.c_str()) != password.length()) return false;
  if (password.length() == 0) return true; // Open networks.
  if (password.length() < 8 || password.length() > 64) return false;
  for (size_t i = 0; i < password.length(); ++i)
  {
    const unsigned char c = password[i];
    if (password.length() == 64)
    {
      if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f')
          || (c >= 'A' && c <= 'F'))) return false;
    }
    else if (c < 32 || c > 126) return false;
  }
  return true;
}

bool loadWiFiSettings()
{
  PreferencesGuard guard;
  if (!guard.acquired() || preferencesResetRequested.load()) return false;
  Preferences settings;
  if (!settings.begin("spectrum", true)) return false;
  StoredWiFiSettings record = {};
  const bool loaded = settings.getBytesLength("wifi") == sizeof(record)
    && settings.getBytes("wifi", &record, sizeof(record)) == sizeof(record);
  settings.end();
  if (!loaded || record.version != 1 || record.ssid[32] != '\0'
      || record.password[64] != '\0'
      || !validWiFiSettings(String(record.ssid), String(record.password))) return false;
  wifiSsid = record.ssid;
  wifiPassword = record.password;
  return true;
}

bool saveWiFiSettings()
{
  PreferencesGuard guard;
  if (!guard.acquired() || preferencesResetRequested.load()) return false;
  StoredWiFiSettings record = {};
  record.version = 1;
  wifiSsid.toCharArray(record.ssid, sizeof(record.ssid));
  wifiPassword.toCharArray(record.password, sizeof(record.password));
  Preferences settings;
  if (!settings.begin("spectrum", false)) return false;
  // One NVS blob avoids mixing an old SSID with a newly written password.
  const bool saved = settings.putBytes("wifi", &record, sizeof(record)) == sizeof(record);
  settings.end();
  return saved;
}
// WIFI SETTINGS END

// WEATHER LOCATION SETTINGS BEGIN
bool validWeatherLocation(const WeatherLocation &location)
{
  return location.version == 1 && isfinite(location.latitude)
    && isfinite(location.longitude) && fabs(location.latitude) <= 90
    && fabs(location.longitude) <= 180 && location.utcOffsetSeconds >= -14 * 3600
    && location.utcOffsetSeconds <= 14 * 3600
    && location.countryCode[0] >= 'A' && location.countryCode[0] <= 'Z'
    && location.countryCode[1] >= 'A' && location.countryCode[1] <= 'Z'
    && location.countryCode[2] == '\0' && location.city[0]
    && location.city[sizeof(location.city) - 1] == '\0'
    && location.region[sizeof(location.region) - 1] == '\0'
    && location.timezone[0] && location.timezone[sizeof(location.timezone) - 1] == '\0';
}

bool readWeatherLocation(WeatherLocation &location)
{
  portENTER_CRITICAL(&locationMux);
  const bool valid = locationConfigured.load();
  location = weatherLocation;
  portEXIT_CRITICAL(&locationMux);
  return valid;
}

void applyLocationTimezone(int32_t offset)
{
  const unsigned seconds = (unsigned)abs(offset);
  // POSIX TZ signs are reversed relative to UTC offsets; include minutes
  // and seconds for zones which are not a whole number of hours from UTC.
  snprintf(activeTimezone, sizeof(activeTimezone), "UTC%c%02u:%02u:%02u",
           offset >= 0 ? '-' : '+', seconds / 3600, seconds / 60 % 60, seconds % 60);
  setenv("TZ", activeTimezone, 1);
  tzset();
}

void publishWeatherLocation(const WeatherLocation &location)
{
  portENTER_CRITICAL(&locationMux);
  weatherLocation = location;
  locationConfigured.store(true);
  portEXIT_CRITICAL(&locationMux);
  applyLocationTimezone(location.utcOffsetSeconds);
}

bool saveWeatherLocation(const WeatherLocation &location)
{
  PreferencesGuard guard;
  if (!guard.acquired() || preferencesResetRequested.load()) return false;
  if (!validWeatherLocation(location)) return false;
  Preferences settings;
  if (!settings.begin("spectrum", false)) return false;
  const bool saved = settings.putBytes("location", &location, sizeof(location)) == sizeof(location);
  settings.end();
  return saved;
}

bool loadWeatherLocation()
{
  PreferencesGuard guard;
  if (!guard.acquired() || preferencesResetRequested.load()) return false;
  Preferences settings;
  if (!settings.begin("spectrum", true)) return false;
  WeatherLocation location = {};
  const bool loaded = settings.getBytesLength("location") == sizeof(location)
    && settings.getBytes("location", &location, sizeof(location)) == sizeof(location);
  settings.end();
  if (!loaded || !validWeatherLocation(location)) return false;
  publishWeatherLocation(location);
  return true;
}

String locationUrlEncode(const String &value)
{
  const char *hex = "0123456789ABCDEF";
  String encoded;
  encoded.reserve(value.length() * 3);
  for (size_t i = 0; i < value.length(); ++i)
  {
    const unsigned char c = value[i];
    if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z')
        || (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '.' || c == '~') encoded += (char)c;
    else { encoded += '%'; encoded += hex[c >> 4]; encoded += hex[c & 15]; }
  }
  return encoded;
}

String weatherUrlForLocation(const WeatherLocation &location)
{
  return String("https://api.open-meteo.com/v1/forecast?latitude=")
    + String(location.latitude, 6) + "&longitude=" + String(location.longitude, 6)
    + "&current=temperature_2m&daily=temperature_2m_max&hourly=weather_code,is_day"
      "&forecast_days=2&temperature_unit=celsius&timezone=" + locationUrlEncode(location.timezone);
}

bool fetchLocationJson(const String &url, cJSON *&result)
{
  result = nullptr;
  if (WiFi.status() != WL_CONNECTED) return false;
  WiFiClientSecure client;
  client.setInsecure(); // Same HTTPS policy as existing weather requests.
  HTTPClient https;
  https.setTimeout(5000);
  https.setConnectTimeout(5000);
  if (!https.begin(client, url)) return false;
  if (https.GET() != HTTP_CODE_OK || https.getSize() > 32768)
  {
    https.end();
    return false;
  }
  const String payload = https.getString();
  https.end();
  if (payload.length() > 32768) return false;
  result = cJSON_Parse(payload.c_str());
  if (!result) return false;
  if (!cJSON_IsObject(result) || cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(result, "error")))
  {
    cJSON_Delete(result);
    result = nullptr;
    return false;
  }
  return true;
}

bool locationJsonString(const cJSON *object, const char *key, char *out, size_t capacity)
{
  const cJSON *item = cJSON_GetObjectItemCaseSensitive(object, key);
  if (!cJSON_IsString(item) || !item->valuestring || strlen(item->valuestring) >= capacity) return false;
  strlcpy(out, item->valuestring, capacity);
  return true;
}

bool searchWeatherLocations(const String &country, const String &city)
{
  locationChoiceCount = 0;
  cJSON *root;
  if (!fetchLocationJson(String("https://geocoding-api.open-meteo.com/v1/search?count=8&language=en&format=json&countryCode=")
      + country + "&name=" + locationUrlEncode(city), root)) return false;
  const cJSON *results = cJSON_GetObjectItemCaseSensitive(root, "results");
  const cJSON *item;
  cJSON_ArrayForEach(item, results)
  {
    if (locationChoiceCount >= 8) break;
    WeatherLocation location = {};
    location.version = 1;
    const cJSON *latitude = cJSON_GetObjectItemCaseSensitive(item, "latitude");
    const cJSON *longitude = cJSON_GetObjectItemCaseSensitive(item, "longitude");
    if (!cJSON_IsNumber(latitude) || !cJSON_IsNumber(longitude)
        || !locationJsonString(item, "country_code", location.countryCode, sizeof(location.countryCode))
        || country != location.countryCode
        || !locationJsonString(item, "name", location.city, sizeof(location.city))
        || !locationJsonString(item, "timezone", location.timezone, sizeof(location.timezone))) continue;
    locationJsonString(item, "admin1", location.region, sizeof(location.region));
    location.latitude = latitude->valuedouble;
    location.longitude = longitude->valuedouble;
    if (validWeatherLocation(location)) locationChoices[locationChoiceCount++] = location;
  }
  cJSON_Delete(root);
  return true;
}

bool resolveLocationOffset(WeatherLocation &location)
{
  cJSON *root;
  const String url = String("https://api.open-meteo.com/v1/forecast?latitude=")
    + String(location.latitude, 6) + "&longitude=" + String(location.longitude, 6)
    + "&current=temperature_2m&timezone=" + locationUrlEncode(location.timezone);
  if (!fetchLocationJson(url, root)) return false;
  const cJSON *offset = cJSON_GetObjectItemCaseSensitive(root, "utc_offset_seconds");
  const bool valid = cJSON_IsNumber(offset) && isfinite(offset->valuedouble)
    && fabs(offset->valuedouble) <= 14 * 3600 && offset->valuedouble == offset->valueint;
  if (valid) location.utcOffsetSeconds = offset->valueint;
  cJSON_Delete(root);
  return valid;
}

bool locationPortalRequest()
{
  if (wifiSetupServer.arg("token") != wifiSetupToken)
  {
    wifiSetupServer.send(403, "text/plain", "Please reopen the setup page.");
    return false;
  }
  if (WiFi.status() != WL_CONNECTED || wifiSetupState.load() == WIFI_SETUP_TESTING
      || wifiSetupState.load() == WIFI_SETUP_SAVED)
  {
    wifiSetupServer.send(409, "text/plain", "Connect to Wi-Fi first, then select your location.");
    return false;
  }
  return true;
}
// WEATHER LOCATION SETTINGS END

void drawWiFiPortal()
{
  display->clearScreen();
  wifiConnectionBrightnessActive = true;
  matrixBrightness = WIFI_CONNECTION_BRIGHTNESS;
  display->setBrightness8(matrixBrightness);
  display->setFont(nullptr);
  display->setTextSize(1);
  display->setTextWrap(false);
  display->setTextColor(display->color565(255, 255, 255));
  const int state = wifiSetupState.load();
  const char *title = state == WIFI_SETUP_TESTING ? "Testing..."
    : state == WIFI_SETUP_SAVED ? "Saved!" : state == WIFI_SETUP_LOCATION ? "Set city" : "Set Wi-Fi";
  const char *lines[] = {title, wifiSetupName, wifiSetupKey};
  for (int row = 0; row < 3; ++row)
  {
    display->setCursor((PANEL_RES_X - strlen(lines[row]) * 6) / 2, row * 8);
    display->print(lines[row]);
  }
  // Five-pixel advance fits the complete address on the 64-pixel panel.
  const char *address = "192.168.4.1";
  for (int i = 0; address[i]; ++i)
  {
    display->setCursor(4 + i * 5, 24);
    display->write(address[i]);
  }
}

const char WIFI_SETUP_PAGE[] PROGMEM = R"portal(<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Spectrum setup</title><style>
body{font:17px system-ui,sans-serif;background:#101b28;color:#edf4fa;margin:0;padding:24px}
main{max-width:470px;margin:4vh auto}h1{font-size:30px}h2{font-size:22px;margin-top:30px}p{line-height:1.5;color:#bacbdb}
label{display:block;margin-top:18px}input,select,button{box-sizing:border-box;width:100%;font:inherit;border-radius:8px;padding:12px;margin-top:8px}
input,select{background:#1b2b3c;color:white;border:1px solid #58738b}button{background:#64dfc3;color:#09221d;border:0;font-weight:700;margin-top:20px}
button:disabled,fieldset:disabled{opacity:.5}fieldset{border:0;padding:0;margin:0}small,summary{color:#bacbdb}#status{min-height:3em}.secondary{background:#294357;color:white}
</style></head><body><main><h1>Set up your spectrum</h1>
<p>Connect to Wi-Fi, then choose the country and city for weather, local time and day/night brightness.</p>
<details id="network" open><summary>Wi-Fi network</summary><form id="setup">
<label for="ssid">2.4 GHz network name</label><input id="ssid" name="ssid" autocomplete="off" required maxlength="32" autocapitalize="none" spellcheck="false">
<label for="password">Wi-Fi password</label><input id="password" name="password" type="password" maxlength="64" autocomplete="new-password">
<small>Leave the password empty for an open network.</small><button id="connect">Test and save Wi-Fi</button></form></details>
<h2>Weather location</h2><p id="saved-location"></p><fieldset id="location-fields" disabled><form id="search">
<label for="country">Country</label><select id="country" required><option value="">Select a country</option></select>
<label for="city">City or town</label><input id="city" required maxlength="95" autocomplete="off" placeholder="Enter a city name">
<button id="find">Find cities</button></form><div id="results" hidden>
<label for="matches">Choose your city</label><select id="matches"></select><button id="save-location">Save location and finish</button></div>
<button id="keep-location" class="secondary" hidden>Keep saved location and finish</button></fieldset>
<p id="status" role="status" aria-live="polite"></p><small>Location search uses Open-Meteo and GeoNames.</small>
<script>
const token='{{TOKEN}}',countryData=[["AF","Afghanistan"],["AX","\u00c5land Islands"],["AL","Albania"],["DZ","Algeria"],["AS","American Samoa"],["AD","Andorra"],["AO","Angola"],["AI","Anguilla"],["AG","Antigua & Barbuda"],["AR","Argentina"],["AM","Armenia"],["AW","Aruba"],["AU","Australia"],["AT","Austria"],["AZ","Azerbaijan"],["BS","Bahamas"],["BH","Bahrain"],["BD","Bangladesh"],["BB","Barbados"],["BY","Belarus"],["BE","Belgium"],["BZ","Belize"],["BJ","Benin"],["BM","Bermuda"],["BT","Bhutan"],["BO","Bolivia"],["BQ","Bonaire, Sint Eustatius and Saba"],["BA","Bosnia & Herzegovina"],["BW","Botswana"],["BR","Brazil"],["IO","British Indian Ocean Territory"],["VG","British Virgin Islands"],["BN","Brunei"],["BG","Bulgaria"],["BF","Burkina Faso"],["BI","Burundi"],["CV","Cabo Verde"],["KH","Cambodia"],["CM","Cameroon"],["CA","Canada"],["KY","Cayman Islands"],["CF","Central African Republic"],["TD","Chad"],["CL","Chile"],["CN","China"],["CX","Christmas Island"],["CC","Cocos (Keeling) Islands"],["CO","Colombia"],["KM","Comoros"],["CG","Congo"],["CD","Congo (DRC)"],["CK","Cook Islands"],["CR","Costa Rica"],["CI","C\u00f4te d\u2019Ivoire"],["HR","Croatia"],["CU","Cuba"],["CW","Cura\u00e7ao"],["CY","Cyprus"],["CZ","Czechia"],["DK","Denmark"],["DJ","Djibouti"],["DM","Dominica"],["DO","Dominican Republic"],["EC","Ecuador"],["EG","Egypt"],["SV","El Salvador"],["GQ","Equatorial Guinea"],["ER","Eritrea"],["EE","Estonia"],["SZ","Eswatini"],["ET","Ethiopia"],["FK","Falkland Islands"],["FO","Faroe Islands"],["FJ","Fiji"],["FI","Finland"],["FR","France"],["GF","French Guiana"],["PF","French Polynesia"],["GA","Gabon"],["GM","Gambia"],["GE","Georgia"],["DE","Germany"],["GH","Ghana"],["GI","Gibraltar"],["GR","Greece"],["GL","Greenland"],["GD","Grenada"],["GP","Guadeloupe"],["GU","Guam"],["GT","Guatemala"],["GG","Guernsey"],["GN","Guinea"],["GW","Guinea-Bissau"],["GY","Guyana"],["HT","Haiti"],["HN","Honduras"],["HK","Hong Kong SAR"],["HU","Hungary"],["IS","Iceland"],["IN","India"],["ID","Indonesia"],["IR","Iran"],["IQ","Iraq"],["IE","Ireland"],["IM","Isle of Man"],["IL","Israel"],["IT","Italy"],["JM","Jamaica"],["JP","Japan"],["JE","Jersey"],["JO","Jordan"],["KZ","Kazakhstan"],["KE","Kenya"],["KI","Kiribati"],["KR","Korea"],["XK","Kosovo"],["KW","Kuwait"],["KG","Kyrgyzstan"],["LA","Laos"],["LV","Latvia"],["LB","Lebanon"],["LS","Lesotho"],["LR","Liberia"],["LY","Libya"],["LI","Liechtenstein"],["LT","Lithuania"],["LU","Luxembourg"],["MO","Macao SAR"],["MG","Madagascar"],["MW","Malawi"],["MY","Malaysia"],["MV","Maldives"],["ML","Mali"],["MT","Malta"],["MH","Marshall Islands"],["MQ","Martinique"],["MR","Mauritania"],["MU","Mauritius"],["YT","Mayotte"],["MX","Mexico"],["FM","Micronesia"],["MD","Moldova"],["MC","Monaco"],["MN","Mongolia"],["ME","Montenegro"],["MS","Montserrat"],["MA","Morocco"],["MZ","Mozambique"],["MM","Myanmar"],["NA","Namibia"],["NR","Nauru"],["NP","Nepal"],["NL","Netherlands"],["NC","New Caledonia"],["NZ","New Zealand"],["NI","Nicaragua"],["NE","Niger"],["NG","Nigeria"],["NU","Niue"],["NF","Norfolk Island"],["KP","North Korea"],["MK","North Macedonia"],["MP","Northern Mariana Islands"],["NO","Norway"],["OM","Oman"],["PK","Pakistan"],["PW","Palau"],["PS","Palestinian Authority"],["PA","Panama"],["PG","Papua New Guinea"],["PY","Paraguay"],["PE","Peru"],["PH","Philippines"],["PN","Pitcairn Islands"],["PL","Poland"],["PT","Portugal"],["PR","Puerto Rico"],["QA","Qatar"],["RE","R\u00e9union"],["RO","Romania"],["RU","Russia"],["RW","Rwanda"],["WS","Samoa"],["SM","San Marino"],["ST","S\u00e3o Tom\u00e9 & Pr\u00edncipe"],["SA","Saudi Arabia"],["SN","Senegal"],["RS","Serbia"],["SC","Seychelles"],["SL","Sierra Leone"],["SG","Singapore"],["SX","Sint Maarten"],["SK","Slovakia"],["SI","Slovenia"],["SB","Solomon Islands"],["SO","Somalia"],["ZA","South Africa"],["SS","South Sudan"],["ES","Spain"],["LK","Sri Lanka"],["SH","St Helena, Ascension, Tristan da Cunha"],["BL","St. Barth\u00e9lemy"],["KN","St. Kitts & Nevis"],["LC","St. Lucia"],["MF","St. Martin"],["PM","St. Pierre & Miquelon"],["VC","St. Vincent & Grenadines"],["SD","Sudan"],["SR","Suriname"],["SJ","Svalbard & Jan Mayen"],["SE","Sweden"],["CH","Switzerland"],["SY","Syria"],["TW","Taiwan"],["TJ","Tajikistan"],["TZ","Tanzania"],["TH","Thailand"],["TL","Timor-Leste"],["TG","Togo"],["TK","Tokelau"],["TO","Tonga"],["TT","Trinidad & Tobago"],["TN","Tunisia"],["TR","T\u00fcrkiye"],["TM","Turkmenistan"],["TC","Turks & Caicos Islands"],["TV","Tuvalu"],["UM","U.S. Outlying Islands"],["VI","U.S. Virgin Islands"],["UG","Uganda"],["UA","Ukraine"],["AE","United Arab Emirates"],["GB","United Kingdom"],["US","United States"],["UY","Uruguay"],["UZ","Uzbekistan"],["VU","Vanuatu"],["VA","Vatican City"],["VE","Venezuela"],["VN","Vietnam"],["WF","Wallis & Futuna"],["YE","Yemen"],["ZM","Zambia"],["ZW","Zimbabwe"]];
const el=id=>document.getElementById(id),statusText=el('status');
for(const [code,name] of countryData)el('country').add(new Option(name,code));
const messages=['Connect to Wi-Fi to continue.','Testing the Wi-Fi connection. Please wait...',
'Could not connect. Check the network name and password, then try again.',
'Settings saved. Setup will close shortly. Reconnect your phone to your usual Wi-Fi.',
'Connected, but Wi-Fi settings could not be saved. Please try again.',
'Wi-Fi connected. Select your country and city, or keep the saved location.'];
let finished=false,localError=false,busy=false,initialized=false,lastConnected=false,generation=null;
function clearResults(){generation=null;el('results').hidden=true;el('matches').replaceChildren();}
el('country').addEventListener('change',clearResults);el('city').addEventListener('input',clearResults);
async function post(path,values){const r=await fetch(path,{method:'POST',body:new URLSearchParams({token,...values})});
if(!r.ok)throw new Error(await r.text());return r;}
function showError(e){localError=true;statusText.textContent=e.message||'Connection interrupted. Rejoin the setup hotspot and reopen this page.';}
async function poll(){if(finished)return;try{const r=await fetch('/status',{cache:'no-store'});const s=await r.json();
if(!localError&&!busy)statusText.textContent=messages[s.state]||messages[0];
el('connect').disabled=busy||s.state===1||s.state===3;
el('location-fields').disabled=busy||!s.connected||s.state===1||s.state===3;
el('keep-location').hidden=!s.hasLocation;
el('saved-location').textContent=s.hasLocation?'Saved location: '+s.city+' ('+s.country+')':'No location selected yet.';
if(!initialized){el('country').value=s.country||'';el('city').value=s.city||'';el('network').open=!s.connected;initialized=true;}
if(s.connected&&!lastConnected)el('network').open=false;lastConnected=s.connected;
if(s.state===3){finished=true;return;}}catch(e){}setTimeout(poll,1000);}
el('setup').addEventListener('submit',async e=>{e.preventDefault();localError=false;busy=true;el('connect').disabled=true;
statusText.textContent=messages[1];try{await post('/save',{ssid:el('ssid').value,password:el('password').value});}
catch(e){showError(e);}finally{el('password').value='';busy=false;}});
el('search').addEventListener('submit',async e=>{e.preventDefault();localError=false;busy=true;el('location-fields').disabled=true;
clearResults();statusText.textContent='Looking up cities...';try{const r=await post('/locations',{country:el('country').value,city:el('city').value});
const data=await r.json();generation=data.generation;for(const choice of data.results)el('matches').add(new Option(choice.label,String(choice.index)));
el('results').hidden=data.results.length===0;statusText.textContent=data.results.length?'Select the matching city, then save.':'No matching cities found. Try a nearby town or another spelling.';
localError=true;}catch(e){showError(e);}finally{busy=false;el('location-fields').disabled=false;}});
el('save-location').addEventListener('click',async()=>{if(generation===null)return;localError=false;busy=true;el('location-fields').disabled=true;
statusText.textContent='Confirming time zone and saving location...';try{await post('/location',{index:el('matches').value,generation:String(generation)});statusText.textContent=messages[3];}
catch(e){showError(e);}finally{busy=false;}});
el('keep-location').addEventListener('click',async()=>{localError=false;busy=true;el('location-fields').disabled=true;
try{await post('/finish',{});statusText.textContent=messages[3];}catch(e){showError(e);}finally{busy=false;}});
poll();</script></main></body></html>)portal";

void stopWiFiPortal()
{
  wifiSetupDns.stop();
  wifiSetupServer.stop();
  WiFi.softAPdisconnect(false);
  WiFi.mode(WIFI_STA);
  wifiPortalActive.store(false);
  pendingWiFiSsid = "";
  pendingWiFiPassword = "";
  previousWiFiSsid = "";
  previousWiFiPassword = "";
  wifiSetupCloseMs = 0;
  wifiPortalHoldOpen = false;
  locationChoiceCount = 0;
  Serial.println("Wi-Fi setup hotspot closed.");
}

bool startWiFiPortal()
{
  if (wifiPortalActive.load()) return true;
  snprintf(wifiSetupName, sizeof(wifiSetupName), "Spec-%04X", (unsigned)(ESP.getEfuseMac() & 0xFFFF));
  snprintf(wifiSetupKey, sizeof(wifiSetupKey), "%08X", (unsigned)esp_random());
  snprintf(wifiSetupToken, sizeof(wifiSetupToken), "%08X%08X", (unsigned)esp_random(), (unsigned)esp_random());
  WiFi.setAutoReconnect(false);
  if (!WiFi.mode(WIFI_AP_STA)
      || !WiFi.softAPConfig(WIFI_SETUP_IP, WIFI_SETUP_IP, IPAddress(255, 255, 255, 0))
      || !WiFi.softAP(wifiSetupName, wifiSetupKey))
  {
    Serial.println("Could not start Wi-Fi setup hotspot; will retry.");
    return false;
  }
  // Advertise the setup URL as well as answering wildcard DNS requests.
  WiFi.AP.enableDhcpCaptivePortal();
  static bool routesInstalled = false;
  if (!routesInstalled)
  {
    wifiSetupServer.on("/", HTTP_GET, []() {
      String page(FPSTR(WIFI_SETUP_PAGE));
      page.replace("{{TOKEN}}", wifiSetupToken);
      wifiSetupServer.sendHeader("Cache-Control", "no-store");
      wifiSetupServer.send(200, "text/html; charset=utf-8", page);
    });
    wifiSetupServer.on("/status", HTTP_GET, []() {
      wifiSetupServer.sendHeader("Cache-Control", "no-store");
      cJSON *status = cJSON_CreateObject();
      cJSON_AddNumberToObject(status, "state", wifiSetupState.load());
      cJSON_AddBoolToObject(status, "connected", WiFi.status() == WL_CONNECTED);
      WeatherLocation location;
      const bool valid = readWeatherLocation(location);
      cJSON_AddBoolToObject(status, "hasLocation", valid);
      cJSON_AddStringToObject(status, "country", valid ? location.countryCode : "");
      cJSON_AddStringToObject(status, "city", valid ? location.city : "");
      char *json = cJSON_PrintUnformatted(status);
      wifiSetupServer.send(200, "application/json", json ? json : "{}");
      cJSON_free(json);
      cJSON_Delete(status);
    });
    wifiSetupServer.on("/locations", HTTP_POST, []() {
      if (!locationPortalRequest()) return;
      const String country = wifiSetupServer.arg("country");
      String city = wifiSetupServer.arg("city");
      city.trim();
      locationChoiceCount = 0;
      ++locationSearchGeneration;
      if (country.length() != 2 || country[0] < 'A' || country[0] > 'Z'
          || country[1] < 'A' || country[1] > 'Z' || city.length() < 2 || city.length() > 95
          || strlen(city.c_str()) != city.length())
      {
        wifiSetupServer.send(400, "text/plain", "Select a country and enter at least two characters of the city name.");
        return;
      }
      if (!searchWeatherLocations(country, city))
      {
        wifiSetupServer.send(502, "text/plain", "City lookup is unavailable. Check that the selected Wi-Fi has internet access and try again.");
        return;
      }
      cJSON *response = cJSON_CreateObject();
      cJSON_AddNumberToObject(response, "generation", locationSearchGeneration);
      cJSON *choices = cJSON_AddArrayToObject(response, "results");
      for (size_t i = 0; i < locationChoiceCount; ++i)
      {
        cJSON *choice = cJSON_CreateObject();
        cJSON_AddNumberToObject(choice, "index", i);
        const String label = String(locationChoices[i].city)
          + (locationChoices[i].region[0] ? String(", ") + locationChoices[i].region : "")
          + " (" + locationChoices[i].countryCode + ")";
        cJSON_AddStringToObject(choice, "label", label.c_str());
        cJSON_AddItemToArray(choices, choice);
      }
      char *json = cJSON_PrintUnformatted(response);
      wifiSetupServer.sendHeader("Cache-Control", "no-store");
      wifiSetupServer.send(200, "application/json", json ? json : "{}");
      cJSON_free(json);
      cJSON_Delete(response);
    });
    wifiSetupServer.on("/location", HTTP_POST, []() {
      if (!locationPortalRequest()) return;
      const String indexText = wifiSetupServer.arg("index");
      char *end;
      const long index = strtol(indexText.c_str(), &end, 10);
      if (indexText.length() == 0 || *end != '\0' || index < 0
          || (size_t)index >= locationChoiceCount
          || wifiSetupServer.arg("generation") != String(locationSearchGeneration))
      {
        wifiSetupServer.send(400, "text/plain", "Search again and select a city from the results.");
        return;
      }
      WeatherLocation location = locationChoices[index];
      if (!resolveLocationOffset(location))
      {
        wifiSetupServer.send(502, "text/plain", "Could not confirm the city's time zone. Please try again.");
        return;
      }
      if (!saveWeatherLocation(location))
      {
        wifiSetupServer.send(500, "text/plain", "Could not save the location. Previous settings were retained.");
        return;
      }
      publishWeatherLocation(location);
      portENTER_CRITICAL(&weatherMux);
      weatherValid = false;
      outsideTemperatureC = NAN;
      ++weatherVersion;
      portEXIT_CRITICAL(&weatherMux);
      locationNeedsWeatherRefresh.store(true);
      wifiSetupState.store(WIFI_SETUP_SAVED);
      wifiSetupCloseMs = millis();
      wifiSetupServer.send(200, "text/plain", "Location saved. Setup will close shortly.");
    });
    wifiSetupServer.on("/finish", HTTP_POST, []() {
      if (!locationPortalRequest()) return;
      if (!locationConfigured.load())
      {
        wifiSetupServer.send(400, "text/plain", "Select a country and city first.");
        return;
      }
      wifiSetupState.store(WIFI_SETUP_SAVED);
      wifiSetupCloseMs = millis();
      wifiSetupServer.send(200, "text/plain", "Keeping the saved location. Setup will close shortly.");
    });
    wifiSetupServer.on("/save", HTTP_POST, []() {
      wifiSetupServer.sendHeader("Cache-Control", "no-store");
      if (wifiSetupServer.arg("token") != wifiSetupToken)
      {
        wifiSetupServer.send(403, "text/plain", "Please reopen the setup page.");
        return;
      }
      if (wifiSetupRequested || wifiSetupState.load() == WIFI_SETUP_TESTING
          || wifiSetupState.load() == WIFI_SETUP_SAVED)
      {
        wifiSetupServer.send(409, "text/plain", "A connection test is already in progress.");
        return;
      }
      const String ssid = wifiSetupServer.arg("ssid");
      const String password = wifiSetupServer.arg("password");
      if (!validWiFiSettings(ssid, password))
      {
        wifiSetupServer.send(400, "text/plain", "Use a network name of 1-32 bytes and a password of 8-63 printable characters (or leave it empty for an open network). A 64-digit hexadecimal key is also supported.");
        return;
      }
      pendingWiFiSsid = ssid;
      pendingWiFiPassword = password;
      wifiSetupRequested = true;
      wifiSetupServer.send(202, "text/plain", "Testing connection.");
    });
    wifiSetupServer.onNotFound([]() {
      wifiSetupServer.sendHeader("Cache-Control", "no-store");
      wifiSetupServer.sendHeader("Location", "http://192.168.4.1/");
      wifiSetupServer.send(302, "text/plain", "Open Wi-Fi setup.");
    });
    routesInstalled = true;
  }
  wifiSetupState.store(WIFI_SETUP_IDLE);
  wifiSetupRequested = false;
  wifiSetupCloseMs = 0;
  if (!wifiSetupDns.start(53, "*", WIFI_SETUP_IP))
    Serial.println("Setup DNS failed; open http://192.168.4.1 manually.");
  wifiSetupServer.begin();
  wifiPortalActive.store(true);
  Serial.print("Wi-Fi setup hotspot: ");
  Serial.println(wifiSetupName);
  Serial.println("Use the setup key shown on the matrix, then open http://192.168.4.1");
  return true;
}

void drawWiFiConnecting(bool retryWaiting)
{
  // Center the connection message on two lines; retry status uses three.
  display->clearScreen();
  wifiConnectionBrightnessActive = true;
  matrixBrightness = WIFI_CONNECTION_BRIGHTNESS;
  display->setBrightness8(matrixBrightness);
  display->setFont(nullptr);
  display->setTextSize(1);
  display->setTextWrap(false);
  display->setTextColor(display->color565(255, 255, 255));
  const char *lines[] = {retryWaiting ? "Wi-Fi" : "Connecting",
                         retryWaiting ? "retrying" : "to Wi-Fi",
                         retryWaiting ? "shortly..." : nullptr};
  const int lineCount = retryWaiting ? 3 : 2;
  const int top = (PANEL_RES_Y - lineCount * 8) / 2;
  for (int row = 0; row < lineCount; ++row)
  {
    const int width = strlen(lines[row]) * 6;
    display->setCursor((PANEL_RES_X - width) / 2, top + row * 8);
    display->print(lines[row]);
  }
}


bool startWiFiAttempt()
{
  // Configure once. begin()/reconnect() may rewrite configuration or overlap
  // an association that the driver still considers active.
  if (wifiSsid.length() == 0) return false;
  WiFi.setAutoReconnect(false);
  if (!wifiStationConfigured)
  {
    // Drop only the station when changing credentials, keeping setup clients
    // connected to the AP. This also cancels a previous pending association.
    const bool portal = wifiPortalActive.load();
    if (!WiFi.mode(portal ? WIFI_AP : WIFI_OFF)
        || !WiFi.mode(portal ? WIFI_AP_STA : WIFI_STA))
    {
      Serial.println("Could not initialize Wi-Fi station.");
      return false;
    }
    // Install configuration without starting a connection.
    if (WiFi.begin(wifiSsid.c_str(), wifiPassword.c_str(), 0, nullptr, false) == WL_CONNECT_FAILED)
    {
      Serial.println("Could not configure Wi-Fi station.");
      return false;
    }
    wifiStationConfigured = true;
  }

  // Cancel pending association even when status() is not WL_CONNECTED.
  esp_err_t error = esp_wifi_disconnect();
  if (error == ESP_OK) error = esp_wifi_connect();
  if (error != ESP_OK)
  {
    Serial.printf("Could not start Wi-Fi attempt: %s\n", esp_err_to_name(error));
    return false;
  }
  return true;
}

// Called only by the Wi-Fi/weather task, which owns all connection changes.
// Return true while a portal test or its success grace period is in progress.
bool serviceWiFiPortal()
{
  if (!wifiPortalActive.load()) return false;
  wifiSetupDns.processNextRequest();
  wifiSetupServer.handleClient();
  const uint32_t now = millis();
  if (wifiSetupRequested)
  {
    wifiSetupRequested = false;
    previousWiFiSsid = wifiSsid;
    previousWiFiPassword = wifiPassword;
    wifiSsid = pendingWiFiSsid;
    wifiPassword = pendingWiFiPassword;
    pendingWiFiSsid = "";
    pendingWiFiPassword = "";
    wifiStationConfigured = false;
    wifiSetupState.store(WIFI_SETUP_TESTING);
    wifiSetupAttemptMs = now;
    wifiConnectionAttemptActive.store(startWiFiAttempt());
  }
  if (wifiSetupState.load() == WIFI_SETUP_TESTING)
  {
    if (WiFi.status() == WL_CONNECTED)
    {
      wifiConnectionAttemptActive.store(false);
      if (saveWiFiSettings())
      {
        previousWiFiSsid = "";
        previousWiFiPassword = "";
        wifiSetupState.store(WIFI_SETUP_LOCATION);
        wifiPortalHoldOpen = true;
        Serial.println("Wi-Fi settings tested and saved.");
      }
      else
      {
        esp_wifi_disconnect();
        wifiSsid = previousWiFiSsid;
        wifiPassword = previousWiFiPassword;
        wifiStationConfigured = false;
        wifiSetupState.store(WIFI_SETUP_STORAGE_ERROR);
      }
    }
    else if (!wifiConnectionAttemptActive.load()
             || (uint32_t)(now - wifiSetupAttemptMs) >= WIFI_CONNECT_TIMEOUT_MS)
    {
      esp_wifi_disconnect();
      wifiConnectionAttemptActive.store(false);
      wifiSsid = previousWiFiSsid;
      wifiPassword = previousWiFiPassword;
      wifiStationConfigured = false;
      previousWiFiSsid = "";
      previousWiFiPassword = "";
      wifiSetupState.store(WIFI_SETUP_FAILED);
      Serial.println("Wi-Fi setup test failed; saved settings retained.");
    }
  }
  if (wifiSetupState.load() == WIFI_SETUP_SAVED)
  {
    if ((uint32_t)(now - wifiSetupCloseMs) >= 5000) stopWiFiPortal();
    return true;
  }
  // The saved network can also recover by itself while setup is open.
  if (WiFi.status() == WL_CONNECTED && wifiSetupState.load() != WIFI_SETUP_TESTING)
  {
    if (wifiPortalHoldOpen || !locationConfigured.load())
    {
      wifiSetupState.store(WIFI_SETUP_LOCATION);
      return true;
    }
    stopWiFiPortal();
    return false;
  }
  return wifiSetupState.load() == WIFI_SETUP_TESTING;
}

bool connectWiFi(
  uint32_t timeoutMs
)
{
  if (
    WiFi.status() ==
    WL_CONNECTED
  )
  {
    return true;
  }


  Serial.println();

  Serial.print(
    "Connecting to Wi-Fi "
  );

  Serial.println(
    wifiSsid
  );


  const uint8_t previousBrightness = matrixBrightness;
  wifiConnectionAttemptActive.store(true);
  drawWiFiConnecting(false);

  const bool attemptStarted = startWiFiAttempt();


  uint32_t start =
    millis();


  while (
    attemptStarted
    &&
    WiFi.status() !=
      WL_CONNECTED
    &&
    millis() - start <
      timeoutMs
  )
  {
    waitForFactoryResetIfRequested();
    delay(
      250
    );


    Serial.print(
      "."
    );
  }


  Serial.println();

  wifiConnectionAttemptActive.store(false);
  // Do not leave the connection message up during NTP/weather requests.
  display->clearScreen();
  wifiConnectionBrightnessActive = false;
  matrixBrightness = previousBrightness;
  display->setBrightness8(matrixBrightness);

  if (
    WiFi.status() ==
    WL_CONNECTED
  )
  {
    Serial.print(
      "Wi-Fi connected. IP: "
    );


    Serial.println(
      WiFi.localIP()
    );


    return true;
  }


  Serial.println(
    "Wi-Fi connection failed."
  );
  Serial.print("Wi-Fi status code: ");
  Serial.println((int)WiFi.status());
  // Stop the pending driver connection before the recovery task retries.
  esp_wifi_disconnect();


  return false;
}


// ============================================================
// NTP CLOCK SYNC
// ============================================================

bool syncInternetClock()
{
  configTzTime(
    activeTimezone,
    "pool.ntp.org",
    "time.google.com",
    "time.cloudflare.com"
  );


  Serial.println(
    "Synchronizing NTP clock..."
  );


  struct tm timeInfo;


  uint32_t start =
    millis();


  while (
    millis() - start <
    10000
  )
  {
    waitForFactoryResetIfRequested();
    if (
      getLocalTime(
        &timeInfo,
        500
      )
    )
    {
      internetTimeValid =
        true;


      char buffer[32];


      strftime(
        buffer,
        sizeof(buffer),
        "%Y-%m-%d %H:%M:%S",
        &timeInfo
      );


      Serial.print(
        "Time synchronized: "
      );


      Serial.println(
        buffer
      );


      return true;
    }


    delay(
      100
    );
  }


  Serial.println(
    "NTP synchronization failed."
  );


  internetTimeValid =
    false;


  return false;
}


// ============================================================
// GET LOCATION TEMPERATURE
// ============================================================

// Read a numeric scalar or an indexed value of a daily array within one object.
// Reject null/missing/malformed values instead of silently displaying zero.
bool readWeatherNumber(const String &object, const char *key, bool array,
                       float &value, size_t index = 0)
{
  String token = String("\"") + key + "\"";
  int position = object.indexOf(token);
  if (position < 0) return false;
  position = object.indexOf(':', position + token.length());
  if (position < 0) return false;
  const char *start = object.c_str() + position + 1;
  while (*start == ' ' || *start == '\n' || *start == '\r' || *start == '\t') ++start;
  if (array)
  {
    if (*start++ != '[') return false;
    while (*start == ' ' || *start == '\n' || *start == '\r' || *start == '\t') ++start;
    for (size_t i = 0; i < index; ++i)
    {
      char *end;
      const float skipped = strtof(start, &end);
      if (end == start || !isfinite(skipped)) return false;
      while (*end == ' ' || *end == '\n' || *end == '\r' || *end == '\t') ++end;
      if (*end != ',') return false;
      start = end + 1;
    }
  }
  char *end;
  value = strtof(start, &end);
  if (end == start || !isfinite(value)) return false;
  while (*end == ' ' || *end == '\n' || *end == '\r' || *end == '\t') ++end;
  return *end == ',' || *end == '}' || (array && *end == ']');
}

bool weatherObject(const String &payload, const char *key, String &object)
{
  int position = payload.indexOf(String("\"") + key + "\"");
  if (position < 0) return false;
  int begin = payload.indexOf('{', position);
  int end = payload.indexOf('}', begin);
  if (begin < 0 || end < 0) return false;
  object = payload.substring(begin, end + 1);
  return true;
}

// All weather parsing stays in the background task, away from audio sampling.
const char *skipWeatherWhitespace(const char *text)
{
  while (*text == ' ' || *text == '\n' || *text == '\r' || *text == '\t') ++text;
  return text;
}

// Forecast timestamps are plain ISO strings without JSON escape sequences.
bool readWeatherTime(const String &object, size_t index, char *value, size_t capacity)
{
  int position = object.indexOf("\"time\"");
  if (position < 0) return false;
  position = object.indexOf(':', position + 6);
  if (position < 0) return false;
  const char *cursor = skipWeatherWhitespace(object.c_str() + position + 1);
  if (*cursor != '[') return false;
  cursor = skipWeatherWhitespace(cursor + 1);
  for (size_t i = 0; ; ++i)
  {
    if (*cursor != '"') return false;
    const char *begin = cursor + 1;
    const char *end = strchr(begin, '"');
    if (!end) return false;
    cursor = skipWeatherWhitespace(end + 1);
    if (*cursor != ',' && *cursor != ']') return false;
    if (i == index)
    {
      const size_t length = end - begin;
      if (length + 1 != capacity || begin[4] != '-' || begin[7] != '-') return false;
      memcpy(value, begin, length);
      value[length] = '\0';
      return true;
    }
    if (*cursor != ',') return false;
    cursor = skipWeatherWhitespace(cursor + 1);
  }
}

bool readWeatherIntegerArray(const String &object, const char *key,
                             int *values, size_t capacity, size_t &count)
{
  count = 0;
  const String token = String("\"") + key + "\"";
  int position = object.indexOf(token);
  if (position < 0) return false;
  position = object.indexOf(':', position + token.length());
  if (position < 0) return false;
  const char *cursor = skipWeatherWhitespace(object.c_str() + position + 1);
  if (*cursor != '[') return false;
  cursor = skipWeatherWhitespace(cursor + 1);
  if (*cursor == ']') return false;
  while (true)
  {
    if (count >= capacity) return false;
    char *end;
    const long value = strtol(cursor, &end, 10);
    if (end == cursor || value < 0 || value > 99) return false;
    values[count++] = (int)value;
    cursor = skipWeatherWhitespace(end);
    if (*cursor == ']') return true;
    if (*cursor != ',') return false;
    cursor = skipWeatherWhitespace(cursor + 1);
  }
}

// Count the conditions we actually display, combining intensity variants.
// Clear/mainly clear both display SUNNY; rain intensities all display RAIN.
constexpr int weatherConditionGroup(int code)
{
  switch (code)
  {
    case 0: case 1: return 0;
    case 2: case 3: return code;
    case 45: case 48: return 45;
    case 51: case 53: case 55: return 51;
    case 56: case 57: return 56;
    case 61: case 63: case 65: return 61;
    case 66: case 67: return 66;
    case 71: case 73: case 75: case 77: case 85: case 86: return 71;
    case 80: case 81: case 82: return 80;
    case 95: case 97: return 95;
    case 96: case 99: return 96;
    default: return -1;
  }
}

constexpr bool predominantWeatherCode(const int *codes, const int *daylight,
                            size_t count, int &conditionCode)
{
  // A complete local day can contain 23, 24 or 25 hours around DST changes.
  if (count < 23 || count > 25) return false;
  uint8_t hours[100] = {};
  uint8_t daylightHours[100] = {};
  for (size_t i = 0; i < count; ++i)
  {
    const int group = weatherConditionGroup(codes[i]);
    if (group < 0 || (daylight[i] != 0 && daylight[i] != 1)) return false;
    ++hours[group];
    daylightHours[group] += daylight[i];
  }

  int best = -1;
  for (int group = 0; group < 100; ++group)
  {
    if (hours[group] == 0) continue;
    if (best < 0 || hours[group] > hours[best] ||
        (hours[group] == hours[best] && daylightHours[group] > daylightHours[best]))
      best = group;
  }
  // Equal totals prefer more daylight hours; a remaining tie uses the lower
  // representative code for a stable result, never the worst condition.
  conditionCode = best;
  return best >= 0;
}

bool readPredominantWeather(const String &hourly, DailyForecast *forecasts)
{
  int codes[50], daylight[50];
  size_t codeCount, daylightCount;
  if (!readWeatherIntegerArray(hourly, "weather_code", codes, 50, codeCount) ||
      !readWeatherIntegerArray(hourly, "is_day", daylight, 50, daylightCount) ||
      codeCount != daylightCount) return false;

  int dailyCodes[2][25], dailyDaylight[2][25];
  size_t dailyCount[2] = {};
  for (size_t hour = 0; hour < codeCount; ++hour)
  {
    char timestamp[17];
    if (!readWeatherTime(hourly, hour, timestamp, sizeof(timestamp)) ||
        timestamp[10] != 'T') return false;
    const int day = strncmp(timestamp, forecasts[0].date, 10) == 0 ? 0 :
                    strncmp(timestamp, forecasts[1].date, 10) == 0 ? 1 : -1;
    if (day < 0 || dailyCount[day] >= 25) return false;
    const size_t slot = dailyCount[day]++;
    dailyCodes[day][slot] = codes[hour];
    dailyDaylight[day][slot] = daylight[hour];
  }
  for (int day = 0; day < 2; ++day)
    if (!predominantWeatherCode(dailyCodes[day], dailyDaylight[day], dailyCount[day],
                                forecasts[day].conditionCode)) return false;
  return true;
}

bool fetchWeather(WeatherReading &reading)
{
  WeatherLocation selectedLocation;
  if (!readWeatherLocation(selectedLocation)) return false;
  const String weatherUrl = weatherUrlForLocation(selectedLocation);
  if (
    WiFi.status() !=
    WL_CONNECTED
  )
  {
    return false;
  }


  WiFiClientSecure client;


  // HTTPS encryption is still used, but we do not install
  // a CA certificate in this embedded application.

  client.setInsecure();


  HTTPClient https;


  https.setTimeout(
    5000
  );


  if (
    !https.begin(
      client,
      weatherUrl
    )
  )
  {
    return false;
  }


  int httpCode =
    https.GET();


  if (
    httpCode !=
    HTTP_CODE_OK
  )
  {
    Serial.print(
      "Weather HTTP error: "
    );


    Serial.println(
      httpCode
    );


    https.end();


    return false;
  }


  String payload =
    https.getString();


  https.end();


  float offset;
  if (!readWeatherNumber(payload, "utc_offset_seconds", false, offset)
      || fabsf(offset) > 14 * 3600 || offset != truncf(offset)) return false;
  if ((int32_t)offset != selectedLocation.utcOffsetSeconds)
  {
    selectedLocation.utcOffsetSeconds = (int32_t)offset;
    // Write only at offset changes (for example DST), not every refresh.
    if (saveWeatherLocation(selectedLocation)) publishWeatherLocation(selectedLocation);
    else applyLocationTimezone(selectedLocation.utcOffsetSeconds);
  }
  String current, daily, hourly;
  if (!weatherObject(payload, "current", current) ||
      !weatherObject(payload, "daily", daily) ||
      !weatherObject(payload, "hourly", hourly) ||
      !readWeatherNumber(current, "temperature_2m", false, reading.currentC)) return false;
  if (reading.currentC < -100 || reading.currentC > 100) return false;

  for (int day = 0; day < 2; ++day)
  {
    DailyForecast &forecast = reading.forecasts[day];
    if (!readWeatherTime(daily, day, forecast.date, sizeof(forecast.date)) ||
        !readWeatherNumber(daily, "temperature_2m_max", true, forecast.maximumC, day) ||
        forecast.maximumC < -100 || forecast.maximumC > 100) return false;
  }
  return readPredominantWeather(hourly, reading.forecasts);
}


// ============================================================
// BACKGROUND WEATHER TASK
//
// Runs separately so HTTPS requests don't stop the FFT loop.
//
// On ESP32-S3 the Arduino application normally has another
// CPU core available. We pin this low-priority job to core 0.
// ============================================================

void setAuxiliaryServicesPaused(bool paused)
{
  if (
    auxiliaryServicesPaused ==
    paused
  )
  {
    return;
  }


  auxiliaryServicesPaused =
    paused;


  if (
    weatherTaskHandle !=
    nullptr
  )
  {
    xTaskNotifyGive(weatherTaskHandle);
  }
}


bool auxiliaryServicesNeeded()
{
  // A failed startup connection must recover even while spectrum is showing.
  return !auxiliaryServicesPaused || (ENABLE_CLOCK_SCREEN && !internetTimeValid);
}

void weatherTask(void *parameter)
{
  uint32_t lastWiFiAttemptMs = millis();
  bool wifiRetryPending = false;
  bool wasConnected = WiFi.status() == WL_CONNECTED;
  bool ntpConfigured = internetTimeValid;
  uint32_t lastWeatherAttemptMs = millis();
  uint32_t nextWeatherDelayMs = weatherValid ? WEATHER_UPDATE_INTERVAL_MS : 0;

  while (true)
  {
    if (preferencesResetRequested.load())
    {
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
      continue;
    }
    if (setupPortalRequested.exchange(false))
    {
      wifiPortalHoldOpen = true;
      startWiFiPortal();
    }
    if (locationNeedsWeatherRefresh.exchange(false)) nextWeatherDelayMs = 0;
    if (serviceWiFiPortal())
    {
      // Portal requests and connection tests run here, never in the FFT loop.
      wifiRetryPending = false;
      lastWiFiAttemptMs = millis();
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
      continue;
    }
    const uint32_t now = millis();
    if (WiFi.status() != WL_CONNECTED)
    {
      wasConnected = false;
      // Allow each attempt to finish before retrying. The display loop shows
      // a separate retry-wait message if no synchronized clock is available.
      if (wifiRetryPending &&
          (uint32_t)(now - lastWiFiAttemptMs) >= WIFI_CONNECT_TIMEOUT_MS)
      {
        wifiRetryPending = false;
        wifiConnectionAttemptActive.store(false);
        lastWiFiAttemptMs = now;
        Serial.print("Wi-Fi connection attempt timed out. Status code: ");
        Serial.println((int)WiFi.status());
        // A non-connected status can still mean the driver is connecting.
        // Cancel association while retaining the configured station.
        esp_wifi_disconnect();
        startWiFiPortal();
      }
      if (!wifiRetryPending &&
          (uint32_t)(now - lastWiFiAttemptMs) >= WIFI_RETRY_INTERVAL_MS)
      {
        lastWiFiAttemptMs = now;
        Serial.println("Wi-Fi disconnected; retrying connection...");
        wifiRetryPending = startWiFiAttempt();
        wifiConnectionAttemptActive.store(wifiRetryPending);
        if (!wifiRetryPending) startWiFiPortal();
      }
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wifiPortalActive.load() ? 20 : 1000));
      continue;
    }

    wifiRetryPending = false;
    wifiConnectionAttemptActive.store(false);
    lastWiFiAttemptMs = now;
    if (!wasConnected)
    {
      wasConnected = true;
      nextWeatherDelayMs = 0;
      Serial.print("Wi-Fi reconnected. IP: ");
      Serial.println(WiFi.localIP());
    }

    // Configure NTP after recovery if startup never reached clock setup.
    if (!ntpConfigured)
    {
      configTzTime(activeTimezone, "pool.ntp.org", "time.google.com", "time.cloudflare.com");
      ntpConfigured = true;
    }
    if (!internetTimeValid)
    {
      struct tm timeInfo;
      if (getLocalTime(&timeInfo, 0))
      {
        internetTimeValid = true;
      }
    }

    if (auxiliaryServicesNeeded() &&
        (nextWeatherDelayMs == 0 ||
         (uint32_t)(now - lastWeatherAttemptMs) >= nextWeatherDelayMs))
    {
      WeatherReading newWeather;
      const bool success = fetchWeather(newWeather);
      lastWeatherAttemptMs = millis();
      nextWeatherDelayMs = success
        ? WEATHER_UPDATE_INTERVAL_MS : WEATHER_RETRY_INTERVAL_MS;
      if (success)
      {
        publishWeather(newWeather);
        Serial.print("Local temperature: ");
        Serial.print(newWeather.currentC, 1);
        Serial.println(" C");
      }
    }

    // Check connectivity every second; notifications request an early refresh.
    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000)) > 0)
    {
      nextWeatherDelayMs = 0;
    }
  }
}


// ============================================================
// INITIAL INTERNET SETUP
// ============================================================

void setupInternetServices()
{
  // Preferences is the only persistent settings store; Wi-Fi's driver config
  // stays in RAM so an unsuccessful test cannot overwrite saved credentials.
  WiFi.persistent(false);
  const bool haveSettings = loadWiFiSettings();
  const bool haveLocation = loadWeatherLocation();
  wifiPortalHoldOpen = !haveLocation;
  WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t info) {
    Serial.printf("Wi-Fi disconnected. Reason code: %u\n",
                  (unsigned)info.wifi_sta_disconnected.reason);
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);

  if (haveSettings && connectWiFi(WIFI_CONNECT_TIMEOUT_MS))
  {
    syncInternetClock();

    WeatherReading initialWeather;
    if (haveLocation && fetchWeather(initialWeather))
    {
      publishWeather(initialWeather);
      Serial.print("Initial local temperature: ");
      Serial.print(initialWeather.currentC, 1);
      Serial.println(" C");
    }
    else
    {
      Serial.println(haveLocation ? "Initial weather request failed."
                                 : "Select a country and city in the setup portal.");
    }
  }
  else
  {
    Serial.println("Wi-Fi setup required; clock/weather will recover after connection.");
    if (startWiFiPortal()) drawWiFiPortal();
  }
  if (!haveLocation && !wifiPortalActive.load())
  {
    if (startWiFiPortal()) drawWiFiPortal();
  }

  // Start recovery even if the initial Wi-Fi connection failed.
  const BaseType_t taskResult = xTaskCreatePinnedToCore(
    weatherTask,
    "weatherTask",
    12288,
    nullptr,
    1,
    &weatherTaskHandle,
    0
  );
  if (taskResult != pdPASS)
  {
    Serial.println("Failed to start Wi-Fi/weather recovery task.");
  }
}


// ============================================================
// SPECTRUM COLOR
// ============================================================

void spectrumColor(
  int band,
  uint8_t &r,
  uint8_t &g,
  uint8_t &b
)
{
  float position =
    (
      (float)band /
      (NUM_BANDS - 1)
    )
    *
    5.0f;


  int section =
    (int)position;


  float f =
    position -
    section;


  if (
    section >=
    5
  )
  {
    section =
      4;


    f =
      1.0f;
  }


  switch (section)
  {
    case 0:

      r =
        255;


      g =
        (uint8_t)(
          255.0f *
          f
        );


      b =
        0;

      break;


    case 1:

      r =
        (uint8_t)(
          255.0f *
          (1.0f - f)
        );


      g =
        255;


      b =
        0;

      break;


    case 2:

      r =
        0;


      g =
        255;


      b =
        (uint8_t)(
          255.0f *
          f
        );

      break;


    case 3:

      r =
        0;


      g =
        (uint8_t)(
          255.0f *
          (1.0f - f)
        );


      b =
        255;

      break;


    default:

      r =
        (uint8_t)(
          180.0f *
          f
        );


      g =
        0;


      b =
        255;

      break;
  }
}


// ============================================================
// SCREEN POSITION -> FREQUENCY
// ============================================================

float positionToFrequency(
  float position
)
{
  if (
    position <=
    0.5f
  )
  {
    float t =
      position /
      0.5f;


    return
      MIN_FREQ *
      powf(
        CENTER_FREQ /
        MIN_FREQ,
        t
      );
  }


  float t =
    (
      position -
      0.5f
    )
    /
    0.5f;


  return
    CENTER_FREQ *
    powf(
      MAX_FREQ /
      CENTER_FREQ,
      t
    );
}


// ============================================================
// FREQUENCY -> FIRST HIGH FFT BIN AT OR ABOVE THE BAND EDGE
// ============================================================

int highFreqToBin(
  float frequency
)
{
  int bin =
    (int)ceilf(
      frequency *
      HIGH_FFT_SIZE /
      HIGH_SAMPLE_RATE
    );


  if (
    bin <
    1
  )
  {
    bin =
      1;
  }


  if (
    bin >
    HIGH_FFT_SIZE / 2 - 1
  )
  {
    bin =
      HIGH_FFT_SIZE / 2 - 1;
  }


  return bin;
}


// ============================================================
// FIR SETUP
// ============================================================

void setupLowPassFIR()
{
  float normalizedCutoff =
    FIR_CUTOFF_HZ /
    HIGH_SAMPLE_RATE;


  float sum =
    0.0f;


  int middle =
    (FIR_TAPS - 1) /
    2;


  for (
    int n = 0;
    n < FIR_TAPS;
    n++
  )
  {
    int m =
      n -
      middle;


    float h;


    if (
      m ==
      0
    )
    {
      h =
        2.0f *
        normalizedCutoff;
    }

    else
    {
      h =
        sinf(
          2.0f *
          PI_F *
          normalizedCutoff *
          m
        )
        /
        (
          PI_F *
          m
        );
    }


    float w =
      0.54f
      -
      0.46f *
      cosf(
        2.0f *
        PI_F *
        n /
        (FIR_TAPS - 1)
      );


    firCoeff[n] =
      h *
      w;


    sum +=
      firCoeff[n];
  }


  for (
    int n = 0;
    n < FIR_TAPS;
    n++
  )
  {
    firCoeff[n] /=
      sum;


    firHistory[n] =
      0.0f;
  }


  firWriteIndex =
    0;


  decimationCounter =
    0;
}


// ============================================================
// LOW SAMPLE RING
// ============================================================

void appendLowSample(
  float sample
)
{
  lowRing[lowWriteIndex] =
    sample;


  lowWriteIndex++;


  if (
    lowWriteIndex >=
    LOW_FFT_SIZE
  )
  {
    lowWriteIndex =
      0;
  }


  if (
    lowSampleCount <
    LOW_FFT_SIZE
  )
  {
    lowSampleCount++;
  }
}


// ============================================================
// FIR + DECIMATION
// ============================================================

void processDecimatorSample(
  float sample
)
{
  firHistory[firWriteIndex] =
    sample;


  firWriteIndex++;


  if (
    firWriteIndex >=
    FIR_TAPS
  )
  {
    firWriteIndex =
      0;
  }


  decimationCounter++;


  if (
    decimationCounter <
    LOW_DECIMATION
  )
  {
    return;
  }


  decimationCounter =
    0;


  float output =
    0.0f;


  int index =
    firWriteIndex;


  for (
    int n = 0;
    n < FIR_TAPS;
    n++
  )
  {
    output +=
      firCoeff[n] *
      firHistory[index];


    index++;


    if (
      index >=
      FIR_TAPS
    )
    {
      index =
        0;
    }
  }


  appendLowSample(
    output
  );
}


// ============================================================
// PROCESS RAW BLOCK THROUGH DECIMATOR
// ============================================================

void processDecimatorBlock(
  float *samples,
  int count
)
{
  for (
    int i = 0;
    i < count;
    i++
  )
  {
    processDecimatorSample(
      samples[i]
    );
  }
}


// ============================================================
// COPY LOW BUFFER INTO FFT BUFFER
// ============================================================

void copyLowWindowToFFT()
{
  int index =
    lowWriteIndex;


  for (
    int i = 0;
    i < LOW_FFT_SIZE;
    i++
  )
  {
    lowReal[i] =
      lowRing[index];


    lowImag[i] =
      0.0f;


    index++;


    if (
      index >=
      LOW_FFT_SIZE
    )
    {
      index =
        0;
    }
  }
}


// ============================================================
// PREPARE FREQUENCY BANDS
// ============================================================

void prepareBands()
{
  for (
    int band = 0;
    band < NUM_BANDS;
    band++
  )
  {
    float leftPosition =
      (float)band /
      NUM_BANDS;


    float rightPosition =
      (float)(band + 1) /
      NUM_BANDS;


    float centerPosition =
      (
        (float)band +
        0.5f
      )
      /
      NUM_BANDS;


    float lowFreq =
      positionToFrequency(
        leftPosition
      );


    float highFreq =
      positionToFrequency(
        rightPosition
      );


    float centerFreq =
      positionToFrequency(
        centerPosition
      );


    bandTargetFrequency[band] =
      centerFreq;


    bandBoostDb[band] =
      (
        (float)band /
        (NUM_BANDS - 1)
      )
      *
      HIGH_FREQ_BOOST_DB;


    // ========================================================
    // LOW 32 COLUMNS
    // ========================================================

    if (
      band <
      LOW_BANDS
    )
    {
      // Coarse fast-attack bins must not drive multiple narrow bass columns.
      fastAssistEnabled[band] =
        (highFreq - lowFreq) >= (HIGH_SAMPLE_RATE / HIGH_FFT_SIZE);

      lowBandEdges[band] = lowFreq;
      lowBandEdges[band + 1] = highFreq;


      int fastBin =
        (int)lroundf(
          centerFreq *
          HIGH_FFT_SIZE /
          HIGH_SAMPLE_RATE
        );


      if (
        fastBin <
        1
      )
      {
        fastBin =
          1;
      }


      if (
        fastBin >
        HIGH_FFT_SIZE / 2 - 1
      )
      {
        fastBin =
          HIGH_FFT_SIZE / 2 - 1;
      }


      fastAssistBin[band] =
        fastBin;
    }


    // ========================================================
    // HIGH 32 COLUMNS
    // ========================================================

    else
    {
      int startBin =
        highFreqToBin(
          lowFreq
        );


      int endBin =
        highFreqToBin(
          highFreq
        ) - (band == NUM_BANDS - 1 ? 0 : 1);

      // Use [lowFreq, highFreq), as in the low FFT: each bin belongs to
      // one column. Inclusive shared edge bins produced duplicate bars.


      if (
        endBin <
        startBin
      )
      {
        endBin =
          startBin;
      }


      highBandStart[band] =
        startBin;


      highBandEnd[band] =
        endBin;
    }


    spectrumColor(
      band,
      bandR[band],
      bandG[band],
      bandB[band]
    );
  }
}


// ============================================================
// ADC ERROR
// ============================================================

void adcFatal(
  const char *message,
  esp_err_t error
)
{
  Serial.print(
    message
  );


  Serial.print(
    ": "
  );


  Serial.println(
    esp_err_to_name(
      error
    )
  );


  while (true)
  {
    delay(
      1000
    );
  }
}


// ============================================================
// ADC DMA SETUP
// ============================================================

// Dropped DMA frames break continuity even if the next read succeeds.
std::atomic<bool> adcOverflow{false};

bool IRAM_ATTR onAdcOverflow(adc_continuous_handle_t, const adc_continuous_evt_data_t *, void *)
{
  adcOverflow.store(true, std::memory_order_relaxed);
  return false;
}

void setupADC_DMA()
{
  esp_err_t err =
    adc_continuous_io_to_channel(
      AUDIO_PIN,
      &adcUnit,
      &adcChannel
    );


  if (
    err !=
    ESP_OK
  )
  {
    adcFatal(
      "Invalid ADC pin",
      err
    );
  }


  if (
    adcUnit !=
    ADC_UNIT_1
  )
  {
    Serial.println(
      "ADC continuous requires ADC1"
    );


    while (true)
    {
      delay(
        1000
      );
    }
  }


  adc_continuous_handle_cfg_t handleConfig =
    {};


  handleConfig.max_store_buf_size =
    ADC_FRAME_BYTES *
    16;


  handleConfig.conv_frame_size =
    ADC_FRAME_BYTES;


  err =
    adc_continuous_new_handle(
      &handleConfig,
      &adcHandle
    );


  if (
    err !=
    ESP_OK
  )
  {
    adcFatal(
      "adc_continuous_new_handle",
      err
    );
  }


  adc_digi_pattern_config_t pattern[1] =
    {};


  pattern[0].atten =
    ADC_ATTEN_DB_12;


  pattern[0].channel =
    (uint8_t)
    adcChannel;


  pattern[0].unit =
    (uint8_t)
    ADC_UNIT_1;


  pattern[0].bit_width =
    SOC_ADC_DIGI_MAX_BITWIDTH;


  adc_continuous_config_t adcConfig =
    {};


  adcConfig.sample_freq_hz =
    (uint32_t)
    (
      HIGH_SAMPLE_RATE
    );


  adcConfig.conv_mode =
    ADC_CONV_SINGLE_UNIT_1;


  adcConfig.format =
    ADC_DIGI_OUTPUT_FORMAT_TYPE2;


  adcConfig.pattern_num =
    1;


  adcConfig.adc_pattern =
    pattern;


  err =
    adc_continuous_config(
      adcHandle,
      &adcConfig
    );


  if (
    err !=
    ESP_OK
  )
  {
    adcFatal(
      "adc_continuous_config",
      err
    );
  }


  adc_continuous_evt_cbs_t callbacks = {};
  callbacks.on_pool_ovf = onAdcOverflow;
  err = adc_continuous_register_event_callbacks(adcHandle, &callbacks, nullptr);
  if (err != ESP_OK) adcFatal("adc_continuous_register_event_callbacks", err);

  err =
    adc_continuous_start(
      adcHandle
    );


  if (
    err !=
    ESP_OK
  )
  {
    adcFatal(
      "adc_continuous_start",
      err
    );
  }
}


// ============================================================
// READ ADC
// ============================================================

bool readRawHop(
  float *destination
)
{
  size_t samplesCopied =
    0;


  while (
    samplesCopied <
    HIGH_HOP_SIZE
  )
  {
    uint32_t bytesRead =
      0;


    esp_err_t err =
      adc_continuous_read(
        adcHandle,
        adcRawBuffer,
        sizeof(adcRawBuffer),
        &bytesRead,
        1000
      );


    if (
      err !=
      ESP_OK
    )
    {
      return false;
    }


    for (
      uint32_t i = 0;

      i +
      SOC_ADC_DIGI_RESULT_BYTES
      <=
      bytesRead;

      i +=
      SOC_ADC_DIGI_RESULT_BYTES
    )
    {
      adc_digi_output_data_t *sample =
        (adc_digi_output_data_t *)
        &adcRawBuffer[i];


      if (
        sample->type2.channel ==
        (uint32_t)
        adcChannel
      )
      {
        destination[samplesCopied] =
          (float)
          sample->type2.data;


        samplesCopied++;


        if (
          samplesCopied >=
          HIGH_HOP_SIZE
        )
        {
          break;
        }
      }


    }
  }

  return true;
}


// ============================================================
// CONSUME AUDIO BLOCK
// ============================================================

void setupInputHighPass()
{
  const float omega =
    2.0f *
    PI_F *
    INPUT_HIGH_PASS_CUTOFF_HZ /
    HIGH_SAMPLE_RATE;


  const float sine =
    sinf(omega);


  const float cosine =
    cosf(omega);


  for (
    int stage = 0;
    stage < INPUT_HIGH_PASS_STAGES;
    ++stage
  )
  {
    HighPassBiquad &filter =
      inputHighPass[stage];


    const float alpha =
      sine /
      (2.0f * inputHighPassQ[stage]);


    const float a0 =
      1.0f +
      alpha;


    filter.b0 =
      (1.0f + cosine) /
      (2.0f * a0);


    filter.b1 =
      -(1.0f + cosine) /
      a0;


    filter.b2 =
      filter.b0;


    filter.a1 =
      -2.0f *
      cosine /
      a0;


    filter.a2 =
      (1.0f - alpha) /
      a0;


    filter.x1 =
      0.0f;


    filter.x2 =
      0.0f;


    filter.y1 =
      0.0f;


    filter.y2 =
      0.0f;
  }
}


float applyInputHighPass(float sample)
{
  float output =
    sample;


  for (
    int stage = 0;
    stage < INPUT_HIGH_PASS_STAGES;
    ++stage
  )
  {
    HighPassBiquad &filter =
      inputHighPass[stage];


    const float filtered =
      filter.b0 * output +
      filter.b1 * filter.x1 +
      filter.b2 * filter.x2 -
      filter.a1 * filter.y1 -
      filter.a2 * filter.y2;


    filter.x2 =
      filter.x1;


    filter.x1 =
      output;


    filter.y2 =
      filter.y1;


    filter.y1 =
      filtered;


    output =
      filtered;
  }


  return output;
}


void consumeRawHop(
  float *samples
)
{
  for (
    int i = 0;
    i < HIGH_HOP_SIZE;
    ++i
  )
  {
    samples[i] =
      applyInputHighPass(samples[i]);
  }


  memmove(
    &highWindow[0],
    &highWindow[HIGH_HOP_SIZE],
    HIGH_HOP_SIZE *
    sizeof(float)
  );


  memcpy(
    &highWindow[HIGH_HOP_SIZE],
    samples,
    HIGH_HOP_SIZE *
    sizeof(float)
  );


  processDecimatorBlock(
    samples,
    HIGH_HOP_SIZE
  );
}


// ============================================================
// PRIME FFT WINDOWS
// ============================================================

void primeAudioWindows()
{
  while (
    lowSampleCount <
    LOW_FFT_SIZE
  )
  {
    if (
      !readRawHop(
        newRawHop
      )
    )
    {
      continue;
    }


    consumeRawHop(
      newRawHop
    );
  }
}


// ============================================================
// ADVANCE AUDIO
// ============================================================

bool advanceAudioWindows()
{
  if (
    !readRawHop(
      newRawHop
    )
  )
  {
    return false;
  }


  consumeRawHop(
    newRawHop
  );


  return true;
}


// ============================================================
// AMPLITUDE -> DB
// ============================================================

float amplitudeToDb(
  float amplitude
)
{
  float normalized =
    amplitude /
    ADC_REFERENCE_AMPLITUDE;


  if (
    normalized <=
    0.000001f
  )
  {
    return
      -120.0f;
  }


  return
    20.0f *
    log10f(
      normalized
    );
}


// ============================================================
// OVERALL AUDIO RMS
// ============================================================

float calculateFrameRmsDb()
{
  double mean =
    0.0;


  for (
    int i = 0;
    i < HIGH_FFT_SIZE;
    i++
  )
  {
    mean +=
      highWindow[i];
  }


  mean /=
    HIGH_FFT_SIZE;


  double sumSquares =
    0.0;


  for (
    int i = 0;
    i < HIGH_FFT_SIZE;
    i++
  )
  {
    double sample =
      (double)
      highWindow[i]
      -
      mean;


    sumSquares +=
      sample *
      sample;
  }


  float rms =
    sqrtf(
      (float)(
        sumSquares /
        HIGH_FFT_SIZE
      )
    );


  return
    amplitudeToDb(
      rms
    );
}


// ============================================================
// GLOBAL COMPRESSOR
// ============================================================

void updateGlobalCompressor(
  float currentFrameRmsDb
)
{
  if (
    !ENABLE_DYNAMIC_COMPRESSION
  )
  {
    globalGainDb =
      0.0f;


    desiredGlobalGainDb =
      0.0f;


    programLevelInitialized =
      false;


    return;
  }


  uint32_t now =
    millis();


  float dt =
    (float)(
      now -
      lastDynamicsTimeMs
    );


  lastDynamicsTimeMs =
    now;


  if (
    dt <=
    0.0f
  )
  {
    return;
  }


  if (
    dt >
    100.0f
  )
  {
    dt =
      100.0f;
  }


  if (
    !programLevelInitialized
  )
  {
    programLevelDb =
      currentFrameRmsDb;


    programLevelInitialized =
      true;
  }

  else
  {
    float detectorCoefficient =
      1.0f -
      expf(
        -dt /
        PROGRAM_LEVEL_SMOOTH_MS
      );


    programLevelDb +=
      (
        currentFrameRmsDb -
        programLevelDb
      )
      *
      detectorCoefficient;
  }


  desiredGlobalGainDb =
    -(
      programLevelDb -
      COMP_PIVOT_DB
    )
    *
    (
      1.0f -
      1.0f /
      COMP_RATIO
    );


  if (desiredGlobalGainDb > 0.0f)
  {
    desiredGlobalGainDb += COMP_EXTRA_QUIET_BOOST_DB;
  }


  if (
    desiredGlobalGainDb >
    COMP_MAX_BOOST_DB
  )
  {
    desiredGlobalGainDb =
      COMP_MAX_BOOST_DB;
  }


  if (
    desiredGlobalGainDb <
    COMP_MAX_CUT_DB
  )
  {
    desiredGlobalGainDb =
      COMP_MAX_CUT_DB;
  }


  if (
    desiredGlobalGainDb >
    0.0f
  )
  {
    float allowedBoost;


    if (
      programLevelDb <=
      NOISE_GATE_DB
    )
    {
      allowedBoost =
        0.0f;
    }

    else if (
      programLevelDb >=
      FULL_BOOST_FROM_DB
    )
    {
      allowedBoost =
        COMP_MAX_BOOST_DB;
    }

    else
    {
      float position =
        (
          programLevelDb -
          NOISE_GATE_DB
        )
        /
        (
          FULL_BOOST_FROM_DB -
          NOISE_GATE_DB
        );


      allowedBoost =
        position *
        COMP_MAX_BOOST_DB;
    }


    if (
      desiredGlobalGainDb >
      allowedBoost
    )
    {
      desiredGlobalGainDb =
        allowedBoost;
    }
  }


  float timeConstant;


  if (
    programLevelDb <=
      NOISE_GATE_DB
    &&
    globalGainDb >
      0.0f
  )
  {
    timeConstant =
      NOISE_GAIN_RELEASE_MS;
  }

  else if (
    desiredGlobalGainDb <
    globalGainDb
  )
  {
    timeConstant =
      COMP_ATTACK_MS;
  }

  else
  {
    timeConstant =
      COMP_RELEASE_MS;
  }


  float coefficient =
    1.0f -
    expf(
      -dt /
      timeConstant
    );


  globalGainDb +=
    (
      desiredGlobalGainDb -
      globalGainDb
    )
    *
    coefficient;
}


// ============================================================
// DB -> DISPLAY HEIGHT
// ============================================================

float dbToHeight(
  float db
)
{
  float level =
    (
      db -
      DB_MIN
    )
    /
    (
      DB_MAX -
      DB_MIN
    )
    *
    DISPLAY_HEIGHT_SCALE;


  if (
    level <
    0.0f
  )
  {
    level =
      0.0f;
  }


  if (
    level >
    1.0f
  )
  {
    level =
      1.0f;
  }


  return
    level *
    PANEL_RES_Y;
}


// ============================================================
// CALCULATE SPECTRUM
// ============================================================

// LOW PEAK MAPPING BEGIN
void blendLowSpectrumPeak(int band, float frequency, float magnitude)
{
  const int neighbor = frequency < bandTargetFrequency[band] ? band - 1 : band + 1;
  if (neighbor < 0 || neighbor > LOW_BANDS)
  {
    lowPeakMagnitude[band] = fmaxf(lowPeakMagnitude[band], magnitude);
    return;
  }

  // Taper the overlap width along the logarithmic frequency axis: full at
  // 1 kHz, shrinking cubically to zero at 40 Hz. Narrower bass transitions
  // avoid broad double bars while retaining a continuous handoff.
  // At least one column retains the measured peak; do not divide its level.
  const float fraction = fmaxf(0.0f, fminf(1.0f,
    logf(frequency / bandTargetFrequency[band])
      / logf(bandTargetFrequency[neighbor] / bandTargetFrequency[band])));
  const float overlapPosition = fmaxf(0.0f, fminf(1.0f,
    logf(frequency / MIN_FREQ) / logf(CENTER_FREQ / MIN_FREQ)));
  const float overlap = overlapPosition * overlapPosition * overlapPosition;
  const float currentWeight = overlap > 0.0f
    ? fmaxf(0.0f, fminf(1.0f, 1.0f + (1.0f - 2.0f * fraction) / overlap))
    : (fraction <= 0.5f ? 1.0f : 0.0f);
  const float neighborWeight = overlap > 0.0f
    ? fmaxf(0.0f, fminf(1.0f, 1.0f + (2.0f * fraction - 1.0f) / overlap))
    : (fraction > 0.5f ? 1.0f : 0.0f);
  lowPeakMagnitude[band] = fmaxf(lowPeakMagnitude[band], magnitude * currentWeight);
  // Column 32 supplies the crossover endpoint; its level still comes from
  // the high FFT. Only the last bass column receives this fading tail.
  if (neighbor < LOW_BANDS)
    lowPeakMagnitude[neighbor] = fmaxf(lowPeakMagnitude[neighbor], magnitude * neighborWeight);
}

void mapLowSpectrumPeaks()
{
  const int binCount = LOW_FFT_SIZE / 2;
  const float binHz = LOW_SAMPLE_RATE / LOW_FFT_SIZE;
  const int firstBin = (int)floorf(MIN_FREQ / binHz);
  const int lastBin = (int)ceilf(bandTargetFrequency[LOW_BANDS] / binHz);
  static int16_t nextBand[LOW_FFT_SIZE / 2];
  static float nextPosition[LOW_FFT_SIZE / 2];
  bool previousUsed[LOW_FFT_SIZE / 2] = {};
  if (!lowPeakTrackingReady)
  {
    for (int k = 0; k < binCount; ++k) previousLowPeakBand[k] = -1;
    lowPeakTrackingReady = true;
  }
  for (int k = 0; k < binCount; ++k) nextBand[k] = -1;
  for (int band = 0; band < LOW_BANDS; ++band) lowPeakMagnitude[band] = 0.0f;

  float strongest = 0.0f;
  for (int k = firstBin; k <= lastBin; ++k)
    strongest = fmaxf(strongest, lowReal[k]);

  for (int k = firstBin; k <= lastBin; ++k)
  {
    const float magnitude = lowReal[k];
    // One maximum per lobe, including an exactly flat two-bin peak.
    if (magnitude <= 0.0f || magnitude < strongest * LOW_PEAK_RELATIVE_FLOOR
        || magnitude <= lowReal[k - 1] || magnitude < lowReal[k + 1]) continue;

    // Three-bin log-parabolic interpolation estimates frequency between bins.
    // Keep the measured peak amplitude so vertical calibration is unchanged.
    const float left = logf(fmaxf(lowReal[k - 1], 1.0e-20f));
    const float middle = logf(fmaxf(magnitude, 1.0e-20f));
    const float right = logf(fmaxf(lowReal[k + 1], 1.0e-20f));
    const float curvature = left - 2.0f * middle + right;
    const float offset = curvature < -1.0e-6f
      ? fmaxf(-0.5f, fminf(0.5f, 0.5f * (left - right) / curvature)) : 0.0f;
    const float position = k + offset;
    const float estimatedFrequency = position * binHz;
    // Allow interpolation error at the lower endpoint (e.g. a 40 Hz tone).
    if (estimatedFrequency < MIN_FREQ - 0.25f * binHz
        || estimatedFrequency >= bandTargetFrequency[LOW_BANDS]) continue;
    const float frequency = fmaxf(MIN_FREQ, estimatedFrequency);

    int band = 0;
    while (band < LOW_BANDS - 1 && frequency >= lowBandEdges[band + 1]) ++band;

    // Match only a nearby peak from the preceding frame; never merge current
    // maxima. A peak can move immediately, without waiting for more frames.
    int previous = -1;
    float distance = 1.0f;
    for (int j = k - 1; j <= k + 1; ++j)
    {
      if (j < 1 || j >= binCount || previousLowPeakBand[j] < 0 || previousUsed[j]) continue;
      const float candidateDistance = fabsf(position - previousLowPeakPosition[j]);
      if (candidateDistance < distance)
      {
        distance = candidateDistance;
        previous = j;
      }
    }
    if (previous >= 0)
    {
      previousUsed[previous] = true;
      const int oldBand = previousLowPeakBand[previous];
      const float margin = fminf(0.5f * binHz, LOW_PEAK_HYSTERESIS
        * (lowBandEdges[oldBand + 1] - lowBandEdges[oldBand]));
      if (frequency >= lowBandEdges[oldBand] - margin
          && frequency < lowBandEdges[oldBand + 1] + margin) band = oldBand;
    }
    nextBand[k] = band;
    nextPosition[k] = position;
    blendLowSpectrumPeak(band, frequency, magnitude);
  }

  // Assign targets only. The shared display smoothing below handles attack,
  // release and peak-marker decay for bass just as it does for higher bands.
  // Neighbor overlap follows frequency, without adding any temporal smoothing.
  memcpy(previousLowPeakBand, nextBand, sizeof(nextBand));
  memcpy(previousLowPeakPosition, nextPosition, sizeof(nextPosition));
}
// LOW PEAK MAPPING END

void calculateSpectrum()
{
  frameRmsDb =
    calculateFrameRmsDb();


  updateGlobalCompressor(
    frameRmsDb
  );


  // ==========================================================
  // HIGH FFT
  // ==========================================================

  for (
    int i = 0;
    i < HIGH_FFT_SIZE;
    i++
  )
  {
    highReal[i] =
      highWindow[i];


    highImag[i] =
      0.0f;
  }


  highFFT.dcRemoval();


  highFFT.windowing(
    FFTWindow::Hamming,
    FFTDirection::Forward
  );


  highFFT.compute(
    FFTDirection::Forward
  );


  highFFT.complexToMagnitude();


  // ==========================================================
  // LOW FFT
  // ==========================================================

  copyLowWindowToFFT();


  lowFFT.dcRemoval();


  lowFFT.windowing(
    FFTWindow::Hamming,
    FFTDirection::Forward
  );


  lowFFT.compute(
    FFTDirection::Forward
  );


  lowFFT.complexToMagnitude();

  mapLowSpectrumPeaks();


  const float highFFTScale =
    2.0f /
    HIGH_FFT_SIZE;


  const float lowFFTScale =
    2.0f /
    LOW_FFT_SIZE;


  // ==========================================================
  // RAW SPECTRUM
  // ==========================================================

  for (
    int band = 0;
    band < NUM_BANDS;
    band++
  )
  {
    if (
      band <
      LOW_BANDS
    )
    {
      const float lowAmplitude = lowPeakMagnitude[band] * lowFFTScale;


      rawBandDb[band] =
        amplitudeToDb(
          lowAmplitude
        )
        +
        LOW_BRANCH_GAIN_DB;


      uint16_t fastBin =
        fastAssistBin[band];


      float fastAmplitude =
        highReal[fastBin]
        *
        highFFTScale;


      fastBassDb[band] =
        amplitudeToDb(
          fastAmplitude
        );
    }

    else
    {
      float magnitude =
        0.0f;


      for (
        uint16_t bin =
          highBandStart[band];

        bin <=
          highBandEnd[band];

        bin++
      )
      {
        if (
          highReal[bin] >
          magnitude
        )
        {
          magnitude =
            highReal[bin];
        }
      }


      float amplitude =
        magnitude *
        highFFTScale;


      rawBandDb[band] =
        amplitudeToDb(
          amplitude
        );
    }
  }


  // ==========================================================
  // DISPLAY LEVELS
  // ==========================================================

  for (
    int band = 0;
    band < NUM_BANDS;
    band++
  )
  {
    float displayDb =
      rawBandDb[band]
      +
      globalGainDb
      +
      bandBoostDb[band];


    float target =
      dbToHeight(
        displayDb
      );


    if (
      band <
      LOW_BANDS
      &&
      lowPeakMagnitude[band] > 0.0f
      &&
      fastAssistEnabled[band]
    )
    {
      float fastDisplayDb =
        fastBassDb[band]
        +
        globalGainDb
        +
        bandBoostDb[band];


      float fastTarget =
        dbToHeight(
          fastDisplayDb
        );


      if (
        fastTarget >
          target
        &&
        fastTarget >
          bandLevel[band]
      )
      {
        target =
          target
          +
          (
            fastTarget -
            target
          )
          *
          FAST_ATTACK_ASSIST;
      }
    }


    if (
      target >
      bandLevel[band]
    )
    {
      bandLevel[band] +=
        (
          target -
          bandLevel[band]
        )
        *
        0.80f;
    }

    else
    {
      bandLevel[band] +=
        (
          target -
          bandLevel[band]
        )
        *
        0.15f;
    }


    if (
      bandLevel[band] >
      peakLevel[band]
    )
    {
      peakLevel[band] =
        bandLevel[band];
    }

    else
    {
      peakLevel[band] -=
        0.30f;


      if (
        peakLevel[band] <
        0.0f
      )
      {
        peakLevel[band] =
          0.0f;
      }
    }
  }
}


// ============================================================
// DRAW BAND PIXEL
// ============================================================

void drawBandPixel(
  int x,
  int y
)
{
  display->drawPixelRGB888(
    x,
    y,
    bandR[x],
    bandG[x],
    bandB[x]
  );
}


// ============================================================
// ERASE PIXEL
// ============================================================

void erasePixel(
  int x,
  int y
)
{
  display->drawPixelRGB888(
    x,
    y,
    0,
    0,
    0
  );
}


// ============================================================
// FLICKER-FREE SPECTRUM DRAW
// ============================================================

void drawSpectrum()
{
  for (
    int x = 0;
    x < NUM_BANDS;
    x++
  )
  {
    int newHeight =
      (int)(
        bandLevel[x] +
        0.5f
      );


    if (
      newHeight <
      0
    )
    {
      newHeight =
        0;
    }


    if (
      newHeight >
      PANEL_RES_Y
    )
    {
      newHeight =
        PANEL_RES_Y;
    }


    int newPeakY =
      -1;


    if (
      peakLevel[x] >=
      1.0f
    )
    {
      newPeakY =
        PANEL_RES_Y -
        (int)
        ceilf(
          peakLevel[x]
        );


      if (
        newPeakY <
        0
      )
      {
        newPeakY =
          0;
      }


      if (
        newPeakY >=
        PANEL_RES_Y
      )
      {
        newPeakY =
          PANEL_RES_Y -
          1;
      }
    }


    // --------------------------------------------------------
    // Bar grew
    // --------------------------------------------------------

    if (
      newHeight >
      oldHeight[x]
    )
    {
      for (
        int h =
          oldHeight[x];

        h <
          newHeight;

        h++
      )
      {
        int y =
          PANEL_RES_Y -
          1 -
          h;


        drawBandPixel(
          x,
          y
        );
      }
    }


    // --------------------------------------------------------
    // Bar shrank
    // --------------------------------------------------------

    else if (
      newHeight <
      oldHeight[x]
    )
    {
      for (
        int h =
          newHeight;

        h <
          oldHeight[x];

        h++
      )
      {
        int y =
          PANEL_RES_Y -
          1 -
          h;


        erasePixel(
          x,
          y
        );
      }
    }


    // --------------------------------------------------------
    // Restore old peak
    // --------------------------------------------------------

    if (
      oldPeakY[x] >=
        0
      &&
      oldPeakY[x] !=
        newPeakY
    )
    {
      int barTop =
        PANEL_RES_Y -
        newHeight;


      if (
        oldPeakY[x] >=
          barTop
        &&
        newHeight >
          0
      )
      {
        drawBandPixel(
          x,
          oldPeakY[x]
        );
      }

      else
      {
        erasePixel(
          x,
          oldPeakY[x]
        );
      }
    }


    // --------------------------------------------------------
    // Draw peak
    // --------------------------------------------------------

    if (
      newPeakY >=
      0
    )
    {
      display->drawPixelRGB888(
        x,
        newPeakY,
        255,
        255,
        255
      );
    }


    oldHeight[x] =
      newHeight;


    oldPeakY[x] =
      newPeakY;
  }
}


// ============================================================
// RESET SPECTRUM DISPLAY STATE
// ============================================================

void resetSpectrumDisplayState()
{
  for (
    int x = 0;
    x < NUM_BANDS;
    x++
  )
  {
    oldHeight[x] =
      0;


    oldPeakY[x] =
      -1;
  }
}


// ============================================================
// DRAW CLOCK + LOCATION TEMPERATURE
// ============================================================

// Compose text in RAM; pastel bubbles tint only the letters, leaving black behind.
bool clockTextMask[PANEL_RES_Y][PANEL_RES_X] = {};
uint16_t clockPixelColors[PANEL_RES_Y][PANEL_RES_X] = {};

struct ClockPastelBubble
{
  float x, y, driftX, driftY, radius;
  uint32_t startedMs, durationMs;
  uint8_t paletteIndex;
};

const int CLOCK_PASTEL_BUBBLE_COUNT = 5;
const uint32_t CLOCK_COLOR_FRAME_MS = 40;
ClockPastelBubble clockPastelBubbles[CLOCK_PASTEL_BUBBLE_COUNT] = {};
uint32_t lastClockColorFrameMs = 0;

// Use a built-in parameter type so Arduino's generated prototype needs no struct.
void restartClockPastelBubble(int index, uint32_t now, bool stagger)
{
  ClockPastelBubble &bubble = clockPastelBubbles[index];
  bubble.x = random(PANEL_RES_X);
  bubble.y = random(PANEL_RES_Y);
  bubble.driftX = random(-120, 121) * 0.1f;
  bubble.driftY = random(-60, 61) * 0.1f;
  bubble.radius = random(14, 29);
  bubble.durationMs = random(18000, 32001);
  // Stagger initial ages so color is already spread across the first frame.
  bubble.startedMs = now - (stagger ? random(bubble.durationMs) : 0);
  bubble.paletteIndex = random(6);
}

void clearClockMaskRows(int y, int height)
{
  for (int row = y; row < y + height && row < PANEL_RES_Y; ++row)
  {
    memset(clockTextMask[row], 0, sizeof(clockTextMask[row]));
  }
}

void setClockMaskPixel(int x, int y)
{
  if (x >= 0 && x < PANEL_RES_X && y >= 0 && y < PANEL_RES_Y)
  {
    clockTextMask[y][x] = true;
  }
}

void renderClockText(bool textChanged)
{
  const uint32_t now = millis();
  if (!textChanged && (uint32_t)(now - lastClockColorFrameMs) < CLOCK_COLOR_FRAME_MS)
    return;
  lastClockColorFrameMs = now;

  // Pronounced pastel tints: blush, peach, lemon, mint, sky, lilac.
  static const uint8_t tint[6][3] =
  {
    {0, 144, 76}, {0, 76, 152}, {16, 0, 152},
    {136, 0, 68}, {136, 60, 0}, {60, 128, 0}
  };
  float centersX[CLOCK_PASTEL_BUBBLE_COUNT];
  float centersY[CLOCK_PASTEL_BUBBLE_COUNT];
  float strengths[CLOCK_PASTEL_BUBBLE_COUNT];
  for (int i = 0; i < CLOCK_PASTEL_BUBBLE_COUNT; ++i)
  {
    ClockPastelBubble &bubble = clockPastelBubbles[i];
    if (bubble.durationMs == 0)
      restartClockPastelBubble(i, now, true);
    else if ((uint32_t)(now - bubble.startedMs) >= bubble.durationMs)
      restartClockPastelBubble(i, now, false);
    const float age = (float)(uint32_t)(now - bubble.startedMs) / bubble.durationMs;
    centersX[i] = bubble.x + bubble.driftX * (age - 0.5f);
    centersY[i] = bubble.y + bubble.driftY * (age - 0.5f);
    const float envelope = sinf(age * 3.14159265f);
    strengths[i] = envelope * envelope;
  }

  for (int y = 0; y < PANEL_RES_Y; ++y)
  {
    for (int x = 0; x < PANEL_RES_X; ++x)
    {
      uint16_t color = 0;
      if (clockTextMask[y][x])
      {
        float reductions[3] = {};
        float totalWeight = 0.0f;
        for (int i = 0; i < CLOCK_PASTEL_BUBBLE_COUNT; ++i)
        {
          const ClockPastelBubble &bubble = clockPastelBubbles[i];
          const float dx = x - centersX[i];
          const float dy = y - centersY[i];
          const float falloff = 1.0f - (dx * dx + dy * dy) /
                                       (bubble.radius * bubble.radius);
          if (falloff <= 0.0f) continue;
          const float weight = 1.8f * falloff * falloff * strengths[i];
          totalWeight += weight;
          for (int channel = 0; channel < 3; ++channel)
            reductions[channel] += tint[bubble.paletteIndex][channel] * weight;
        }
        // Normalize overlaps to preserve pastel brightness without oversaturation.
        const float divisor = fmaxf(1.0f, totalWeight);
        color = display->color565(
          (uint8_t)(255.0f - reductions[0] / divisor + 0.5f),
          (uint8_t)(255.0f - reductions[1] / divisor + 0.5f),
          (uint8_t)(255.0f - reductions[2] / divisor + 0.5f));
      }
      if (color != clockPixelColors[y][x])
      {
        // Replace each pixel directly; only obsolete glyph pixels go black.
        display->fillRect(x, y, 1, 1, color);
        clockPixelColors[y][x] = color;
      }
    }
  }
}

// Original 5x7 clock glyphs, now drawn at their native size.
void drawClockText(int x, int y, const char *text)
{
  const int scale = 1;
  const int glyphAdvance = 6 * scale;
  const char characters[] = "0123456789:";
  static const uint8_t glyphs[][7] =
  {
    {14, 17, 19, 21, 25, 17, 14}, // 0
    {4, 12, 4, 4, 4, 4, 14}, // 1
    {14, 17, 1, 2, 4, 8, 31}, // 2
    {31, 2, 4, 2, 1, 17, 14}, // 3
    {2, 6, 10, 18, 31, 2, 2}, // 4
    {31, 16, 30, 1, 1, 17, 14}, // 5
    {6, 8, 16, 30, 17, 17, 14}, // 6
    {31, 1, 2, 4, 8, 8, 8}, // 7
    {14, 17, 17, 14, 17, 17, 14}, // 8
    {14, 17, 17, 15, 1, 2, 12}, // 9
    {0, 0, 4, 0, 4, 0, 0}, // :
  };

  for (; *text; ++text)
  {
    const char *glyph = strchr(characters, *text);
    if (!glyph)
    {
      x += glyphAdvance;


      continue;
    }


    const size_t index = glyph - characters;
    for (int row = 0; row < 7; ++row)
    {
      for (int column = 0; column < 5; ++column)
      {
        if (glyphs[index][row] & (1 << (4 - column)))
        {
          for (int pixelY = 0; pixelY < scale; ++pixelY)
          {
            for (int pixelX = 0; pixelX < scale; ++pixelX)
            {
              setClockMaskPixel(
                x + column * scale + pixelX,
                y + row * scale + pixelY
              );
            }
          }
        }
      }
    }


    // Keep the original tighter colon spacing at the smaller scale.
    const bool nextCharacterIsSeparator = *(text + 1) == ':';


    x +=
      glyphAdvance -
      ((*text == ':' || nextCharacterIsSeparator) ? scale : 0);
  }
}

// Compact 4x5 weather letters, matching the clock-screen preview.
int weatherGlyphWidth(char character)
{
  if (character == '.') return 1;
  if (character == ' ') return 2;
  if (character == '-' || character == '*' || character == 'I') return 3;
  return 4;
}

int weatherTextWidth(const char *text, int spacing = 1)
{
  int width = 0;
  for (; *text; ++text) width += weatherGlyphWidth(*text) + spacing;
  return width > 0 ? width - spacing : 0;
}

void drawWeatherText(int x, int y, const char *text, int spacing = 1)
{
  const char characters[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-.* ";
  static const uint8_t glyphs[][5] =
  {
    {6,9,9,9,6}, {4,12,4,4,14}, // 0-1
    {14,1,6,8,15}, {14,1,6,1,14}, // 2-3
    {9,9,15,1,1}, {15,8,14,1,14}, // 4-5
    {7,8,14,9,6}, {15,1,2,4,4}, // 6-7
    {6,9,6,9,6}, {6,9,7,1,14}, // 8-9
    {6,9,15,9,9}, // A
    {14,9,14,9,14}, // B
    {7,8,8,8,7}, // C
    {14,9,9,9,14}, // D
    {15,8,14,8,15}, // E
    {15,8,14,8,8}, // F
    {7,8,11,9,7}, // G
    {9,9,15,9,9}, // H
    {7,2,2,2,7}, // I, 3 pixels wide
    {3,1,1,9,6}, // J
    {9,10,12,10,9}, // K
    {8,8,8,8,15}, // L
    {9,15,15,9,9}, // M
    {9,13,11,9,9}, // N
    {6,9,9,9,6}, // O
    {14,9,14,8,8}, // P
    {6,9,9,11,7}, // Q
    {14,9,14,10,9}, // R
    {7,8,6,1,14}, // S
    {15,6,6,6,6}, // T
    {9,9,9,9,6}, // U
    {9,9,9,6,6}, // V
    {9,9,15,15,9}, // W
    {9,9,6,9,9}, // X
    {9,9,6,6,6}, // Y
    {15,1,6,8,15}, // Z
    {0,0,7,0,0}, // minus, 3 pixels wide
    {0,0,0,0,1}, // decimal point, 1 pixel wide
    {2,5,2,0,0}, // degree, 3 pixels wide
    {0,0,0,0,0} // space, 2 pixels wide
  };
  for (; *text; ++text)
  {
    const int width = weatherGlyphWidth(*text);
    const char *glyph = strchr(characters, *text);
    if (glyph)
      for (int row = 0; row < 5; ++row)
        for (int column = 0; column < width; ++column)
          if (glyphs[glyph - characters][row] & (1 << (width - 1 - column)))
            setClockMaskPixel(x + column, y + row);
    x += width + spacing;
  }
}

void drawTemperatureRows(float currentC, bool currentValid,
                         float maximumC, bool maximumValid, bool showTomorrow)
{
  const char *labels[2] = {"NOW", showTomorrow ? "N MAX" : "MAX"};
  const float temperatures[2] = {currentC, maximumC};
  const bool valid[2] = {currentValid, maximumValid};
  char values[2][16];
  bool negative[2];
  for (int row = 0; row < 2; ++row)
  {
    if (valid[row] && isfinite(temperatures[row]))
    {
      snprintf(values[row], sizeof(values[row]), "%.1f*C", (double)temperatures[row]);
      // Normalize negative zero after rounding to the displayed precision.
      if (strcmp(values[row], "-0.0*C") == 0) strcpy(values[row], "0.0*C");
    }
    else
      strcpy(values[row], "--.-*C");
    negative[row] = valid[row] && isfinite(temperatures[row]) && values[row][0] == '-';
  }

  // Center the actual pair, keeping the original three-pixel gap before the
  // sign. Only an unsigned row gets an empty sign slot when the other is minus.
  const int gap = 3;
  int spacing = 1;
  int labelWidth = 0;
  int valueWidth = 0;
  int signWidth = 0;
  for (;;)
  {
    labelWidth = valueWidth = 0;
    signWidth = (negative[0] || negative[1]) ? weatherGlyphWidth('-') + spacing : 0;
    for (int row = 0; row < 2; ++row)
    {
      const int labelSize = weatherTextWidth(labels[row], spacing);
      const int valueSize = weatherTextWidth(values[row] + (negative[row] ? 1 : 0), spacing);
      if (labelSize > labelWidth) labelWidth = labelSize;
      if (valueSize > valueWidth) valueWidth = valueSize;
    }
    if (labelWidth + gap + signWidth + valueWidth <= PANEL_RES_X || spacing == 0) break;
    spacing = 0;
  }
  const int labelX = (PANEL_RES_X - labelWidth - gap - signWidth
    - valueWidth) / 2;
  const int signX = labelX + labelWidth + gap;
  const int digitX = signX + signWidth;
  for (int row = 0; row < 2; ++row)
  {
    const int y = 12 + row * 6;
    clearClockMaskRows(y, 5);
    drawWeatherText(labelX, y, labels[row], spacing);
    if (negative[row]) drawWeatherText(signX, y, "-", spacing);
    drawWeatherText(digitX, y, values[row] + (negative[row] ? 1 : 0), spacing);
  }
}

const char *weatherConditions(int code)
{
  switch (code)
  {
    case 0: case 1: return "SUNNY";
    case 2: return "PART CLOUD";
    case 3: return "CLOUDY";
    case 45: case 48: return "FOG";
    case 51: case 53: case 55: return "DRIZZLE";
    case 56: case 57: return "FRZ DRIZ";
    case 61: case 63: case 65: return "RAIN";
    case 66: case 67: return "FRZ RAIN";
    case 71: case 73: case 75: case 77: case 85: case 86: return "SNOW";
    case 80: case 81: case 82: return "SHOWERS";
    case 95: case 97: return "T-STORM";
    case 96: case 99: return "STORM HAIL";
    default: return "NO DATA";
  }
}

// Advance the calendar at noon so DST changes cannot skip or repeat a date.
void clockForecastDate(const struct tm &timeInfo, char *date, size_t capacity)
{
  struct tm forecastTime = timeInfo;
  if (timeInfo.tm_hour >= 18)
  {
    forecastTime.tm_mday++;
    forecastTime.tm_hour = 12;
    forecastTime.tm_isdst = -1;
    mktime(&forecastTime);
  }
  strftime(date, capacity, "%Y-%m-%d", &forecastTime);
}

// NOAA solar equations, with the standard 90.833-degree sunrise/sunset zenith.
// https://gml.noaa.gov/grad/solcalc/main.js
bool locationIsNight(double julianDay, double utcMinutes, double latitudeDegrees, double longitudeDegrees)
{
  const double radians = 0.017453292519943295;
  const double latitude = latitudeDegrees * radians;
  const double longitude = longitudeDegrees;
  const double t = (julianDay - 2451545.0) / 36525.0;
  const double meanLongitude = fmod(280.46646 + t * (36000.76983 + t * 0.0003032),
                                    360.0) * radians;
  const double anomaly = (357.52911 + t * (35999.05029 - 0.0001537 * t)) * radians;
  const double eccentricity = 0.016708634 - t * (0.000042037 + 0.0000001267 * t);
  const double center = sin(anomaly) * (1.914602 - t * (0.004817 + 0.000014 * t))
    + sin(2.0 * anomaly) * (0.019993 - 0.000101 * t) + sin(3.0 * anomaly) * 0.000289;
  const double omega = (125.04 - 1934.136 * t) * radians;
  const double apparentLongitude = meanLongitude
    + (center - 0.00569 - 0.00478 * sin(omega)) * radians;
  const double obliquity = (23.0 + (26.0 + (21.448
    - t * (46.8150 + t * (0.00059 - t * 0.001813))) / 60.0) / 60.0
    + 0.00256 * cos(omega)) * radians;
  const double declination = asin(sin(obliquity) * sin(apparentLongitude));
  const double y = pow(tan(obliquity / 2.0), 2.0);
  const double equationOfTime = 4.0 / radians * (y * sin(2.0 * meanLongitude)
    - 2.0 * eccentricity * sin(anomaly)
    + 4.0 * eccentricity * y * sin(anomaly) * cos(2.0 * meanLongitude)
    - 0.5 * y * y * sin(4.0 * meanLongitude)
    - 1.25 * eccentricity * eccentricity * sin(2.0 * anomaly));
  const double solarMinutes = fmod(utcMinutes + equationOfTime + 4.0 * longitude + 1440.0, 1440.0);
  const double hourAngle = (solarMinutes / 4.0 - 180.0) * radians;
  const double sineAltitude = sin(latitude) * sin(declination)
    + cos(latitude) * cos(declination) * cos(hourAngle);
  // Solar altitude handles polar day/night and UTC date crossings without
  // assuming sunrise and sunset both occur inside the same UTC day.
  return sineAltitude < sin(-0.833 * radians);
}

bool isLocationNight(time_t utcNow, const struct tm &utcTime)
{
  WeatherLocation location;
  if (!readWeatherLocation(location)) return false;
  const double julianDay = (double)utcNow / 86400.0 + 2440587.5;
  const double minutes = utcTime.tm_hour * 60.0 + utcTime.tm_min + utcTime.tm_sec / 60.0;
  return locationIsNight(julianDay, minutes, location.latitude, location.longitude);
}


// Both the clock and spectrum follow the same sunset/sunrise brightness schedule.
void updateScheduledBrightness(bool force = false)
{
  if (!ENABLE_DISPLAY_DIMMING) return;

  static uint32_t lastCheckMs = 0;
  static uint8_t scheduledBrightness = MATRIX_BRIGHTNESS_LIGHT;
  const uint32_t now = millis();
  if (force || (uint32_t)(now - lastCheckMs) >= 1000)
  {
    lastCheckMs = now;
    const time_t utcNow = time(nullptr);
    struct tm utcTime;
    // Calculate locally after NTP sync, even while weather/Wi-Fi is unavailable.
    if (internetTimeValid && gmtime_r(&utcNow, &utcTime))
    {
      scheduledBrightness = isLocationNight(utcNow, utcTime)
        ? MATRIX_BRIGHTNESS_DARK : MATRIX_BRIGHTNESS_LIGHT;
    }
  }
  const uint8_t target = wifiConnectionBrightnessActive
    ? WIFI_CONNECTION_BRIGHTNESS : scheduledBrightness;
  if (target != matrixBrightness)
  {
    matrixBrightness = target;
    display->setBrightness8(matrixBrightness);
  }
}

void drawClock()
{
  if (!internetTimeValid) return;

  struct tm timeInfo;
  if (!getLocalTime(&timeInfo, 10)) return;

  const bool showTomorrow = timeInfo.tm_hour >= 18;
  char forecastDate[11];
  clockForecastDate(timeInfo, forecastDate, sizeof(forecastDate));
  static char displayedForecastDate[11] = "";
  static bool displayedTomorrow = false;
  const bool forecastChanged = strcmp(forecastDate, displayedForecastDate) != 0 ||
                               showTomorrow != displayedTomorrow;

  WeatherReading reading;
  uint32_t currentWeatherVersion;
  bool valid;
  portENTER_CRITICAL(&weatherMux);
  reading = latestWeather;
  currentWeatherVersion = weatherVersion;
  valid = weatherValid;
  portEXIT_CRITICAL(&weatherMux);
  const bool timeChanged = timeInfo.tm_min != lastClockMinute;
  const bool outsideChanged = currentWeatherVersion != displayedWeatherVersion;
  const bool textChanged = timeChanged || outsideChanged || forecastChanged;

  if (timeChanged)
  {
    lastClockMinute = timeInfo.tm_min;
    clearClockMaskRows(0, 9);
    char timeString[6];
    strftime(timeString, sizeof(timeString), "%H:%M", &timeInfo);
    // HH:MM occupies 27x7 pixels with a steady colon, centered above the weather.
    drawClockText((PANEL_RES_X - 27) / 2, 2, timeString);
  }

  if (timeChanged || outsideChanged || forecastChanged)
  {
    displayedWeatherVersion = currentWeatherVersion;
    strcpy(displayedForecastDate, forecastDate);
    displayedTomorrow = showTomorrow;
    const DailyForecast *forecast = nullptr;
    if (valid)
      for (int day = 0; day < 2; ++day)
        if (strcmp(forecastDate, reading.forecasts[day].date) == 0)
          forecast = &reading.forecasts[day];
    drawTemperatureRows(reading.currentC, valid,
                        forecast ? forecast->maximumC : NAN, forecast != nullptr, showTomorrow);
    clearClockMaskRows(24, 5);
    char conditions[16];
    snprintf(conditions, sizeof(conditions), "%s%s", showTomorrow ? "N " : "",
             forecast ? weatherConditions(forecast->conditionCode) : "NO DATA");
    const int spacing = weatherTextWidth(conditions) > PANEL_RES_X ? 0 : 1;
    drawWeatherText((PANEL_RES_X - weatherTextWidth(conditions, spacing)) / 2,
                    24, conditions, spacing);
    // Refresh a missing target date; never show a different day's forecast.
    static char requestedDate[11] = "";
    if (!forecast && strcmp(forecastDate, requestedDate) != 0 && weatherTaskHandle)
    {
      strcpy(requestedDate, forecastDate);
      xTaskNotifyGive(weatherTaskHandle);
    }
  }

  renderClockText(textChanged);

  // Start the delay only after the clock has actually been rendered.
  if (!clockDisplayStarted)
  {
    clockDisplayedSinceMs = millis();
    clockDisplayStarted = true;
  }
}


// ============================================================
// ENTER CLOCK MODE
// ============================================================

void enterClockMode()
{
  if (
    clockMode
  )
  {
    return;
  }


  clockMode =
    true;
  updateScheduledBrightness(true);
  clockDisplayStarted = false;


  setAuxiliaryServicesPaused(
    false
  );


  lastClockMinute =
    -1;


  displayedWeatherVersion =
    0;


  display->clearScreen();
  memset(clockTextMask, 0, sizeof(clockTextMask));
  memset(clockPixelColors, 0, sizeof(clockPixelColors));
  memset(clockPastelBubbles, 0, sizeof(clockPastelBubbles));



  Serial.println(
    "CLOCK + WEATHER mode"
  );


  drawClock();
}


// ============================================================
// LEAVE CLOCK MODE
// ============================================================

void leaveClockMode()
{
  if (
    !clockMode
  )
  {
    return;
  }


  clockMode =
    false;
  updateScheduledBrightness(true);


  setAuxiliaryServicesPaused(
    true
  );


  display->clearScreen();


  resetSpectrumDisplayState();


  Serial.println(
    "Audio detected -> SPECTRUM mode"
  );
}


// ============================================================
// UPDATE DISPLAY MODE
// ============================================================

// Apply the stricter threshold before rounding only when leaving the clock.
bool spectrumHasBarAtLeast(float minimumHeight)
{
  for (int band = 0; band < NUM_BANDS; ++band)
  {
    if (bandLevel[band] >= minimumHeight) return true;
  }
  return false;
}

// Count only new samples, excluding the overlapping half of each FFT window.
bool audioConfirmed(uint32_t now)
{
  const uint32_t requiredSamples = (uint32_t)(HIGH_SAMPLE_RATE * CLOCK_EXIT_CONFIRM_MS / 1000);
  if (!confirmedSamples || (uint32_t)(now - lastAudioFrameMs) > CLOCK_EXIT_MAX_GAP_MS)
  {
    audioReturnStartMs = now;
    confirmedSamples = 0;
  }
  lastAudioFrameMs = now;
  confirmedSamples += HIGH_HOP_SIZE;
  return confirmedSamples >= requiredSamples
    && (uint32_t)(now - audioReturnStartMs) >= CLOCK_EXIT_CONFIRM_MS;
}

void updateDisplayMode(bool evaluationValid)
{
  if (
    !ENABLE_CLOCK_SCREEN
  )
  {
    lowSignalStartMs =
      0;


    confirmedSamples = 0;


    if (
      clockMode
    )
    {
      leaveClockMode();
    }


    return;
  }


  if (
    !evaluationValid || !internetTimeValid
  )
  {
    confirmedSamples = 0;
    return;
  }


  uint32_t now =
    millis();


  const float signalThresholdDb = clockMode ? CLOCK_EXIT_DB : CLOCK_ENTER_DB;
  const bool signalDetected = isfinite(frameRmsDb)
    && frameRmsDb > signalThresholdDb
    && spectrumHasBarAtLeast(clockMode ? CLOCK_EXIT_MIN_HEIGHT : 0.5f);


  // ==========================================================
  // SPECTRUM -> CLOCK
  // ==========================================================

  if (
    !clockMode
  )
  {
    confirmedSamples = 0;
    // Require sustained absence of drawable audio, ignoring blank noise frames.
    if (!signalDetected)
    {
      if (
        lowSignalStartMs ==
        0
      )
      {
        lowSignalStartMs =
          now;
      }


      if (
        (uint32_t)(now - lowSignalStartMs) >=
        CLOCK_ENTER_DELAY_MS
      )
      {
        enterClockMode();


        lowSignalStartMs =
          0;
      }
    }

    else
    {
      lowSignalStartMs =
        0;
    }
  }


  // ==========================================================
  // CLOCK -> SPECTRUM
  // ==========================================================

  else
  {
    lowSignalStartMs =
      0;


    if (signalDetected)
    {
      if (audioConfirmed(now))
      {
        leaveClockMode();
        confirmedSamples = 0;
      }
    }
    else
    {
      confirmedSamples = 0;
    }
  }
}


// ============================================================
// DISPLAY SETUP
// ============================================================

void setupDisplay()
{
  HUB75_I2S_CFG mxconfig(
    PANEL_RES_X,
    PANEL_RES_Y,
    PANEL_CHAIN
  );


  mxconfig.gpio.r1 =
    R1_PIN;

  mxconfig.gpio.g1 =
    G1_PIN;

  mxconfig.gpio.b1 =
    B1_PIN;


  mxconfig.gpio.r2 =
    R2_PIN;

  mxconfig.gpio.g2 =
    G2_PIN;

  mxconfig.gpio.b2 =
    B2_PIN;


  mxconfig.gpio.a =
    A_PIN;

  mxconfig.gpio.b =
    B_PIN;

  mxconfig.gpio.c =
    C_PIN;

  mxconfig.gpio.d =
    D_PIN;

  mxconfig.gpio.e =
    E_PIN;


  mxconfig.gpio.clk =
    CLK_PIN;

  mxconfig.gpio.lat =
    LAT_PIN;

  mxconfig.gpio.oe =
    OE_PIN;


  // ==========================================================
  // KNOWN-GOOD FLICKER-FREE CONFIG
  // ==========================================================

  mxconfig.double_buff =
    false;


  mxconfig.i2sspeed =
    HUB75_I2S_CFG::HZ_8M;


  mxconfig.setPixelColorDepthBits(
    8
  );


  mxconfig.min_refresh_rate =
    60;


  // With the SN74HCT245 in the signal path, the opposite clock edge is
  // required. Otherwise column 0 wraps onto the right edge of the panel.
  mxconfig.clkphase =
    false;


  display =
    new MatrixPanel_I2S_DMA(
      mxconfig
    );


  if (
    !display->begin()
  )
  {
    Serial.println(
      "HUB75 allocation failed"
    );


    while (true)
    {
      delay(
        1000
      );
    }
  }


  display->setBrightness8(
    matrixBrightness
  );


  display->clearScreen();


  Serial.print(
    "Matrix refresh: "
  );


  Serial.print(
    display->
    calculated_refresh_rate
  );


  Serial.println(
    " Hz"
  );

  // Matrix GPIOs and DMA are ready, with a cleared frame and brightness set.
  // This is never reached if display->begin() fails.
  ESP_ERROR_CHECK(gpio_set_level(BUFFER_OE_PIN, 0));
}


// ============================================================
// SETUP
// ============================================================

void setup()
{
  // ESP32-S3-DevKitC-1 onboard addressable RGB LED is on GPIO48.
  rgbLedWrite(48, 0, 0, 0);

  // The external pull-up disables the buffers during reset. Preload HIGH
  // before enabling the output to avoid an initial LOW pulse on /OE.
  ESP_ERROR_CHECK(gpio_set_level(BUFFER_OE_PIN, 1));
  ESP_ERROR_CHECK(gpio_set_direction(BUFFER_OE_PIN, GPIO_MODE_OUTPUT));

  Serial.begin(
    115200
  );

  pinMode(BOOT_BUTTON_PIN, INPUT_PULLUP);
  preferencesMutex = xSemaphoreCreateMutex();
  ESP_ERROR_CHECK(preferencesMutex ? ESP_OK : ESP_ERR_NO_MEM);


  delay(
    500
  );


  Serial.println();

  Serial.println(
    "========================================"
  );

  Serial.println(
    "Spectrum + Clock + Local Weather | Firmware v7"
  );

  Serial.println(
    "========================================"
  );


  // ----------------------------------------------------------
  // Matrix
  // ----------------------------------------------------------

  setupDisplay();

  if (xTaskCreatePinnedToCore(bootResetTask, "bootReset", 4096, nullptr, 1, nullptr, 0) != pdPASS)
    Serial.println("Could not start BOOT reset monitor.");
  waitForFactoryResetIfRequested();


  // ----------------------------------------------------------
  // Wi-Fi / NTP / weather
  //
  // Done before starting ADC DMA.
  // ----------------------------------------------------------

  setupInternetServices();
  waitForFactoryResetIfRequested();


  if (ENABLE_CLOCK_SCREEN && internetTimeValid)
  {
    startupAudioDelayActive = true;
    enterClockMode();
  }


  // ----------------------------------------------------------
  // Initialize spectrum state
  // ----------------------------------------------------------

  for (
    int i = 0;
    i < NUM_BANDS;
    i++
  )
  {
    bandLevel[i] =
      0.0f;


    peakLevel[i] =
      0.0f;


    oldHeight[i] =
      0;


    oldPeakY[i] =
      -1;


    rawBandDb[i] =
      -120.0f;
  }


  for (
    int i = 0;
    i < LOW_FFT_SIZE;
    i++
  )
  {
    lowRing[i] =
      0.0f;
  }


  for (
    int i = 0;
    i < HIGH_FFT_SIZE;
    i++
  )
  {
    highWindow[i] =
      0.0f;
  }


  setupLowPassFIR();


  setupInputHighPass();


  prepareBands();


  setupADC_DMA();


  primeAudioWindows();


  lastDynamicsTimeMs =
    millis();


  Serial.println();

  Serial.println(
    "Spectrum analyzer running"
  );


  Serial.println(
    "Bass resolution : 7.8125 Hz/bin"
  );


  Serial.println(
    "Main resolution : 39.06 Hz/bin"
  );


  Serial.print(
    "Internet clock  : "
  );


  Serial.println(
    internetTimeValid
      ? "YES"
      : "NO"
  );


  Serial.print(
    "Weather         : "
  );


  if (
    weatherValid
  )
  {
    Serial.print(
      outsideTemperatureC,
      1
    );


    Serial.println(
      " C"
    );
  }

  else
  {
    Serial.println(
      "not available"
    );
  }


  Serial.print(
    "Clock enter     : "
  );


  Serial.print(
    CLOCK_ENTER_DB,
    1
  );


  Serial.print(
    " dB for "
  );


  Serial.print(
    CLOCK_ENTER_DELAY_MS
  );


  Serial.println(
    " ms"
  );


  Serial.println();
}


// ============================================================
// LOOP
// ============================================================

void serviceSetupSerialCommand()
{
  static char command[8] = {};
  static uint8_t length = 0;
  static bool overflow = false;
  // Bounded, nonblocking work; radio changes remain on the network task.
  for (int count = 0; count < 16 && Serial.available(); ++count)
  {
    const char c = (char)Serial.read();
    if (c == '\r' || c == '\n')
    {
      command[length] = '\0';
      if (!overflow && strcmp(command, "setup") == 0)
      {
        setupPortalRequested.store(true);
        if (weatherTaskHandle) xTaskNotifyGive(weatherTaskHandle);
        Serial.println("Opening Wi-Fi/location setup.");
      }
      length = 0;
      overflow = false;
    }
    else if (length < sizeof(command) - 1) command[length++] = c;
    else overflow = true;
  }
}

void loop()
{
  serviceSetupSerialCommand();
  updateScheduledBrightness();

  // Only setup()/loop() draw to the panel; the recovery task handles Wi-Fi.
  const bool attemptActive = wifiConnectionAttemptActive.load();
  const bool portalActive = wifiPortalActive.load();
  const bool resetActive = preferencesResetRequested.load();
  const bool wifiConnecting = resetActive || portalActive || (WiFi.status() != WL_CONNECTED
    && (attemptActive || !internetTimeValid));
  static bool connectionMessageVisible = false;
  static bool retryMessageVisible = false;
  static bool portalMessageVisible = false;
  static int displayedSetupState = -1;
  static int displayedResetState = -1;
  static bool resetMessageVisible = false;
  if (!resetActive) resetMessageVisible = false;
  if (!wifiConnecting && connectionMessageVisible)
  {
    display->clearScreen();
    wifiConnectionBrightnessActive = false;
    updateScheduledBrightness(true);
    resetSpectrumDisplayState();
    // Force the clock to rebuild its text and redraw every lit pixel.
    lastClockMinute = -1;
    displayedWeatherVersion = 0;
    memset(clockTextMask, 0, sizeof(clockTextMask));
    memset(clockPixelColors, 0, sizeof(clockPixelColors));
    connectionMessageVisible = false;
    portalMessageVisible = false;
  }

  // Keep the startup clock visible before evaluating the GPIO1 audio signal.
  if (
    startupAudioDelayActive
    &&
    clockDisplayStarted
    &&
    (uint32_t)(millis() - clockDisplayedSinceMs) >= STARTUP_AUDIO_DELAY_MS
  )
  {
    startupAudioDelayActive = false;
    lastDynamicsTimeMs = millis();
  }


  // setup() primes the first window. Never reuse a window after a failed read.
  static bool freshAudio = true;
  if (!startupAudioDelayActive && freshAudio) calculateSpectrum();
  const bool overflow = adcOverflow.exchange(false, std::memory_order_relaxed);
  updateDisplayMode(freshAudio && !overflow && !startupAudioDelayActive && !wifiConnecting);


  // ==========================================================
  // DISPLAY
  // ==========================================================

  if (resetActive)
  {
    const int state = factoryResetState.load();
    if (!resetMessageVisible || displayedResetState != state)
    {
      drawFactoryResetStatus(state);
      displayedResetState = state;
      resetMessageVisible = true;
      connectionMessageVisible = true;
      portalMessageVisible = false;
    }
  }
  else if (portalActive)
  {
    const int state = wifiSetupState.load();
    if (!portalMessageVisible || displayedSetupState != state)
    {
      drawWiFiPortal();
      portalMessageVisible = true;
      connectionMessageVisible = true;
      displayedSetupState = state;
    }
  }
  else if (wifiConnecting)
  {
    const bool retryWaiting = !attemptActive;
    if (!connectionMessageVisible || portalMessageVisible || retryMessageVisible != retryWaiting)
    {
      drawWiFiConnecting(retryWaiting);
      connectionMessageVisible = true;
      retryMessageVisible = retryWaiting;
      portalMessageVisible = false;
    }
  }
  else if (clockMode)
  {
    drawClock();
  }
  else
  {
    drawSpectrum();
  }


  // ==========================================================
  // STATUS
  // ==========================================================

  static uint32_t frames =
    0;


  static uint32_t lastTime =
    millis();


  frames++;


  if (
    millis() -
    lastTime >=
    1000
  )
  {
    Serial.print(
      "FPS "
    );


    Serial.print(
      frames
    );


    Serial.print(
      " | RMS "
    );


    Serial.print(
      frameRmsDb,
      1
    );


    Serial.print(
      " | AVG "
    );


    Serial.print(
      programLevelDb,
      1
    );


    Serial.print(
      " | gain "
    );


    if (
      globalGainDb >=
      0.0f
    )
    {
      Serial.print(
        "+"
      );
    }


    Serial.print(
      globalGainDb,
      1
    );


    Serial.print(
      " dB | temp "
    );


    if (
      weatherValid
    )
    {
      Serial.print(
        outsideTemperatureC,
        1
      );


      Serial.print(
        " C"
      );
    }

    else
    {
      Serial.print(
        "N/A"
      );
    }


    Serial.print(
      " | "
    );


    Serial.println(
      clockMode
        ? "CLOCK"
        : "SPECTRUM"
    );


    frames =
      0;


    lastTime +=
      1000;
  }


  // ==========================================================
  // NEXT ADC DMA BLOCK
  // ==========================================================

  freshAudio = advanceAudioWindows();
  if (!freshAudio)
  {
    Serial.println(
      "ADC DMA read failed"
    );


    delay(
      100
    );
  }
}
