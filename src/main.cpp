// pio run --target upload  --environment esp32s3_seed  # USB
// pio run --target uploadfs  --environment esp32s3_seed  # USB

// wenn es nur ein Environment gibt, kann man auch einfach nur pio run --target upload
// pio run --target upload  
// pio run --target uploadfs  

// nur firmware.bin und littlefs bauen:
// pio run --target buildfs
// pio run --target build


#include <WiFi.h>
#include <WiFiUdp.h>
#include <ETH.h>
#include <DNSServer.h>
#include <WebServer.h>
#include "FS.h"
#include "LittleFS.h"
#include <ArduinoJson.h>
#include <stdlib.h>
#include <time.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <Update.h>
#include "esp_ota_ops.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include "lwip/netif.h"
#include "lwip/etharp.h"
#include "lwip/tcpip.h"
#include "lwip/ip4_addr.h"

// WiFi Configuration - Runtime variables
String ap_ssid = "PLC-Control";
String ap_password = "plc123456";
String systemName = "SVM PLC Control";
String plcSerialNumber = "";
String sta_ssid = "";
String sta_password = "";
bool wifi_ap_enabled = true;
bool wifi_sta_enabled = false;

// Preferences object for persistent storage
Preferences preferences;

// Network configuration state
bool lan_dhcp_enabled = true;
String lan_ip = "192.168.1.50";
String lan_gateway = "192.168.1.1";
String lan_subnet = "255.255.255.0";
String lan_dns1 = "8.8.8.8";
String lan_dns2 = "8.8.4.4";

// Hardware Configuration
// #define PLC_SERIAL_RX 16
// #define PLC_SERIAL_TX 17
#define PLC_BAUD_RATE 115200
#define PLC_UART_RX_PIN 5
#define PLC_UART_TX_PIN 17
// WT32-ETH01 LAN8720 wiring
constexpr eth_phy_type_t ETH_PHY_TYPE_CFG = ETH_PHY_LAN8720;
constexpr int ETH_PHY_ADDR_CFG = 1;
constexpr int ETH_PHY_MDC_CFG = 23;
constexpr int ETH_PHY_MDIO_CFG = 18;
constexpr int ETH_PHY_POWER_CFG = 16;
constexpr eth_clock_mode_t ETH_CLK_MODE_CFG = ETH_CLOCK_GPIO0_IN;
#define LED_RED   21 //4  // red LED on esp32-2432s028
#define LED_GREEN 21 // 16   // green LED on esp32-2432s028
#define LED_BLUE  21 //17    // blue LED on esp32-2432s028

// Firmware version: set in version.txt, passed in by scripts/version.py (platformio.ini)
#ifndef FW_VERSION
#define FW_VERSION "dev"
#endif

// Communication settings
#define COMMAND_TIMEOUT 100
// SET / GET of one channel: the PLC answers within its own cycle (measured up to ~75 ms for '?',
// more while modules are busy) - 100 ms was too short and made /api/set fail now and then
#define SET_COMMAND_TIMEOUT 500
#define MAX_RESPONSE_LENGTH 1024
#define MAX_MULTILINE_RESPONSE_LENGTH 8192   // LIST / ? with many modules
#define HEARTBEAT_INTERVAL 30000

WebServer server(80);
DNSServer dnsServer;
HardwareSerial plcSerial(2);

// Global state
bool plcConnected = false;
unsigned long lastPlcCommunication = 0;
String lastPlcResponse = "";

// Cached PLC snapshot for read-only API endpoints
struct PlcSnapshot {
  bool valid = false;
  uint32_t sequence = 0;
  uint32_t updatedAtMs = 0;
  String listData = "";
  String valuesData = "";
  std::vector<String> moduleNames;
};

SemaphoreHandle_t plcSnapshotMutex = nullptr;
SemaphoreHandle_t plcSerialMutex = nullptr;
PlcSnapshot plcSnapshot;
TaskHandle_t plcPollTaskHandle = nullptr;

// Background poll settings (Preferences namespace "plc", see /api/plc/timing)
#define PLC_POLL_INTERVAL_DEFAULT_MS 95   // default poll period (10 Hz clients always get fresh data)
uint32_t plcPollIntervalMs = PLC_POLL_INTERVAL_DEFAULT_MS;     // target period of the '?' poll; 0 = as fast as possible
uint32_t plcIdleEndMs = 50;           // fallback end of a LIST/? reply when no '>' prompt arrives
const uint32_t PLC_POLL_MIN_GAP_MS = 5;   // pause between polls so web requests get the UART

// Poll statistics, protected by plcSnapshotMutex
struct PlcPollStats {
  uint32_t sinceMs = 0;
  uint32_t polls = 0;
  uint32_t errors = 0;
  uint32_t lists = 0;
  uint32_t lastQueryMs = 0;
  uint32_t minQueryMs = 0;
  uint32_t maxQueryMs = 0;
  uint64_t sumQueryMs = 0;
  uint32_t lastListMs = 0;
  uint32_t lastIntervalMs = 0;
  uint32_t minIntervalMs = 0;
  uint32_t maxIntervalMs = 0;
  uint64_t sumIntervalMs = 0;
  uint32_t intervals = 0;
  uint32_t lastBytes = 0;
  uint16_t valueLines = 0;
  uint16_t modules = 0;
  uint32_t promptEnds = 0;
  uint32_t idleEnds = 0;
  float sumFirstByteMs = 0;
  float maxFirstByteMs = 0;
  float sumTransferMs = 0;
  float maxTransferMs = 0;
};
PlcPollStats plcPollStats;

std::vector<String> cachedModuleNames;
String cachedPlcListData = "";
String cachedPlcValuesData = "";
bool moduleConfigCached = false;
bool plcDataCacheValid = false;
unsigned long lastPlcDataRefresh = 0;
const unsigned long PLC_DATA_CACHE_INTERVAL = 250;
bool ledState = false;
unsigned long lastHeartbeat = 0;
unsigned long lastWiFiCheck = 0;
unsigned long lastWiFiReconnect = 0;
unsigned long lastAutoConnectAttempt = 0;
bool ethernetActive = false;
bool ethernetLinkUp = false;
bool wifiApStarted = false;
unsigned long wifiApStartedAt = 0;
bool firmwareUpdateReadyToReboot = false;
String firmwareUpdateMessage = "";
bool filesystemUpdateReadyToReboot = false;
String filesystemUpdateMessage = "";
bool plcStartupRetryActive = false;
bool plcStartupWaitingForClient = true;
unsigned long plcStartupRetryDeadline = 0;
unsigned long plcStartupRetryLastAttempt = 0;
bool simulatorActive = false;

String fallbackApSsid();
String buildApSsid(const String& plcIdnResponse = "");
void updateAccessPointSsid();
void maintainAccessPoint();
bool extractPlcSerialFromIdn(const String& response);
void plcPollTask(void* parameter);
void loadPlcPollConfig();
void savePlcPollConfig();
uint16_t countPlcValueLines(const String& data);

constexpr uint16_t UDP_BROADCAST_PORT = 30718;
const uint8_t UDP_BROADCAST_REQUEST[4] = {0x00, 0x00, 0x00, 0xF6};
const uint8_t UDP_BROADCAST_REPLY_HEADER[4] = {0x00, 0x00, 0x00, 0xF8};
WiFiUDP udpBroadcast;

struct ChannelListEntry {
  int moduleNo;
  int channelNo;
  String type;
  String name;
  String unit;
  float offset;
  float scale;
};

std::vector<ChannelListEntry> channelListEntries;
bool channelListLoaded = false;
File channelListUploadFile;
bool channelListUploadAccepted = false;

#define WIFI_CHECK_INTERVAL 10000      // Check WiFi every 10 seconds
#define WIFI_RECONNECT_INTERVAL 30000   // Wait 30 seconds between reconnect attempts
#define AUTO_CONNECT_RETRY_INTERVAL 30000
#define PLC_STARTUP_RETRY_INTERVAL 5000
#define PLC_STARTUP_RETRY_WINDOW 20000
#define PLC_STARTUP_STABILIZATION_DELAY 3000
#define WIFI_AP_START_GRACE_PERIOD 60000

// PLC Communication Class
class PLCController {
private:
  String commandBuffer = "";
  bool waitingForResponse = false;
  unsigned long commandStartTime = 0;
  int consecutiveQueryErrors = 0;

  void trackQueryHealth(const String& command, const String& response) {
    String cmdUpper = command;
    cmdUpper.toUpperCase();
    cmdUpper.trim();

    if (cmdUpper != "?") {
      return;
    }

    bool queryFailed = (response.length() == 0 || response.startsWith("ERROR"));
    if (queryFailed) {
      consecutiveQueryErrors++;
      Serial.println("[PLC] '?' error " + String(consecutiveQueryErrors) + "/3");
      if (consecutiveQueryErrors >= 3) {
        plcConnected = false;
        Serial.println("[PLC] 3 consecutive '?' errors -> plcConnected=false");
      }
    } else {
      consecutiveQueryErrors = 0;
    }
  }
  
public:
  bool initializeSerial() {
#if defined(ARDUINO_WT32_ETH01)
    plcSerial.begin(PLC_BAUD_RATE, SERIAL_8N1, PLC_UART_RX_PIN, PLC_UART_TX_PIN);
#else
    plcSerial.begin(PLC_BAUD_RATE);
#endif
    // Serial.println("PLC UART initialized");
    return true;
  }

  bool enterControlMode() {
    // Clear any accumulated UART chatter first.
    while (plcSerial.available()) {
      plcSerial.read();
    }

    // Send the control-mode wake-up , then discard any immediate response
    // that the PLC emits while changing mode.
    plcSerial.print("*IDN?");
    plcSerial.print("\r\n");
    delay(10);

    unsigned long start = millis();
    while (millis() - start < 50) {
      while (plcSerial.available()) {
        plcSerial.read();
      }
      delay(1);
    }

    return true;
  }
  
  bool connectToPLC() {
    bool success = false;
    bool lockHeld = false;

    if (plcSerialMutex != nullptr) {
      lockHeld = (xSemaphoreTake(plcSerialMutex, portMAX_DELAY) == pdTRUE);
    }

    Serial.println("[PLC] connectToPLC() start");

    // Some PLCs emit startup text on the UART until control mode is entered.
    enterControlMode();
    delay(100);

    // Give the PLC a couple of chances to answer after startup chatter.
    for (int probe = 0; probe < 3; probe++) {
      Serial.println("[PLC] probe " + String(probe + 1) + "/3");
      String response = sendCommandInternal("*IDN?", 1000);
      Serial.println("[PLC] probe response: " + response);
      if (response.length() > 0 && !response.startsWith("ERROR")) {
        extractPlcSerialFromIdn(response);
        updateAccessPointSsid();
        plcConnected = true;
        consecutiveQueryErrors = 0;
        lastPlcCommunication = millis();
        plcStartupRetryActive = false;
        plcStartupRetryDeadline = 0;
        plcStartupRetryLastAttempt = 0;
        success = true;
        break;
      }

      // Clear any partial input and give the PLC a moment before retrying.
      while (plcSerial.available()) {
        char c = plcSerial.read();
        Serial.print("[PLC] drain:");
        Serial.write(c);
        Serial.println();
      }
      delay(250);
    }

    if (plcSerialMutex != nullptr && lockHeld) {
      xSemaphoreGive(plcSerialMutex);
    }

    if (success) {
      Serial.println("[PLC] connect success");
    } else {
      Serial.println("[PLC] connect failed");
    }
    return success;
  }

  bool autoConnect() {
    Serial.println("[PLC] autoConnect() called");
    if (plcConnected) {
      Serial.println("[PLC] already connected, skipping");
      return true;
    }

    for (int attempt = 1; attempt <= 3; attempt++) {
      Serial.println("[PLC] auto-connect attempt " + String(attempt) + "/3");
      if (connectToPLC()) {
        Serial.println("[PLC] auto-connect succeeded");
        return true;
      }
      delay(500);
    }

    Serial.println("[PLC] auto-connect failed");
    return false;
  }
  
  void disconnectFromPLC() {
    plcConnected = false;
    consecutiveQueryErrors = 0;
    Serial.println("[PLC] disconnectFromPLC() called");
  }
  
  String sendCommandInternal(String command, int timeout = COMMAND_TIMEOUT) {
    if (!plcConnected && command != "*IDN?") {
      return "ERROR: PLC not connected";
    }

    // Clear any pending data
    while (plcSerial.available()) {
      plcSerial.read();
    }

    // Send command
    plcSerial.print(command);
    if (!command.endsWith("\r\n") && !command.endsWith("\r")) {
      plcSerial.print("\r\n");
    }

    // Determine if this is a multi-line command (case-insensitive)
    String cmdUpper = command;
    cmdUpper.toUpperCase();
    cmdUpper.trim();
    bool isMultiLineCommand = (cmdUpper == "LIST" || cmdUpper == "?");

    if (isMultiLineCommand) {
      String response = readMultiLineResponse(command, timeout);
      trackQueryHealth(command, response);
      return response;
    }

    // Wait for single-line response
    String response = "";
    unsigned long startTime = millis();

    while (millis() - startTime < timeout) {
      if (plcSerial.available()) {
        char c = plcSerial.read();
        response += c;

        // Check for common terminators
        if (response.endsWith("\r\n") || response.endsWith("\n") ||
            response.endsWith("OK") || response.endsWith("ERROR")) {
          break;
        }

        // Prevent buffer overflow
        if (response.length() > MAX_RESPONSE_LENGTH) {
          break;
        }
      }
      delay(1);
    }

    response.trim();
    if (response.length() > 0) {
      lastPlcCommunication = millis();
    } else {
      return "ERROR: Command timeout";
    }

    lastPlcResponse = response;
    trackQueryHealth(command, response);
    return response;
  }

  // Timing of one LIST / ? reply. Copied while the UART lock is still held,
  // so another task's command cannot overwrite it before the caller reads it.
  struct ReplyInfo {
    bool endedByPrompt = false;
    float firstByteMs = 0;
    float transferMs = 0;
  };

  String sendCommand(String command, int timeout = COMMAND_TIMEOUT, ReplyInfo* info = nullptr) {
    bool lockHeld = false;
    if (plcSerialMutex != nullptr) {
      lockHeld = (xSemaphoreTake(plcSerialMutex, portMAX_DELAY) == pdTRUE);
    }

    String result = sendCommandInternal(command, timeout);
    if (info != nullptr) {
      info->endedByPrompt = lastReplyEndedByPrompt;
      info->firstByteMs = lastReplyFirstByteMs;
      info->transferMs = lastReplyTransferMs;
    }

    if (plcSerialMutex != nullptr && lockHeld) {
      xSemaphoreGive(plcSerialMutex);
    }

    return result;
  }

  // LIST / ? replies end with a line that only holds the '>' prompt.
  // The read stops as soon as that prompt arrives; the UART idle time
  // (plcIdleEndMs) is only a fallback when no prompt is seen.
  static bool endsWithPrompt(const String& s) {
    int i = (int)s.length() - 1;
    while (i >= 0 && (s[i] == '\r' || s[i] == '\n' || s[i] == ' ' || s[i] == '\t')) i--;
    if (i < 1 || s[i] != '>') return false;
    int j = i - 1;
    while (j >= 0 && (s[j] == ' ' || s[j] == '\t')) j--;
    if (j < 0 || (s[j] != '\n' && s[j] != '\r')) return false;
    // a lone leftover prompt is not a reply: data must precede the prompt line
    while (j >= 0 && isspace((unsigned char)s[j])) j--;
    return j >= 0;
  }

  bool lastReplyEndedByPrompt = false;
  float lastReplyFirstByteMs = 0;    // command sent -> first reply byte (PLC reaction time)
  float lastReplyTransferMs = 0;     // first byte -> end of reply

  String readMultiLineResponse(String command, int timeout) {
    String response;
    response.reserve(1024);
    unsigned long startTime = millis();
    unsigned long lastDataTime = startTime;
    bool receivedData = false;
    lastReplyEndedByPrompt = false;
    lastReplyFirstByteMs = 0;
    lastReplyTransferMs = 0;
    uint32_t startUs = micros();
    uint32_t firstUs = 0;

    while (millis() - startTime < (unsigned long)timeout) {
      int avail = plcSerial.available();
      if (avail > 0) {
        if (!receivedData) {
          firstUs = micros();
          lastReplyFirstByteMs = (firstUs - startUs) / 1000.0f;
        }
        while (avail-- > 0) {
          response += (char)plcSerial.read();
        }
        receivedData = true;
        lastDataTime = millis();
        if (response.length() > MAX_MULTILINE_RESPONSE_LENGTH) {
          break;
        }
        if (endsWithPrompt(response)) {
          lastReplyEndedByPrompt = true;
          break;
        }
      } else {
        if (receivedData && millis() - lastDataTime > plcIdleEndMs) {
          break;
        }
        delay(1);
      }
    }

    if (receivedData) {
      lastReplyTransferMs = (micros() - firstUs) / 1000.0f;
    }

    response.trim();
    if (response.length() > 0) {
      lastPlcCommunication = millis();
    } else if (receivedData) {
      // Data was seen but trimmed away; return empty rather than timeout.
      return "";
    } else {
      return "ERROR: Command timeout";
    }

    lastPlcResponse = response;
    return response;   // health tracking is done by sendCommandInternal
  }
  
  void setPlcClock() {
    struct tm timeinfo;
    if (!getLocalTime(&timeinfo)) {
      // Serial.println("Failed to obtain time");
      return;
    }
    
    // Format and send TIME command
    char timeCmd[50];
    sprintf(timeCmd, "TIME %02d %02d %02d\r\n", 
            timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);
    sendCommand(timeCmd, 2000);
    
    delay(100);
    
    // Format and send DATE command  
    char dateCmd[50];
    sprintf(dateCmd, "DATE %02d %02d %02d\r", 
            timeinfo.tm_mday, timeinfo.tm_mon + 1, timeinfo.tm_year - 100);
    sendCommand(dateCmd, 2000);
    
    // Serial.println("PLC clock set to current time");
  }
  
  bool isConnected() {
    return plcConnected;
  }
  
  void heartbeat() {
    if (!plcConnected) {
      return;
    }

    Serial.println("[PLC] heartbeat tick");

    if (millis() - lastHeartbeat > HEARTBEAT_INTERVAL) {
      lastHeartbeat = millis();

      // Skip aggressive heartbeat checks while the startup retry window is still active.
      if (plcStartupRetryActive) {
        return;
      }

      String response = sendCommand("*IDN?", 1000);
      if (response.startsWith("ERROR") || response.length() == 0) {
        // Only mark disconnected if we have been quiet for a long time.
        if (millis() - lastPlcCommunication > 60000) {
          plcConnected = false;
          Serial.println("PLC heartbeat failed; marking disconnected");
        }
      }
    }
  }
};


PLCController plc;

// Pressure regulation: all I/O is performed by plcPollTask(), sharing the
// existing PLC serial mutex and background poll cycle.
static bool pressureValveState = false;
static bool pressureValveStateKnown = false;

bool writePressureValve(bool open) {
  if (!plc.isConnected()) {
    pressureValveStateKnown = false;
    return false;
  }

  String command = String("SET 0 5 ") + (open ? "1" : "0");
  String response = plc.sendCommand(command, SET_COMMAND_TIMEOUT);
  if (response.length() == 0 || response.startsWith("ERROR")) {
    pressureValveStateKnown = false;
    Serial.println("[PRESSURE] DO5 command failed: " + response);
    return false;
  }

  pressureValveState = open;
  pressureValveStateKnown = true;
  Serial.println(String("[PRESSURE] Valve ") + (open ? "ON" : "OFF"));
  return true;
}

bool parsePressureValue(String value, float& parsed) {
  value.trim();
  if (value.length() == 0) return false;
  char* end = nullptr;
  parsed = strtof(value.c_str(), &end);
  return end != value.c_str() && end != nullptr && *end == '\0' && isfinite(parsed);
}

void updatePressureValveControl(bool queryOk, const String& valuesData,
                                const std::vector<String>& moduleNames) {
  if (!plc.isConnected()) {
    pressureValveStateKnown = false;
    pressureValveState = false;
    return;
  }

  bool sensorValid = queryOk;
  float pressure1 = 0.0f;
  float pressure2 = 0.0f;
  bool pressureModuleFound = false;

  if (sensorValid) {
    int pressureModuleId = -1;
    for (size_t i = 0; i < moduleNames.size(); ++i) {
      String name = moduleNames[i];
      name.toUpperCase();
      if (name.startsWith("AI2_P")) {
        pressureModuleId = (int)i;
        break;
      }
    }

    std::vector<String> valueLines;
    int pos = 0;
    while (pos < valuesData.length()) {
      int end = valuesData.indexOf('\n', pos);
      if (end < 0) end = valuesData.length();
      String line = valuesData.substring(pos, end);
      line.replace("\r", "");
      line.trim();
      pos = end + 1;
      if (line.length() > 0 && line != ">") valueLines.push_back(line);
    }

    // The first non-empty line is the PLC timestamp; following lines map to LIST IDs.
    if (pressureModuleId >= 0 && pressureModuleId + 1 < (int)valueLines.size()) {
      String pressureLine = valueLines[pressureModuleId + 1];
      int tab = pressureLine.indexOf('\t');
      if (tab >= 0) {
        String first = pressureLine.substring(0, tab);
        String second = pressureLine.substring(tab + 1);
        int nextTab = second.indexOf('\t');
        if (nextTab >= 0) second = second.substring(0, nextTab);
        pressureModuleFound = parsePressureValue(first, pressure1) &&
                              parsePressureValue(second, pressure2);
      }
    }
    sensorValid = pressureModuleFound;
  }

  // Any invalid/missing sensor data is fail-safe OFF.
  bool desiredState = false;
  if (sensorValid) {
    if (pressure1 > 100.0f || pressure2 > 100.0f) {
      desiredState = true;
    } else if (pressure1 < 50.0f && pressure2 < 50.0f) {
      desiredState = false;
    } else {
      // Hysteresis band: retain the last confirmed state; after restart default OFF.
      desiredState = pressureValveStateKnown ? pressureValveState : false;
    }
  }

  if (!pressureValveStateKnown || desiredState != pressureValveState) {
    writePressureValve(desiredState);
  }
}

bool extractPlcSerialFromIdn(const String& response) {
  if (response.length() == 0) {
    return false;
  }

  String idnUpper = response;
  idnUpper.toUpperCase();
  int serialMarker = idnUpper.indexOf("S/N:");
  if (serialMarker < 0) {
    return false;
  }

  plcSerialNumber = response.substring(serialMarker + 4);
  plcSerialNumber.trim();
  int separator = plcSerialNumber.indexOf(' ');
  if (separator > 0) {
    plcSerialNumber = plcSerialNumber.substring(0, separator);
  }
  return plcSerialNumber.length() > 0;
}

String getUdpIdnPayload() {
  String payload;
  if (!plc.isConnected() && !plc.connectToPLC()) {
    payload = "SVM PLC SN: 00000 - FW: unknown";
  } else {
    String response = plc.sendCommand("*IDN?", 1000);
    if (response.length() == 0 || response.startsWith("ERROR")) {
      payload = "SVM PLC SN: 00000 - FW: unknown";
    } else {
      response.trim();
      payload = response;
    }
  }

  String trimmedSystemName = systemName;
  trimmedSystemName.trim();
  if (trimmedSystemName.length() > 0 && trimmedSystemName != "SVM PLC Control") {
    payload += " : " + trimmedSystemName;
  }
  return payload;
}

bool isUdpBroadcastRequest(const uint8_t* data, size_t length) {
  return length == sizeof(UDP_BROADCAST_REQUEST) &&
         memcmp(data, UDP_BROADCAST_REQUEST, sizeof(UDP_BROADCAST_REQUEST)) == 0;
}

void handleUdpBroadcast() {
  int packetSize = udpBroadcast.parsePacket();
  if (packetSize <= 0) {
    return;
  }

  uint8_t packet[64];
  size_t len = udpBroadcast.read(packet, sizeof(packet));
  if (len == 0) {
    return;
  }

  if (!isUdpBroadcastRequest(packet, len)) {
    return;
  }

  IPAddress remoteIp = udpBroadcast.remoteIP();
  uint16_t remotePort = udpBroadcast.remotePort();
  String idnPayload = getUdpIdnPayload();

  const size_t maxReplyLength = 64;
  uint8_t reply[maxReplyLength];
  memset(reply, 0, sizeof(reply));
  memcpy(reply, UDP_BROADCAST_REPLY_HEADER, sizeof(UDP_BROADCAST_REPLY_HEADER));

  size_t payloadLength = idnPayload.length();
  if (payloadLength > maxReplyLength - sizeof(UDP_BROADCAST_REPLY_HEADER)) {
    payloadLength = maxReplyLength - sizeof(UDP_BROADCAST_REPLY_HEADER);
  }

  for (size_t i = 0; i < payloadLength; ++i) {
    reply[sizeof(UDP_BROADCAST_REPLY_HEADER) + i] = (uint8_t)idnPayload.charAt(i);
  }

  udpBroadcast.beginPacket(remoteIp, remotePort);
  udpBroadcast.write(reply, sizeof(UDP_BROADCAST_REPLY_HEADER) + payloadLength);
  udpBroadcast.endPacket();

  Serial.printf("[UDP] request from %s:%u matched 00 00 00 F6 -> sent 00 00 00 F8 %s\n",
                remoteIp.toString().c_str(), remotePort, idnPayload.c_str());
}

// Function declarations
String buildDeviceHostname();
void loadSystemNameConfig();
void saveSystemNameConfig();
void initializeEthernet();
bool networkIsConnected();
String getNetworkIP();
String getNetworkMacAddress();
String getNetworkSSID();
int getNetworkRSSI();
int getNetworkStatusCode();
String getNetworkStatusText();
String getNetworkModeName();
void setupWiFi();
void setupOTA();
void setupWebServer();
void setupAPIEndpoints();
void handleFileUpload();
void handleFirmwareUpload();
void handleFilesystemUpload();
String safeUpdateErrorString();
bool loadChannelListEntries();
const ChannelListEntry* findChannelListEntry(int moduleNo, int channelNo);

// HTML Content (compressed/minified version)
const char* html_content = R"rawliteral(
<!DOCTYPE html>
<html><head><meta charset="UTF-8"><meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>PLC Control - SVM-PLC</title>
<script>
// Note: This would contain the compressed version of plc_control_esp32.html
// For development, ESP32 can serve the full HTML file from LittleFS
window.location = '/plc_control_esp32.html';
</script>
</head><body>Loading PLC Control Interface...</body></html>
)rawliteral";

// ---------------------------------------------------------------------------
// Firmware rollback after a network update
//
// The bootloader of arduino-esp32 2.0.x has app rollback enabled. A new
// firmware written by /api/firmware/update starts in state PENDING_VERIFY;
// if it reboots before it is confirmed (crash, watchdog, power loss), the
// bootloader starts the previous firmware again. The Arduino core confirms
// every firmware immediately unless verifyRollbackLater() returns true - we
// confirm only when the network works:
//   - link up and an IP address (DHCP, static or link-local) for 20 s -> confirmed
//   - link up but still no IP address after 120 s -> back to the previous firmware
//   - no link at all: confirmed after 300 s (cannot be checked)
// ---------------------------------------------------------------------------
extern "C" bool verifyRollbackLater() {
  return true;
}

bool otaPendingVerify = false;
unsigned long otaNetworkOkSince = 0;

void initOtaRollbackCheck() {
  const esp_partition_t* running = esp_ota_get_running_partition();
  esp_ota_img_states_t state;
  if (running != nullptr && esp_ota_get_state_partition(running, &state) == ESP_OK &&
      state == ESP_OTA_IMG_PENDING_VERIFY) {
    otaPendingVerify = true;
    Serial.println("[OTA] new firmware " FW_VERSION " - confirmed when the network works");
  }
}

void maintainOtaRollback() {
  if (!otaPendingVerify) {
    return;
  }
  unsigned long now = millis();
  bool link = ethernetActive && ETH.linkUp();
  bool networkOk = link && (uint32_t)ETH.localIP() != 0;
  if (!networkOk) {
    otaNetworkOkSince = 0;
  } else if (otaNetworkOkSince == 0) {
    otaNetworkOkSince = now;
  }
  if ((networkOk && now - otaNetworkOkSince >= 20000UL) || (!link && now >= 300000UL)) {
    esp_ota_mark_app_valid_cancel_rollback();
    otaPendingVerify = false;
    Serial.println("[OTA] firmware " FW_VERSION " confirmed");
    return;
  }
  if (link && !networkOk && now >= 120000UL) {
    Serial.println("[OTA] no IP address with the new firmware - returning to the previous firmware");
    delay(100);
    esp_ota_mark_app_invalid_rollback_and_reboot();
  }
}

void setup() {
  // Initialize UART0 for debug output on WT32-ETH01
#if defined(ARDUINO_WT32_ETH01)
  Serial.begin(115200, SERIAL_8N1, RXD0, TXD0);
#else
  Serial.begin(115200);
#endif
  delay(1000);
  
  Serial.println("\n\n======================");
  Serial.println("SVM PLC Control " FW_VERSION);
  initOtaRollbackCheck();
  Serial.println("======================");
  
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  digitalWrite(LED_RED, HIGH);
  digitalWrite(LED_GREEN, HIGH);
  digitalWrite(LED_BLUE, HIGH);
  
  Serial.println("Initializing LittleFS...");
  
  // Initialize LittleFS
  if (!LittleFS.begin(true)) {
    Serial.println("ERROR: LittleFS initialization failed");
    return;
  }
  Serial.println("LittleFS initialized successfully");
  loadChannelListEntries();
  
  loadSystemNameConfig();

  // Initialize PLC communication
  Serial.println("Initializing PLC serial...");
  plc.initializeSerial();

  // Setup WiFi
  setupWiFi();
  
  // Setup OTA updates
  setupOTA();
  
  // Setup NTP for time synchronization
  configTime(0, 0, "pool.ntp.org", "time.nist.gov");
  
  // Setup web server routes
  Serial.println("Setting up web server...");
  setupWebServer();
  
  udpBroadcast.begin(UDP_BROADCAST_PORT);
  Serial.println("UDP listener active on port " + String(UDP_BROADCAST_PORT));

  server.begin();

  if (plcSnapshotMutex == nullptr) {
    plcSnapshotMutex = xSemaphoreCreateMutex();
  }
  if (plcSerialMutex == nullptr) {
    plcSerialMutex = xSemaphoreCreateMutex();
  }

  loadPlcPollConfig();
  if (plcSnapshotMutex != nullptr) {
    xTaskCreatePinnedToCore(plcPollTask, "plcPollTask", 8192, nullptr, 2, &plcPollTaskHandle, 1);
    Serial.println("[PLC] background polling task started");
  }

  plcStartupWaitingForClient = false;
  plcStartupRetryActive = true;
  plcStartupRetryDeadline = millis() + PLC_STARTUP_RETRY_WINDOW;
  plcStartupRetryLastAttempt = 0;
  Serial.println("Starting PLC auto-connect retries immediately...");
  delay(3000);
  
  Serial.println("\n======================");
  Serial.println("SERVER STARTED!");
  Serial.println("======================");
  if (ethernetActive && ETH.linkUp()) {
    Serial.println("Ethernet IP: " + ETH.localIP().toString());
  } else if (wifi_ap_enabled) {
    Serial.println("Access Point: " + ap_ssid);
    Serial.println("AP IP: " + WiFi.softAPIP().toString());
  }
  if (!ethernetActive && wifi_sta_enabled && WiFi.status() == WL_CONNECTED) {
    Serial.println("Station IP: " + WiFi.localIP().toString());
  }
  Serial.println("======================\n");
}

void initializeEthernet() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true);
  WiFi.config(INADDR_NONE, INADDR_NONE, INADDR_NONE);     
  String hostname = buildDeviceHostname();
  WiFi.setHostname(hostname.c_str());
  ETH.setHostname(hostname.c_str());
  ArduinoOTA.setHostname(hostname.c_str());

  Serial.println("Initializing Ethernet for WT32-ETH01...");
  Serial.println("Hostname: " + hostname);
  Serial.printf("ETH config: phy=%d mdc=%d mdio=%d power=%d clk=GPIO0_IN\n",
    ETH_PHY_ADDR_CFG, ETH_PHY_MDC_CFG, ETH_PHY_MDIO_CFG, ETH_PHY_POWER_CFG);
  Serial.println("LAN mode: " + String(lan_dhcp_enabled ? "DHCP" : "Static"));
  if (lan_dhcp_enabled) {
    Serial.println("LAN DHCP enabled; static IP values will be ignored.");
  }

  pinMode(ETH_PHY_POWER_CFG, OUTPUT);
  digitalWrite(ETH_PHY_POWER_CFG, LOW);
  delay(200);
  digitalWrite(ETH_PHY_POWER_CFG, HIGH);
  delay(1000);

  if (!lan_dhcp_enabled) {
    IPAddress ip, gateway, subnet, dns1, dns2;
    if (ip.fromString(lan_ip) && gateway.fromString(lan_gateway) && subnet.fromString(lan_subnet) && dns1.fromString(lan_dns1) && dns2.fromString(lan_dns2)) {
      ETH.config(ip, gateway, subnet, dns1, dns2);
      Serial.println("Static LAN addresses configured");
    } else {
      Serial.println("Invalid static LAN configuration, falling back to DHCP");
      lan_dhcp_enabled = true;
    }
  }

  ethernetActive = ETH.begin(
    ETH_PHY_TYPE_CFG,
    ETH_PHY_ADDR_CFG,
    ETH_PHY_MDC_CFG,
    ETH_PHY_MDIO_CFG,
    ETH_PHY_POWER_CFG,
    ETH_CLK_MODE_CFG
  );

  delay(2000);
  ETH.setHostname(hostname.c_str());
  ethernetLinkUp = ETH.linkUp();
  Serial.println("Ethernet Hostname: " + String(ETH.getHostname()));
  Serial.println("Ethernet initialization complete");
  Serial.println("Ethernet link: " + String(ethernetLinkUp ? "up" : "down"));
  if (ethernetActive) {
    Serial.println("Ethernet active flag: true");
    Serial.println("Ethernet IP: " + ETH.localIP().toString());
  } else {
    Serial.println("Ethernet active flag: false");
  }

  if (!ethernetLinkUp) {
    Serial.println("PHY did not establish link.");
  }
}

// ---------------------------------------------------------------------------
// Link-local fallback address (Auto-IP like RFC 3927)
//
// DHCP enabled but no answer within AUTOIP_DHCP_TIMEOUT_MS after link up:
// the PLC takes an address 169.254.1.0 - 169.254.254.255 / 255.255.0.0.
// Uniqueness:
//  1. the candidate is derived from the MAC address (FNV hash) - every unit
//     starts with its own, reproducible address;
//  2. before it is used, it is probed with ARP (AUTOIP_PROBE_COUNT requests);
//     if any device answers, the next candidate is taken (attempt + 1);
//  3. while in use, a periodic ARP check detects a device that appears later
//     with the same address -> a new address is chosen.
// When the link goes down and up again (cable / switch), DHCP is tried again.
// lwIP's own AUTOIP is not compiled into arduino-esp32 2.0.x, therefore the
// ARP calls run in the tcpip thread via tcpip_callback().
// ---------------------------------------------------------------------------
#define AUTOIP_DHCP_TIMEOUT_MS 15000UL
#define AUTOIP_PROBE_COUNT 3
#define AUTOIP_PROBE_INTERVAL_MS 250UL
#define AUTOIP_PROBE_WAIT_MS 750UL
#define AUTOIP_DEFEND_CHECK_MS 10000UL
#define AUTOIP_MAX_ATTEMPTS 50

enum LanIpMode { LAN_IP_WAITING = 0, LAN_IP_DHCP, LAN_IP_STATIC, LAN_IP_AUTOIP };
LanIpMode lanIpMode = LAN_IP_WAITING;

enum AutoIpState { AUTOIP_IDLE = 0, AUTOIP_PROBING, AUTOIP_WAIT_REPLIES, AUTOIP_WAIT_CHECK, AUTOIP_WAIT_DEFEND };
AutoIpState autoipState = AUTOIP_IDLE;
unsigned long autoipDhcpWaitStart = 0;
unsigned long autoipNextAction = 0;
unsigned long autoipLastDefendCheck = 0;
bool autoipLastLinkUp = false;
int autoipProbesSent = 0;
uint32_t autoipAttempt = 0;
uint32_t autoipConflicts = 0;
ip4_addr_t autoipCandidate;
volatile int autoipCheckResult = -1;      // -1 pending, 0 free, 1 used by another device

String lanIpModeName() {
  switch (lanIpMode) {
    case LAN_IP_DHCP: return "dhcp";
    case LAN_IP_STATIC: return "static";
    case LAN_IP_AUTOIP: return "link-local";
    default: return "waiting";
  }
}

static struct netif* findEthNetif() {
  uint8_t mac[6];
  ETH.macAddress(mac);
  for (struct netif* n = netif_list; n != nullptr; n = n->next) {
    if (n->hwaddr_len == 6 && memcmp(n->hwaddr, mac, 6) == 0) {
      return n;
    }
  }
  return nullptr;
}

// --- run in the lwIP tcpip thread ---
static void autoipProbeCb(void* ctx) {
  // creates a pending ARP entry + sends the request; a reply turns it into a stable entry
  etharp_query((struct netif*)ctx, &autoipCandidate, nullptr);
}

static void autoipCheckCb(void* ctx) {
  struct netif* n = (struct netif*)ctx;
  struct eth_addr* eth = nullptr;
  const ip4_addr_t* ip = nullptr;
  int used = 0;
  if (etharp_find_addr(n, &autoipCandidate, &eth, &ip) >= 0 && eth != nullptr &&
      memcmp(eth->addr, n->hwaddr, 6) != 0) {
    used = 1;
  }
  autoipCheckResult = used;
}

static void autoipAnnounceCb(void* ctx) {
  etharp_gratuitous((struct netif*)ctx);
}

// candidate number <attempt> for this MAC: 169.254.1.0 .. 169.254.254.255 without .0 / .255
static void autoipMakeCandidate(uint32_t attempt) {
  uint8_t mac[6];
  ETH.macAddress(mac);
  uint32_t h = 2166136261u;
  for (int i = 0; i < 6; i++) {
    h ^= mac[i];
    h *= 16777619u;
  }
  h ^= attempt * 2654435761u;
  uint32_t host;
  do {
    host = 256u + (h % (254u * 256u));
    h = h * 1103515245u + 12345u;
  } while ((host & 0xFF) == 0 || (host & 0xFF) == 0xFF);
  IP4_ADDR(&autoipCandidate, 169, 254, (host >> 8) & 0xFF, host & 0xFF);
}

static String autoipCandidateText() {
  char buf[16];
  return String(ip4addr_ntoa_r(&autoipCandidate, buf, sizeof(buf)));
}

void maintainLinkLocalFallback() {
  if (!ethernetActive) {
    return;
  }
  unsigned long now = millis();
  bool link = ETH.linkUp();
  if (link != autoipLastLinkUp) {
    autoipLastLinkUp = link;
    autoipState = AUTOIP_IDLE;
    if (link) {
      autoipDhcpWaitStart = now;
      if (lanIpMode == LAN_IP_AUTOIP && lan_dhcp_enabled) {
        Serial.println("[NET] link up again - trying DHCP again");
        ETH.config(IPAddress((uint32_t)0), IPAddress((uint32_t)0), IPAddress((uint32_t)0));    // back to DHCP
        lanIpMode = LAN_IP_WAITING;
      }
    }
  }
  if (!lan_dhcp_enabled) {
    lanIpMode = LAN_IP_STATIC;
    return;
  }
  if (!link) {
    return;
  }

  if (lanIpMode != LAN_IP_AUTOIP) {
    if ((uint32_t)ETH.localIP() != 0) {
      if (lanIpMode != LAN_IP_DHCP) {
        Serial.println("[NET] address from DHCP: " + ETH.localIP().toString());
      }
      lanIpMode = LAN_IP_DHCP;
      autoipState = AUTOIP_IDLE;
      return;
    }
    lanIpMode = LAN_IP_WAITING;
    if (autoipState == AUTOIP_IDLE && now - autoipDhcpWaitStart < AUTOIP_DHCP_TIMEOUT_MS) {
      return;
    }
  }

  struct netif* n = findEthNetif();
  if (n == nullptr) {
    return;
  }

  switch (autoipState) {
    case AUTOIP_IDLE:
      if (lanIpMode == LAN_IP_AUTOIP) {
        // address in use: check now and then that no other device has appeared with it
        if (now - autoipLastDefendCheck < AUTOIP_DEFEND_CHECK_MS) {
          return;
        }
        autoipLastDefendCheck = now;
        autoipCandidate.addr = (uint32_t)ETH.localIP();
        autoipCheckResult = -1;
        tcpip_callback(autoipCheckCb, n);
        autoipNextAction = now + 100;
        autoipState = AUTOIP_WAIT_DEFEND;
        return;
      }
      if (autoipAttempt >= AUTOIP_MAX_ATTEMPTS) {
        return;
      }
      autoipMakeCandidate(autoipAttempt);
      Serial.println("[NET] no DHCP answer - probing link-local address " + autoipCandidateText());
      autoipProbesSent = 0;
      autoipNextAction = now;
      autoipState = AUTOIP_PROBING;
      return;

    case AUTOIP_PROBING:
      if ((long)(now - autoipNextAction) < 0) {
        return;
      }
      if (autoipProbesSent < AUTOIP_PROBE_COUNT) {
        tcpip_callback(autoipProbeCb, n);
        autoipProbesSent++;
        autoipNextAction = now + AUTOIP_PROBE_INTERVAL_MS;
        return;
      }
      autoipNextAction = now + AUTOIP_PROBE_WAIT_MS;
      autoipState = AUTOIP_WAIT_REPLIES;
      return;

    case AUTOIP_WAIT_REPLIES:
      if ((long)(now - autoipNextAction) < 0) {
        return;
      }
      autoipCheckResult = -1;
      tcpip_callback(autoipCheckCb, n);
      autoipNextAction = now + 100;
      autoipState = AUTOIP_WAIT_CHECK;
      return;

    case AUTOIP_WAIT_CHECK:
      if (autoipCheckResult < 0 && (long)(now - autoipNextAction) < 0) {
        return;
      }
      if (autoipCheckResult == 1) {
        autoipConflicts++;
        Serial.println("[NET] " + autoipCandidateText() + " is used by another device - next address");
        autoipAttempt++;
        autoipState = AUTOIP_IDLE;
        return;
      }
      if ((uint32_t)ETH.localIP() != 0) {          // DHCP answered meanwhile
        autoipState = AUTOIP_IDLE;
        return;
      }
      ETH.config(IPAddress((uint32_t)autoipCandidate.addr), IPAddress(0, 0, 0, 0), IPAddress(255, 255, 0, 0));
      lanIpMode = LAN_IP_AUTOIP;
      autoipLastDefendCheck = now;
      tcpip_callback(autoipAnnounceCb, n);
      Serial.println("[NET] link-local address " + autoipCandidateText() + " / 255.255.0.0 (no DHCP server)");
      autoipState = AUTOIP_IDLE;
      return;

    case AUTOIP_WAIT_DEFEND:
      if (autoipCheckResult < 0 && (long)(now - autoipNextAction) < 0) {
        return;
      }
      autoipState = AUTOIP_IDLE;
      if (autoipCheckResult == 1) {
        autoipConflicts++;
        Serial.println("[NET] another device uses " + ETH.localIP().toString() + " - choosing a new address");
        autoipAttempt++;
        ETH.config(IPAddress((uint32_t)0), IPAddress((uint32_t)0), IPAddress((uint32_t)0));   // drop the address (DHCP runs again)
        lanIpMode = LAN_IP_WAITING;
        autoipDhcpWaitStart = now - AUTOIP_DHCP_TIMEOUT_MS;   // probe the next candidate right away
      }
      return;
  }
}

bool networkIsConnected() {
  if (ethernetActive) {
    return ETH.linkUp();
  }
  return WiFi.status() == WL_CONNECTED;
}

String getNetworkIP() {
  if (ethernetActive && ETH.linkUp()) {
    return ETH.localIP().toString();
  }
  return WiFi.localIP().toString();
}

String getNetworkMacAddress() {
  if (ethernetActive) {
    return ETH.macAddress();
  }
  return WiFi.macAddress();
}

String getNetworkSSID() {
  if (ethernetActive) {
    return "Ethernet";
  }
  return WiFi.SSID();
}

int getNetworkRSSI() {
  if (ethernetActive) {
    return 0;
  }
  return WiFi.RSSI();
}

int getNetworkStatusCode() {
  if (ethernetActive) {
    return ETH.linkUp() ? 0 : 1;
  }
  return WiFi.status();
}

String getNetworkStatusText() {
  if (ethernetActive) {
    return ETH.linkUp() ? "connected" : "disconnected";
  }
  return WiFi.status() == WL_CONNECTED ? "connected" : "disconnected";
}

String getNetworkModeName() {
  if (ethernetActive) {
    return "ethernet";
  }
  return "wifi";
}

bool parseIntStrict(const String& input, int& outValue) {
  String tmp = input;
  tmp.trim();
  if (tmp.length() == 0) return false;

  char* endPtr = nullptr;
  long parsed = strtol(tmp.c_str(), &endPtr, 10);
  if (endPtr == tmp.c_str() || *endPtr != '\0') return false;

  outValue = (int)parsed;
  return true;
}

bool parseFloatStrict(const String& input, float& outValue) {
  String tmp = input;
  tmp.trim();
  if (tmp.length() == 0) return false;

  char* endPtr = nullptr;
  float parsed = strtof(tmp.c_str(), &endPtr);
  if (endPtr == tmp.c_str() || *endPtr != '\0') return false;

  outValue = parsed;
  return true;
}

void parseListDataToModuleNames(const String& listData, std::vector<String>& moduleNames) {
  moduleNames.clear();
  if (listData.length() == 0) {
    return;
  }

  int startPos = 0;
  int endPos = 0;
  while ((endPos = listData.indexOf('\n', startPos)) != -1) {
    String line = listData.substring(startPos, endPos);
    line.replace("\r", "");
    line.trim();
    startPos = endPos + 1;

    if (line.length() == 0 || line == "ID Module" || line == "<===========" || line == ">") {
      continue;
    }

    int spaceIdx = line.indexOf(' ');
    String idStr, name;
    if (spaceIdx == -1) {
      idStr = line;
      name = "";
    } else {
      idStr = line.substring(0, spaceIdx);
      name = line.substring(spaceIdx + 1);
      name.trim();
    }

    int moduleId = idStr.toInt();
    if (name.length() == 0) {
      name = "Module " + String(moduleId);
    }
    moduleNames.push_back(name);
  }

  if (startPos < listData.length()) {
    String line = listData.substring(startPos);
    line.replace("\r", "");
    line.trim();
    if (line.length() > 0 && line != "ID Module" && line != "<===========" && line != ">") {
      int spaceIdx = line.indexOf(' ');
      String idStr, name;
      if (spaceIdx == -1) {
        idStr = line;
        name = "";
      } else {
        idStr = line.substring(0, spaceIdx);
        name = line.substring(spaceIdx + 1);
        name.trim();
      }
      int moduleId = idStr.toInt();
      if (name.length() == 0) name = "Module " + String(moduleId);
      moduleNames.push_back(name);
    }
  }
}

// Number of value lines in a '?' reply (header '<...' and '>' prompt excluded).
uint16_t countPlcValueLines(const String& data) {
  uint16_t count = 0;
  int start = 0;
  int len = data.length();
  while (start < len) {
    int end = data.indexOf('\n', start);
    if (end < 0) end = len;
    int a = start;
    int b = end;
    while (a < b && isspace((unsigned char)data[a])) a++;
    while (b > a && isspace((unsigned char)data[b - 1])) b--;
    if (b > a && data[a] != '<' && !(b - a == 1 && data[a] == '>')) {
      count++;
    }
    start = end + 1;
  }
  return count;
}

void loadPlcPollConfig() {
  preferences.begin("plc", false);
  plcPollIntervalMs = preferences.getUInt("poll_ms", PLC_POLL_INTERVAL_DEFAULT_MS);
  plcIdleEndMs = preferences.getUInt("idle_ms", 50);
  preferences.end();
}

void savePlcPollConfig() {
  preferences.begin("plc", false);
  preferences.putUInt("poll_ms", plcPollIntervalMs);
  preferences.putUInt("idle_ms", plcIdleEndMs);
  preferences.end();
}

// Background poll: modules do not change while the PLC is powered (no hot swap),
// so LIST is read once after each (re)connect; afterwards only '?' is sent at a
// fixed period of plcPollIntervalMs (0 = back to back with PLC_POLL_MIN_GAP_MS pause).
void plcPollTask(void* parameter) {
  bool wasConnected = false;
  bool needList = true;
  bool listChanged = false;
  uint32_t lastUpdateAt = 0;
  String listData;
  std::vector<String> moduleNames;
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    if (!plc.isConnected()) {
      wasConnected = false;
      needList = true;
      lastUpdateAt = 0;
      vTaskDelay(pdMS_TO_TICKS(100));
      lastWake = xTaskGetTickCount();
      continue;
    }
    if (!wasConnected) {
      wasConnected = true;
      needList = true;
      // Establish the safe output state before reading sensors after every connect/reconnect.
      pressureValveState = false;
      pressureValveStateKnown = false;
      writePressureValve(false);
    }

    if (needList) {
      uint32_t t0 = millis();
      String newList = plc.sendCommand("LIST", 5000);
      uint32_t dt = millis() - t0;
      if (newList.length() > 0 && !newList.startsWith("ERROR")) {
        std::vector<String> names;
        parseListDataToModuleNames(newList, names);
        listChanged = listChanged || (newList != listData);
        listData = newList;
        moduleNames = names;
        needList = false;
        if (plcSnapshotMutex != nullptr) {
          xSemaphoreTake(plcSnapshotMutex, portMAX_DELAY);
          plcPollStats.lists++;
          plcPollStats.lastListMs = dt;
          plcPollStats.modules = names.size();
          xSemaphoreGive(plcSnapshotMutex);
        }
      } else {
        if (plcSnapshotMutex != nullptr) {
          xSemaphoreTake(plcSnapshotMutex, portMAX_DELAY);
          plcPollStats.errors++;
          xSemaphoreGive(plcSnapshotMutex);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
        lastWake = xTaskGetTickCount();
        continue;
      }
    }

    uint32_t t0 = millis();
    PLCController::ReplyInfo info;
    String valuesData = plc.sendCommand("?", 5000, &info);
    uint32_t dt = millis() - t0;
    bool byPrompt = info.endedByPrompt;
    bool ok = valuesData.length() > 0 && !valuesData.startsWith("ERROR");
    uint16_t lines = ok ? countPlcValueLines(valuesData) : 0;

    if (plcSnapshotMutex != nullptr) {
      xSemaphoreTake(plcSnapshotMutex, portMAX_DELAY);
      PlcPollStats& st = plcPollStats;
      if (ok) {
        uint32_t now = millis();
        plcSnapshot.valid = true;
        plcSnapshot.sequence += 1;
        plcSnapshot.updatedAtMs = now;
        plcSnapshot.valuesData = valuesData;
        cachedPlcValuesData = valuesData;
        if (listChanged || plcSnapshot.listData.length() == 0) {
          plcSnapshot.listData = listData;
          plcSnapshot.moduleNames = moduleNames;
          cachedPlcListData = listData;
          cachedModuleNames = moduleNames;
          listChanged = false;
        }
        moduleConfigCached = true;
        plcDataCacheValid = true;

        st.polls++;
        st.lastQueryMs = dt;
        if (st.polls == 1 || dt < st.minQueryMs) st.minQueryMs = dt;
        if (dt > st.maxQueryMs) st.maxQueryMs = dt;
        st.sumQueryMs += dt;
        st.lastBytes = valuesData.length();
        st.valueLines = lines;
        if (byPrompt) st.promptEnds++; else st.idleEnds++;
        st.sumFirstByteMs += info.firstByteMs;
        if (info.firstByteMs > st.maxFirstByteMs) st.maxFirstByteMs = info.firstByteMs;
        st.sumTransferMs += info.transferMs;
        if (info.transferMs > st.maxTransferMs) st.maxTransferMs = info.transferMs;
        if (lastUpdateAt != 0) {
          uint32_t iv = now - lastUpdateAt;
          st.lastIntervalMs = iv;
          if (st.intervals == 0 || iv < st.minIntervalMs) st.minIntervalMs = iv;
          if (iv > st.maxIntervalMs) st.maxIntervalMs = iv;
          st.sumIntervalMs += iv;
          st.intervals++;
        }
        lastUpdateAt = now;
      } else {
        st.errors++;
      }
      xSemaphoreGive(plcSnapshotMutex);
    }

    // Apply the pressure hysteresis using the same successful PLC poll snapshot.
    // Failed queries and invalid/missing pressure channels force DO5 OFF.
    updatePressureValveControl(ok, valuesData, moduleNames);

    // pacing: fixed period, but always a short pause for web requests
    TickType_t gap = pdMS_TO_TICKS(PLC_POLL_MIN_GAP_MS);
    if (gap == 0) gap = 1;
    if (plcPollIntervalMs == 0) {
      vTaskDelay(gap);
      lastWake = xTaskGetTickCount();
    } else {
      TickType_t period = pdMS_TO_TICKS(plcPollIntervalMs);
      if (period == 0) period = 1;
      TickType_t elapsed = xTaskGetTickCount() - lastWake;
      if (elapsed + gap >= period) {
        vTaskDelay(gap);                 // overrun: poll again right after the pause
        lastWake = xTaskGetTickCount();
      } else {
        vTaskDelayUntil(&lastWake, period);
      }
    }
  }
}

void refreshPLCDataCache() {
  if (plcSnapshotMutex == nullptr || plcPollTaskHandle == nullptr) {
    return;
  }

  if (plcSnapshot.valid) {
    cachedPlcListData = plcSnapshot.listData;
    cachedPlcValuesData = plcSnapshot.valuesData;
    cachedModuleNames = plcSnapshot.moduleNames;
    moduleConfigCached = true;
    plcDataCacheValid = true;
  }
}

void parseCsvLine(const String& line, std::vector<String>& fields) {
  fields.clear();
  String current = "";
  bool inQuotes = false;

  for (int i = 0; i < line.length(); i++) {
    char c = line.charAt(i);
    if (c == '"') {
      inQuotes = !inQuotes;
    } else if (c == ',' && !inQuotes) {
      current.trim();
      if (current.startsWith("\"") && current.endsWith("\"") && current.length() >= 2) {
        current = current.substring(1, current.length() - 1);
      }
      fields.push_back(current);
      current = "";
    } else {
      current += c;
    }
  }

  current.trim();
  if (current.startsWith("\"") && current.endsWith("\"") && current.length() >= 2) {
    current = current.substring(1, current.length() - 1);
  }
  fields.push_back(current);
}

bool loadChannelListEntries() {
  channelListEntries.clear();
  channelListLoaded = false;

  if (!LittleFS.exists("/channelList.txt")) {
    Serial.println("[CFG] /channelList.txt not found");
    return false;
  }

  File file = LittleFS.open("/channelList.txt", "r");
  if (!file) {
    Serial.println("[CFG] Failed to open /channelList.txt");
    return false;
  }

  String headerLine = file.readStringUntil('\n');
  headerLine.replace("\r", "");
  headerLine.trim();
  if (headerLine.length() == 0) {
    file.close();
    Serial.println("[CFG] /channelList.txt has no header");
    return false;
  }

  std::vector<String> headers;
  parseCsvLine(headerLine, headers);

  int moduleIdx = -1;
  int channelIdx = -1;
  int typeIdx = -1;
  int nameIdx = -1;
  int unitIdx = -1;
  int offsetIdx = -1;
  int scaleIdx = -1;

  for (size_t i = 0; i < headers.size(); i++) {
    String key = headers[i];
    key.trim();
    key.toLowerCase();

    if (key == "module") moduleIdx = (int)i;
    else if (key == "channel") channelIdx = (int)i;
    else if (key == "type") typeIdx = (int)i;
    else if (key == "name") nameIdx = (int)i;
    else if (key == "unit") unitIdx = (int)i;
    else if (key == "offset") offsetIdx = (int)i;
    else if (key == "scale") scaleIdx = (int)i;
  }

  if (moduleIdx < 0 || channelIdx < 0) {
    file.close();
    Serial.println("[CFG] /channelList.txt missing required Module/Channel columns");
    return false;
  }

  while (file.available()) {
    String line = file.readStringUntil('\n');
    line.replace("\r", "");
    line.trim();
    if (line.length() == 0) continue;

    std::vector<String> cols;
    parseCsvLine(line, cols);

    int requiredIdx = moduleIdx > channelIdx ? moduleIdx : channelIdx;
    if ((int)cols.size() <= requiredIdx) continue;

    int moduleNo = 0;
    int channelNo = 0;
    if (!parseIntStrict(cols[moduleIdx], moduleNo) || !parseIntStrict(cols[channelIdx], channelNo)) {
      continue;
    }

    ChannelListEntry entry;
    entry.moduleNo = moduleNo;
    entry.channelNo = channelNo;
    entry.type = (typeIdx >= 0 && typeIdx < (int)cols.size()) ? cols[typeIdx] : "";
    entry.name = (nameIdx >= 0 && nameIdx < (int)cols.size()) ? cols[nameIdx] : "";
    entry.unit = (unitIdx >= 0 && unitIdx < (int)cols.size()) ? cols[unitIdx] : "";
    entry.offset = 0.0f;
    entry.scale = 1.0f;

    if (offsetIdx >= 0 && offsetIdx < (int)cols.size()) {
      float parsedOffset = 0.0f;
      if (parseFloatStrict(cols[offsetIdx], parsedOffset)) {
        entry.offset = parsedOffset;
      }
    }

    if (scaleIdx >= 0 && scaleIdx < (int)cols.size()) {
      float parsedScale = 1.0f;
      if (parseFloatStrict(cols[scaleIdx], parsedScale)) {
        entry.scale = parsedScale;
      }
    }

    channelListEntries.push_back(entry);
  }

  file.close();
  channelListLoaded = !channelListEntries.empty();
  Serial.println("[CFG] Loaded channelList entries: " + String(channelListEntries.size()));
  return channelListLoaded;
}

const ChannelListEntry* findChannelListEntry(int moduleNo, int channelNo) {
  for (size_t i = 0; i < channelListEntries.size(); i++) {
    if (channelListEntries[i].moduleNo == moduleNo && channelListEntries[i].channelNo == channelNo) {
      return &channelListEntries[i];
    }
  }
  return nullptr;
}

void loadLanConfig() {
  preferences.begin("lan", false);
  lan_dhcp_enabled = preferences.getBool("dhcp_enabled", true);
  lan_ip = preferences.getString("ip", "192.168.1.50");
  lan_gateway = preferences.getString("gateway", "192.168.1.1");
  lan_subnet = preferences.getString("subnet", "255.255.255.0");
  lan_dns1 = preferences.getString("dns1", "8.8.8.8");
  lan_dns2 = preferences.getString("dns2", "8.8.4.4");
  preferences.end();
}

void saveLanConfig() {
  preferences.begin("lan", false);
  preferences.putBool("dhcp_enabled", lan_dhcp_enabled);
  preferences.putString("ip", lan_ip);
  preferences.putString("gateway", lan_gateway);
  preferences.putString("subnet", lan_subnet);
  preferences.putString("dns1", lan_dns1);
  preferences.putString("dns2", lan_dns2);
  preferences.end();
}

void loadSystemNameConfig() {
  preferences.begin("system", false);
  systemName = preferences.getString("name", "SVM PLC Control");
  systemName.trim();
  if (systemName.length() == 0) {
    systemName = "SVM PLC Control";
  }
  preferences.end();
}

void saveSystemNameConfig() {
  preferences.begin("system", false);
  String nameToSave = systemName;
  nameToSave.trim();
  if (nameToSave.length() == 0) {
    nameToSave = "SVM PLC Control";
  }
  preferences.putString("name", nameToSave);
  preferences.end();
}

String buildDeviceHostname() {
  String mac = WiFi.macAddress();
  mac.replace(":", "");
  mac.toUpperCase();
  if (mac.length() > 6) {
    mac = mac.substring(mac.length() - 6);
  }
  return "SVM-PLC-" + mac;
}

String fallbackApSsid() {
  String mac = WiFi.macAddress();
  mac.replace(":", "");
  mac.toUpperCase();
  if (mac.length() > 6) {
    mac = mac.substring(mac.length() - 6);
  }
  return "SVM-PLC-" + mac;
}

String buildApSsid(const String& plcIdnResponse) {
  String serial = plcSerialNumber;
  if (serial.length() == 0 && plcIdnResponse.length() > 0) {
    String idnUpper = plcIdnResponse;
    idnUpper.toUpperCase();
    int serialMarker = idnUpper.indexOf("S/N:");
    if (serialMarker >= 0) {
      serial = plcIdnResponse.substring(serialMarker + 4);
      serial.trim();
      int separator = serial.indexOf(' ');
      if (separator > 0) {
        serial = serial.substring(0, separator);
      }
    }
  }

  if (serial.length() == 0) {
    return fallbackApSsid();
  }

  String result = "SVM-PLC-" + serial;
  result.replace(" ", "");
  return result.substring(0, result.length() > 32 ? 32 : result.length());
}

void updateAccessPointSsid() {
  String newSsid = buildApSsid();
  if (newSsid == ap_ssid && wifiApStarted) {
    return;
  }

  ap_ssid = newSsid;
  if (!wifiApStarted) {
    return;
  }

  dnsServer.stop();
  WiFi.softAPdisconnect(true);
  delay(100);
  bool started = ap_password.length() >= 8
    ? WiFi.softAP(ap_ssid.c_str(), ap_password.c_str(), 1, 0, 4)
    : WiFi.softAP(ap_ssid.c_str(), nullptr, 1, 0, 4);
  wifiApStarted = started;
  if (started) {
    dnsServer.start(53, "*", WiFi.softAPIP());
    Serial.println("Access Point renamed to: " + ap_ssid);
  } else {
    Serial.println("Failed to rename Access Point to: " + ap_ssid);
  }
}

void maintainAccessPoint() {
  if (!wifiApStarted || wifi_ap_enabled || !wifi_sta_enabled || WiFi.status() != WL_CONNECTED) {
    return;
  }

  if (millis() - wifiApStartedAt < WIFI_AP_START_GRACE_PERIOD) {
    return;
  }

  dnsServer.stop();
  WiFi.softAPdisconnect(true);
  wifiApStarted = false;
  WiFi.mode(WIFI_STA);
  Serial.println("Access Point stopped: configured WiFi station is connected");
}

void setupWiFi() {
  Serial.println("\n=== Network Configuration ===");
  wifiApStarted = false;
  loadLanConfig();
  initializeEthernet();
  if (ethernetActive && ETH.linkUp()) {
    Serial.println("Using Ethernet network; WiFi AP/STA will run in parallel");
  }
  
  // Load WiFi settings from preferences
  preferences.begin("wifi", false);
  ap_password = preferences.getString("ap_pass", "plc123456");
  sta_ssid = preferences.getString("sta_ssid", "");
  sta_password = preferences.getString("sta_pass", "");
  wifi_ap_enabled = preferences.getBool("ap_enabled", true);
  wifi_sta_enabled = preferences.getBool("sta_enabled", false);
  preferences.end();
  ap_ssid = buildApSsid();
  
  Serial.println("\n=== WiFi Configuration Loaded ===");
  Serial.println("AP Enabled: " + String(wifi_ap_enabled));
  Serial.print("AP SSID: '");
  Serial.print(ap_ssid);
  Serial.println("'");
  Serial.println("AP Password length: " + String(ap_password.length()));
  Serial.println("STA Enabled: " + String(wifi_sta_enabled));
  Serial.print("STA SSID: '");
  Serial.print(sta_ssid);
  Serial.println("'");
  Serial.println("STA Password length: " + String(sta_password.length()));
  if (sta_password.length() > 0) {
    Serial.println("STA Password starts with: " + sta_password.substring(0, 1) + "...");
  }
  
  // VALIDATE STA CONFIGURATION - Disable if invalid
  if (wifi_sta_enabled) {
    if (sta_ssid.length() == 0 || sta_ssid.indexOf('\0') != sta_ssid.length() || sta_ssid.length() > 32) {
      Serial.println("WARNING: Invalid STA SSID detected! Disabling STA mode.");
      wifi_sta_enabled = false;
      sta_ssid = "";
      sta_password = "";
      // Save corrected settings
      preferences.begin("wifi", false);
      preferences.putBool("sta_enabled", false);
      preferences.putString("sta_ssid", "");
      preferences.putString("sta_pass", "");
      preferences.end();
    }
  }
  
  // Disable WiFi persistence to avoid flash wear
  WiFi.persistent(false);
  String hostname = buildDeviceHostname();
  WiFi.setHostname(hostname.c_str());
  ETH.setHostname(hostname.c_str());
  WiFi.softAPsetHostname(hostname.c_str());
  Serial.println("WiFi Hostname: " + hostname);
  Serial.println("AP Hostname: " + hostname);
  
  // Keep the AP available during startup even when disabled in preferences.
  // It remains available indefinitely until a configured STA connection is active.
  bool apShouldStart = true;

  // Configure WiFi mode based on settings and the startup AP grace period.
  if (apShouldStart && wifi_sta_enabled) {
    Serial.println("Mode: AP+STA");
    WiFi.mode(WIFI_AP_STA);
  } else if (apShouldStart) {
    Serial.println("Mode: AP only");
    WiFi.mode(WIFI_AP);
  }
  
  Serial.print("WiFi mode set to: ");
  Serial.println(WiFi.getMode());
  
  // Start Access Point FIRST for immediate availability
  if (apShouldStart) {
    Serial.println("\n=== Starting Access Point ===");
    Serial.print("ap_ssid: '");
    Serial.print(ap_ssid);
    Serial.println("'");
    Serial.print("ap_password.length(): ");
    Serial.println(ap_password.length());
    
    // Use channel 1 by default for better compatibility
    // Max connections: 4, Hidden: false
    bool apStarted = false;
    
    if (ap_password.length() >= 8) {
      // Start with password
      Serial.println("Starting AP with password...");
      apStarted = WiFi.softAP(ap_ssid.c_str(), ap_password.c_str(), 1, 0, 4);
      Serial.print("softAP result (with password): ");
      Serial.println(apStarted ? "true" : "false");
    } else {
      // Start open network (no password)
      Serial.println("Starting AP open (no password)...");
      apStarted = WiFi.softAP(ap_ssid.c_str(), nullptr, 1, 0, 4);
      Serial.print("softAP result (open network): ");
      Serial.println(apStarted ? "true" : "false");
    }
    
    if (apStarted) {
      wifiApStarted = true;
      wifiApStartedAt = millis();
      Serial.println("✓ Access Point started successfully!");
      Serial.println("AP IP address: " + WiFi.softAPIP().toString());
      Serial.print("AP network count: ");
      Serial.println(WiFi.softAPgetStationNum());
    } else {
      Serial.println("✗ FAILED to start Access Point!");
      // Try again without parameters
      delay(500);
      apStarted = WiFi.softAP(ap_ssid.c_str());
      Serial.print("Retry softAP result: ");
      Serial.println(apStarted ? "true" : "false");
      if (apStarted) {
        wifiApStarted = true;
        wifiApStartedAt = millis();
        Serial.println("✓ Access Point started on retry!");
        Serial.println("Retry AP IP: " + WiFi.softAPIP().toString());
      }
    }
    if (wifiApStarted) {
      dnsServer.start(53, "*", WiFi.softAPIP());
      Serial.println("Captive portal DNS started");
    }
    delay(500); // Give AP time to stabilize
  }
  
  // Try to connect to WiFi network (non-blocking approach)
  if (wifi_sta_enabled && sta_ssid.length() > 0) {
    Serial.println("\n=== WiFi Station Mode ===");
    Serial.println("Connecting to SSID: " + sta_ssid);
    Serial.println("Password length: " + String(sta_password.length()));
    
    // Configure station settings
    WiFi.setAutoReconnect(true);
    WiFi.begin(sta_ssid.c_str(), sta_password.c_str());
    
    // Very short wait - just check once quickly, then let it continue in background
    delay(1000);  // Give it 1 second to start connecting
    
    if (WiFi.status() == WL_CONNECTED) {
      Serial.println("WiFi connected successfully!");
      Serial.println("IP address: " + WiFi.localIP().toString());
      Serial.println("Signal strength (RSSI): " + String(WiFi.RSSI()) + " dBm");
      Serial.println("Channel: " + String(WiFi.channel()));
      
      // If AP is running, try to match its channel to STA for better stability
      if (wifi_ap_enabled) {
        Serial.println("Note: AP and STA running on channel " + String(WiFi.channel()));
      }
    } else {
      Serial.println("WiFi connection in progress in background");
      Serial.print("Initial status code: ");
      Serial.println(WiFi.status());
      if (wifi_ap_enabled) {
        Serial.println("AP mode available at " + WiFi.softAPIP().toString());
      }
    }
  }
  
  Serial.println("\n=== WiFi Setup Complete ===");
  if (wifi_ap_enabled) {
    Serial.println("AP Mode: " + WiFi.softAPIP().toString());
  }
  if (wifi_sta_enabled && WiFi.status() == WL_CONNECTED) {
    Serial.println("STA Mode: " + WiFi.localIP().toString());
  }
}

// Reconnect to WiFi (can be called from API)
bool reconnectWiFi() {
  if (ethernetActive && ETH.linkUp()) {
    return true;
  }
  
  Serial.println("=== reconnectWiFi called ===");
  Serial.print("wifi_sta_enabled: ");
  Serial.println(wifi_sta_enabled);
  Serial.print("sta_ssid: '");
  Serial.print(sta_ssid);
  Serial.println("'");
  Serial.print("sta_ssid.length(): ");
  Serial.println(sta_ssid.length());
  Serial.print("sta_ssid.c_str(): '");
  Serial.print(sta_ssid.c_str());
  Serial.println("'");
  
  if (!wifi_sta_enabled || sta_ssid.length() == 0) {
    Serial.println("STA mode not enabled or no SSID configured");
    return false;
  }
  
  Serial.println("\n=== Testing WiFi Connection ===");
  Serial.println("SSID: " + sta_ssid);
  Serial.print("Password length: ");
  Serial.println(sta_password.length());
  
  // If already connected, just report success
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("Already connected!");
    Serial.println("IP address: " + WiFi.localIP().toString());
    Serial.println("Signal strength: " + String(WiFi.RSSI()) + " dBm");
    return true;
  }
  
  // Ensure we're in the correct mode
  if (wifi_ap_enabled) {
    Serial.println("Mode: AP+STA (preserving AP)");
    WiFi.mode(WIFI_AP_STA);
  } else {
    Serial.println("Mode: STA only");
    WiFi.mode(WIFI_STA);
  }
  
  // Disconnect any existing connection before attempting new connection
  WiFi.disconnect(true);
  delay(1000);
  
  // Start connection attempt (non-blocking)
  Serial.println("Starting connection attempt...");
  WiFi.begin(sta_ssid.c_str(), sta_password.c_str());
  
  // Don't wait - let it connect in background
  Serial.println("Connection started in background");
  return true;  // Return true to indicate attempt started
}

// Save WiFi configuration to preferences
void saveWiFiConfig() {
  // Validate data before saving
  if (sta_ssid.indexOf('\0') != sta_ssid.length() || sta_ssid.length() > 32) {
    Serial.println("WARNING: Attempted to save invalid STA SSID, clearing it");
    sta_ssid = "";
    wifi_sta_enabled = false;
  }
  
  Serial.println("=== Saving WiFi Config ===");
  Serial.println("AP SSID: " + buildApSsid());
  Serial.println("AP Password length: " + String(ap_password.length()));
  Serial.println("STA SSID: " + sta_ssid);
  Serial.println("STA Password length: " + String(sta_password.length()));
  Serial.println("STA Enabled: " + String(wifi_sta_enabled));
  
  preferences.begin("wifi", false);
  preferences.putString("ap_pass", ap_password);
  preferences.putString("sta_ssid", sta_ssid);
  preferences.putString("sta_pass", sta_password);
  preferences.putBool("ap_enabled", wifi_ap_enabled);
  preferences.putBool("sta_enabled", wifi_sta_enabled);
  preferences.end();
  
  Serial.println("WiFi config saved to preferences");
}

// Reset WiFi configuration to defaults (preserves STA settings)
void resetWiFiConfig() {
  // Only reset AP settings, keep STA settings
  ap_ssid = buildApSsid();
  ap_password = "plc123456";
  wifi_ap_enabled = true;
  
  Serial.println("=== Reset WiFi Config ===");
  Serial.println("Generated AP SSID: " + ap_ssid);
  Serial.print("Setting ap_password to: '");
  Serial.print(ap_password);
  Serial.println("'");
  
  // Save only the AP settings, preserving STA settings
  preferences.begin("wifi", false);
  preferences.putString("ap_pass", ap_password);
  preferences.putBool("ap_enabled", wifi_ap_enabled);
  // Don't touch STA settings
  preferences.end();
  
  Serial.println("WiFi config reset and saved");
}

void setupOTA() {
  // OTA hostname
  String hostname = buildDeviceHostname();
  ArduinoOTA.setHostname(hostname.c_str());
  Serial.println("OTA Hostname: " + hostname);
  
  // OTA password (optional but recommended)
  ArduinoOTA.setPassword("plc123456");
  
  // OTA callbacks
  ArduinoOTA.onStart([]() {
    String type;
    if (ArduinoOTA.getCommand() == U_FLASH) {
      type = "sketch";
    } else { // U_SPIFFS
      type = "filesystem";
      // Unmount filesystem if updating SPIFFS/LittleFS
      LittleFS.end();
    }
    // Serial.println("Start updating " + type);
    // Turn on LED to indicate OTA in progress
    digitalWrite(LED_BLUE, LOW);
  });
  
  ArduinoOTA.onEnd([]() {
    // Serial.println("\nEnd");
    digitalWrite(LED_BLUE, HIGH);
  });
  
  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    // Serial.printf("Progress: %u%%\r", (progress / (total / 100)));
    // Blink LED during update
    digitalWrite(LED_BLUE, (millis() % 200) < 100 ? LOW : HIGH);
  });
  
  ArduinoOTA.onError([](ota_error_t error) {
    // Serial.printf("Error[%u]: ", error);
    if (error == OTA_AUTH_ERROR) {
      // Serial.println("Auth Failed");
    } else if (error == OTA_BEGIN_ERROR) {
      // Serial.println("Begin Failed");
    } else if (error == OTA_CONNECT_ERROR) {
      // Serial.println("Connect Failed");
    } else if (error == OTA_RECEIVE_ERROR) {
      // Serial.println("Receive Failed");
    } else if (error == OTA_END_ERROR) {
      // Serial.println("End Failed");
    }
    // Flash LED rapidly on error
    for (int i = 0; i < 10; i++) {
      digitalWrite(LED_BLUE, LOW);
      delay(100);
      digitalWrite(LED_BLUE, HIGH);
      delay(100);
    }
  });
  
  ArduinoOTA.begin();
  // Serial.println("OTA ready");
  // Serial.println("Hostname: ESP32-PLC-Control");
}

void setupWebServer() {
  // CORS headers for all responses
  server.enableCORS(true);

  // HTTP keep-alive (patched WebServer in lib/WebServer):
  // connections stay open after a response instead of being closed.
  // Pool size: WEBSERVER_MAX_CLIENTS (default 6, override via build_flags).
  server.enableKeepAlive(true);
  server.setKeepAliveTimeout(30000);   // close idle connections after 30 s
  server.setKeepAliveMaxRequests(0);   // 0 = unlimited requests per connection
  
  // Serve main HTML interface
  server.on("/", HTTP_GET, []() {
    File file = LittleFS.open("/plc_control_esp32.html", "r");
    if (file) {
      server.streamFile(file, "text/html");
      file.close();
    } else {
      // Fallback to embedded HTML
      server.send(200, "text/html", html_content);
    }
  });
  
  // Handle favicon.ico to prevent error spam
  server.on("/favicon.ico", HTTP_GET, []() {
    server.send(204); // 204 No Content - suppresses browser errors
  });
  
  // API Endpoints
  setupAPIEndpoints();
  
  // Handle 404 - try to serve from LittleFS first
  server.onNotFound([]() {
    Serial.println("[WEB] 404 for " + server.uri());
    String path = server.uri();
    
    bool isOptionalPath = path.endsWith(".map");
    
    // Try to serve file from LittleFS
    if (LittleFS.exists(path)) {
      File file = LittleFS.open(path, "r");
      if (file) {
        String contentType = "text/plain";
        
        // Determine content type based on file extension
        if (path.endsWith(".html")) contentType = "text/html";
        else if (path.endsWith(".css")) contentType = "text/css";
        else if (path.endsWith(".js")) contentType = "application/javascript";
        else if (path.endsWith(".json")) contentType = "application/json";
        else if (path.endsWith(".png")) contentType = "image/png";
        else if (path.endsWith(".gif")) contentType = "image/gif";
        else if (path.endsWith(".jpg") || path.endsWith(".jpeg")) contentType = "image/jpeg";
        else if (path.endsWith(".ico")) contentType = "image/x-icon";
        else if (path.endsWith(".svg")) contentType = "image/svg+xml";
        else if (path.endsWith(".txt")) contentType = "text/plain";
        
        server.streamFile(file, contentType);
        file.close();
        return;
      }
    }

    if (wifiApStarted && !path.startsWith("/api/")) {
      server.sendHeader("Location", "http://" + WiFi.softAPIP().toString() + "/", true);
      server.send(302, "text/plain", "Redirecting to PLC Control portal");
      return;
    }
    
    // File not found - only log if not an optional path
    if (!isOptionalPath) {
      Serial.println("404 Not Found: " + path);
    }
    
    // Send appropriate response
    if (path.endsWith(".js") || path.endsWith(".json")) {
      // Return a JavaScript comment for a missing script file.
      String emptyResponse = path.endsWith(".json") ? "{}" : "// File not found";
      server.send(404, "application/javascript", emptyResponse);
    } else {
      server.send(404, "text/plain", "Not found: " + path);
    }
  });
}

// Virtual PLC simulator helpers
struct VirtualModule {
  int id;
  String name;
  String type;
  int channels;
};

std::vector<VirtualModule> virtualModules;

void initializeVirtualModules() {
  virtualModules.clear();
  virtualModules.push_back({0, "Controller", "Controller", 8});
  virtualModules.push_back({1, "DI8", "DI", 8});
  virtualModules.push_back({2, "DO8", "DO", 8});
  virtualModules.push_back({3, "AI4", "AI", 4});
  virtualModules.push_back({4, "AO4", "AO", 4});
}

String handleVirtualCommand(String command) {
  String cmdUpper = command;
  cmdUpper.toUpperCase();
  cmdUpper.trim();
  String parts[10];
  int partCount = 0;

  int start = 0;
  while (start < cmdUpper.length() && partCount < 10) {
    while (start < cmdUpper.length() && cmdUpper.charAt(start) == ' ') start++;
    if (start >= cmdUpper.length()) break;
    int end = cmdUpper.indexOf(' ', start);
    if (end == -1) end = cmdUpper.length();
    parts[partCount++] = cmdUpper.substring(start, end);
    start = end;
  }

  String baseCmd = partCount > 0 ? parts[0] : "";

  if (command == "*IDN?" || cmdUpper == "SN?") {
    return "SVM PLC SN: 00000 - FW: V1.0.5";
  } else if (cmdUpper == "LIST") {
    String response = "ID Module\n<===========\n";
    for (size_t i = 0; i < virtualModules.size(); i++) {
      response += String(virtualModules[i].id) + " " + virtualModules[i].name + "\n";
    }
    response += ">";
    return response;
  } else if (cmdUpper == "?") {
    String response = String(millis() / 1000) + "\n";
    for (size_t i = 0; i < virtualModules.size(); i++) {
      for (int ch = 0; ch < virtualModules[i].channels; ch++) {
        String value;
        if (virtualModules[i].type == "DI" || virtualModules[i].type == "DO" || virtualModules[i].type == "Controller") {
          value = String(random(0, 2));
        } else if (virtualModules[i].type == "AI") {
          value = String((random(0, 10000) / 1000.0), 3);
        } else if (virtualModules[i].type == "AO") {
          value = String((random(0, 20000) / 1000.0), 3);
        } else {
          value = String(random(0, 1024));
        }
        response += value;
        if (ch < virtualModules[i].channels - 1) response += "\t";
      }
      response += "\n";
    }
    response += ">";
    return response;
  } else if (baseCmd == "GET" || baseCmd == "G") {
    if (partCount >= 3) {
      return String(random(0, 1024));
    }
    return "ERROR: Invalid GET command";
  } else if (baseCmd == "SET" || baseCmd == "S") {
    if (partCount >= 4) {
      return "OK";
    }
    return "ERROR: Invalid SET command";
  } else if (cmdUpper == "INIT" || cmdUpper == "RESET" || cmdUpper == "BEEP") {
    return "OK";
  } else if (cmdUpper == "TEMP") {
    return "23.5°C";
  } else if (cmdUpper == "HELP") {
    return "Available commands: ?, *IDN?, LIST, GET, SET, INIT, RESET, TEMP, HELP";
  }

  return "ERROR: Unknown command";
}

void setupAPIEndpoints() {
  // Send generic command
  server.on("/api/command", HTTP_ANY, []() {
    // Serial.println("[WEB] /api/command requested");
    DynamicJsonDocument request(512);
    DynamicJsonDocument response(2048);  // Increased size for multi-line responses

    String command;
    bool hasCommand = false;

    // 1. URL query parameter or form-encoded argument: ?command=*IDN?
    if (server.hasArg("command")) {
      command = server.arg("command");
      command.trim();
      hasCommand = command.length() > 0;
      if (hasCommand) {
        Serial.println("[WEB] /api/command using query/command arg: '" + command + "'");
      }
    }

    // 2. JSON body or raw plain body
    if (!hasCommand && server.hasArg("plain")) {
      String body = server.arg("plain");
      // Serial.println("[WEB] /api/command body length: " + String(body.length()));
      // Serial.println("[WEB] /api/command body: '" + body + "'");
      DeserializationError jsonError = deserializeJson(request, body);
      // if (jsonError) {
      //   Serial.println("[WEB] /api/command JSON parse error: " + String(jsonError.c_str()));
      // } else {
      //   Serial.println("[WEB] /api/command JSON parsed OK");
      // }

      if (!jsonError && request.containsKey("command")) {
        command = request["command"].as<String>();
        hasCommand = true;
        // Serial.println("[WEB] /api/command parsed JSON command: '" + command + "'");
      } else {
        // Fallback: treat the raw body as the command (convenient for curl/plain text).
        command = body;
        command.trim();
        // If the user quoted the command for the shell (e.g. curl -d '"?"'),
        // remove one matching pair of surrounding quotes.
        if (command.startsWith("\"") && command.endsWith("\"") && command.length() >= 2) {
          command = command.substring(1, command.length() - 1);
          command.trim();
        }
        hasCommand = command.length() > 0;
        if (hasCommand) {
          // Serial.println("[WEB] /api/command using plain body command: '" + command + "'");
        }
      }
    }

    if (hasCommand) {
        // Determine command type before choosing execution path
        String cmdUpper = command;
        cmdUpper.toUpperCase();
        cmdUpper.trim();
        bool isMultiLineCommand = (cmdUpper == "LIST" || cmdUpper == "?");
        int timeout = isMultiLineCommand ? 5000 : SET_COMMAND_TIMEOUT;

        String plcResponse;
        bool simulated = false;

        if (plc.isConnected()) {
          // The PLC must be in control mode before raw commands are accepted.
          // Serial.println("[WEB] /api/command sending to PLC: '" + command + "' timeout=" + String(timeout));
          plcResponse = plc.sendCommand(command, timeout);
          // Serial.println("[WEB] /api/command PLC raw response length: " + String(plcResponse.length()));
          // Serial.println("[WEB] /api/command PLC raw response: '" + plcResponse + "'");
        } else if (simulatorActive) {
          Serial.println("[WEB] /api/command using simulator for: '" + command + "'");
          plcResponse = handleVirtualCommand(command);
          simulated = true;
          Serial.println("[WEB] /api/command simulator response: '" + plcResponse + "'");
        } else {
          Serial.println("[WEB] /api/command plc.isConnected() = false, calling connectToPLC...");
          if (!plc.connectToPLC()) {
            Serial.println("[WEB] /api/command connectToPLC failed");
            response["success"] = false;
            response["message"] = "Failed to connect to PLC before sending command";
            response["response"] = "ERROR: PLC connection failed";
            String responseStr;
            serializeJson(response, responseStr);
            server.send(200, "application/json", responseStr);
            return;
          }
          Serial.println("[WEB] /api/command connectToPLC succeeded");
          plcResponse = plc.sendCommand(command, timeout);
        }

        response["success"] = simulated ? true : !plcResponse.startsWith("ERROR");
        response["message"] = simulated ? "Simulated command executed" : (plcResponse.startsWith("ERROR") ? "Command failed" : "Command sent successfully");
        response["response"] = plcResponse;
        response["simulated"] = simulated;
        
        // For multi-line commands, also provide the response as an array of lines
        if (cmdUpper == "LIST" || cmdUpper == "?") {
          JsonArray lines = response.createNestedArray("lines");
          String tempResponse = plcResponse;
          int startPos = 0;
          int endPos = 0;
          
          while ((endPos = tempResponse.indexOf('\n', startPos)) != -1) {
            String line = tempResponse.substring(startPos, endPos);
            line.replace("\r", "");  // Remove carriage returns
            if (line.length() > 0) {
              lines.add(line);
            }
            startPos = endPos + 1;
          }
          // Add the last line if any
          if (startPos < tempResponse.length()) {
            String line = tempResponse.substring(startPos);
            line.replace("\r", "");
            line.trim();
            if (line.length() > 0) {
              lines.add(line);
            }
          }
        }
      } else {
        response["success"] = false;
        response["message"] = "Missing command parameter or empty body";
      }

    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  });

  // Set channel value using query parameters: /api/set?module=1&channel=2&value=3.14
  server.on("/api/set", HTTP_GET, []() {
    // Serial.println("[WEB] /api/set requested");   // per-request print costs time
    DynamicJsonDocument response(1024);

    if ((!server.hasArg("module") && !server.hasArg("moduleNo")) ||
        (!server.hasArg("channel") && !server.hasArg("channelNo")) ||
        !server.hasArg("value")) {
      response["success"] = false;
      response["message"] = "Missing required parameters. Use module (or moduleNo), channel (or channelNo), value";
      String responseStr;
      serializeJson(response, responseStr);
      server.send(200, "application/json", responseStr);
      return;
    }

    String moduleArg = server.hasArg("module") ? server.arg("module") : server.arg("moduleNo");
    String channelArg = server.hasArg("channel") ? server.arg("channel") : server.arg("channelNo");
    String valueArg = server.arg("value");
    moduleArg.trim();
    channelArg.trim();
    valueArg.trim();

    if (moduleArg.length() == 0 || channelArg.length() == 0 || valueArg.length() == 0) {
      response["success"] = false;
      response["message"] = "Parameters module, channel and value must not be empty";
      String responseStr;
      serializeJson(response, responseStr);
      server.send(200, "application/json", responseStr);
      return;
    }

    char* moduleEnd = nullptr;
    long moduleNoLong = strtol(moduleArg.c_str(), &moduleEnd, 10);
    bool moduleValid = (moduleEnd != moduleArg.c_str() && *moduleEnd == '\0');

    char* valueEnd = nullptr;
    float setValue = strtof(valueArg.c_str(), &valueEnd);
    bool valueValid = (valueEnd != valueArg.c_str() && *valueEnd == '\0');

    if (!moduleValid || !valueValid) {
      response["success"] = false;
      response["message"] = "Invalid parameter format. module must be integer and value must be numeric";
      String responseStr;
      serializeJson(response, responseStr);
      server.send(200, "application/json", responseStr);
      return;
    }

    int moduleNo = (int)moduleNoLong;
    float plcValue = setValue;
    bool scalingApplied = false;

    int channelNo = 0;
    if (parseIntStrict(channelArg, channelNo) && channelListLoaded) {
      const ChannelListEntry* entry = findChannelListEntry(moduleNo, channelNo);
      if (entry != nullptr) {
        String typeUpper = entry->type;
        typeUpper.toUpperCase();

        // Convert scaled user setpoint to raw PLC value for analog outputs.
        if (typeUpper.startsWith("AO")) {
          if (entry->scale != 0.0f) {
            plcValue = (setValue - entry->offset) / entry->scale;
            scalingApplied = true;
          }
        }
      }
    }

    String plcCommand = "s " + String(moduleNo) + " " + channelArg + " " + String(plcValue, 6);

    String plcResponse;
    bool simulated = false;

    if (plc.isConnected()) {
      plcResponse = plc.sendCommand(plcCommand, SET_COMMAND_TIMEOUT);
    } else if (simulatorActive) {
      Serial.println("[WEB] /api/set using simulator for: '" + plcCommand + "'");
      plcResponse = handleVirtualCommand(plcCommand);
      simulated = true;
    } else {
      if (!plc.connectToPLC()) {
        response["success"] = false;
        response["message"] = "Failed to connect to PLC before sending set command";
        response["response"] = "ERROR: PLC connection failed";
        response["command"] = plcCommand;
        String responseStr;
        serializeJson(response, responseStr);
        server.send(200, "application/json", responseStr);
        return;
      }
      plcResponse = plc.sendCommand(plcCommand, SET_COMMAND_TIMEOUT);
    }

    response["success"] = simulated ? true : !plcResponse.startsWith("ERROR");
    response["message"] = simulated ? "Simulated set command executed" : (plcResponse.startsWith("ERROR") ? "Set command failed" : "Set command sent successfully");
    response["command"] = plcCommand;
    response["response"] = plcResponse;
    response["moduleNo"] = moduleNo;
    response["channel"] = channelArg;
    response["value"] = setValue;
    response["plc_value"] = plcValue;


    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  });

  // Get simulator state
  server.on("/api/simulator/state", HTTP_GET, []() {
    DynamicJsonDocument response(512);
    response["success"] = true;
    response["active"] = simulatorActive;
    response["connected"] = plc.isConnected();
    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  });
  
  
  // Get status
  server.on("/api/status", HTTP_GET, []() {
    // Serial.println("[WEB] /api/status requested");   // per-request print costs time
    DynamicJsonDocument response(1024);
    
    response["success"] = true;
    response["connected"] = plc.isConnected();
    response["last_communication"] = lastPlcCommunication;
    response["firmware_version"] = FW_VERSION;
    
    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  });

  // Get current PLC data from the background snapshot.
  server.on("/api/plc/data", HTTP_GET, []() {
    // Serial.println("[WEB] /api/plc/data requested");   // per-request print costs time
    PlcSnapshot snapshot;
    if (plcSnapshotMutex != nullptr) {
      xSemaphoreTake(plcSnapshotMutex, portMAX_DELAY);
      snapshot.valid = plcSnapshot.valid;
      snapshot.sequence = plcSnapshot.sequence;
      snapshot.updatedAtMs = plcSnapshot.updatedAtMs;
      snapshot.valuesData = plcSnapshot.valuesData;   // LIST / module names not needed here
      xSemaphoreGive(plcSnapshotMutex);
    }

    // raw + lines are both copied into the document: size it from the data
    size_t lineCount = 1;
    for (size_t i = 0; i < snapshot.valuesData.length(); i++) {
      if (snapshot.valuesData[i] == '\n') lineCount++;
    }
    DynamicJsonDocument response(768 + snapshot.valuesData.length() * 2 + lineCount * 24);

    response["success"] = snapshot.valid;
    response["connected"] = plc.isConnected();
    response["last_communication"] = lastPlcCommunication;
    response["sequence"] = snapshot.sequence;
    response["age_ms"] = snapshot.valid ? (millis() - snapshot.updatedAtMs) : -1;

    if (snapshot.valid) {
      response["message"] = "PLC data retrieved from background cache";
      response["raw"] = snapshot.valuesData;

      JsonArray lines = response.createNestedArray("lines");
      String tempResponse = snapshot.valuesData;
      int startPos = 0;
      int endPos = 0;

      while ((endPos = tempResponse.indexOf('\n', startPos)) != -1) {
        String line = tempResponse.substring(startPos, endPos);
        line.replace("\r", "");
        if (line.length() > 0) {
          lines.add(line);
        }
        startPos = endPos + 1;
      }

      if (startPos < tempResponse.length()) {
        String line = tempResponse.substring(startPos);
        line.replace("\r", "");
        line.trim();
        if (line.length() > 0) {
          lines.add(line);
        }
      }
    } else {
      response["message"] = "PLC data cache not ready";
      response["raw"] = "";
    }

    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  });

  // Poll timing: statistics, settings and a rate test.
  //   /api/plc/timing                      statistics + settings
  //   /api/plc/timing?test=50&gap_ms=5     50 '?' queries with gap_ms pause (stop other clients first)
  //   /api/plc/timing?interval_ms=100      set poll period (0 = as fast as possible), saved
  //   /api/plc/timing?idle_ms=50&reset=1
  server.on("/api/plc/timing", HTTP_ANY, []() {
    bool changed = false;
    if (server.hasArg("interval_ms")) {
      plcPollIntervalMs = constrain(server.arg("interval_ms").toInt(), 0L, 10000L);
      changed = true;
    }
    if (server.hasArg("idle_ms")) {
      plcIdleEndMs = constrain(server.arg("idle_ms").toInt(), 5L, 500L);
      changed = true;
    }
    if (changed) {
      savePlcPollConfig();
    }
    if (changed || server.hasArg("reset")) {
      if (plcSnapshotMutex != nullptr) {
        xSemaphoreTake(plcSnapshotMutex, portMAX_DELAY);
        uint16_t modules = plcPollStats.modules;
        plcPollStats = PlcPollStats();
        plcPollStats.modules = modules;
        plcPollStats.sinceMs = millis();
        xSemaphoreGive(plcSnapshotMutex);
      }
    }

    DynamicJsonDocument response(3072);
    response["success"] = true;
    response["connected"] = plc.isConnected();
    JsonObject settings = response.createNestedObject("settings");
    settings["interval_ms"] = plcPollIntervalMs;
    settings["idle_ms"] = plcIdleEndMs;
    settings["min_gap_ms"] = PLC_POLL_MIN_GAP_MS;
    settings["uart_baud"] = PLC_BAUD_RATE;

    PlcPollStats st;
    if (plcSnapshotMutex != nullptr) {
      xSemaphoreTake(plcSnapshotMutex, portMAX_DELAY);
      st = plcPollStats;
      xSemaphoreGive(plcSnapshotMutex);
    }
    JsonObject poll = response.createNestedObject("poll");
    poll["since_s"] = (millis() - st.sinceMs) / 1000;
    poll["polls"] = st.polls;
    poll["errors"] = st.errors;
    poll["lists"] = st.lists;
    poll["modules"] = st.modules;
    poll["value_lines"] = st.valueLines;
    poll["bytes"] = st.lastBytes;
    poll["uart_ms"] = st.lastBytes * 10000UL / PLC_BAUD_RATE;
    poll["query_last_ms"] = st.lastQueryMs;
    poll["query_min_ms"] = st.minQueryMs;
    poll["query_avg_ms"] = st.polls ? (float)st.sumQueryMs / st.polls : 0.0f;
    poll["query_max_ms"] = st.maxQueryMs;
    poll["list_last_ms"] = st.lastListMs;
    poll["update_last_ms"] = st.lastIntervalMs;
    poll["update_min_ms"] = st.minIntervalMs;
    poll["update_avg_ms"] = st.intervals ? (float)st.sumIntervalMs / st.intervals : 0.0f;
    poll["update_max_ms"] = st.maxIntervalMs;
    poll["update_hz"] = (st.intervals && st.sumIntervalMs) ? 1000.0f * st.intervals / st.sumIntervalMs : 0.0f;
    poll["prompt_ends"] = st.promptEnds;
    poll["idle_ends"] = st.idleEnds;
    poll["first_byte_avg_ms"] = st.polls ? st.sumFirstByteMs / st.polls : 0.0f;
    poll["first_byte_max_ms"] = st.maxFirstByteMs;
    poll["transfer_avg_ms"] = st.polls ? st.sumTransferMs / st.polls : 0.0f;
    poll["transfer_max_ms"] = st.maxTransferMs;

    int n = server.hasArg("test") ? constrain(server.arg("test").toInt(), 0L, 100L) : 0;
    int gapMs = server.hasArg("gap_ms") ? constrain(server.arg("gap_ms").toInt(), 1L, 1000L) : (int)PLC_POLL_MIN_GAP_MS;
    if (n > 0) {
      JsonObject test = response.createNestedObject("test");
      if (!plc.isConnected()) {
        test["error"] = "PLC not connected";
      } else {
        uint32_t minUs = 0xFFFFFFFF, maxUs = 0, bytes = 0, prompts = 0, errors = 0, ok = 0;
        uint64_t sumUs = 0;
        uint16_t lines = 0;
        float sumFirst = 0, maxFirst = 0, sumTransfer = 0, maxTransfer = 0;
        String idleSample;
        uint32_t t0;
        for (int i = 0; i < n; i++) {
          t0 = micros();
          PLCController::ReplyInfo info;
          String v = plc.sendCommand("?", 5000, &info);
          uint32_t us = micros() - t0;
          if (v.length() == 0 || v.startsWith("ERROR")) {
            errors++;
            continue;
          }
          ok++;
          sumUs += us;
          if (us < minUs) minUs = us;
          if (us > maxUs) maxUs = us;
          bytes = v.length();
          lines = countPlcValueLines(v);
          sumFirst += info.firstByteMs;
          if (info.firstByteMs > maxFirst) maxFirst = info.firstByteMs;
          sumTransfer += info.transferMs;
          if (info.transferMs > maxTransfer) maxTransfer = info.transferMs;
          if (info.endedByPrompt) {
            prompts++;
          } else if (idleSample.length() == 0) {
            idleSample = v.substring(0, 300);   // first reply without prompt, for diagnosis
          }
          delay(gapMs);
        }
        test["queries"] = n;
        test["gap_ms"] = gapMs;
        test["ok"] = ok;
        test["errors"] = errors;
        test["modules"] = st.modules;
        test["value_lines"] = lines;
        test["bytes"] = bytes;
        test["uart_ms"] = bytes * 10000UL / PLC_BAUD_RATE;
        test["prompt_ends"] = prompts;
        if (ok > 0) {
          float avgMs = sumUs / 1000.0f / ok;
          test["query_min_ms"] = minUs / 1000.0f;
          test["query_avg_ms"] = avgMs;
          test["query_max_ms"] = maxUs / 1000.0f;
          test["first_byte_avg_ms"] = sumFirst / ok;
          test["first_byte_max_ms"] = maxFirst;
          test["transfer_avg_ms"] = sumTransfer / ok;
          test["transfer_max_ms"] = maxTransfer;
          test["max_rate_hz"] = 1000.0f / (avgMs + gapMs);
          // period that also covers the slowest reply, rounded up to 10 ms
          uint32_t rec = ((maxUs / 1000 + gapMs + 9) / 10) * 10;
          test["recommended_interval_ms"] = rec;
          if (prompts < ok) {
            test["note"] = "some replies ended by UART idle time instead of the '>' prompt";
            test["idle_sample"] = idleSample;
          }
        }
      }
    }

    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  });

  // Get the PLC module list as a plain JSON array of module names.
  server.on("/api/list", HTTP_GET, []() {
    // Serial.println("[WEB] /api/list requested");   // per-request print costs time

    String listData = "";
    if (plcSnapshotMutex != nullptr) {
      xSemaphoreTake(plcSnapshotMutex, portMAX_DELAY);
      if (plcSnapshot.valid) {
        listData = plcSnapshot.listData;
      }
      xSemaphoreGive(plcSnapshotMutex);
    }

    if (simulatorActive) {
      listData = handleVirtualCommand("LIST");
    }

    if (listData.length() == 0 || listData.startsWith("ERROR")) {
      server.send(200, "application/json", "[]");
      return;
    }

    DynamicJsonDocument doc(4096);
    JsonArray modules = doc.to<JsonArray>();

    std::vector<String> moduleNames;
    parseListDataToModuleNames(listData, moduleNames);
    for (const String& moduleName : moduleNames) {
      modules.add(moduleName);
    }

    String responseStr;
    serializeJson(doc, responseStr);
    server.send(200, "application/json", responseStr);
  });

  // Get parsed PLC data: module list from LIST and values from ?
  server.on("/api/data", HTTP_GET, []() {
    // Serial.println("[WEB] /api/data requested");   // per-request print costs time
    DynamicJsonDocument response(8192);

    PlcSnapshot snapshot;
    if (plcSnapshotMutex != nullptr) {
      xSemaphoreTake(plcSnapshotMutex, portMAX_DELAY);
      snapshot = plcSnapshot;
      xSemaphoreGive(plcSnapshotMutex);
    }

    response["success"] = snapshot.valid;
    response["connected"] = plc.isConnected();
    response["last_communication"] = lastPlcCommunication;
    response["sequence"] = snapshot.sequence;
    response["age_ms"] = snapshot.valid ? (millis() - snapshot.updatedAtMs) : -1;

    if (!snapshot.valid) {
      response["message"] = "PLC data cache not ready";
      String responseStr;
      serializeJson(response, responseStr);
      server.send(200, "application/json", responseStr);
      return;
    }

    std::vector<String> moduleNames = snapshot.moduleNames;
    String valuesData = snapshot.valuesData;
    response["message"] = "PLC data parsed successfully";
    response["timestamp"] = "";

    std::vector<String> valueLines;
    int valPos = 0;
    int valEnd = 0;
    while ((valEnd = valuesData.indexOf('\n', valPos)) != -1) {
      String line = valuesData.substring(valPos, valEnd);
      line.replace("\r", "");
      line.trim();
      valPos = valEnd + 1;
      if (line.length() > 0 && line != ">") {
        valueLines.push_back(line);
      }
    }
    if (valPos < valuesData.length()) {
      String line = valuesData.substring(valPos);
      line.replace("\r", "");
      line.trim();
      if (line.length() > 0 && line != ">") {
        valueLines.push_back(line);
      }
    }

    if (valueLines.size() > 0) {
      response["timestamp"] = valueLines[0];
      valueLines.erase(valueLines.begin());
    }

    auto findModuleName = [&](int moduleId) -> String {
      if (moduleId >= 0 && moduleId < (int)moduleNames.size()) {
        return moduleNames[moduleId];
      }
      return "Module " + String(moduleId);
    };

    auto getModuleChannelInfo = [](const String& moduleName, int& channelCount, String& channelType, String& unit) {
      String nameUpper = moduleName;
      nameUpper.toUpperCase();

      if (moduleName == "Controller") {
        channelCount = 8;
        channelType = "MIXED";
      } else if (nameUpper.startsWith("MI8-CT")) {
        channelCount = 8;
        channelType = "CT";
        unit = nameUpper.endsWith("_SEC") ? "/s" : "";
      } else if (nameUpper.startsWith("MI")) {
        int dashIdx = nameUpper.indexOf('-');
        int count = 8;
        if (dashIdx > 2) {
          String numStr = nameUpper.substring(2, dashIdx);
          count = numStr.toInt();
          if (count == 0) count = 8;
        }
        channelCount = count;
        channelType = "MI";
      } else if (nameUpper.startsWith("DI")) {
        String numStr = "";
        for (int c = 2; c < nameUpper.length(); c++) {
          if (isDigit(nameUpper.charAt(c))) numStr += nameUpper.charAt(c);
          else break;
        }
        channelCount = numStr.toInt();
        if (channelCount == 0) channelCount = 8;
        channelType = "DI";
      } else if (nameUpper.startsWith("DO")) {
        String numStr = "";
        for (int c = 2; c < nameUpper.length(); c++) {
          if (isDigit(nameUpper.charAt(c))) numStr += nameUpper.charAt(c);
          else break;
        }
        channelCount = numStr.toInt();
        if (channelCount == 0) channelCount = 8;
        channelType = "DO";
      } else if (nameUpper.startsWith("AI2_P")) {
        channelCount = 2;
        channelType = "AI";
        unit = "Pa";
      } else if (nameUpper.startsWith("AI")) {
        String numStr = "";
        for (int c = 2; c < nameUpper.length(); c++) {
          if (isDigit(nameUpper.charAt(c))) numStr += nameUpper.charAt(c);
          else break;
        }
        channelCount = numStr.toInt();
        if (channelCount == 0) channelCount = 4;
        channelType = "AI";
        if (nameUpper.indexOf("PT100") >= 0) unit = "°C";
        else unit = nameUpper.indexOf("0-10V") >= 0 ? "V" : (nameUpper.indexOf("4-20MA") >= 0 || nameUpper.indexOf("0-20MA") >= 0 ? "mA" : "");
      } else if (nameUpper.startsWith("AO")) {
        String numStr = "";
        for (int c = 2; c < nameUpper.length(); c++) {
          if (isDigit(nameUpper.charAt(c))) numStr += nameUpper.charAt(c);
          else break;
        }
        channelCount = numStr.toInt();
        if (channelCount == 0) channelCount = 4;
        channelType = "AO";
        if (nameUpper.indexOf("0-10V") >= 0) unit = "V";
        else if (nameUpper.indexOf("4-20MA") >= 0 || nameUpper.indexOf("0-20MA") >= 0) unit = "mA";
        else unit = "V";
      } else {
        channelCount = 0;
        channelType = "UNKNOWN";
      }
    };

    auto addChannel = [&](JsonArray& channelsArray, int moduleId, const String& moduleName, const String& nameUpper,
                         const String& channelType, const String& unit, int valueIndex, const String& valueStr) {
      JsonObject chObj = channelsArray.createNestedObject();
      int channelNo = valueIndex + 1;
      chObj["channelNo"] = channelNo;
      chObj["value"] = valueStr;

      if (moduleName == "Controller") {
        if (valueIndex < 4) {
          chObj["type"] = "DI";
          chObj["name"] = "DI" + String(valueIndex + 1);
        } else {
          chObj["type"] = "DO";
          chObj["name"] = "DO" + String(valueIndex + 1);
        }
      } else if (channelType == "CT") {
        chObj["type"] = "CT";
        chObj["name"] = nameUpper.endsWith("_SEC") ? "CT/sec " + String(valueIndex + 1) : "Counter " + String(valueIndex + 1);
        chObj["unit"] = unit;
      } else if (channelType == "AI2_P") {
        chObj["type"] = "AI";
        chObj["name"] = "Pressure " + String(valueIndex + 1);
        chObj["unit"] = unit;
      } else {
        chObj["type"] = channelType;
        chObj["name"] = channelType + String(valueIndex + 1);
        chObj["unit"] = unit;
      }

      if (channelListLoaded) {
        const ChannelListEntry* entry = findChannelListEntry(moduleId, channelNo);
        if (entry != nullptr) {
          if (entry->name.length() > 0) chObj["name"] = entry->name;
          if (entry->unit.length() > 0) chObj["unit"] = entry->unit;

          chObj["offset"] = entry->offset;
          chObj["scale"] = entry->scale;

          float rawNumeric = 0.0f;
          if (parseFloatStrict(valueStr, rawNumeric)) {
            chObj["scaled_value"] = entry->offset + (rawNumeric * entry->scale);
          }
        }
      }
    };

    JsonArray modulesArray = response.createNestedArray("modules");
    for (size_t i = 0; i < valueLines.size(); i++) {
      int moduleId = (int)i;
      String moduleName = findModuleName(moduleId);
      String nameUpper = moduleName;
      nameUpper.toUpperCase();

      int channelCount = 0;
      String channelType = "UNKNOWN";
      String unit = "";
      getModuleChannelInfo(moduleName, channelCount, channelType, unit);

      String line = valueLines[i];
      int actualCount = 1;
      for (int c = 0; c < line.length(); c++) {
        if (line.charAt(c) == '\t') actualCount++;
      }
      if (channelCount == 0) {
        channelCount = actualCount;
      }

      JsonObject modObj = modulesArray.createNestedObject();
      modObj["moduleNo"] = moduleId;
      modObj["name"] = moduleName;
      JsonArray channelsArray = modObj.createNestedArray("channels");

      int tabPos = 0;
      int tabEnd = 0;
      int valueIndex = 0;

      while ((tabEnd = line.indexOf('\t', tabPos)) != -1 && valueIndex < channelCount) {
        String valueStr = line.substring(tabPos, tabEnd);
        valueStr.trim();
        tabPos = tabEnd + 1;
        addChannel(channelsArray, moduleId, moduleName, nameUpper, channelType, unit, valueIndex, valueStr);
        valueIndex++;
      }
      if (tabPos < line.length() && valueIndex < channelCount) {
        String valueStr = line.substring(tabPos);
        valueStr.trim();
        addChannel(channelsArray, moduleId, moduleName, nameUpper, channelType, unit, valueIndex, valueStr);
      }
    }

    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  });
  
  // Get system information
  server.on("/api/info", HTTP_GET, []() {
    DynamicJsonDocument response(1024);
    
    response["success"] = true;
    
    // ESP32 information
    JsonObject esp32Info = response.createNestedObject("esp32_info");
    esp32Info["firmware_version"] = FW_VERSION;
    esp32Info["firmware_confirmed"] = !otaPendingVerify;   // false: new firmware not yet confirmed (rollback possible)
    esp32Info["free_heap"] = ESP.getFreeHeap();
    esp32Info["uptime"] = millis() / 1000; // uptime in seconds
    esp32Info["wifi_status"] = getNetworkStatusText();
    esp32Info["ip_address"] = getNetworkIP();
    esp32Info["ip_mode"] = lanIpModeName();          // dhcp | static | link-local | waiting
    esp32Info["link_local_conflicts"] = autoipConflicts;
    esp32Info["mac_address"] = getNetworkMacAddress();
    esp32Info["rssi"] = getNetworkRSSI();
    esp32Info["ssid"] = getNetworkSSID();
    
    // PLC information
    JsonObject plcInfo = response.createNestedObject("plc_info");
    plcInfo["connected"] = plc.isConnected();
    plcInfo["uart_baud"] = PLC_BAUD_RATE;
    plcInfo["last_communication"] = lastPlcCommunication;
    
    if (plc.isConnected()) {
      // Try to get PLC version/model info
      String versionInfo = plc.sendCommand("*idn?", 1000);
      if (!versionInfo.startsWith("ERROR")) {
        plcInfo["version"] = versionInfo;
      }
    }
    
    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  });

  // Get channel list load status
  server.on("/api/channel-list/status", HTTP_GET, []() {
    DynamicJsonDocument response(512);
    response["success"] = true;
    response["loaded"] = channelListLoaded;
    response["entries"] = (int)channelListEntries.size();
    response["file_exists"] = LittleFS.exists("/channelList.txt");

    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  });

  // File upload endpoint
  server.on("/api/upload", HTTP_POST, []() {
    DynamicJsonDocument response(512);
    response["success"] = true;
    response["message"] = "File uploaded successfully";
    
    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  }, handleFileUpload);

  // Firmware upload endpoint
  server.on("/api/firmware/update", HTTP_POST, []() {
    DynamicJsonDocument response(512);
    if (firmwareUpdateReadyToReboot) {
      response["success"] = true;
      response["message"] = "Firmware update completed successfully. Reboot required to apply the update.";
      response["restart_required"] = true;
    } else {
      response["success"] = false;
      response["message"] = firmwareUpdateMessage.length() > 0 ? firmwareUpdateMessage : "Firmware update failed";
      response["restart_required"] = false;
    }

    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  }, handleFirmwareUpload);

  // Filesystem image upload endpoint
  server.on("/api/filesystem/update", HTTP_POST, []() {
    DynamicJsonDocument response(512);
    if (filesystemUpdateReadyToReboot) {
      response["success"] = true;
      response["message"] = "Filesystem update completed successfully. Reboot required to apply the update.";
      response["restart_required"] = true;
    } else {
      response["success"] = false;
      response["message"] = filesystemUpdateMessage.length() > 0 ? filesystemUpdateMessage : "Filesystem update failed";
      response["restart_required"] = false;
    }

    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  }, handleFilesystemUpload);
  
  server.on("/api/partitions", HTTP_GET, []() {
    DynamicJsonDocument response(512);
    response["success"] = true;
    JsonObject partitions = response.createNestedObject("partitions");
    const auto addPartition = [&partitions](const char* name, esp_partition_type_t type,
                                            esp_partition_subtype_t subtype) {
      const esp_partition_t* partition = esp_partition_find_first(type, subtype, nullptr);
      if (partition != nullptr) {
        JsonObject entry = partitions.createNestedObject(name);
        entry["offset"] = partition->address;
        entry["size"] = partition->size;
      } else {
        partitions[name] = nullptr;
      }
    };
    addPartition("ota_0", ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0);
    addPartition("ota_1", ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_1);
    addPartition("filesystem", ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS);
    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  });

  // Get LAN configuration
  server.on("/api/lan/config", HTTP_GET, []() {
    DynamicJsonDocument response(1024);
    response["success"] = true;
    response["dhcp_enabled"] = lan_dhcp_enabled;
    response["ip_mode"] = lanIpModeName();           // dhcp | static | link-local | waiting
    response["ethernet_initialized"] = ethernetActive;
    response["link_up"] = ethernetActive && ETH.linkUp();
    response["current_ip"] = ethernetActive ? ETH.localIP().toString() : String("");
    response["ip"] = lan_ip;
    response["gateway"] = lan_gateway;
    response["subnet"] = lan_subnet;
    response["dns1"] = lan_dns1;
    response["dns2"] = lan_dns2;
    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  });

  // Update LAN configuration
  server.on("/api/lan/config", HTTP_POST, []() {
    DynamicJsonDocument request(1024);
    DynamicJsonDocument response(512);

    if (server.hasArg("plain")) {
      DeserializationError error = deserializeJson(request, server.arg("plain"));
      if (error) {
        response["success"] = false;
        response["message"] = "Invalid JSON: " + String(error.c_str());
      } else {
        if (request.containsKey("dhcp_enabled")) {
          lan_dhcp_enabled = request["dhcp_enabled"];
        }
        if (request.containsKey("ip")) {
          lan_ip = request["ip"].as<String>();
        }
        if (request.containsKey("gateway")) {
          lan_gateway = request["gateway"].as<String>();
        }
        if (request.containsKey("subnet")) {
          lan_subnet = request["subnet"].as<String>();
        }
        if (request.containsKey("dns1")) {
          lan_dns1 = request["dns1"].as<String>();
        }
        if (request.containsKey("dns2")) {
          lan_dns2 = request["dns2"].as<String>();
        }

        saveLanConfig();
        response["success"] = true;
        response["message"] = "LAN configuration updated. Restart required to apply changes.";
        response["restart_required"] = true;
      }
    } else {
      response["success"] = false;
      response["message"] = "Invalid request format - no body";
    }

    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  });

  // Get / set system name configuration
  server.on("/api/system/name", HTTP_GET, []() {
    DynamicJsonDocument response(512);
    response["success"] = true;
    response["name"] = systemName;
    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  });

  server.on("/api/system/name", HTTP_POST, []() {
    DynamicJsonDocument request(512);
    DynamicJsonDocument response(512);

    if (server.hasArg("plain")) {
      DeserializationError error = deserializeJson(request, server.arg("plain"));
      if (error) {
        response["success"] = false;
        response["message"] = "Invalid JSON: " + String(error.c_str());
      } else {
        if (request.containsKey("name")) {
          systemName = request["name"].as<String>();
          systemName.trim();
          if (systemName.length() == 0) {
            systemName = "SVM PLC Control";
          }
          saveSystemNameConfig();
          response["success"] = true;
          response["name"] = systemName;
          response["message"] = "System name saved";
        } else {
          response["success"] = false;
          response["message"] = "Missing name field";
        }
      }
    } else {
      response["success"] = false;
      response["message"] = "Invalid request format - no body";
    }

    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  });

  // Get WiFi configuration
  server.on("/api/wifi/config", HTTP_GET, []() {
    DynamicJsonDocument response(1024);
    
    response["success"] = true;
    response["ap_enabled"] = wifi_ap_enabled;
    response["ap_active"] = wifiApStarted;
    response["sta_enabled"] = wifi_sta_enabled;
    response["ap_ssid"] = ap_ssid;
    response["sta_ssid"] = sta_ssid;
    
    // Don't send passwords for security, just indicate if they're set
    response["ap_password_set"] = ap_password.length() > 0;
    response["sta_password_set"] = sta_password.length() > 0;
    
    // Current status
    response["wifi_mode"] = getNetworkModeName();
    response["ap_ip"] = wifiApStarted ? WiFi.softAPIP().toString() : "";
    response["sta_ip"] = (wifi_sta_enabled && WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : "";
    response["sta_connected"] = wifi_sta_enabled && WiFi.status() == WL_CONNECTED;
    
    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  });
  
  // Update WiFi configuration
  server.on("/api/wifi/config", HTTP_POST, []() {
    DynamicJsonDocument request(1024);
    DynamicJsonDocument response(512);
    
    if (server.hasArg("plain")) {
      DeserializationError error = deserializeJson(request, server.arg("plain"));
      
      if (error) {
        response["success"] = false;
        response["message"] = "Invalid JSON: " + String(error.c_str());
      } else {
        // Update AP mode settings
        if (request.containsKey("ap_enabled")) {
          wifi_ap_enabled = request["ap_enabled"];
        }
        if (request.containsKey("ap_password") && request["ap_password"].as<String>().length() >= 8) {
          ap_password = request["ap_password"].as<String>();
        }
        
        // Update Station mode settings
        if (request.containsKey("sta_enabled")) {
          wifi_sta_enabled = request["sta_enabled"];
          Serial.print("Setting wifi_sta_enabled to: ");
          Serial.println(wifi_sta_enabled);
        }
        if (request.containsKey("sta_ssid")) {
          const char* ssidPtr = request["sta_ssid"];
          String newStaSsid;
          if (ssidPtr) {
            newStaSsid = String(ssidPtr);
          } else {
            newStaSsid = request["sta_ssid"].as<String>();
          }

          if (newStaSsid.length() > 0) {
            int nullIndex = newStaSsid.indexOf('\0');
            if (newStaSsid.length() <= 32 && nullIndex == newStaSsid.length()) {
              sta_ssid = newStaSsid;
              Serial.print("Updated STA SSID to: ");
              Serial.println(sta_ssid);
            } else {
              Serial.println("WARNING: Attempted to save invalid STA SSID, preserving existing SSID");
            }
          } else {
            Serial.println("STA SSID empty, preserving existing SSID");
          }
        }
        if (request.containsKey("sta_password")) {
          String newStaPassword = request["sta_password"].as<String>();
          if (newStaPassword.length() > 0) {
            sta_password = newStaPassword;
            Serial.print("Updated STA password length to: ");
            Serial.println(sta_password.length());
          } else {
            Serial.println("STA password empty, preserving existing password");
          }
        }
        
        // Save configuration
        saveWiFiConfig();
        
        response["success"] = true;
        response["message"] = "WiFi configuration updated. Restart required to apply changes.";
        response["restart_required"] = true;
      }
    } else {
      response["success"] = false;
      response["message"] = "Invalid request format - no body";
    }
    
    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  });
  
  // Reset WiFi configuration to defaults
  server.on("/api/wifi/reset", HTTP_POST, []() {
    resetWiFiConfig();
    
    DynamicJsonDocument response(512);
    response["success"] = true;
    response["message"] = "Access Point configuration reset to defaults. Station settings preserved. Restart required.";
    response["restart_required"] = true;
    
    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  });
  
  // Restart SVM-PLC
  server.on("/api/restart", HTTP_POST, []() {
    DynamicJsonDocument response(256);
    response["success"] = true;
    response["message"] = "Restarting SVM-PLC...";
    
    String responseStr;
    serializeJson(response, responseStr);
    server.closeConnectionAfterResponse();
    server.send(200, "application/json", responseStr);
    
    delay(1000);
    ESP.restart();
  });
  
  // Reconnect to WiFi
  server.on("/api/wifi/reconnect", HTTP_POST, []() {
    DynamicJsonDocument response(512);
    
    bool success = reconnectWiFi();
    response["success"] = success;
    
    if (success) {
      // Wait up to 5 seconds for IP address to be assigned
      int ipWaitCount = 0;
      while (WiFi.localIP().toString() == "0.0.0.0" && ipWaitCount < 50) {
        delay(100);
        ipWaitCount++;
      }
      
      response["message"] = "WiFi reconnected successfully";
      response["ip_address"] = getNetworkIP();
      response["rssi"] = getNetworkRSSI();
    } else {
      response["message"] = "WiFi reconnection failed";
      response["status_code"] = getNetworkStatusCode();
    }
    
    String responseStr;
    serializeJson(response, responseStr);
    server.send(200, "application/json", responseStr);
  });
}

void handleFileUpload() {
  HTTPUpload& upload = server.upload();
  
  if (upload.status == UPLOAD_FILE_START) {
    Serial.printf("Upload Start: %s\n", upload.filename.c_str());

    channelListUploadAccepted = false;
    if (channelListUploadFile) {
      channelListUploadFile.close();
    }

    String lowerName = upload.filename;
    lowerName.toLowerCase();
    if (lowerName.endsWith(".txt") || lowerName.endsWith(".csv")) {
      channelListUploadFile = LittleFS.open("/channelList.txt", "w");
      if (!channelListUploadFile) {
        Serial.println("[UPLOAD] Failed to open /channelList.txt for write");
        return;
      }
      channelListUploadAccepted = true;
      Serial.println("[UPLOAD] Replacing /channelList.txt");
    }
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (channelListUploadAccepted && channelListUploadFile && upload.buf != nullptr && upload.currentSize > 0) {
      channelListUploadFile.write(upload.buf, upload.currentSize);
    }
  } else if (upload.status == UPLOAD_FILE_END) {
    if (channelListUploadFile) {
      channelListUploadFile.close();
    }

    if (channelListUploadAccepted) {
      bool loaded = loadChannelListEntries();
      Serial.println(String("[UPLOAD] Channel list upload complete, entries loaded: ") + (loaded ? "yes" : "no"));
    }
    channelListUploadAccepted = false;
  } else if (upload.status == UPLOAD_FILE_ABORTED) {
    if (channelListUploadFile) {
      channelListUploadFile.close();
    }
    channelListUploadAccepted = false;
    Serial.println("[UPLOAD] Channel list upload aborted");
  }
}

String safeUpdateErrorString() {
  const char* err = Update.errorString();
  return (err != nullptr) ? String(err) : String("Unknown update error");
}

void handleFirmwareUpload() {
  HTTPUpload& upload = server.upload();

  if (upload.status == UPLOAD_FILE_START) {
    firmwareUpdateReadyToReboot = false;
    firmwareUpdateMessage = "";
    Serial.printf("Firmware upload start: %s\n", upload.filename.c_str());

    if (upload.filename.length() == 0 || !upload.filename.endsWith(".bin")) {
      firmwareUpdateMessage = "Only .bin firmware files are supported";
      return;
    }

    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      firmwareUpdateMessage = safeUpdateErrorString();
      return;
    }
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (firmwareUpdateMessage.length() > 0) {
      return;
    }

    if (upload.buf == nullptr || upload.currentSize == 0) {
      return;
    }

    if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
      firmwareUpdateMessage = safeUpdateErrorString();
    }
  } else if (upload.status == UPLOAD_FILE_END) {
    if (firmwareUpdateMessage.length() > 0) {
      return;
    }

    if (Update.end(true)) {
      firmwareUpdateReadyToReboot = true;
      firmwareUpdateMessage = "Firmware update completed";
    } else {
      firmwareUpdateMessage = safeUpdateErrorString();
    }
  }
}

void handleFilesystemUpload() {
  HTTPUpload& upload = server.upload();

  if (upload.status == UPLOAD_FILE_START) {
    filesystemUpdateReadyToReboot = false;
    filesystemUpdateMessage = "";
    Serial.printf("Filesystem upload start: %s\n", upload.filename.c_str());

    if (upload.filename.length() == 0 || !upload.filename.endsWith(".bin")) {
      filesystemUpdateMessage = "Only .bin filesystem image files are supported";
      return;
    }

    // Unmount filesystem before writing the filesystem partition.
    LittleFS.end();

    if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_SPIFFS)) {
      filesystemUpdateMessage = safeUpdateErrorString();
      return;
    }
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (filesystemUpdateMessage.length() > 0) {
      return;
    }

    if (upload.buf == nullptr || upload.currentSize == 0) {
      return;
    }

    if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
      filesystemUpdateMessage = safeUpdateErrorString();
    }
  } else if (upload.status == UPLOAD_FILE_END) {
    if (filesystemUpdateMessage.length() > 0) {
      return;
    }

    if (Update.end(true)) {
      filesystemUpdateReadyToReboot = true;
      filesystemUpdateMessage = "Filesystem update completed";
    } else {
      filesystemUpdateMessage = safeUpdateErrorString();
    }
  }
}

void loop() {
  server.handleClient();
  handleUdpBroadcast();
  maintainLinkLocalFallback();
  maintainOtaRollback();
  if (wifiApStarted) {
    dnsServer.processNextRequest();
  }
  maintainAccessPoint();
  ArduinoOTA.handle();
  
  // WiFi auto-reconnect monitoring (non-blocking)
  // Only attempt reconnect if STA is enabled AND has a valid SSID configured and Ethernet is not active
  if (wifi_sta_enabled && sta_ssid.length() > 0 && millis() - lastWiFiCheck > WIFI_CHECK_INTERVAL) {
    lastWiFiCheck = millis();
    
    if (WiFi.status() != WL_CONNECTED) {
      // WiFi disconnected - try to reconnect if enough time has passed
      if (millis() - lastWiFiReconnect > WIFI_RECONNECT_INTERVAL) {
        lastWiFiReconnect = millis();
        Serial.println("WiFi disconnected. Attempting reconnect to: " + sta_ssid);
        reconnectWiFi();
      }
    }
  }
  
  // PLC background task handles refreshes; HTTP endpoints use the cached snapshot only.

  // PLC heartbeat and monitoring
  // plc.heartbeat();

  if (!plc.isConnected()) {
    unsigned long now = millis();

    if (plcStartupRetryActive && now < plcStartupRetryDeadline &&
        now - plcStartupRetryLastAttempt > PLC_STARTUP_RETRY_INTERVAL) {
      plcStartupRetryLastAttempt = now;
      Serial.println("Attempting PLC startup auto-connect...");
      plc.autoConnect();
    } else if (!plcStartupRetryActive &&
               now - lastAutoConnectAttempt > AUTO_CONNECT_RETRY_INTERVAL) {
      lastAutoConnectAttempt = now;
      Serial.println("Attempting PLC auto-reconnect...");
      plc.autoConnect();
    }
  }
  
  // Status LED indication
  if (plc.isConnected()) {
    digitalWrite(LED_RED, HIGH);
    // Slow blink when connected
    if (millis() % 2000 < 1000) {
      digitalWrite(LED_GREEN, HIGH);
    } else {
      digitalWrite(LED_GREEN, LOW);
    }
  } else {
    digitalWrite(LED_GREEN, HIGH);
    // Fast blink when disconnected
    if (millis() % 500 < 250) {
      digitalWrite(LED_RED, HIGH);
    } else {
      digitalWrite(LED_RED, LOW);
    }
  }
  
  delay(10);
}

// Utility functions
void printSystemInfo() {
  // Serial.println("=== ESP32 PLC Controller System Info ===");
  // Serial.println("Free Heap: " + String(ESP.getFreeHeap()));
  // Serial.println("Uptime: " + String(millis() / 1000) + " seconds");
  // Serial.println("WiFi Status: " + String(WiFi.status()));
  // Serial.println("PLC Connected: " + String(plc.isConnected()));
  // Serial.println("=========================================");
}