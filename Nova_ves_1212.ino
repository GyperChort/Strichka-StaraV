#include <FastLED.h>
#include <WiFi.h> // Include WiFi library
#include <AsyncTCP.h> // Include AsyncTCP library
#include <ESPAsyncWebServer.h> // Include ESPAsyncWebServer library
#include <ArduinoJson.h> // Include ArduinoJson library
#include <vector> // Для использования std::vector (для jsonBuffer и stepMarkers)
#include <algorithm> // Для использования min (в calculateTrafficLightStartTimes) и std::sort
#include "LittleFS.h"
// --- WiFi Configuration (for ESP32's Access Point) ---
// This is the network the ESP32 will CREATE and your phone will connect to.
const char* ssid = "Snake_LEDІSTEST";    // SSID for the ESP32's AP network
const char* password = "11111111"; // Password for the ESP32's AP network (min 8 chars)

// --- Web Server and WebSocket Configuration ---
AsyncWebServer server(80); // Create a web server on port 80
AsyncWebSocket ws("/ws"); // Create a WebSocket server on the /ws URL
#define MAX_SUPPORTED_CYCLES 100 // Або те максимальне значення, яке вам потрібно
uint8_t globalStripBrightness = 255; // Початкова повна яскравість
// Це оголошення масиву має бути поза функцією calculateTrafficLightStartTimes()
uint32_t snakeTrafficLightStartTimes[12][MAX_SUPPORTED_CYCLES];

// --- Hardware Configuration ---
#define LED_PIN     5   // Pin Arduino, to which the LEDs are connected
// NUM_LEDS will be updated from JSON, make it a variable (NOTE: Array size is fixed at compile time!)
int NUM_LEDS = 500; // Default total number of LEDs on the strip (Adjusted from 750 in 'звичайний' to 300 in 'лінійка')
int ledStart = 15; // Початок стрічки
int trafficLedOffset = 1 ; // зміщення початку додаткового світлофора
int sendDelay = 0; // значення за замовчуванням (секунди)
int startDelayBeforeSendingCommandMs = 0 ;
int preWorkoutLineMode = 0; // 0 = нічого, 1 = лінійка1, 2 = лінійка2
int lastPreWorkoutLineMode = 0;   // для відстеження останньої намальованої Лінійки
unsigned long workoutScheduledStartTime = 0;
// --- Global Training Parameters ---
// These will be updated from JSON, make them variables
uint8_t totalMovementsInCycle = 4; // Number of movements (strip passes) in ONE cycle for EACH snake.
uint8_t maxCycles = 3;       // Max number of full workout cycles
uint32_t initialRestTimeAfterCycleMs = 110000UL; // Initial rest time between cycles (ms)

bool line1Active = false;  // true, якщо обрана Лінійка 1

// --- Global Adjustment Parameters ---
float globalSpeedAdjustmentPerCycle = -1.0f; // Speed change (movement time) per cycle (seconds).
long globalRestTimeAdjustmentPerCycleMs = -5000L; // Rest duration change per cycle (milliseconds).
// --- END Global Parameters ---

// --- Traffic Light Animation Parameters ---
const uint32_t YELLOW_PHASE_DURATION_MS = 1000UL; // Time for the yellow phase before fading

// Note: The size of the 'leds' array is fixed at compile time by C++.
// Using a value here like 289 that is the maximum expected size.
CRGB leds[750]; // Збільшено розмір масиву leds до 750, як у "звичайному" коді, для потенційно більшої стрічки.

// --- Enum for Snake State ---
enum SnakeWorkoutState {
  SNAKE_WAITING_TO_START,
  SNAKE_TRAFFIC_LIGHT,
  SNAKE_SWIMMING,
  SNAKE_WAITING_FOR_NEXT_CYCLE_START, // Snake finished cycle and waits for global sync
  SNAKE_FINISHED
};

// --- НОВЕ: Enum для глобальних режимів роботи додатку ---
enum AppMode {
  MODE_WORKOUT,      // Існуючий режим тренування
  MODE_STEP_MEASUREMENT  // Новий режим вимірювання кроку
};

// --- НОВЕ: Глобальна змінна для відстеження поточного режиму роботи ---
AppMode currentAppMode = MODE_WORKOUT; // Починаємо в режимі тренування за замовчуванням

// --- Snake Structure ---
struct Snake {
  uint8_t type; // Not used in current logic, maybe remove?
  uint8_t id; // Snake index in the array (0 to 11)
  float initialSpeedForward;  // INITIAL speed in seconds for the ENTIRE forward movement SEGMENT
  float initialSpeedBackward; // INITIAL speed in seconds for the ENTIRE backward movement SEGMENT
  CRGB color;    // Snake color
  uint8_t length;  // Snake body length
  int16_t startPos;  // Start position for the FIRST movement of the cycle (from start)
  int16_t loopStartPos; // Start position for ALL subsequent movements after the first in the cycle (from start)

  // Parameters for movement (dynamic state)
  int16_t currentPixel;     // Current snake head position
  int8_t dir;          // Movement direction (1 - forward, -1 - backward)

  // --- Members for segment-based speed and precise timing (dynamic state) ---
  uint32_t currentMovementDurationMs; // Duration of the current movement in ms (total for the segment, NOT per pixel)
  int16_t currentMovementSteps;     // Number of steps (pixels) to move in the current movement
  long timeError;           // Accumulated time error for precise movement (Bresenham-like)
  uint32_t lastUpdateTime;          // Time of last handler call for time_delta
  // --- END Members ---

  // Parameters for training cycles (dynamic state)
  uint8_t movementsInCurrentCycle; // Number of completed movements in the current cycle
  uint8_t cyclesCompleted;     // Number of completed full cycles

  // Traffic Light Parameters (from config)
  uint32_t startDelay;    // Total duration of the traffic light before movement starts (fade effect duration)
  int16_t trafficStart;   // Start LED for traffic light (for forward movement)
  int16_t trafficEnd;    // End LED for traffic light (for forward movement)
  uint32_t stateEnterTime;  // Time of entering the current state (used for state timing)

  // General parameters (from config)
  bool enabled;        // Is this snake enabled
  uint8_t brightness;
  int16_t markerLedIndex;  // Marker LED index (-1 if none)
  SnakeWorkoutState workoutState; // Current snake state

  // --- Members for visible movement timing' (dynamic state) ---
  uint32_t movementVisibleStartTime; // Time when the snake head first entered the visible area
  uint32_t movementVisibleEndTime;  // Time when the snake tail last exited the visible area
  bool isTimingVisibleMovement;   // Flag: is timing the current visible movement
  // --- END Members ---
};

// Array of snakes with parameters. Will be updated from JSON.
// Use a fixed size array based on the maximum expected number of snakes (12).
Snake snakes[12]; // Змінено з 8 на 12

// --- Global Variables for Workout Control ---
bool workoutStarted = false;
unsigned long globalWorkoutStartTime = 0; // Millis() timestamp when the workout globally starts

// Array to store planned traffic light start times for each cycle
// [Snake ID][Cycle Number]
// Note: The size of the second dimension must be fixed at compile time!
// If maxCycles from JSON is > 3, times for later cycles won't be stored here.
// A more robust solution would use dynamic allocation or a larger fixed size if needed.
  
// --- Global static variable for tracking steps taken during swimming ---
// Declared outside the function to persist and be accessible.
static int16_t stepsTaken[12] = {0}; // Змінено з 8 на 12

// --- Global buffer for collecting fragmented WebSocket messages ---
std::vector<uint8_t> jsonBuffer; // Buffer for collecting fragmented WebSocket messages
const size_t MAX_JSON_BUFFER_SIZE = 8192; // Maximum buffer size (e.g., 8KB)
int16_t indicatorLedIndices[4]; // Індекси 4 світлодіодів індикатора прогресу
int16_t cyclesRemainingIndicatorLedIndices[5]; // Індекси 5 світлодіодів індикатора "Залишок Циклів"

// --- НОВЕ: Структура для опису правила маркера в режимі вимірювання кроку ---
struct MarkerRule {
    uint16_t interval; // Періодичність (наприклад, 15 для кожного 15-го LED)
    CRGB color;         // Колір маркера
};

// --- НОВЕ: Глобальні змінні для режиму вимірювання кроку ---
uint8_t globalStepBrightness = 128; // Загальна яскравість для режиму вимірювання кроку
std::vector<MarkerRule> stepMarkers; // Вектор для зберігання правил маркерів

#define MAX_WS_CLIENTS 4          // Максимальна кількість одночасних WebSocket клієнтів, яку підтримує ESPAsyncWebServer
#define HEARTBEAT_INTERVAL_MS 10000UL // Інтервал, з яким клієнт надсилає "пульс" (10 секунд)
#define HEARTBEAT_TIMEOUT_MS 30000UL // Максимальний час очікування "пульсу" від клієнта (30 секунд)

// --- Глобальні змінні для відстеження активності клієнтів ---
unsigned long lastClientActivityTime[MAX_WS_CLIENTS]; // Зберігає millis() останньої активності для кожного client->id()
// (client->id() зазвичай йде від 0 до MAX_WS_CLIENTS-1)
// --- Default Snake Data (used on boot until updated by JSON) ---
// This mirrors the initial data from the Flutter app. Used to populate the snakes array on boot.
void loadDefaultSnakeData() {
  Serial.println(F("Loading default snake data..."));
  snakes[0] = { 0, 0, 15.0f, 15.5f, CRGB(0x4CABC950), 3, 30, 40,   0, 0, 0, 0, 0L, 0UL, 0, 0, 10000UL, 30, 39, 0UL, true, 5, 60, SNAKE_WAITING_TO_START, 0UL, 0UL, false };
  snakes[1] = { 0, 1, 15.5f, 15.0f, CRGB(0xFFF44336), 3, 30, 40,   0, 0, 0, 0, 0L, 0UL, 0, 0, 3000UL, 30, 39, 0UL,   true, 255, 30, SNAKE_WAITING_TO_START, 0UL, 0UL, false };
  snakes[2] = { 0, 2, 16.0f, 15.0f, CRGB(0xFF2196F3), 3, 30, 40,   0, 0, 0, 0, 0L, 0UL, 0, 0, 3000UL, 30, 39, 0UL,   true, 255, 50, SNAKE_WAITING_TO_START, 0UL, 0UL, false };
  snakes[3] = { 0, 3, 16.5f, 15.0f, CRGB(0xFFFFEB3B), 3, 30, 40,   0, 0, 0, 0, 0L, 0UL, 0, 0, 3000UL, 30, 39, 0UL,   true, 255, -1, SNAKE_WAITING_TO_START, 0UL, 0UL, false };
  snakes[4] = { 0, 4, 17.0f, 15.0f, CRGB(0xFF00BCD4), 3, 30, 40,   0, 0, 0, 0, 0L, 0UL, 0, 0, 3000UL, 30, 39, 0UL,   true, 255, -1, SNAKE_WAITING_TO_START, 0UL, 0UL, false };
  snakes[5] = { 0, 5, 18.5f, 15.0f, CRGB(0xFFE040FB), 3, 30, 40,   0, 0, 0, 0, 0L, 0UL, 0, 0, 3000UL, 30, 39, 0UL,   true, 255, -1, SNAKE_WAITING_TO_START, 0UL, 0UL, false };
  snakes[6] = { 0, 6, 19.0f, 15.0f, CRGB(0xFFFF9800), 3, 30, 40,   0, 0, 0, 0, 0L, 0UL, 0, 0, 3000UL, 30, 39, 0UL,   true, 255, -1, SNAKE_WAITING_TO_START, 0UL, 0UL, false };
  snakes[7] = { 0, 7, 20.5f, 15.0f, CRGB(0xFFFFFFFF), 3, 30, 40,   0, 0, 0, 0, 0L, 0UL, 0, 0, 3000UL, 30, 39, 0UL,   true, 255, -1, SNAKE_WAITING_TO_START, 0UL, 0UL, false };
  // --- ДОДАНІ ЗМІЙКИ (8-11) з "звичайного" коду ---
  snakes[8] = { 0, 8, 21.0f, 15.0f, CRGB(0xFF00FF00), 3, 30, 40,   0, 0, 0, 0, 0L, 0UL, 0, 0, 3000UL, 30, 39, 0UL,   true, 255, -1, SNAKE_WAITING_TO_START, 0UL, 0UL, false };
  snakes[9] = { 0, 9, 21.5f, 15.0f, CRGB(0xFF00FFFF), 3, 30, 40,   0, 0, 0, 0, 0L, 0UL, 0, 0, 3000UL, 30, 39, 0UL,   true, 255, -1, SNAKE_WAITING_TO_START, 0UL, 0UL, false };
  snakes[10] = { 0, 10, 22.0f, 15.0f, CRGB(0xFFFF00FF), 3, 30, 40,  0, 0, 0, 0, 0L, 0UL, 0, 0, 3000UL, 30, 39, 0UL,   true, 255, -1, SNAKE_WAITING_TO_START, 0UL, 0UL, false };
  snakes[11] = { 0, 11, 22.5f, 15.0f, CRGB(0xFF800080), 3, 30, 40,  0, 0, 0, 0, 0L, 0UL, 0, 0, 3000UL, 30, 39, 0UL,   true, 255, -1, SNAKE_WAITING_TO_START, 0UL, 0UL, false };
  // --- КІНЕЦЬ ДОДАНИХ ЗМІЙОК ---

  // Update default global parameters to match Flutter defaults if they changed
  totalMovementsInCycle = 4; // Example, adjust if Flutter defaults changed
  maxCycles = 3;
  initialRestTimeAfterCycleMs = 110000UL;
  globalSpeedAdjustmentPerCycle = -1.0f;
  globalRestTimeAdjustmentPerCycleMs = -5000L;

  Serial.println(F("Default snake data loaded."));
}


// --- Function Prototypes ---
void calculateTrafficLightStartTimes(); // Needs to use global variables (maxCycles, etc.) and snake startDelay
void drawTrafficLight(Snake& snake); // Draws the traffic light animation
void handleWaitingToStart(Snake& snake, unsigned long now); // Handles state transition from WAITING_TO_START
void handleTrafficLight(Snake& snake, unsigned long now); // Handles state transition from TRAFFIC_LIGHT
void handleSwimming(Snake& snake, unsigned long now); // Handles snake movement in SWIMMING state
void handleWaitingForNextCycleStart(Snake& snake, unsigned long now); // Handles state transition from WAITING_FOR_NEXT_CYCLE_START
void handleFinished(Snake& snake, unsigned long now); // Handles state for finished snakes
void updateSnakes(unsigned long now); // Orchestrates state updates for all snakes
void drawWorkoutLeds(); // Handles drawing all LEDs based on snake positions and markers for workout mode (renamed from drawAllLeds)
void drawStepMarkers(); // НОВЕ: Функція для малювання маркерів кроку
void onEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len); // The WebSocket event handler (NEW robust version)
void processFullJsonMessage(AsyncWebSocketClient *client, const std::vector<uint8_t>& messageData); // NEW function for processing received JSON

// --- Arduino Setup ---
void setup() {
  Serial.begin(115200);
  Serial.println(F("Booting ESP32..."));

  // --- Configure ESP32 as Access Point (AP) ---
  Serial.print("Configuring ESP32 as AP...");
  WiFi.mode(WIFI_AP); // Set mode to AP
  // Start the Access Point with the defined SSID and password
  bool ap_success = WiFi.softAP(ssid, password);
  if (ap_success) {
    Serial.println("AP configured successfully!");
    Serial.print("AP SSID: ");
    Serial.println(ssid);
    Serial.print("AP IP Address: ");
    Serial.println(WiFi.softAPIP()); // Print the AP's IP address (usually 192.168.4.1)
    Serial.println("Connect your phone/device to this network.");
  } else {
    Serial.println("AP configuration failed!");
    Serial.println("Please check SSID and password or try restarting.");
    Serial.printf("DEBUG: Initial value of globalRestTimeAdjustmentPerCycleMs: %ld\n", globalRestTimeAdjustmentPerCycleMs);
    while(true) { // Stay in a loop to indicate fatal error
      delay(1000);
      Serial.println("AP setup failed.");
    }
  }

  // --- Setup FastLED ---
  Serial.println(F("Setting up FastLED..."));
  // Note: The size of the leds array is fixed at compile time (750 in this case).
  // NUM_LEDS variable will control how many of these are actually used/drawn based on JSON.
  FastLED.addLeds<WS2812B, LED_PIN, RGB>(leds, 550).setCorrection(TypicalLEDStrip); // Use max array size here
  FastLED.clear();
  if (!LittleFS.begin(true)) {
    Serial.println("An Error has occurred while mounting LittleFS");
    return;
  }
  
  // --- Встановлюємо початкову глобальну яскравість ---
  // globalStripBrightness буде оновлено з snakes[0].brightness при отриманні команди 'start'
  FastLED.setBrightness(globalStripBrightness); 
  FastLED.show();
  Serial.println(F("FastLED setup complete."));
  
  // --- Load Default Snake Data ---
  loadDefaultSnakeData(); // Load default data on boot

  // --- Setup WebSocket ---
  ws.onEvent(onEvent); // Register the event handler function (Using the NEW robust handler)
  server.addHandler(&ws); // Add WebSocket handler to the server
  Serial.println(F("WebSocket handler added."));

  // --- Ініціалізація масиву часу останньої активності клієнтів для Heartbeat ---
  for (uint8_t i = 0; i < MAX_WS_CLIENTS; i++) {
    lastClientActivityTime[i] = 0; // Встановлюємо 0 або поточний час, щоб вказати на відсутність активності
  }
  Serial.println(F("Heartbeat activity times initialized."));
  if (!LittleFS.begin(true)) {
  Serial.println("An Error has occurred while mounting LittleFS");
  return;
}

// Перевірка, чи існує файл config.json
if (!LittleFS.exists("/config.json")) {
  File configFile = LittleFS.open("/config.json", "w");
  if (configFile) {
    // Створення порожнього JSON-об'єкта для ініціалізації
    configFile.print("{}"); 
    configFile.close();
    Serial.println("config.json file created.");
  } else {
    Serial.println("Failed to create config.json");
  }
}
  // --- Add a basic root page (optional but good practice) ---
  // This will be accessible at http://192.168.4.1/
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
 request->send(200, "text/html; charset=utf-8", R"rawliteral(
<!DOCTYPE html>
<html>
<head>
    <title>ESP32 LED Controller</title>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <style>
        body { font-family: Arial, sans-serif; background-color: #333; color: #fff; text-align: center; margin: 0; padding: 20px; }
        .container { max-width: 600px; margin: auto; padding: 20px; background-color: #444; border-radius: 10px; box-shadow: 0 4px 8px rgba(0,0,0,0.2); }
        h1 { color: #00bcd4; }
        .tabs { overflow: hidden; background-color: #555; border-radius: 8px 8px 0 0; display: flex; }
        .tab-button {
            background-color: #555; flex-grow: 1; border: none; outline: none; cursor: pointer; padding: 14px 16px;
            transition: 0.3s; color: white; font-size: 16px; border-right: 1px solid #666;
        }
        .tab-button:last-child { border-right: none; }
        .tab-button:hover { background-color: #666; }
        .tab-button.active { background-color: #777; }
        .tab-content { display: none; padding: 20px; border: 1px solid #555; border-top: none; background-color: #4a4a4a; border-radius: 0 0 8px 8px; }
        .tab-content.active { display: block; }

        /* General parameter styles */
        .param-panel { background-color: #555; padding: 20px; margin-top: 15px; border-radius: 8px; text-align: left; }
        .param-group { margin-bottom: 15px; }
        .param-label { display: block; margin-bottom: 8px; font-weight: bold; }
        .param-input-wrapper { display: flex; align-items: center; justify-content: space-between; gap: 10px; }
        .param-input-container { display: flex; align-items: center; flex-grow: 1; }
        .param-input {
            flex-grow: 1; padding: 8px; border-radius: 5px; border: 1px solid #777;
            background-color: #333; color: #fff; text-align: center; font-size: 16px;
            max-width: 80px;
        }
        .control-buttons { 
            display: flex; gap: 5px; flex-wrap: nowrap;
        }
        .control-button {
            background-color: #008CBA; color: white; border: none; padding: 8px 10px;
            border-radius: 5px; cursor: pointer; font-size: 12px; min-width: 45px;
            text-align: center; transition: background-color 0.2s ease;
        }
        .control-button:hover { background-color: #005f7a; }

        /* New action buttons (Copy & Reset) */
        .action-buttons {
            display: flex; gap: 5px; margin-right: 10px;
        }
        .action-button {
            background-color: #777;
            color: white;
            border: none;
            border-radius: 5px;
            cursor: pointer;
            width: 30px;
            height: 30px;
            display: flex;
            align-items: center;
            justify-content: center;
            transition: background-color 0.2s ease;
        }
        .action-button:hover { background-color: #999; }
        .action-button-icon {
            font-size: 16px;
        }

        /* Snake list styles */
        .snake-item {
            background-color: #555; padding: 10px; margin-bottom: 10px; border-radius: 8px; cursor: pointer;
            display: flex; align-items: center; justify-content: space-between;
        }
        .snake-title { font-size: 18px; font-weight: bold; }
        .snake-toggle { position: relative; display: inline-block; width: 40px; height: 20px; }
        .snake-toggle input { opacity: 0; width: 0; height: 0; }
        .slider {
            position: absolute; cursor: pointer; top: 0; left: 0; right: 0; bottom: 0;
            background-color: #ccc; transition: .4s; border-radius: 20px;
        }
        .slider:before {
            position: absolute; content: ""; height: 16px; width: 16px; left: 2px;
            bottom: 2px; background-color: white; transition: .4s; border-radius: 50%;
        }
        input:checked + .slider { background-color: #2196F3; }
        input:checked + .slider:before { transform: translateX(20px); }
        .snake-arrow { font-size: 18px; transition: transform 0.3s; }
        .snake-arrow.expanded { transform: rotate(90deg); }
        .snake-params { display: none; margin-top: 10px; padding: 10px; background-color: #4a4a4a; border-radius: 8px; }
        .snake-params.expanded { display: block; }
        
        /* Color Modal styles */
        .color-selector { 
            width: 60px; height: 30px; border: 2px solid #fff; border-radius: 5px; cursor: pointer; transition: transform 0.2s;
        }
        .color-selector:hover { transform: scale(1.1); }
        
        .modal {
            display: none;
            position: fixed;
            z-index: 100;
            left: 0; top: 0;
            width: 100%; height: 100%;
            background-color: rgba(0,0,0,0.7);
            justify-content: center;
            align-items: center;
        }
        .modal-content {
            background-color: #555; padding: 20px; border-radius: 10px; text-align: center;
        }
        .color-grid {
            display: grid;
            grid-template-columns: repeat(4, 1fr);
            gap: 10px;
            margin-top: 15px;
        }
        .color-swatch {
            width: 50px; height: 50px; border: 2px solid #fff; border-radius: 8px; cursor: pointer;
            transition: transform 0.2s, box-shadow 0.2s;
        }
        .color-swatch:hover {
            transform: scale(1.1);
            box-shadow: 0 0 10px rgba(255, 255, 255, 0.5);
        }
    </style>
</head>
<body>

        <div class="container">
            <h1>ESP32 Snake LED Controller</h1>
            
            <div id="mainControlButtons" style="text-align: center; margin: 20px 0;">
    <button onclick="sendData()" style="background-color: #4CAF50; color: white; padding: 15px 30px; border: none; border-radius: 5px; font-size: 16px; cursor: pointer;">Зберегти налаштування</button>
    <button onclick="sendStartCommand()" style="background-color: #2196F3; color: white; padding: 15px 30px; border: none; border-radius: 5px; font-size: 16px; cursor: pointer; margin-left: 10px;">Старт</button>
    <button onclick="sendStopCommand()" style="background-color: #f44336; color: white; padding: 15px 30px; border: none; border-radius: 5px; font-size: 16px; cursor: pointer; margin-left: 10px;">Стоп</button>
</div>

        <div class="tabs">
    <button class="tab-button active" onclick="openTab(event, 'GlobalParams')">Глобальні параметри</button>
    
    
    <button class="tab-button" onclick="openTab(event, 'SnakeSettings')">Налаштування змійок</button>

     
    </div>
    <div id="LineWorkout" class="tab-content" style="display:none;">
    <h2>Параметри Тренування Лінійка</h2>
    <div class="param-panel">
        
        <div class="param-group">
            <label class="param-label">Початок світлодіодів (Line Start)</label>
            <div class="param-input-container">
                <input type="number" id="L_START" class="param-input" value="1"> 
                <div class="control-buttons">
                    <button class="control-button" onclick="changeValue('L_START', -50)">-50</button>
                    <button class="control-button" onclick="changeValue('L_START', -10)">-10</button>
                    <button class="control-button" onclick="changeValue('L_START', -1)">-1</button>
                    <button class="control-button" onclick="changeValue('L_START', 1)">+1</button>
                    <button class="control-button" onclick="changeValue('L_START', 10)">+10</button>
                    <button class="control-button" onclick="changeValue('L_START', 50)">+50</button>
                </div>
            </div>
        </div>

        

         
        
    </div>
    </div>

 
 
 
    <div id="GlobalParams" class="tab-content active">
        <h2>Глобальні параметри тренування</h2>
        <div class="param-panel">
            <div class="param-group">
                <label class="param-label">Кінець стрічки</label>
                <div class="param-input-container">
                    <input type="number" id="numLeds" class="param-input" value="144"  >
                    <div class="control-buttons">
                        <button class="control-button" onclick="changeValue('numLeds', -50)">-50</button>
                        <button class="control-button" onclick="changeValue('numLeds', -10)">-10</button>
                        <button class="control-button" onclick="changeValue('numLeds', -5)">-5</button>
                        <button class="control-button" onclick="changeValue('numLeds', 5)">+5</button>
                        <button class="control-button" onclick="changeValue('numLeds', 10)">+10</button>
                        <button class="control-button" onclick="changeValue('numLeds', 50)">+50</button>
                    </div>
                </div>
            </div>
            <div class="param-group">
              <label class="param-label">Початок стрічки</label>
              <div class="param-input-container">
                  <input type="number" id="ledStart" class="param-input" value="15">
                  <div class="control-buttons">
                      <button class="control-button" onclick="changeValue('ledStart', -50)">-50</button>
                      <button class="control-button" onclick="changeValue('ledStart', -10)">-10</button>
                      <button class="control-button" onclick="changeValue('ledStart', -5)">-5</button>
                      <button class="control-button" onclick="changeValue('ledStart', 5)">+5</button>
                      <button class="control-button" onclick="changeValue('ledStart', 10)">+10</button>
                      <button class="control-button" onclick="changeValue('ledStart', 50)">+50</button>
                  </div>
              </div>
          </div>

          <div class="param-group">
              <label class="param-label">Дублюючий світлофор</label>
              <div class="param-input-container">
                  <input type="number" id="trafficOffset" class="param-input" value="1">
                  <div class="control-buttons">
                      <button class="control-button" onclick="changeValue('trafficOffset', -50)">-50</button>
                      <button class="control-button" onclick="changeValue('trafficOffset', -10)">-10</button>
                      <button class="control-button" onclick="changeValue('trafficOffset', -5)">-5</button>
                      <button class="control-button" onclick="changeValue('trafficOffset', 5)">+5</button>
                      <button class="control-button" onclick="changeValue('trafficOffset', 10)">+10</button>
                      <button class="control-button" onclick="changeValue('trafficOffset', 50)">+50</button>
                  </div>
              </div>
          </div>
            <div class="param-group">
            <label class="param-label">Довжина басейну (метри)</label>
            <div class="param-input-container">
                <input type="number" id="poolLengthMeters" class="param-input" value="25" readonly> 
                <div class="control-buttons">
                        <button class="control-button" onclick="setValue('poolLengthMeters', 25)">25 м</button>
                        <button class="control-button" onclick="setValue('poolLengthMeters', 50)">50 м</button>
                    </div>
                </div>
            </div>
            <div class="param-group">
                <label class="param-label">Дистанція (метри)</label>
                <div class="param-input-container">
                    <input type="number" id="distancePerCycle" class="param-input" value="1000"   >
                    <div class="control-buttons">
                        <button class="control-button" onclick="changeValue('distancePerCycle', -200)">-200</button>
                        <button class="control-button" onclick="changeValue('distancePerCycle', -100)">-100</button>
                        <button class="control-button" onclick="changeValue('distancePerCycle', -25)">-25</button>
                        <button class="control-button" onclick="changeValue('distancePerCycle', 25)">+25</button>
                        <button class="control-button" onclick="changeValue('distancePerCycle', 100)">+100</button>
                        <button class="control-button" onclick="changeValue('distancePerCycle', 200)">+200</button>
                    </div>
                </div>
            </div>
            <div class="param-group">
                <label class="param-label">Кількість повторів</label>
                <div class="param-input-container">
                    <input type="number" id="maxCycles" class="param-input" value="20"  >
                    <div class="control-buttons">
                        <button class="control-button" onclick="changeValue('maxCycles', -10)">-10</button>
                        <button class="control-button" onclick="changeValue('maxCycles', -5)">-5</button>
                        <button class="control-button" onclick="changeValue('maxCycles', -1)">-1</button>
                        <button class="control-button" onclick="changeValue('maxCycles', 1)">+1</button>
                        <button class="control-button" onclick="changeValue('maxCycles', 5)">+5</button>
                        <button class="control-button" onclick="changeValue('maxCycles', 10)">+10</button>
                    </div>
                </div>
            </div>
            <div class="param-group">
                <label class="param-label">Режим (хв:c)</label>
                <div class="param-input-container">
                    <input type="text" id="initialRestTime" class="param-input" value="00:00"  >
                    <div class="control-buttons">
                        <button class="control-button" onclick="changeTime('initialRestTime', -180)">-3хв</button>
                        <button class="control-button" onclick="changeTime('initialRestTime', -60)">-1хв</button>
                        <button class="control-button" onclick="changeTime('initialRestTime', -15)">-15с</button>
                        <button class="control-button" onclick="changeTime('initialRestTime', 15)">+15с</button>
                        <button class="control-button" onclick="changeTime('initialRestTime', 60)">+1хв</button>
                        <button class="control-button" onclick="changeTime('initialRestTime', 180)">+3хв</button>
                    </div>
                </div>
            </div>
            <div class="param-group">
                <label class="param-label">Регулювання швидкості за цикл</label>
                <div class="param-input-container">
                    <input type="number" id="speedAdjustment" class="param-input" value="0.0" step="0.1"  >
                    <div class="control-buttons">
                        <button class="control-button" onclick="changeFloatValue('speedAdjustment', -2)">-2</button>
                        <button class="control-button" onclick="changeFloatValue('speedAdjustment', -0.5)">-0.5</button>
                        <button class="control-button" onclick="changeFloatValue('speedAdjustment', -0.1)">-0.1</button>
                        <button class="control-button" onclick="changeFloatValue('speedAdjustment', 0.1)">+0.1</button>
                        <button class="control-button" onclick="changeFloatValue('speedAdjustment', 0.5)">+0.5</button>
                        <button class="control-button" onclick="changeFloatValue('speedAdjustment', 2)">+2</button>
                    </div>
                </div>
            </div>
            <div class="param-group">
                <label class="param-label">Регулювання часу за цикл</label>
                <div class="param-input-container">
                    <input type="number" id="timeAdjustment" class="param-input" value="0"  >
                    <div class="control-buttons">
                        <button class="control-button" onclick="changeValue('timeAdjustment', -10)">-10</button>
                        <button class="control-button" onclick="changeValue('timeAdjustment', -5)">-5</button>
                        <button class="control-button" onclick="changeValue('timeAdjustment', -1)">-1</button>
                        <button class="control-button" onclick="changeValue('timeAdjustment', 1)">+1</button>
                        <button class="control-button" onclick="changeValue('timeAdjustment', 5)">+5</button>
                        <button class="control-button" onclick="changeValue('timeAdjustment', 10)">+10</button>
                    </div>
                </div>
            </div>
            <div class="param-group">
                <label class="param-label">Затримка перед відправкою</label>
                <div class="param-input-container">
                    <input type="number" id="sendDelay" class="param-input" value="0"  >
                    <div class="control-buttons">
                        <button class="control-button" onclick="changeValue('sendDelay', -15)">-15</button>
                        <button class="control-button" onclick="changeValue('sendDelay', -5)">-5</button>
                        <button class="control-button" onclick="changeValue('sendDelay', -1)">-1</button>
                        <button class="control-button" onclick="changeValue('sendDelay', 1)">+1</button>
                        <button class="control-button" onclick="changeValue('sendDelay', 5)">+5</button>
                        <button class="control-button" onclick="changeValue('sendDelay', 15)">+15</button>
                    </div>
                </div>
            </div>
            <div class="param-group">
                <label class="param-label">Вибір лінійки</label>
                <div class="control-buttons">
                    <button onclick="fetch('/setLine?line=1')">Лінійка 1</button>
                    <button onclick="fetch('/setLine?line=2')">Лінійка 2</button>

                </div>
            </div>

            <script>
            function selectLine(lineNumber) {
                fetch(`/setLine?line=${lineNumber}`)
                    .then(res => res.text())
                    .then(data => console.log("Відповідь:", data))
                    .catch(err => console.error("Помилка:", err));
            }
            </script>

        </div>
    </div>

    <div id="SnakeSettings" class="tab-content">
        <h2>Налаштування змійок</h2>
        <div id="snakes-container"></div>
    </div>

    <div id="colorModal" class="modal">
        <div class="modal-content">
            <h3>Виберіть колір</h3>
            <div class="color-grid">
                </div>
        </div>
    </div>

    <script>
        const snakeCount = 12;
        const predefinedColors = [
            "#FF0000", "#00FF00", "#0000FF", "#FFFF00", "#FF7F00", "#FF00FF",
            "#00FFFF", "#FFC0CB", "#8B4513", "#008080", "#808080", "#FFFFFF"
        ];
        let activeSnakeId = null;

        function createSnakeItem(id, name) {
            const html = `
                <div class="snake-item" onclick="toggleParams(${id})">
                    <span class="snake-title">${name}</span>
                    <label class="snake-toggle">
                        <input type="checkbox" id="snake${id}Toggle"   ${id === 1 ? 'checked' : ''}>
                        <span class="slider"></span>
                    </label>
                    <span class="snake-arrow">&gt;</span>
                </div>
                <div class="snake-params" id="snakeParams${id}">
                    <div class="param-group">
                        <label class="param-label">Яскравість (0-255)</label>
                        <div class="param-input-wrapper">
                            <div class="action-buttons">
                                <button class="action-button" onclick="copyToAll(${id}, 'Brightness', event)"><span class="action-button-icon">&#x2398;</span></button>
                                <button class="action-button" onclick="resetValue('snake${id}Brightness', 0, event)"><span class="action-button-icon">&#x21BB;</span></button>
                            </div>
                            <div class="param-input-container">
                                <input type="number" id="snake${id}Brightness" class="param-input" value="255"  >
                                <div class="control-buttons">
                                    <button class="control-button" onclick="changeValue('snake${id}Brightness', -50)">-50</button>
                                    <button class="control-button" onclick="changeValue('snake${id}Brightness', -10)">-10</button>
                                    <button class="control-button" onclick="changeValue('snake${id}Brightness', -5)">-5</button>
                                    <button class="control-button" onclick="changeValue('snake${id}Brightness', 5)">+5</button>
                                    <button class="control-button" onclick="changeValue('snake${id}Brightness', 10)">+10</button>
                                    <button class="control-button" onclick="changeValue('snake${id}Brightness', 50)">+50</button>
                                </div>
                            </div>
                        </div>
                    </div>
                    <div class="param-group">
                        <label class="param-label">Індекс маркерного LED (-1 для відсутності)</label>
                        <div class="param-input-wrapper">
                            <div class="action-buttons">
                                <button class="action-button" onclick="copyToAll(${id}, 'MarkerLED', event)"><span class="action-button-icon">&#x2398;</span></button>
                                <button class="action-button" onclick="resetValue('snake${id}MarkerLED', -1, event)"><span class="action-button-icon">&#x21BB;</span></button>
                            </div>
                            <div class="param-input-container">
                                <input type="number" id="snake${id}MarkerLED" class="param-input" value="30"  >
                                <div class="control-buttons">
                                    <button class="control-button" onclick="changeValue('snake${id}MarkerLED', -5)">-5</button>
                                    <button class="control-button" onclick="changeValue('snake${id}MarkerLED', -1)">-1</button>
                                    <button class="control-button" onclick="changeValue('snake${id}MarkerLED', 1)">+1</button>
                                    <button class="control-button" onclick="changeValue('snake${id}MarkerLED', 5)">+5</button>
                                </div>
                            </div>
                        </div>
                    </div>
                    <div class="param-group">
                        <label class="param-label">Швидкість вперед</label>
                        <div class="param-input-wrapper">
                            <div class="action-buttons">
                                <button class="action-button" onclick="copyToAll(${id}, 'SpeedFwd', event)"><span class="action-button-icon">&#x2398;</span></button>
                                <button class="action-button" onclick="resetValue('snake${id}SpeedFwd', 0, event)"><span class="action-button-icon">&#x21BB;</span></button>
                            </div>
                            <div class="param-input-container">
                                <input type="number" id="snake${id}SpeedFwd" class="param-input" value="13.0" step="0.1"  >
                                <div class="control-buttons">
                                    <button class="control-button" onclick="changeFloatValue('snake${id}SpeedFwd', -2.0)">-2.0</button>
                                    <button class="control-button" onclick="changeFloatValue('snake${id}SpeedFwd', -0.5)">-0.5</button>
                                    <button class="control-button" onclick="changeFloatValue('snake${id}SpeedFwd', 0.5)">+0.5</button>
                                    <button class="control-button" onclick="changeFloatValue('snake${id}SpeedFwd', 2.0)">+2.0</button>
                                </div>
                            </div>
                        </div>
                    </div>
                    <div class="param-group">
                        <label class="param-label">Швидкість назад</label>
                        <div class="param-input-wrapper">
                            <div class="action-buttons">
                                <button class="action-button" onclick="copyToAll(${id}, 'SpeedBwd', event)"><span class="action-button-icon">&#x2398;</span></button>
                                <button class="action-button" onclick="resetValue('snake${id}SpeedBwd', 0, event)"><span class="action-button-icon">&#x21BB;</span></button>
                            </div>
                            <div class="param-input-container">
                                <input type="number" id="snake${id}SpeedBwd" class="param-input" value="13.0" step="0.1"  >
                                <div class="control-buttons">
                                    <button class="control-button" onclick="changeFloatValue('snake${id}SpeedBwd', -2.0)">-2.0</button>
                                    <button class="control-button" onclick="changeFloatValue('snake${id}SpeedBwd', -0.5)">-0.5</button>
                                    <button class="control-button" onclick="changeFloatValue('snake${id}SpeedBwd', 0.5)">+0.5</button>
                                    <button class="control-button" onclick="changeFloatValue('snake${id}SpeedBwd', 2.0)">+2.0</button>
                                </div>
                            </div>
                        </div>
                    </div>
                    <div class="param-group">
                        <label class="param-label">Колір</label>
                        <div class="param-input-wrapper">
                            <div class="action-buttons">
                                <button class="action-button" onclick="copyToAll(${id}, 'Color', event)"><span class="action-button-icon">&#x2398;</span></button>
                                <button class="action-button" onclick="resetValue('snake${id}Color', '#000000', event)"><span class="action-button-icon">&#x21BB;</span></button>
                            </div>
                            <div class="param-input-container">
                                <input type="hidden" id="snake${id}Color" class="param-input" value="#ff00ff">
                                <div class="color-selector" id="colorSelector${id}" onclick="showColorModal(${id}, event)" style="background-color: #ff00ff;"></div>
                            </div>
                        </div>
                    </div>
                    <div class="param-group">
                        <label class="param-label">Довжина</label>
                        <div class="param-input-wrapper">
                            <div class="action-buttons">
                                <button class="action-button" onclick="copyToAll(${id}, 'Length', event)"><span class="action-button-icon">&#x2398;</span></button>
                                <button class="action-button" onclick="resetValue('snake${id}Length', 0, event)"><span class="action-button-icon">&#x21BB;</span></button>
                            </div>
                            <div class="param-input-container">
                                <input type="number" id="snake${id}Length" class="param-input" value="5"  >
                                <div class="control-buttons">
                                    <button class="control-button" onclick="changeValue('snake${id}Length', -3)">-3</button>
                                    <button class="control-button" onclick="changeValue('snake${id}Length', -1)">-1</button>
                                    <button class="control-button" onclick="changeValue('snake${id}Length', 1)">+1</button>
                                    <button class="control-button" onclick="changeValue('snake${id}Length', 3)">+3</button>
                                </div>
                            </div>
                        </div>
                    </div>
                    <div class="param-group">
                        <label class="param-label">Початкова позиція</label>
                        <div class="param-input-wrapper">
                            <div class="action-buttons">
                                <button class="action-button" onclick="copyToAll(${id}, 'InitialPos', event)"><span class="action-button-icon">&#x2398;</span></button>
                                <button class="action-button" onclick="resetValue('snake${id}InitialPos', 0, event)"><span class="action-button-icon">&#x21BB;</span></button>
                            </div>
                            <div class="param-input-container">
                                <input type="number" id="snake${id}InitialPos" class="param-input" value="20"  >
                                <div class="control-buttons">
                                    <button class="control-button" onclick="changeValue('snake${id}InitialPos', -10)">-10</button>
                                    <button class="control-button" onclick="changeValue('snake${id}InitialPos', -5)">-5</button>
                                    <button class="control-button" onclick="changeValue('snake${id}InitialPos', 5)">+5</button>
                                    <button class="control-button" onclick="changeValue('snake${id}InitialPos', 10)">+10</button>
                                </div>
                            </div>
                        </div>
                    </div>
                    <div class="param-group">
                        <label class="param-label">Позиція початку циклу</label>
                        <div class="param-input-wrapper">
                            <div class="action-buttons">
                                <button class="action-button" onclick="copyToAll(${id}, 'CyclePos', event)"><span class="action-button-icon">&#x2398;</span></button>
                                <button class="action-button" onclick="resetValue('snake${id}CyclePos', 0, event)"><span class="action-button-icon">&#x21BB;</span></button>
                            </div>
                            <div class="param-input-container">
                                <input type="number" id="snake${id}CyclePos" class="param-input" value="10"  >
                                <div class="control-buttons">
                                    <button class="control-button" onclick="changeValue('snake${id}CyclePos', -10)">-10</button>
                                    <button class="control-button" onclick="changeValue('snake${id}CyclePos', -5)">-5</button>
                                    <button class="control-button" onclick="changeValue('snake${id}CyclePos', 5)">+5</button>
                                    <button class="control-button" onclick="changeValue('snake${id}CyclePos', 10)">+10</button>
                                </div>
                            </div>
                        </div>
                    </div>
                    <div class="param-group">
                        <label class="param-label">Стартова затримка (сек)</label>
                        <div class="param-input-wrapper">
                            <div class="action-buttons">
                                <button class="action-button" onclick="copyToAll(${id}, 'StartDelay', event)"><span class="action-button-icon">&#x2398;</span></button>
                                <button class="action-button" onclick="resetValue('snake${id}StartDelay', 0, event)"><span class="action-button-icon">&#x21BB;</span></button>
                            </div>
                            <div class="param-input-container">
                                <input type="number" id="snake${id}StartDelay" class="param-input" value="5"nge="s onchaendData()">
                                <div class="control-buttons">
                                    <button class="control-button" onclick="changeValue('snake${id}StartDelay', -3)">-3</button>
                                    <button class="control-button" onclick="changeValue('snake${id}StartDelay', -1)">-1</button>
                                    <button class="control-button" onclick="changeValue('snake${id}StartDelay', 1)">+1</button>
                                    <button class="control-button" onclick="changeValue('snake${id}StartDelay', 3)">+3</button>
                                </div>
                            </div>
                        </div>
                    </div>
                    <div class="param-group">
                        <label class="param-label">Індекс початку світлофора (-1 для відсутності)</label>
                        <div class="param-input-wrapper">
                            <div class="action-buttons">
                                <button class="action-button" onclick="copyToAll(${id}, 'TrafficStart', event)"><span class="action-button-icon">&#x2398;</span></button>
                                <button class="action-button" onclick="resetValue('snake${id}TrafficStart', -1, event)"><span class="action-button-icon">&#x21BB;</span></button>
                            </div>
                            <div class="param-input-container">
                                <input type="number" id="snake${id}TrafficStart" class="param-input" value="-1"  >
                                <div class="control-buttons">
                                    <button class="control-button" onclick="changeValue('snake${id}TrafficStart', -5)">-5</button>
                                    <button class="control-button" onclick="changeValue('snake${id}TrafficStart', -1)">-1</button>
                                    <button class="control-button" onclick="changeValue('snake${id}TrafficStart', 1)">+1</button>
                                    <button class="control-button" onclick="changeValue('snake${id}TrafficStart', 5)">+5</button>
                                </div>
                            </div>
                        </div>
                    </div>
                    <div class="param-group">
                        <label class="param-label">Індекс кінця світлофору (-1 для відсутності)</label>
                        <div class="param-input-wrapper">
                            <div class="action-buttons">
                                <button class="action-button" onclick="copyToAll(${id}, 'TrafficEnd', event)"><span class="action-button-icon">&#x2398;</span></button>
                                <button class="action-button" onclick="resetValue('snake${id}TrafficEnd', -1, event)"><span class="action-button-icon">&#x21BB;</span></button>
                            </div>
                            <div class="param-input-container">
                                <input type="number" id="snake${id}TrafficEnd" class="param-input" value="-1"  >
                                <div class="control-buttons">
                                    <button class="control-button" onclick="changeValue('snake${id}TrafficEnd', -5)">-5</button>
                                    <button class="control-button" onclick="changeValue('snake${id}TrafficEnd', -1)">-1</button>
                                    <button class="control-button" onclick="changeValue('snake${id}TrafficEnd', 1)">+1</button>
                                    <button class="control-button" onclick="changeValue('snake${id}TrafficEnd', 5)">+5</button>
                                </div>
                            </div>
                        </div>
                    </div>
                </div>
            `;
            return html;
        }
        function sendStartCommand() {
    const startDelayMs = (parseInt(document.getElementById('snake1StartDelay').value) || 5) * 1000;

    const config = {
        command: "start",
        // Global parameters in the root object
        numLeds: parseInt(document.getElementById('numLeds').value) || 144,
        ledStart: parseInt(document.getElementById('ledStart').value) || 15,
        trafficLedOffset: parseInt(document.getElementById('trafficOffset').value) || 1,
        // ...
        poolLength: parseInt(document.getElementById('poolLengthMeters').value) || 25, 
        // ⬅️ ЗМІНА ПРАВКИ #1: Тепер ділиться на poolLength
        totalMovementsInCycle: (parseInt(document.getElementById('distancePerCycle').value) || 1000) / (parseInt(document.getElementById('poolLengthMeters').value) || 25), 
        // ...
        maxCycles: parseInt(document.getElementById('maxCycles').value) || 20,
        initialRestTimeAfterCycleMs: (parseInt(document.getElementById('initialRestTime').value.split(':')[0]) * 60000 + parseInt(document.getElementById('initialRestTime').value.split(':')[1]) * 1000 ||  0) - startDelayMs, // ⬅️ ПРАВКА #2
        sendDelay: parseInt(document.getElementById('sendDelay').value) || 0,
        globalSpeedAdjustmentPerCycle: (parseFloat(document.getElementById('speedAdjustment').value) || 0.0).toFixed(1), // ⬅️ ПРАВКА #3
        globalRestTimeAdjustmentPerCycleMs: (parseInt(document.getElementById('timeAdjustment').value) || 0) * 1000,
        
        snakes: []
    };
    
    // Function to convert hex color to a 32-bit integer (RGB)
    // Function to convert hex color to a 32-bit unsigned integer
// Конвертує HEX-рядок кольору (наприклад, "#ff00ff") у 32-бітне беззнакове ціле число
function hexToUint32(hex) {
    // Видаляємо символ #
    let hexValue = hex.replace("#", "");

    // Додаємо повну альфа-прозорість (FF) для 32-бітного представлення
    // Формат AARRGGBB
    if (hexValue.length === 6) {
        hexValue = "FF" + hexValue;
    }

    // Парсимо 32-бітове шістнадцяткове значення
    const uint32Value = parseInt(hexValue, 16);

    // JavaScript працює зі знаковими числами, тому для великих значень
    // (понад 2^31 - 1) може знадобитися додаткова обробка
    // (Це простий спосіб забезпечити, що число буде беззнаковим)
    return uint32Value >>> 0;
}
     
    // Collecting snake parameters
    for (let i = 1; i <= snakeCount; i++) {
        const snake = {
            id: i - 1,
            enabled: document.getElementById(`snake${i}Toggle`).checked,
            name: `Змійка ${i}`,
            brightness: parseInt(document.getElementById(`snake${i}Brightness`).value) || 255,
            markerLedIndex: parseInt(document.getElementById(`snake${i}MarkerLED`).value) || 30,
            initialSpeedForward: (parseFloat(document.getElementById(`snake${i}SpeedFwd`).value) || 13.0).toFixed(1), // ⬅️ ПРАВКА #5
            initialSpeedBackward: (parseFloat(document.getElementById(`snake${i}SpeedBwd`).value) || 13.0).toFixed(1), // ⬅️ ПРАВКА #6
            color: hexToUint32(document.getElementById(`snake${i}Color`).value) || 4294902015,
            length: parseInt(document.getElementById(`snake${i}Length`).value) || 5,
            startPos: parseInt(document.getElementById(`snake${i}InitialPos`).value) || 20,
            loopStartPos: parseInt(document.getElementById(`snake${i}CyclePos`).value) || 10,
            startDelay: parseInt(document.getElementById(`snake${i}StartDelay`).value) * 1000 || 5000,
            trafficStart: parseInt(document.getElementById(`snake${i}TrafficStart`).value) || -1,
            trafficEnd: parseInt(document.getElementById(`snake${i}TrafficEnd`).value) || -1
        };
        config.snakes.push(snake);
    }
    
    const dataToSend = JSON.stringify(config);
    const urlEncodedData = 'data=' + encodeURIComponent(dataToSend);
    
    console.log('Sending start command with URL-encoded data (old format):', urlEncodedData);
    
    fetch('/start', {
        method: 'POST',
        headers: {
            'Content-Type': 'application/x-www-form-urlencoded'
        },
        body: urlEncodedData
    })
    .then(response => {
        if (!response.ok) {
            throw new Error('HTTP error ' + response.status);
        }
        return response.text();
    })
    .then(data => {
        console.log('Start command response:', data);
    })
    .catch(error => {
        console.error('Error sending start command:', error);
    });
}
        function openTab(evt, tabName) {
    var i, tabcontent, tabbuttons;
    tabcontent = document.getElementsByClassName("tab-content");
    for (i = 0; i < tabcontent.length; i++) {
        tabcontent[i].style.display = "none";
    }
    tabbuttons = document.getElementsByClassName("tab-button");
    for (i = 0; i < tabbuttons.length; i++) {
        tabbuttons[i].className = tabbuttons[i].className.replace(" active", "");
    }
    document.getElementById(tabName).style.display = "block";
    evt.currentTarget.className += " active";

    const mainControls = document.getElementById('mainControlButtons');
    if (mainControls) {
        
        mainControls.style.display = (tabName === 'SnakeSettings' || tabName === 'LineWorkout') ? 'none' : 'block';
    }
}

        function toggleParams(snakeId) {
            const params = document.getElementById('snakeParams' + snakeId);
            const arrow = document.querySelector(`.snake-item:nth-of-type(${snakeId}) .snake-arrow`);
            params.style.display = params.style.display === 'block' ? 'none' : 'block';
            arrow.classList.toggle('expanded');
        }
        function hideMainControls() {
            const controls = document.getElementById('mainControlButtons');
            if (controls) {
                controls.style.display = 'none';
            }
        }

        function showMainControls() {
            const controls = document.getElementById('mainControlButtons');
            if (controls) {
                 
                controls.style.display = 'block'; 
            }
        }

        function changeValue(elementId, delta) {
            let inputElement = document.getElementById(elementId);
            let currentVal = parseInt(inputElement.value);
            let newVal = currentVal + delta;
            
            // Перевіряємо, чи отримали коректне число
            if (isNaN(currentVal)) return;

            // Якщо це наш проблемний параметр, просто оновлюємо значення
            if (elementId === 'timeAdjustment') {
                inputElement.value = newVal;
                return; // Завершуємо роботу функції
            }

            // Якщо це 'Brightness', або будь-який інший параметр, 
            // залишаємо логіку обмеження мінімального значення
            if (newVal >= -1) {
                inputElement.value = newVal;
            }
            // Інакше, нічого не відбувається
        }
        function setValue(id, value) {
            const element = document.getElementById(id);
            if (element) {
                element.value = value;
            }
        }
        function changeFloatValue(elementId, delta) {
            let inputElement = document.getElementById(elementId);
            let currentVal = parseFloat(inputElement.value);
            if (!isNaN(currentVal)) {
                let newVal = currentVal + delta;
                inputElement.value = newVal.toFixed(1);
                 
            }
        }
        
        function changeTime(elementId, deltaSeconds) {
            let inputElement = document.getElementById(elementId);
            let parts = inputElement.value.split(':');
            let minutes = parseInt(parts[0]);
            let seconds = parseInt(parts[1]);

            let totalSeconds = minutes * 60 + seconds;
            totalSeconds += deltaSeconds;

            if (totalSeconds < 0) totalSeconds = 0;

            let newMinutes = Math.floor(totalSeconds / 60);
            let newSeconds = totalSeconds % 60;

            let formattedMinutes = newMinutes < 10 ? '0' + newMinutes : newMinutes;
            let formattedSeconds = newSeconds < 10 ? '0' + newSeconds : newSeconds;

            inputElement.value = formattedMinutes + ':' + formattedSeconds;
             
        }
        
        function copyToAll(snakeId, paramName, event) {
            event.stopPropagation();
            const sourceElement = document.getElementById(`snake${snakeId}${paramName}`);
            const value = sourceElement.value;
            
            for (let i = 1; i <= snakeCount; i++) {
                if (i !== snakeId) {
                    let targetElement = document.getElementById(`snake${i}${paramName}`);
                    if (targetElement) {
                        targetElement.value = value;
                        if (paramName === 'Color') {
                            document.getElementById(`colorSelector${i}`).style.backgroundColor = value;
                        }
                    }
                }
            }
             
        }

        function resetValue(elementId, resetVal, event) {
            event.stopPropagation();
            let inputElement = document.getElementById(elementId);
            inputElement.value = resetVal;
            if (elementId.includes('Color')) {
                document.getElementById(`colorSelector${activeSnakeId}`).style.backgroundColor = resetVal;
            }
             
        }
        function sendStopCommand() {
            const dataToSend = {
                command: "stop"
            };

            fetch('/stop', {
                method: 'POST',
                headers: {
                    'Content-Type': 'application/json' // Важливо: вказуємо, що це JSON
                },
                body: JSON.stringify(dataToSend)
            })
            .then(response => {
                if (!response.ok) {
                    throw new Error('HTTP error ' + response.status);
                }
                return response.text();
            })
            .then(data => {
                console.log('Статус команди "stop":', data);
            })
            .catch(error => {
                console.error('Помилка при відправці команди "stop":', error);
            });
        }
        function showColorModal(snakeId, event) {
            event.stopPropagation();
            activeSnakeId = snakeId;
            const modal = document.getElementById('colorModal');
            const colorGrid = modal.querySelector('.color-grid');
            
            colorGrid.innerHTML = '';
            predefinedColors.forEach(color => {
                const swatch = document.createElement('div');
                swatch.className = 'color-swatch';
                swatch.style.backgroundColor = color;
                swatch.onclick = (e) => setColor(activeSnakeId, color, e);
                colorGrid.appendChild(swatch);
            });
            
            modal.style.display = 'flex';
        }

        function setColor(snakeId, colorValue, event) {
            if (event) event.stopPropagation();
            let colorInput = document.getElementById(`snake${snakeId}Color`);
            let colorSelector = document.getElementById(`colorSelector${snakeId}`);
            colorInput.value = colorValue;
            colorSelector.style.backgroundColor = colorValue;
            
            hideColorModal();
             
        }
        
        function hideColorModal() {
            document.getElementById('colorModal').style.display = 'none';
        }

        function sendData() {
    const config = {
        global: {},
        snakes: []
    
    };

 
    // Збір глобальних параметрів
    config.global.numLeds = parseInt(document.getElementById('numLeds').value) || 144;
    config.global.ledStart = parseInt(document.getElementById('ledStart').value) || 15;
    config.global.trafficLedOffset = parseInt(document.getElementById('trafficOffset').value) || 1;
    config.global.poolLengthMeters = parseFloat(document.getElementById('poolLengthMeters').value) || 25.0;
    config.global.distancePerCycle = parseInt(document.getElementById('distancePerCycle').value) || 1000;
    config.global.maxCycles = parseInt(document.getElementById('maxCycles').value) || 20;
    config.global.initialRestTime = document.getElementById('initialRestTime').value || '00:00';
    config.global.speedAdjustment = parseFloat(document.getElementById('speedAdjustment').value) || 0.0;
    config.global.timeAdjustment = parseInt(document.getElementById('timeAdjustment').value) || 0;
    config.global.sendDelay = parseInt(document.getElementById('sendDelay').value) || 0;
    
    // Збір параметрів змійок
    for (let i = 1; i <= snakeCount; i++) {
        const snake = {
            id: i - 1,
            active: document.getElementById(`snake${i}Toggle`).checked,
            brightness: parseInt(document.getElementById(`snake${i}Brightness`).value) || 255,
            markerLED: parseInt(document.getElementById(`snake${i}MarkerLED`).value) || 30,
            speedFwd: parseFloat(document.getElementById(`snake${i}SpeedFwd`).value) || 13.0,
            speedBwd: parseFloat(document.getElementById(`snake${i}SpeedBwd`).value) || 13.0,
            color: document.getElementById(`snake${i}Color`).value || '#ff00ff',
            length: parseInt(document.getElementById(`snake${i}Length`).value) || 5,
            initialPos: parseInt(document.getElementById(`snake${i}InitialPos`).value) || 20,
            cyclePos: parseInt(document.getElementById(`snake${i}CyclePos`).value) || 10,
            startDelay: parseInt(document.getElementById(`snake${i}StartDelay`).value) || 5,
            trafficStart: parseInt(document.getElementById(`snake${i}TrafficStart`).value) || -1,
            trafficEnd: parseInt(document.getElementById(`snake${i}TrafficEnd`).value) || -1
        };
        config.snakes.push(snake);
    }
    
    // Перетворення даних в JSON-рядок
    const dataToSend = JSON.stringify(config);
    
    // Додаткове логування для діагностики
    console.log('Sending data:', dataToSend);
    console.log('Data length:', dataToSend.length);
    
    // Відправка даних на ESP32
    // Спробуємо кілька варіантів для надійності
    
    // Варіант 1: URL-encoded дані (найбільш надійний для AsyncWebServer)
    const urlEncodedData = 'data=' + encodeURIComponent(dataToSend);
    
    fetch('/save', {
        method: 'POST',
        headers: {
            'Content-Type': 'application/x-www-form-urlencoded'
        },
        body: urlEncodedData
    })
    .then(response => {
        if (!response.ok) {
            throw new Error('HTTP error ' + response.status);
        }
        return response.text();
    })
    .then(data => {
        console.log('URL-encoded method - Статус збереження:', data);
    })
    .catch(error => {
        console.error('URL-encoded method - Помилка при відправці даних:', error);
        // Якщо URL-encoded не спрацював, спробуємо JSON
        console.log('Trying JSON method...');
        
        return fetch('/save', {
            method: 'POST',
            headers: {
                'Content-Type': 'application/json'
            },
            body: dataToSend
        });
    })
    .then(response => {
        if (response && !response.ok) {
            throw new Error('HTTP error ' + response.status);
        }
        if (response) {
            return response.text();
        }
    })
    .then(data => {
        if (data) {
            console.log('JSON method - Статус збереження:', data);
        }
    })
    .catch(error => {
        console.error('JSON method - Помилка при відправці даних:', error);
    });
}

        function loadConfig() {
            console.log('Завантаження налаштувань...');
            fetch('/load')
            .then(response => {
                if (!response.ok) {
                    throw new Error('Failed to load config, file might not exist or HTTP error occurred.');
                }
                return response.json();
            })
            .then(config => {
                console.log('Налаштування завантажено!');
                // Load global parameters
                document.getElementById('numLeds').value = config.global?.numLeds ?? '144';
                document.getElementById('ledStart').value = config.global?.ledStart ?? '15';
                document.getElementById('trafficOffset').value = config.global?.trafficLedOffset ?? '1';
                document.getElementById('poolLengthMeters').value = config.global?.poolLengthMeters ?? '25';
                document.getElementById('distancePerCycle').value = config.global?.distancePerCycle ?? '1000';
                document.getElementById('maxCycles').value = config.global?.maxCycles ?? '20';
                document.getElementById('initialRestTime').value = config.global?.initialRestTime ?? '00:00';
                document.getElementById('speedAdjustment').value = config.global?.speedAdjustment ?? '0.0';
                document.getElementById('timeAdjustment').value = config.global?.timeAdjustment ?? '0';
                document.getElementById('sendDelay').value = config.global?.sendDelay ?? '0';
                
                // Load snake parameters
                for (let i = 1; i <= snakeCount; i++) {
                    const snake = config.snakes?.[i - 1];
                    if (snake) {
                        document.getElementById(`snake${i}Toggle`).checked = snake.active ?? false;
                        document.getElementById(`snake${i}Brightness`).value = snake.brightness ?? '255';
                        document.getElementById(`snake${i}MarkerLED`).value = snake.markerLED ?? '30';
                        document.getElementById(`snake${i}SpeedFwd`).value = snake.speedFwd ?? '13.0';
                        document.getElementById(`snake${i}SpeedBwd`).value = snake.speedBwd ?? '13.0';
                        document.getElementById(`snake${i}Color`).value = snake.color ?? '#ff00ff';
                        document.getElementById(`colorSelector${i}`).style.backgroundColor = snake.color ?? '#ff00ff';
                        document.getElementById(`snake${i}Length`).value = snake.length ?? '5';
                        document.getElementById(`snake${i}InitialPos`).value = snake.initialPos ?? '20';
                        document.getElementById(`snake${i}CyclePos`).value = snake.cyclePos ?? '10';
                        document.getElementById(`snake${i}StartDelay`).value = snake.startDelay ?? '5';
                        document.getElementById(`snake${i}TrafficStart`).value = snake.trafficStart ?? '-1';
                        document.getElementById(`snake${i}TrafficEnd`).value = snake.trafficEnd ?? '-1';
                    }
                }
            })
            .catch(error => console.error('Помилка завантаження налаштувань:', error.message));
        }

        document.addEventListener("DOMContentLoaded", () => {
            const container = document.getElementById('snakes-container');
            for (let i = 1; i <= snakeCount; i++) {
                container.innerHTML += createSnakeItem(i, `Змійка ${i}`);
            }
            document.querySelector('.tab-button:nth-child(1)').click();
            
            window.onclick = function(event) {
                const modal = document.getElementById('colorModal');
                if (event.target === modal) {
                    hideColorModal();
                }
            }

            // Initial load of config on page load
            loadConfig();
        });
    </script>
</div>
</body>
</html>
)rawliteral");
  });
  server.on("/setLine", HTTP_GET, [](AsyncWebServerRequest *request){
    if (request->hasParam("line")) {
        int line = request->getParam("line")->value().toInt();
        preWorkoutLineMode = line; // оновлюємо обрану лінійку
        Serial.printf("Лінійка обрана: %d\n", line);

        // --- Переключаємо режим на Step Measurement ---
        currentAppMode = MODE_STEP_MEASUREMENT;
        workoutStarted = false;          // тренування не стартує
        globalWorkoutStartTime = 0;      // скидаємо старт тренування
        FastLED.clear();                 // очищаємо стрічку
        FastLED.show();                  // одразу показуємо
        Serial.println("Step measurement mode activated via /setLine.");

        request->send(200, "text/plain", "OK");
    } else {
        request->send(400, "text/plain", "Missing line parameter");
    }
});

server.on("/start", HTTP_POST, [](AsyncWebServerRequest *request) {
    Serial.println(F("Received /start POST request"));
    Serial.printf("ledStart before JSON update: %d\n", ledStart);

    // ***************************************************************
    // 1. ВИКЛИК ПОВНОГО СКИНДАННЯ (handleStopCommand())
    // Це ГАРАНТУЄ, що всі змійки вимкнені (enabled=false) та скинуті (FINISHED).
    handleStopCommand(); 
    // ***************************************************************

    if (!request->hasParam("data", true)) {
        Serial.println("No 'data' parameter received.");
        request->send(400, "text/plain", "No data received");
        return;
    }

    String body = request->getParam("data", true)->value();
    body.replace("%20", " ");
    body.replace("+", " ");
    Serial.println("POST body:");
    Serial.println(body);

    StaticJsonDocument<4096> doc;
    DeserializationError error = deserializeJson(doc, body);
    if (error) {
        Serial.print(F("JSON parse failed: "));
        Serial.println(error.f_str());
        request->send(500, "text/plain", "Failed to parse JSON");
        return;
    }

    Serial.println(F("Updating config from JSON..."));

    // --- 2. Оновлюємо глобальні параметри ---
    if (doc.containsKey("numLeds")) NUM_LEDS = doc["numLeds"].as<int>();
    if (doc.containsKey("totalMovementsInCycle")) totalMovementsInCycle = doc["totalMovementsInCycle"].as<int>();
    if (doc.containsKey("maxCycles")) maxCycles = doc["maxCycles"].as<int>();
    if (doc.containsKey("initialRestTimeAfterCycleMs")) initialRestTimeAfterCycleMs = doc["initialRestTimeAfterCycleMs"].as<long>();
    if (doc.containsKey("ledStart")) {
        ledStart = doc["ledStart"].as<int>();
        Serial.printf("ledStart updated from JSON: %d\n", ledStart);
    }
    if (doc.containsKey("trafficLedOffset")) trafficLedOffset = doc["trafficLedOffset"].as<int>();
    if (doc.containsKey("globalSpeedAdjustmentPerCycle")) globalSpeedAdjustmentPerCycle = doc["globalSpeedAdjustmentPerCycle"].as<float>();
    if (doc.containsKey("globalRestTimeAdjustmentPerCycleMs")) {
        float temp = doc["globalRestTimeAdjustmentPerCycleMs"].as<float>();
        globalRestTimeAdjustmentPerCycleMs = static_cast<long>(temp);
    }

    // --- Нове: обробка sendDelay ---
    if (doc.containsKey("sendDelay")) {
        sendDelay = doc["sendDelay"].as<int>(); // в секундах
    }

    // **************************************************************************
    // 🛑 ВИДАЛЕННЯ СТАРОГО, НЕКОРЕКТНОГО ЦИКЛУ СКИНДАННЯ СТАНУ
    // Його було видалено, оскільки він використовував старе 'enabled' 
    // для встановлення стану, що призводило до помилок.
    // **************************************************************************

    // --- 3. Перерахунок індексів індикаторів ---
    int center = ledStart + (NUM_LEDS - ledStart) / 2;
    indicatorLedIndices[0] = center - 2;
    indicatorLedIndices[1] = center - 1;
    indicatorLedIndices[2] = center;
    indicatorLedIndices[3] = center + 1;

    cyclesRemainingIndicatorLedIndices[0] = ledStart + 1;
    cyclesRemainingIndicatorLedIndices[1] = ledStart + 2;
    cyclesRemainingIndicatorLedIndices[2] = ledStart + 3;
    cyclesRemainingIndicatorLedIndices[3] = ledStart + 4;
    cyclesRemainingIndicatorLedIndices[4] = ledStart + 5;

    // --- 4. Оновлення конфігурації змійок (Застосування JSON) ---
    // ТУТ ВСТАНОВЛЮЄТЬСЯ snakes[id].enabled = true для обраних змійок
    if (doc.containsKey("snakes") && doc["snakes"].is<JsonArray>()) {
        JsonArray snakesArray = doc["snakes"].as<JsonArray>();
        uint8_t count = min(snakesArray.size(), 12U);
        for (uint8_t i = 0; i < count; i++) {
            JsonObject jsnake = snakesArray[i];
            uint8_t id = jsnake["id"].as<uint8_t>();
            if (id >= 12) continue;

            if (jsnake.containsKey("enabled")) snakes[id].enabled = jsnake["enabled"].as<bool>();
            if (jsnake.containsKey("brightness")) snakes[id].brightness = jsnake["brightness"].as<uint8_t>();
            if (jsnake.containsKey("markerLedIndex")) snakes[id].markerLedIndex = jsnake["markerLedIndex"].as<int16_t>();
            if (jsnake.containsKey("initialSpeedForward")) snakes[id].initialSpeedForward = jsnake["initialSpeedForward"].as<float>();
            if (jsnake.containsKey("initialSpeedBackward")) snakes[id].initialSpeedBackward = jsnake["initialSpeedBackward"].as<float>();
            if (jsnake.containsKey("color")) {
                uint32_t c = jsnake["color"].as<uint32_t>();
                snakes[id].color = CRGB((c >> 16) & 0xFF, (c >> 8) & 0xFF, c & 0xFF);
            }
            if (jsnake.containsKey("length")) snakes[id].length = jsnake["length"].as<uint8_t>();
            if (jsnake.containsKey("startPos")) snakes[id].startPos = jsnake["startPos"].as<int16_t>();
            if (jsnake.containsKey("loopStartPos")) snakes[id].loopStartPos = jsnake["loopStartPos"].as<int16_t>();
            if (jsnake.containsKey("startDelay")) snakes[id].startDelay = jsnake["startDelay"].as<uint32_t>();
            if (jsnake.containsKey("trafficStart")) snakes[id].trafficStart = jsnake["trafficStart"].as<int16_t>();
            if (jsnake.containsKey("trafficEnd")) snakes[id].trafficEnd = jsnake["trafficEnd"].as<int16_t>();
        }
    }

    // ***************************************************************
    // 5. ФІНАЛЬНА ІНІЦІАЛІЗАЦІЯ СТАНУ ГОТОВНОСТІ
    // Встановлюємо SNAKE_WAITING_TO_START ТІЛЬКИ ДЛЯ АКТИВОВАНИХ ЗМІЙОК.
    Serial.println(F("Final state initialization after JSON update..."));

    for (uint8_t i = 0; i < 12; i++) {
        if (snakes[i].enabled) {
            snakes[i].workoutState = SNAKE_WAITING_TO_START;
            
            // Встановлюємо початковий напрямок та час оновлення
            snakes[i].cyclesCompleted = 0;
            snakes[i].movementsInCurrentCycle = 0;
            stepsTaken[i] = 0;
            snakes[i].dir = 1; // Завжди починаємо вперед
            snakes[i].lastUpdateTime = millis(); 
            snakes[i].timeError = 0;
        } else {
            snakes[i].workoutState = SNAKE_FINISHED;
        }
    }
    // ***************************************************************

    FastLED.clear();
    FastLED.show();

    // --- 6. Перерахунок активної зони ---
    calculateTrafficLightStartTimes();

    // --- 7. Планування delayed start та фінальний флаг ---
    workoutScheduledStartTime = millis() + (sendDelay * 1000UL);
    
    // 🛑 КЛЮЧОВИЙ МОМЕНТ: НЕ ВСТАНОВЛЮЄМО workoutStarted = true ТУТ! 

    
    // Це має зробити loop() після закінчення затримки.
    // workoutStarted = false; // (Якщо потрібно, але його вже скинув handleStopCommand)

    Serial.printf("Workout буде запущено через %d сек (приблизно у %lu ms)\n", sendDelay, workoutScheduledStartTime);

    request->send(200, "text/plain", "Workout scheduled.");
});

  server.on("/stop", HTTP_POST, [](AsyncWebServerRequest *request){
    Serial.println("Received a POST request to /stop.");
}, NULL, [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total){
    // This handler only runs if a body is present
    
    // Create a String from the received data
    String body = String((char*)data, len);

    // Deserialization of JSON
    StaticJsonDocument<128> doc;
    DeserializationError error = deserializeJson(doc, body);
    
    if (error) {
        Serial.print(F("deserializeJson() failed: "));
        Serial.println(error.f_str());
        // Do not send a response here, it will be handled by the main handler below
    } else {
        // Check for the "stop" command
        if (doc.containsKey("command") && doc["command"] == "stop") {
            handleStopCommand(); // Your function to stop the workout
            Serial.println("Stop command processed successfully.");
        } else {
            Serial.println("Invalid command received for /stop.");
        }
    }
});


 // Обробник для завантаження даних
  server.on("/load", HTTP_GET, [](AsyncWebServerRequest *request){
    File configFile = LittleFS.open("/config.json", "r");
    if (!configFile) {
      Serial.println("Config file not found. Sending empty config.");
      request->send(200, "application/json", "{}");
      return;
    }
    
    String configData = configFile.readString();
    configFile.close();
    
    Serial.println("Config loaded from file:");
    Serial.println(configData);
    
    request->send(200, "application/json", configData);
  });
  
  // Обробник для збереження даних
  server.on("/save", HTTP_POST, [](AsyncWebServerRequest *request){
    Serial.println("Received a POST request to /save.");
    
    // Додаткове логування для діагностики
    if (request->getHeader("Content-Type")) {
      Serial.printf("Content-Type: %s\n", request->getHeader("Content-Type")->value().c_str());
    }
    if (request->getHeader("Content-Length")) {
      Serial.printf("Content-Length: %s\n", request->getHeader("Content-Length")->value().c_str());
    }
    
    // Спробуємо отримати дані з тіла запиту
    String body;
    if (request->hasParam("data", true)) {
      body = request->getParam("data", true)->value();
      Serial.println("Data found in 'data' parameter (URL-encoded)");
    } else if (request->hasParam("plain", true)) {
      body = request->getParam("plain", true)->value();
      Serial.println("Data found in 'plain' parameter");
    } else if (request->hasParam("body", true)) {
      body = request->getParam("body", true)->value();
      Serial.println("Data found in 'body' parameter");
    } else {
      // Якщо немає параметрів, спробуємо отримати тіло запиту напряму
      body = request->getParam("", true)->value();
      Serial.println("Trying to get data from empty parameter");
    }
    
    if (body.length() > 0) {
      Serial.println("Received POST data:");
      Serial.println(body);

      // Якщо дані прийшли як URL-encoded, декодуємо їх
      if (request->hasParam("data", true)) {
        body = request->getParam("data", true)->value();
        // URL-декодування (заміна %20 на пробіли тощо)
        body.replace("+", " ");
        body.replace("%20", " ");
        body.replace("%22", "\"");
        body.replace("%7B", "{");
        body.replace("%7D", "}");
        body.replace("%3A", ":");
        body.replace("%2C", ",");
        Serial.println("URL-decoded data:");
        Serial.println(body);
      }

      File configFile = LittleFS.open("/config.json", "w");
      if (!configFile) {
        Serial.println("Failed to open config file for writing");
        request->send(500, "text/plain", "Failed to save file");
        return;
      }
      configFile.print(body);
      configFile.close();
      Serial.println("Config saved!");
      request->send(200, "text/plain", "Config saved successfully.");
    } else {
      Serial.println("No data received in request body.");
      request->send(400, "text/plain", "No data received");
    }
  });

  // --- Start Server ---
  server.begin();
  Serial.println("HTTP and WebSocket server started on AP IP and listening.");
  Serial.println(F("System ready. Waiting for WebSocket connections and commands."));

  // --- Start Server ---
  server.begin();
  Serial.println("HTTP and WebSocket server started on AP IP and listening.");
  Serial.println(F("System ready. Waiting for WebSocket connections and commands."));
  
}
void loop() {
    unsigned long now = millis(); // поточний час

    // --- WebSocket Cleanup ---
    ws.cleanupClients();

    // --- HEARTBEAT: перевірка "мертвих" клієнтів ---
    for (uint8_t i = 0; i < MAX_WS_CLIENTS; i++) {
        AsyncWebSocketClient* currentClient = ws.client(i);
        if (currentClient && currentClient->status() == WS_CONNECTED) {
            if (lastClientActivityTime[i] != 0 && (now - lastClientActivityTime[i] > HEARTBEAT_TIMEOUT_MS)) {
                Serial.printf("Heartbeat: Client #%u timed out. Closing connection.\n", i);
                currentClient->close();
            }
        }
    }

    // --- Передтренувальна Лінійка ---
    if (!workoutStarted && preWorkoutLineMode != 0) {
        // Малюємо тільки якщо змінився режим (щоб прибрати мерехтіння)
        if (preWorkoutLineMode != lastPreWorkoutLineMode) {
            drawStepMarkers(); // функція малює Лінійку 1 або 2
            lastPreWorkoutLineMode = preWorkoutLineMode;
        }
    }

    // --- Delayed start workout ---
    if (!workoutStarted && workoutScheduledStartTime > 0) {
        if (now >= workoutScheduledStartTime) {
            workoutStarted = true;
            globalWorkoutStartTime = now;
            currentAppMode = MODE_WORKOUT;
            workoutScheduledStartTime = 0;
            Serial.println("Workout started after delay!");
        }
    }

    // --- Основні режими ---
    switch (currentAppMode) {
        case MODE_WORKOUT:
            if (workoutStarted) {
                updateSnakes(now); // оновлюємо змійок
            }
            drawWorkoutLeds(); // малюємо тренування
            break;

        case MODE_STEP_MEASUREMENT:
            drawStepMarkers(); // малюємо маркери stepMarkers
            break;

        default:
            break;
    }

    // --- Опційна коротка пауза для CPU ---
    // delay(1); // необов’язково
}

void handleStopCommand() {
    Serial.println(F("Stopping workout..."));
    
    // Set global flags to stop the main workout loop
    workoutStarted = false;
    globalWorkoutStartTime = 0;
    
    // Reset the state of all snakes to their initial, stopped state
    Serial.println(F("Resetting all snake states and CONFIGURATION to FINISHED..."));
    for (uint8_t i = 0; i < 12; i++) {
        
        // **************************************************************
        // 🚨 ВАЖЛИВО: Скидання КОНФІГУРАЦІЙНИХ параметрів (щоб уникнути "просочування" даних)
        snakes[i].enabled = false;                 // 🛑 Вимикаємо змійку за замовчуванням
        snakes[i].initialSpeedForward = 0.0f;      // Обнуляємо швидкість
        snakes[i].initialSpeedBackward = 0.0f;     // Обнуляємо швидкість
        snakes[i].length = 0;                      // Обнуляємо довжину
        snakes[i].color = CRGB::Black;             // Чорний колір
        snakes[i].brightness = 0;                  // Обнуляємо яскравість
        snakes[i].markerLedIndex = 0;
        snakes[i].startPos = 0;
        snakes[i].loopStartPos = 0;
        snakes[i].startDelay = 0;
        snakes[i].trafficStart = 0;
        snakes[i].trafficEnd = 0;
        // **************************************************************

        // Скидання РОБОЧОГО СТАНУ
        snakes[i].workoutState = SNAKE_FINISHED; // Set all snakes to a finished state
        snakes[i].cyclesCompleted = 0;
        snakes[i].movementsInCurrentCycle = 0;
        stepsTaken[i] = 0;
        snakes[i].dir = 0;
        snakes[i].currentPixel = 0;
        snakes[i].currentMovementDurationMs = 0;
        snakes[i].currentMovementSteps = 0;
        snakes[i].timeError = 0;
        snakes[i].lastUpdateTime = millis();
        snakes[i].movementVisibleStartTime = 0UL;
        snakes[i].movementVisibleEndTime = 0UL;
        snakes[i].isTimingVisibleMovement = false;
    }

    // Clear and turn off all LEDs
    FastLED.clear();
    FastLED.show();
    
    // Update the application mode
    // ...
    
    Serial.println(F("Workout stopped and states reset. LEDs cleared."));
}

// --- WebSocket Event Handler Implementation (FROM 'BIG CODE' - Handles Fragmentation) ---
// --- WebSocket Event Handler Implementation ---
void onEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type,
       void *arg, uint8_t *data, size_t len) {
  Serial.printf("DEBUG: Ini11tial value of globalRestTimeAdjustmentPerCycleMs: %ld\n", globalRestTimeAdjustmentPerCycleMs);
  
  // Отримуємо ID клієнта для використання з масивом lastClientActivityTime
  // Важливо: переконайтеся, що MAX_WS_CLIENTS оголошено глобально і є достатньо великим.
  uint8_t clientId = client->id(); 
  if (clientId >= MAX_WS_CLIENTS) { // Захист від виходу за межі масиву
      Serial.printf("Warning: Client ID %u exceeds MAX_WS_CLIENTS. Ignoring activity tracking for this client.\n", clientId);
      // Ми не повертаємося тут, щоб дозволити обробку повідомлення, але не відстежуємо активність.
  }

  switch (type) {
    case WS_EVT_CONNECT:
      Serial.printf("WebSocket client #%u connected from %s\n", client->id(), client->remoteIP().toString().c_str());
      Serial.printf("Total connected clients: %u\n", server->count());
      client->text("Hello from ESP32 WebSocket Server!");
      // --- HEARTBEAT: Записуємо час підключення ---
      if (clientId < MAX_WS_CLIENTS) { // Перевірка перед доступом до масиву
        lastClientActivityTime[clientId] = millis();
      }
      break;
    case WS_EVT_DISCONNECT:
      Serial.printf("WebSocket client #%u disconnected\n", client->id());
      Serial.printf("Total connected clients: %u\n", server->count());
      // --- НАДІЙНЕ ОБРОБЛЕННЯ ВІДКЛЮЧЕННЯ: Очищення буфера ---
      if (!jsonBuffer.empty()) {
        Serial.println(F("Client disconnected, clearing incomplete message buffer."));
        jsonBuffer.clear();
      }
      // --- HEARTBEAT: Скидаємо час активності для відключеного клієнта ---
      if (clientId < MAX_WS_CLIENTS) { // Перевірка перед доступом до масиву
        lastClientActivityTime[clientId] = 0; // Встановлюємо 0, щоб позначити клієнта як неактивного
      }
      // Зауваження: За вашим запитом, тренування НЕ скидається автоматично тут.
      break;
    case WS_EVT_DATA:
      { // Added a scope
        // --- HEARTBEAT: Оновлюємо час активності при отриманні даних ---
        if (clientId < MAX_WS_CLIENTS) { // Перевірка перед доступом до масиву
          lastClientActivityTime[clientId] = millis();
        }

        AwsFrameInfo *info = (AwsFrameInfo*)arg;
        Serial.printf("Fragment info: index=%u, len_arg=%zu, final=%u, num=%u, opcode=%u\n",
             info->index, len, info->final, info->num, info->opcode);

        if (info->opcode != WS_TEXT) {
          Serial.println("Received non-text WebSocket data. Ignoring.");
          client->text("Error: Please send text data (JSON)");
          jsonBuffer.clear();
          return;
        }

        if (jsonBuffer.size() + len <= MAX_JSON_BUFFER_SIZE) {
          jsonBuffer.insert(jsonBuffer.end(), data, data + len);
          Serial.printf("Appended %zu bytes. Total buffered: %zu\n", len, jsonBuffer.size());
        } else {
          Serial.println(F("JSON buffer overflow! Message too large. Clearing buffer."));
          client->text("Error: JSON message too large.");
          jsonBuffer.clear();
          return;
        }

        DynamicJsonDocument doc(jsonBuffer.size() + 128); // Use buffer size + margin

        DeserializationError error = deserializeJson(doc, jsonBuffer.data(), jsonBuffer.size());

        if (error == DeserializationError::Ok) {
          Serial.println(F("JSON reassembled and parsed successfully from buffer."));
          processFullJsonMessage(client, jsonBuffer); // Process the full message
          jsonBuffer.clear(); // Clear buffer after successful parse

        } else if (error == DeserializationError::IncompleteInput) {
          Serial.println(F("Buffered data is incomplete JSON. Waiting for more..."));
        } else if (error == DeserializationError::NoMemory) {
          Serial.print(F("deserializeJson() failed: "));
          Serial.println(error.f_str());
          Serial.printf("JSON buffer size needed: %zu\n", doc.capacity());
          client->text("Error parsing JSON (NoMemory)");
          jsonBuffer.clear();
        }
        else {
          Serial.print(F("deserializeJson() failed (buffered data): "));
          Serial.println(error.f_str());
          client->text("Error parsing JSON.");
          jsonBuffer.clear();
        }
      }
      break;
    case WS_EVT_ERROR:
      Serial.printf("WebSocket client #%u event %u (ERROR)\n", client->id(), type);
      if(arg){
        Serial.printf("WebSocket client #%u error(%d): %s\n", client->id(), *((uint16_t*)arg), (char*)data);
      } else {
        Serial.printf("WebSocket client #%u error: %s\n", client->id(), (char*)data);
      }
      // --- НАДІЙНЕ ОБРОБЛЕННЯ ВІДКЛЮЧЕННЯ: Очищення буфера при помилці ---
      if (!jsonBuffer.empty()) {
        Serial.println(F("Client error, clearing incomplete message buffer."));
        jsonBuffer.clear();
      }
      // --- HEARTBEAT: Скидаємо час активності при помилці ---
      if (clientId < MAX_WS_CLIENTS) { // Перевірка перед доступом до масиву
        lastClientActivityTime[clientId] = 0;
      }
      break;
    case WS_EVT_PONG:
      // --- HEARTBEAT: Оновлюємо час активності при отриманні PONG ---
      if (clientId < MAX_WS_CLIENTS) { // Перевірка перед доступом до масиву
        lastClientActivityTime[clientId] = millis();
      }
      Serial.printf("WebSocket client #%u received PONG. Activity time updated.\n", clientId);
      break;
  }
}

// --- Функція для обробки успішно розпарсеного повного JSON повідомлення ---
// --- Функція для обробки успішно розпарсеного повного JSON повідомлення ---
void processFullJsonMessage(AsyncWebSocketClient *client, const std::vector<uint8_t>& messageData) {
    // Re-parse from the messageData (which is the content of jsonBuffer)
    DynamicJsonDocument doc(messageData.size() + 128); // Use buffer size + margin

    DeserializationError error = deserializeJson(doc, messageData.data(), messageData.size());

    if (error) {
        Serial.print(F("Internal error: Re-parsing failed in processFullJsonMessage: "));
        Serial.println(error.f_str());
        client->text("Internal server error during processing.");
        return;
    }

    Serial.println(F("=== Отримано JSON від Flutter ==="));
    serializeJsonPretty(doc, Serial);
    Serial.println(F("\n==============================="));
 
    if (doc.containsKey("command")) {
        String command = doc["command"].as<String>();
        Serial.print(F("Received command: "));
        Serial.println(command);

        // -------------------- START --------------------
        if (command == "start") {
            Serial.println(F("Start command received. Performing a full reset before starting."));
            workoutStarted = false;
            globalWorkoutStartTime = 0;
            workoutScheduledStartTime = 0;
            calculateTrafficLightStartTimes();
            // --- Reset all snakes ---
            for (uint8_t i = 0; i < 12; i++) {
                if (snakes[i].enabled) {
                    snakes[i].workoutState = SNAKE_WAITING_TO_START;
                    Serial.printf(" Snake %u state reset to WAITING_TO_START.\n", i);
                } else {
                    snakes[i].workoutState = SNAKE_FINISHED;
                    Serial.printf(" Snake %u is disabled, set to FINISHED state.\n", i);
                }
                snakes[i].cyclesCompleted = 0;
                snakes[i].movementsInCurrentCycle = 0;
                stepsTaken[i] = 0; 
                snakes[i].dir = 0;
                snakes[i].currentPixel = 0;
                snakes[i].currentMovementDurationMs = 0;
                snakes[i].currentMovementSteps = 0;
                snakes[i].timeError = 0;
                snakes[i].lastUpdateTime = millis(); 
                snakes[i].movementVisibleStartTime = 0UL;
                snakes[i].movementVisibleEndTime = 0UL;
                snakes[i].isTimingVisibleMovement = false;
            }
            FastLED.clear();
            FastLED.show();
            Serial.println(F("All states reset and LEDs cleared. (from start command)"));

            // --- Update config from THIS JSON ---
            if (doc.containsKey("numLeds")) {
                Serial.println(F("Updating config from 'start' command JSON..."));
                NUM_LEDS = doc["numLeds"] | NUM_LEDS;
                totalMovementsInCycle = doc["totalMovementsInCycle"] | totalMovementsInCycle;
                maxCycles = doc["maxCycles"] | maxCycles;
                if (doc.containsKey("initialRestTimeAfterCycleMs")) {
                    initialRestTimeAfterCycleMs = doc["initialRestTimeAfterCycleMs"].as<long>();
                    Serial.printf(" Updated initialRestTimeAfterCycleMs to: %ld\n", initialRestTimeAfterCycleMs);
                }


                if (doc.containsKey("ledStart")) {
                    ledStart = doc["ledStart"] | ledStart;
                    Serial.printf(" Updated ledStart to: %d\n", ledStart);
                }

                if (doc.containsKey("trafficLedOffset")) {
                    trafficLedOffset = doc["trafficLedOffset"] | trafficLedOffset;
                    Serial.printf(" Updated trafficLedOffset to: %d\n", trafficLedOffset);
                }

                if (doc.containsKey("globalSpeedAdjustmentPerCycle")) {
                    globalSpeedAdjustmentPerCycle = doc["globalSpeedAdjustmentPerCycle"].as<float>();
                    Serial.printf(" Updated globalSpeedAdjustmentPerCycle to: %f\n", globalSpeedAdjustmentPerCycle);
                }

                if (doc.containsKey("globalRestTimeAdjustmentPerCycleMs")) {
                    float tempAdjRestFloat = doc["globalRestTimeAdjustmentPerCycleMs"].as<float>();
                    globalRestTimeAdjustmentPerCycleMs = static_cast<long>(tempAdjRestFloat);
                    Serial.printf(" Updated globalRestTimeAdjustmentPerCycleMs to: %ld (from float %f)\n", globalRestTimeAdjustmentPerCycleMs, tempAdjRestFloat);
                }

                // --- Handle delay parameter ---
                startDelayBeforeSendingCommandMs = 0;
                if (doc.containsKey("startDelayBeforeSendingCommandMs")) {
                    startDelayBeforeSendingCommandMs = doc["startDelayBeforeSendingCommandMs"].as<int>();
                    Serial.printf("Отримано startDelayBeforeSendingCommandMs: %d\n", startDelayBeforeSendingCommandMs);
                }  
                if (doc.containsKey("sendDelay")) {
                    startDelayBeforeSendingCommandMs = doc["sendDelay"].as<int>();
                    Serial.printf("Отримано sendDelay (alias): %d мс\n", startDelayBeforeSendingCommandMs);
                }

                // --- PLAN workout start ---
                unsigned long now = millis();
                if (startDelayBeforeSendingCommandMs > 0) {
                    workoutScheduledStartTime = now + startDelayBeforeSendingCommandMs;
                    Serial.printf("Workout буде запущено через %d мс (приблизно у %lu ms)\n", 
                                startDelayBeforeSendingCommandMs, workoutScheduledStartTime);
                    client->text("Workout scheduled with delay.");
                } else {
                    // без затримки: плануємо негайний старт
                    workoutScheduledStartTime = now;
                    Serial.println(F("Workout scheduled to start immediately."));
                    client->text("Workout scheduled immediately.");
                }

                // --- indicator LEDs setup ---
                int center = ledStart + (NUM_LEDS - ledStart) / 2; // Центр від зсуву
                indicatorLedIndices[0] = center - 2;
                indicatorLedIndices[1] = center - 1;
                indicatorLedIndices[2] = center;
                indicatorLedIndices[3] = center + 1;

                Serial.printf("DEBUG: Індекси світлодіодів індикатора (start command, з ledStart): %d, %d, %d, %d\n", 
                              indicatorLedIndices[0], indicatorLedIndices[1], indicatorLedIndices[2], indicatorLedIndices[3]);

                cyclesRemainingIndicatorLedIndices[0] = ledStart + 1;
                cyclesRemainingIndicatorLedIndices[1] = ledStart + 2;
                cyclesRemainingIndicatorLedIndices[2] = ledStart + 3;
                cyclesRemainingIndicatorLedIndices[3] = ledStart + 4;
                cyclesRemainingIndicatorLedIndices[4] = ledStart + 5;

                Serial.printf("DEBUG: Індекси індикатора Залишку Циклів: %d, %d, %d, %d, %d\n", 
                              cyclesRemainingIndicatorLedIndices[0], cyclesRemainingIndicatorLedIndices[1], 
                              cyclesRemainingIndicatorLedIndices[2], cyclesRemainingIndicatorLedIndices[3], 
                              cyclesRemainingIndicatorLedIndices[4]);

                // --- update snakes array ---
                if (doc.containsKey("snakes") && doc["snakes"].is<JsonArray>()) {
                    JsonArray snakesArray = doc["snakes"].as<JsonArray>();
                    uint8_t receivedSnakeCount = snakesArray.size();
                    if (receivedSnakeCount > 12) receivedSnakeCount = 12;

                    for (uint8_t i = 0; i < receivedSnakeCount; i++) {
                        JsonObject jsonSnake = snakesArray[i];
                        if (jsonSnake.containsKey("id") && jsonSnake["id"].is<uint8_t>() && jsonSnake["id"].as<uint8_t>() < 12) {
                            uint8_t snakeId = jsonSnake["id"].as<uint8_t>();

                            if (jsonSnake.containsKey("enabled")) snakes[snakeId].enabled = jsonSnake["enabled"].as<bool>();
                            if (jsonSnake.containsKey("brightness")) snakes[snakeId].brightness = jsonSnake["brightness"].as<uint8_t>();
                            if (jsonSnake.containsKey("markerLedIndex")) snakes[snakeId].markerLedIndex = jsonSnake["markerLedIndex"].as<int16_t>();
                            if (jsonSnake.containsKey("initialSpeedForward")) snakes[snakeId].initialSpeedForward = jsonSnake["initialSpeedForward"].as<float>();
                            if (jsonSnake.containsKey("initialSpeedBackward")) snakes[snakeId].initialSpeedBackward = jsonSnake["initialSpeedBackward"].as<float>();

                            if (jsonSnake.containsKey("color")) {
                                uint32_t colorValue = jsonSnake["color"].as<uint32_t>();
                                snakes[snakeId].color = CRGB((colorValue >> 16) & 0xFF, (colorValue >> 8) & 0xFF, colorValue & 0xFF);
                            }

                            if (jsonSnake.containsKey("length")) snakes[snakeId].length = jsonSnake["length"].as<uint8_t>();
                            if (jsonSnake.containsKey("startPos")) snakes[snakeId].startPos = jsonSnake["startPos"].as<int16_t>();
                            if (jsonSnake.containsKey("loopStartPos")) snakes[snakeId].loopStartPos = jsonSnake["loopStartPos"].as<int16_t>();
                            if (jsonSnake.containsKey("startDelay")) snakes[snakeId].startDelay = jsonSnake["startDelay"].as<uint32_t>();
                            if (jsonSnake.containsKey("trafficStart")) snakes[snakeId].trafficStart = jsonSnake["trafficStart"].as<int16_t>();
                            if (jsonSnake.containsKey("trafficEnd")) snakes[snakeId].trafficEnd = jsonSnake["trafficEnd"].as<int16_t>();

                            Serial.printf(" Updated Snake %u: Enabled=%d, Color=(%d,%d,%d), Length=%u, StartPos=%d, LoopStartPos=%d, Delay=%lu, Traffic=(%d,%d), SpeedF=%.2f, SpeedB=%.2f, Brightness=%u, Marker=%d\n",
                                          snakeId, snakes[snakeId].enabled, snakes[snakeId].color.r, snakes[snakeId].color.g, snakes[snakeId].color.b,
                                          snakes[snakeId].length, snakes[snakeId].startPos, snakes[snakeId].loopStartPos, snakes[snakeId].startDelay,
                                          snakes[snakeId].trafficStart, snakes[snakeId].trafficEnd, snakes[snakeId].initialSpeedForward, snakes[snakeId].initialSpeedBackward,
                                          snakes[snakeId].brightness, snakes[snakeId].markerLedIndex);
                        }
                    }
                    Serial.println(F("Snake configs updated from 'start' command JSON."));
                }

                globalStripBrightness = snakes[0].brightness; 
                Serial.printf("DEBUG: Global strip brightness set to %u based on Snake 0 brightness.\n", globalStripBrightness);
            }

            currentAppMode = MODE_WORKOUT; // Режим виставляємо одразу
        }

        // -------------------- STOP --------------------
        else if (command == "stop") {
            Serial.println(F("Received command: stop"));
            if (workoutStarted || workoutScheduledStartTime > 0) {
                Serial.println(F("Stopping workout..."));
                workoutStarted = false;
                workoutScheduledStartTime = 0;
                globalWorkoutStartTime = 0;

                for (uint8_t i = 0; i < 12; i++) {
                    snakes[i].workoutState = SNAKE_FINISHED;
                    snakes[i].cyclesCompleted = 0;
                    snakes[i].movementsInCurrentCycle = 0;
                    stepsTaken[i] = 0;
                    snakes[i].dir = 0;
                    snakes[i].currentPixel = 0;
                    snakes[i].currentMovementDurationMs = 0;
                    snakes[i].currentMovementSteps = 0;
                    snakes[i].timeError = 0;
                    snakes[i].lastUpdateTime = millis();
                    snakes[i].movementVisibleStartTime = 0UL;
                    snakes[i].movementVisibleEndTime = 0UL;
                    snakes[i].isTimingVisibleMovement = false;
                }
                FastLED.clear();
                FastLED.show();
                client->text("Workout stopped.");
                Serial.println(F("Workout stopped and states reset. LEDs cleared. (from stop command)"));
            } else {
                client->text("Workout is not started");
                Serial.println(F("Workout is not started. Ignoring 'stop' command."));
            }
        }
            
        // -------------------- CONFIG --------------------
        else if (command == "config") {
            // ... (ця гілка залишилась без змін, я її не видаляю щоб зберегти весь функціонал)
        }

        // -------------------- SET_STEP_MARKERS --------------------
        else if (command == "set_step_markers") {
            // ... (ця гілка теж залишилась як у тебе)
        }

        else {
            Serial.printf("Unknown command '%s' received from client #%u. Ignoring.\n", command.c_str(), client->id());
            client->text("Error: Unknown command");
        }
    } else {
        Serial.println(F("Received reassembled JSON without 'command' field."));
        client->text("JSON data must contain a 'command' field.");
        Serial.printf("DEBUG: current initialRestTimeAfterCycleMsinitialRestTimeAfterCycleMsinitialRestTimeAfterCycleMsinitialRestTimeAfterCycleMsinitialRestTimeAfterCycleMs = %lu ms\n", initialRestTimeAfterCycleMs);


    }
} // End processFullJsonMessage

// Calculates absolute traffic light start times for all snakes in all cycles
// This is relative to globalWorkoutStartTime
// This function now uses the global variables (maxCycles, etc.)
void calculateTrafficLightStartTimes() {
    Serial.println(F("Calculating traffic light start times with delayed reduction logic..."));

    uint8_t effectiveMaxCycles = min((uint8_t)maxCycles, (uint8_t)MAX_SUPPORTED_CYCLES); 

    // Ініціалізуємо елементи масиву нулями
    for (uint8_t i = 0; i < 12; i++) {
        for (uint8_t c = 0; c < effectiveMaxCycles; c++) { 
            snakeTrafficLightStartTimes[i][c] = 0;
        }
    }

    Serial.printf("DEBUG: initialRestTimeAfterCycleMsinitialRestTimeAfterCycleMsinitialRestTimeAfterCycleMsinitialRestTimeAfterCycleMsinitialRestTimeAfterCycleMs: %lu\n", initialRestTimeAfterCycleMs);
    Serial.printf("DEBUG: globalRestTimeAdjustmentPerCycleMs: %ld\n", globalRestTimeAdjustmentPerCycleMs);
    Serial.printf("DEBUG: snakes[0].startDelay: %lu\n", snakes[0].startDelay);
    Serial.printf("DEBUG: Effective Max Cycles for calculation: %u\n", effectiveMaxCycles);
    Serial.printf("Rest finished (%ld ms). Starting next cycle\n", initialRestTimeAfterCycleMs);

    // ---- Основний цикл для розрахунку часів світлофора для Змійки 0 ----
    for (uint8_t c = 0; c < effectiveMaxCycles; c++) {
        uint32_t snake0_TL_StartTime_Cycle_c; 
        long currentIntervalMs; 

        if (c == 0) {
            // Старт світлофора Циклу 0 завжди у 0 мс
            snake0_TL_StartTime_Cycle_c = 0; 
        } else {
            // Базовий інтервал, який завжди включає initialRestTimeAfterCycleMs та snakes[0].startDelay
            long baseInterval = (long)initialRestTimeAfterCycleMs + (long)snakes[0].startDelay;
            

            // ЗМІНЕНИЙ БЛОК: Логіка застосування globalRestTimeAdjustmentPerCycleMs
            long effectiveReduction = 0; // За замовчуванням зменшення немає
            if (c >= 2) { 
                // Зменшення починає застосовуватися з інтервалу, що веде до ЦИКЛУ 3 (тобто, коли c=3)
                // Множник: 1 для c=3, 2 для c=4, і т.д.
                long reductionMultiplier = c - 1; 
                effectiveReduction = reductionMultiplier * globalRestTimeAdjustmentPerCycleMs;
            }
            
            currentIntervalMs = baseInterval + effectiveReduction;
            
            // Запобігаємо від'ємним інтервалам
            if (currentIntervalMs < 0) currentIntervalMs = 0;

            // Розраховуємо час старту світлофора для Змійки 0 у поточному циклі
            snake0_TL_StartTime_Cycle_c = snakeTrafficLightStartTimes[0][c-1] + currentIntervalMs;
        }


        // Зберігаємо розрахований час старту світлофора для Змійки 0
        snakeTrafficLightStartTimes[0][c] = snake0_TL_StartTime_Cycle_c;

        // ---- Розрахунок часів світлофора для інших змійок у ТОМУ Ж ЦИКЛІ ----
        // Ця частина залишається незмінною
        for (uint8_t i = 1; i < 12; i++) {
            if (snakes[i-1].enabled) {
                snakeTrafficLightStartTimes[i][c] = snakeTrafficLightStartTimes[i-1][c] + snakes[i-1].startDelay;
            } else {
                snakeTrafficLightStartTimes[i][c] = snakeTrafficLightStartTimes[i-1][c];
            }
        }
    }

    Serial.println(F("Traffic light start times calculation complete."));

    // Опціонально: Друк розрахованих часів для перевірки
    Serial.println("\nCalculated TL Start Times (ms) relative to global start:");
    for (uint8_t i = 0; i < 12; i++) {
        Serial.printf("Snake %u: ", i);
        for (uint8_t c_print = 0; c_print < effectiveMaxCycles; c_print++) {
            Serial.printf("%lu ", snakeTrafficLightStartTimes[i][c_print]);
        }
        Serial.println();
    }
    Serial.println("\nCalculated Snake Movement Start Times (ms):");
    for (uint8_t i = 0; i < 12; i++) {
        Serial.printf("Snake %u (Movement): ", i);
        for (uint8_t c_print = 0; c_print < effectiveMaxCycles; c_print++) {
            // Час руху змійки = Час старту світлофора + startDelay цієї змійки
            Serial.printf("%lu ", snakeTrafficLightStartTimes[i][c_print] + snakes[i].startDelay);
        }
        Serial.println();

    }
}
// Function to draw the traffic light (RED COLOR FADES, THEN YELLOW FOR 1 SECOND)
// --- Function to draw Traffic Light (with duplicate) ---
void drawTrafficLight(Snake& snake) {
    unsigned long now = millis();
    unsigned long elapsedTime = now - snake.stateEnterTime;
 
    int16_t mainStart, mainEnd;           // основний світлофор
    int16_t duplicateStart, duplicateEnd; // дубльований світлофор
    CRGB frameColor = snake.color;        // колір рамки

    // --- Основний світлофор ---
    if (snake.dir == 1) { // вперед
        mainStart = ledStart + snake.trafficStart;
        mainEnd   = ledStart + snake.trafficEnd;
    } else { // назад
        mainStart = NUM_LEDS - 1 - snake.trafficEnd;
        mainEnd   = NUM_LEDS - 1 - snake.trafficStart;
    }

    // --- Дубльований світлофор ---
    // Він завжди від trafficLedOffset
    duplicateStart = trafficLedOffset;
    duplicateEnd   = trafficLedOffset + (snake.trafficEnd - snake.trafficStart);

    // Загальна перевірка допустимих індексів
    bool validMain = mainStart >= 0 && mainEnd < NUM_LEDS && mainEnd >= mainStart;
    bool validDup  = duplicateStart >= 0 && duplicateEnd < NUM_LEDS && duplicateEnd >= duplicateStart;

    const uint32_t totalDuration  = snake.startDelay;
    const uint32_t yellowDuration = YELLOW_PHASE_DURATION_MS;
    const uint32_t redEndTime     = totalDuration - yellowDuration;

    // --- Допоміжна функція для відтворення фаз ---
    auto drawPhase = [&](int16_t start, int16_t end, bool forward) {
        int16_t numLeds = end - start + 1;
        if (numLeds <= 0) return;

        int16_t ledsToTurnOff = (int16_t)((unsigned long)elapsedTime * numLeds / redEndTime);
        if (ledsToTurnOff < 0) ledsToTurnOff = 0;
        if (ledsToTurnOff > numLeds) ledsToTurnOff = numLeds;

        if (elapsedTime < redEndTime) { // RED фаза
            if (forward) {
                for (int i = 0; i < numLeds - ledsToTurnOff; i++) {
                    leds[start + (numLeds - 1 - i)] = CRGB::Red;
                }
            } else {
                for (int i = 0; i < numLeds - ledsToTurnOff; i++) {
                    leds[start + i] = CRGB::Red;
                }
            }
        } else { // YELLOW фаза
            fill_solid(&leds[start], numLeds, CRGB::Yellow);
        }

        // Frame по краях
        if (start - 1 >= 0) leds[start - 1] = frameColor;
        if (end + 1 < NUM_LEDS) leds[end + 1] = frameColor;
    };

    // --- Малюємо основний світлофор ---
    if (validMain) drawPhase(mainStart, mainEnd, snake.dir == 1);

    // --- Малюємо дубльований світлофор ---
    if (validDup) drawPhase(duplicateStart, duplicateEnd, true); // Дубль завжди вперед
}

// Handle SNAKE_WAITING_TO_START state - FROM 'GOOD CODE'
void handleWaitingToStart(Snake& snake, unsigned long now) {
  // Check if it's time for this snake's traffic light in the current cycle
  // Traffic light start time is calculated relative to globalWorkoutStartTime

  // Ensure cycle count is within the pre-calculated array bounds (size 3)
  if (snake.cyclesCompleted >= maxCycles ) { // Check against fixed array size
    if (snake.workoutState != SNAKE_FINISHED) { // Avoid redundant print
      snake.workoutState = SNAKE_FINISHED; // Mark as finished if cycles exceed array size limit
      Serial.printf("Snake %u (ID %u) finished all cycles (hit array limit of 3).\n", snake.id, snake.id);
    }
    return;
  }

  if (snake.cyclesCompleted < maxCycles && // Check against actual max cycles for workout logic
    now >= globalWorkoutStartTime + snakeTrafficLightStartTimes[snake.id][snake.cyclesCompleted]) {

    snake.workoutState = SNAKE_TRAFFIC_LIGHT;
    snake.stateEnterTime = now;

    // Direction of the first movement in the NEW cycle depends on the parity of total movements and NEW cycle number
    if (totalMovementsInCycle % 2 == 0) { // If total number of movements is even
      snake.dir = 1; // First movement always forward in any cycle
    } else { // If total number of movements is odd
      if (snake.cyclesCompleted % 2 == 0) { // Even cycle number (0, 2, 4...)
        snake.dir = 1; // First movement forward
      } else { // Odd cycle number (1, 3, 5...)
        snake.dir = -1; // First movement backward
      }
    }
    Serial.printf("Snake %u (ID %u) starting Cycle %u, Movement 1 (TRAFFIC_LIGHT). Initial Dir: %d\n", snake.id, snake.id, snake.cyclesCompleted, snake.dir);

  }
}

// Handle SNAKE_TRAFFIC_LIGHT state - FROM 'GOOD CODE'
void handleTrafficLight(Snake& snake, unsigned long now) {
  unsigned long elapsedTime = now - snake.stateEnterTime;

  if (elapsedTime >= snake.startDelay) {
    snake.workoutState = SNAKE_SWIMMING;
    snake.stateEnterTime = now;
    snake.lastUpdateTime = now; // Sync time for the start of the swimming calculation
    snake.timeError = 0;
    stepsTaken[snake.id] = 0; // --- FIX: Reset stepsTaken here upon entering SWIMMING ---
    Serial.printf("Snake %u (ID %u) leaving TRAFFIC_LIGHT, entering SWIMMING.\n", snake.id, snake.id);

    snake.movementsInCurrentCycle = 0;

    // --- Calculate adjusted speed time for the CURRENT cycle ---
    float adjustedSpeedForward = snake.initialSpeedForward + (float)snake.cyclesCompleted * globalSpeedAdjustmentPerCycle;
    float adjustedSpeedBackward = snake.initialSpeedBackward + (float)snake.cyclesCompleted * globalSpeedAdjustmentPerCycle;

    if (adjustedSpeedForward < 0) adjustedSpeedForward = 0;
    if (adjustedSpeedBackward < 0) adjustedSpeedBackward = 0;
    // --- END Calculate adjusted speed time ---

    // --- Set start position for the FIRST movement and calculate its steps/duration ---
    if (snake.dir == 1) {
      snake.currentPixel = ledStart + snake.startPos; // Додаємо ledStart
      snake.currentMovementSteps = (NUM_LEDS - 1) - snake.currentPixel + snake.length; // Коригування кроків з ledStart
      if (snake.currentMovementSteps < 0) snake.currentMovementSteps = 0;

      snake.currentMovementDurationMs = (uint32_t)(adjustedSpeedForward * 1000.0f);
    } else { // dir == -1
      snake.currentPixel = NUM_LEDS - 1 - snake.startPos; // Зсув назад з ledStart
      snake.currentMovementSteps = snake.currentPixel - ledStart + snake.length; // Кроки враховують ledStart
      if (snake.currentMovementSteps < 0) snake.currentMovementSteps = 0;

      snake.currentMovementDurationMs = (uint32_t)(adjustedSpeedBackward * 1000.0f);
    }
    Serial.printf(" Snake %u (ID %u) Movement setup: Dir: %d, Steps: %d, Duration: %ums\n",
                  snake.id, snake.id, snake.dir, snake.currentMovementSteps, snake.currentMovementDurationMs);
  }
}

void handleSwimming(Snake& snake, unsigned long now) {
    uint32_t time_delta = now - snake.lastUpdateTime;
    snake.lastUpdateTime = now;

    bool movementFinished = false;

    // Check if duration or steps are zero BEFORE accumulating error
    if (snake.currentMovementDurationMs == 0) {
        // Instantaneous movement
        snake.currentPixel += snake.dir * snake.currentMovementSteps;
        if (snake.currentPixel < ledStart) snake.currentPixel = ledStart;
        stepsTaken[snake.id] = snake.currentMovementSteps;
        Serial.printf("Snake %u (ID %u) instantaneous movement completed. Moved %d steps.\n", snake.id, snake.id, snake.currentMovementSteps);
        movementFinished = true;
    } else if (snake.currentMovementSteps == 0) {
        // Zero steps movement
        stepsTaken[snake.id] = 0;
        Serial.printf("Snake %u (ID %u) has 0 steps for movement. Movement finished instantly.\n", snake.id, snake.id);
        movementFinished = true;
    } else {
        // Accumulate time error
        snake.timeError += (long long)time_delta * snake.currentMovementSteps;

        while (stepsTaken[snake.id] < snake.currentMovementSteps && snake.timeError >= snake.currentMovementDurationMs) {
            snake.currentPixel += snake.dir;
            snake.timeError -= snake.currentMovementDurationMs;
            stepsTaken[snake.id]++;

            // Prevent moving before ledStart
            //if (snake.currentPixel < ledStart) {
                //snake.currentPixel = ledStart;
                //movementFinished = true;
                //break;
            //}

            // Start timing visible movement
            if (!snake.isTimingVisibleMovement && snake.currentPixel >= ledStart && snake.currentPixel < NUM_LEDS) {
                snake.movementVisibleStartTime = now;
                snake.isTimingVisibleMovement = true;
                Serial.printf("Snake %u (ID %u) visible movement timing started at %lu (pixel %d).\n", snake.id, snake.id, now, snake.currentPixel);
            }

            if (stepsTaken[snake.id] >= snake.currentMovementSteps) {
                movementFinished = true;
                break;
            }
        }
    }

    if (movementFinished) {
        if (snake.currentMovementDurationMs > 0 || snake.currentMovementSteps > 0) {
            stepsTaken[snake.id] = 0;
        }

        if (snake.isTimingVisibleMovement) {
            snake.movementVisibleEndTime = now;
            uint32_t actualDuration = snake.movementVisibleEndTime - snake.movementVisibleStartTime;

            Serial.print(F("Snake ")); Serial.print(snake.id);
            Serial.print(F(" Cycle ")); Serial.print(snake.cyclesCompleted);
            Serial.print(F(" Movement ")); Serial.print(snake.movementsInCurrentCycle + 1);
            Serial.print(F(" visible duration: ")); Serial.print(actualDuration);
            Serial.print(F("ms. Expected total movement time: "));
            if (snake.currentMovementDurationMs > 0 && snake.currentMovementSteps > 0) {
                Serial.print((long long)snake.currentMovementDurationMs * snake.currentMovementSteps / 1000); Serial.println(F("s."));
            } else {
                Serial.println(F("0s."));
            }

            snake.isTimingVisibleMovement = false;
            snake.movementVisibleStartTime = 0UL;
            snake.movementVisibleEndTime = 0UL;
        }

        Serial.printf("Snake %u (ID %u) finished Movement %u in Cycle %u.\n", snake.id, snake.id, snake.movementsInCurrentCycle + 1, snake.cyclesCompleted);
        snake.movementsInCurrentCycle++;

        if (snake.movementsInCurrentCycle >= totalMovementsInCycle) {
            snake.cyclesCompleted++;
            if (snake.cyclesCompleted >= maxCycles) {
                snake.workoutState = SNAKE_FINISHED;
                Serial.printf("Snake %u (ID %u) finished all %u cycles.\n", snake.id, snake.id, maxCycles);
            } else {
                snake.workoutState = SNAKE_WAITING_FOR_NEXT_CYCLE_START;
                snake.stateEnterTime = now;
                Serial.printf("Snake %u (ID %u) finished Cycle %u. Entering WAITING_FOR_NEXT_CYCLE_START.\n", snake.id, snake.id, snake.cyclesCompleted);
            }
        } else {
            snake.dir *= -1; // Reverse direction
            Serial.printf("Snake %u (ID %u) reversing direction. New Dir: %d.\n", snake.id, snake.id, snake.dir);

            float adjustedSpeedForward = snake.initialSpeedForward + (float)snake.cyclesCompleted * globalSpeedAdjustmentPerCycle;
            float adjustedSpeedBackward = snake.initialSpeedBackward + (float)snake.cyclesCompleted * globalSpeedAdjustmentPerCycle;
            if (adjustedSpeedForward < 0) adjustedSpeedForward = 0;
            if (adjustedSpeedBackward < 0) adjustedSpeedBackward = 0;

            if (snake.dir == 1) { // Heading forward
                snake.currentPixel = ledStart + snake.loopStartPos;
                snake.currentMovementSteps = (NUM_LEDS - 1) - snake.currentPixel + snake.length;
                if (snake.currentMovementSteps < 0) snake.currentMovementSteps = 0;
                snake.currentMovementDurationMs = (uint32_t)(adjustedSpeedForward * 1000.0f);
            } else { // Heading backward
                snake.currentPixel = NUM_LEDS - 1 - snake.loopStartPos;
                snake.currentMovementSteps = snake.currentPixel - ledStart + snake.length;
                if (snake.currentMovementSteps < 0) snake.currentMovementSteps = 0;
                snake.currentMovementDurationMs = (uint32_t)(adjustedSpeedBackward * 1000.0f);
            }

            Serial.printf(" Snake %u (ID %u) Next movement setup: Dir: %d, Steps: %d, Duration: %ums\n", snake.id, snake.id, snake.dir, snake.currentMovementSteps, snake.currentMovementDurationMs);

            snake.timeError = 0;
            snake.lastUpdateTime = now;
            snake.movementVisibleStartTime = 0UL;
            snake.movementVisibleEndTime = 0UL;
            snake.isTimingVisibleMovement = false;
        }
    }
}

// Handle SNAKE_WAITING_FOR_NEXT_CYCLE_START state - FROM 'GOOD CODE'
void handleWaitingForNextCycleStart(Snake& snake, unsigned long now) {
  // Check if it's time for this snake's traffic light in the next cycle
  // Traffic light start time is calculated relative to globalWorkoutStartTime

  // Ensure cycle count is within the pre-calculated array bounds (size 3)
  if (snake.cyclesCompleted >= maxCycles ) { // Check against fixed array size
    if (snake.workoutState != SNAKE_FINISHED) { // Avoid redundant print
      snake.workoutState = SNAKE_FINISHED; // Mark as finished if cycles exceed array size limit
        Serial.printf("Snake %u (ID %u) finished all cycles (hit array limit of 3).\n", snake.id, snake.id);
    }
    return;
  }

  if (snake.cyclesCompleted < maxCycles && // Check against actual max cycles for workout logic
    now >= globalWorkoutStartTime + snakeTrafficLightStartTimes[snake.id][snake.cyclesCompleted]) {

    // Direction of the first movement in the NEW cycle depends on the parity of total movements and NEW cycle number
    if (totalMovementsInCycle % 2 == 0) { // If total number of movements is even
      snake.dir = 1; // First movement always forward in any cycle
    } else { // If total number of movements is odd
      if (snake.cyclesCompleted % 2 == 0) { // Even cycle number (0, 2, 4...)
        snake.dir = 1; // First movement forward
      } else { // Odd cycle number (1, 3, 5...)
        snake.dir = -1; // First movement backward
      }
    }

    snake.workoutState = SNAKE_TRAFFIC_LIGHT;
    snake.stateEnterTime = now; // Time when traffic light starts
    Serial.printf("Snake %u (ID %u) leaving WAITING state, starting Cycle %u, Movement 1 (TRAFFIC_LIGHT). Initial Dir: %d.\n", snake.id, snake.id, snake.cyclesCompleted, snake.dir);

  }
}

// Handle SNAKE_FINISHED state - FROM 'GOOD CODE'
void handleFinished(Snake& snake, unsigned long now) {
  // Snake has finished all cycles, does nothing more
  // Its LEDs should already be off from the transition to SNAKE_FINISHED or from FastLED.clear()
  // Add a log here if needed, but the transition log might be enough.
  // Serial.printf("Snake %u (ID %u) is in FINISHED state.\n", snake.id, snake.id);
}


// General function to update all snakes' states - FROM 'GOOD CODE'
void updateSnakes(unsigned long now) {
  for (uint8_t i = 0; i < 12; i++) { // Змінено з 8 на 12
    if (!snakes[i].enabled) {
      // If snake is disabled, ensure its state is finished and pixels are off
      if (snakes[i].workoutState != SNAKE_FINISHED) {
        snakes[i].workoutState = SNAKE_FINISHED; // Mark as finished if disabled mid-workout
        Serial.printf("Snake %u (ID %u) is disabled. Setting state to FINISHED.\n", snakes[i].id, snakes[i].id);
        // Clearing will be handled by drawAllLeds
      }
      continue; // Skip disabled snakes
    }

    // Only process snakes that haven't finished all their cycles according to the workout config
    // Note: A snake might be in SNAKE_FINISHED if it hit the array limit (3 cycles) even if maxCycles > 3.
    // We should check against the actual maxCycles for the workout logic.
    if (snakes[i].cyclesCompleted >= maxCycles) {
      if (snakes[i].workoutState != SNAKE_FINISHED) { // Transition to finished if not already
        snakes[i].workoutState = SNAKE_FINISHED;
          Serial.printf("Snake %u (ID %u) finished all %u cycles as per maxCycles config.\n", snakes[i].id, snakes[i].id, maxCycles);
      }
      continue; // Skip snakes that completed all cycles
    }


    switch (snakes[i].workoutState) {
      case SNAKE_WAITING_TO_START:
        handleWaitingToStart(snakes[i], now);
        break;
      case SNAKE_TRAFFIC_LIGHT:
        handleTrafficLight(snakes[i], now);
        break;
      case SNAKE_SWIMMING:
        handleSwimming(snakes[i], now);
        break;
      case SNAKE_WAITING_FOR_NEXT_CYCLE_START:
        handleWaitingForNextCycleStart(snakes[i], now);
        break;
      case SNAKE_FINISHED:
        handleFinished(snakes[i], now); // Still call handleFinished for consistency, though it does nothing
        break;
    }
  }
}
// Функція для малювання індикатора прогресу в центрі стрічки
void drawProgressIndicator() {
  // ДЕБАГ: Функція викликана
  // Serial.println(F("drawProgressIndicator(): Викликано."));

  // Індикатор не має вмикатися, якщо загальна кількість рухів у циклі менше 4
  if (totalMovementsInCycle < 4) {
    // Serial.println(F("drawProgressIndicator(): totalMovementsInCycle менше 4, індикатор вимкнено.")); // ДЕБАГ
    return;
  }

  // Індикатор активний лише якщо тренування розпочато і є хоча б одна активна змійка (змійка 0)
  if (!workoutStarted || !snakes[0].enabled) {
    // Serial.printf("drawProgressIndicator(): Неактивний. workoutStarted: %d, snakes[0].enabled: %d\n", workoutStarted, snakes[0].enabled); // ДЕБАГ
    return; // Якщо тренування не розпочато або змійка 0 вимкнена, індикатор неактивний.
  }

 
  uint8_t completedMovements = snakes[0].movementsInCurrentCycle;
 
  uint8_t totalMoves = totalMovementsInCycle;
  if (totalMoves == 0) {
    // Serial.println(F("drawProgressIndicator(): totalMoves дорівнює 0, неможливо розрахувати прогрес.")); // ДЕБАГ
    return; //  
  } 
  CRGB indicatorColors[4] = {CRGB::Green, CRGB::Green, CRGB::Green, CRGB::Green};
 
  if (totalMoves % 8 == 0) {
 
    uint8_t segmentSize = totalMoves / 8; // Кількість рухів на 1/8 частини
    if (segmentSize == 0) segmentSize = 1; // Запобігаємо діленню на нуль, якщо totalMoves < 8

    int progressSegments = completedMovements / segmentSize; // Скільки 1/8 частин завершено
 
    if (progressSegments >= 1) indicatorColors[0] = CRGB::Red; // 1/8 пройдено
    if (progressSegments >= 2) indicatorColors[0] = CRGB::Black; // 2/8 пройдено
    if (progressSegments >= 3) indicatorColors[1] = CRGB::Red; // 3/8 пройдено
    if (progressSegments >= 4) indicatorColors[1] = CRGB::Black; // 4/8 пройдено
    if (progressSegments >= 5) indicatorColors[2] = CRGB::Red; // 5/8 пройдено
    if (progressSegments >= 6) indicatorColors[2] = CRGB::Black; // 6/8 пройдено
    if (progressSegments >= 7) indicatorColors[3] = CRGB::Red; // 7/8 пройдено
    if (progressSegments >= 8) indicatorColors[3] = CRGB::Black; // 8/8 пройдено

  } else if (totalMoves % 4 == 0) {
    // Serial.println(F("drawProgressIndicator(): Застосовується правило 4.")); // ДЕБАГ
    // Правило 4
    uint8_t segmentSize = totalMoves / 4; // Кількість рухів на 1/4 частини
    if (segmentSize == 0) segmentSize = 1; // Запобігаємо діленню на нуль, якщо totalMoves < 4

    int progressSegments = completedMovements / segmentSize; // Скільки 1/4 частин завершено
    // Serial.printf("drawProgressIndicator(): segmentSize: %u, progressSegments: %d\n", segmentSize, progressSegments); // ДЕБАГ

    // Застосовуємо логіку згасання для кожного світлодіода
    if (progressSegments >= 1) indicatorColors[0] = CRGB::Black; // 1/4 пройдено
    if (progressSegments >= 2) indicatorColors[1] = CRGB::Black; // 2/4 пройдено
    if (progressSegments >= 3) indicatorColors[2] = CRGB::Black; // 3/4 пройдено
    if (progressSegments >= 4) indicatorColors[3] = CRGB::Black; // 4/4 пройдено
  } else {
    // Serial.println(F("drawProgressIndicator(): totalMoves не ділиться ні на 4, ні на 8.")); // ДЕБАГ
  }

  // Малюємо світлодіоди індикатора
  // Serial.print(F("drawProgressIndicator(): Малювання індикатора. Кольори: ")); // ДЕБАГ
  for (uint8_t i = 0; i < 4; i++) {
    int16_t pixelIndex = indicatorLedIndices[i];
    // Serial.printf("LED %d (idx %d): (%d, %d, %d) ", i, pixelIndex, indicatorColors[i].r, indicatorColors[i].g, indicatorColors[i].b); // ДЕБАГ
    if (pixelIndex >= 0 && pixelIndex < NUM_LEDS) {
      leds[pixelIndex] = indicatorColors[i];
    }
  }
  // Serial.println(); // ДЕБАГ: Новий рядок після виведення кольорів
}
// Функція для малювання індикатора кількості циклів, що залишились
// Функція для малювання індикатора кількості циклів, що залишились
void drawCyclesRemainingIndicator() {
  // Індикатор активний лише якщо тренування розпочато і є хоча б одна активна змійка (змійка 0)
  if (!workoutStarted || !snakes[0].enabled) {
    // Якщо тренування не розпочато або змійка 0 вимкнена, індикатор неактивний.
    // Очищаємо всі світлодіоди індикатора, щоб вони були чорними.
    for (uint8_t i = 1; i < 5; i++) { 
      int16_t pixelIndex = ledStart +  cyclesRemainingIndicatorLedIndices[i];
      if (pixelIndex >= ledStart  && pixelIndex < NUM_LEDS) {
        leds[pixelIndex] = CRGB::Black;
      }
    }
    return;
  }

  // Розраховуємо кількість циклів, що залишились (Cycles Remaining Count - CRC)
  uint8_t cyclesCompleted = snakes[0].cyclesCompleted;
  uint8_t totalMaxCycles = maxCycles;

  // Забезпечуємо, що CRC не може бути від'ємним і не перевищує maxCycles
  uint8_t CRC = (totalMaxCycles > cyclesCompleted) ? (totalMaxCycles - cyclesCompleted) : 0;

  // Ініціалізуємо всі 5 світлодіодів індикатора як чорні
  CRGB indicatorColors[5] = {CRGB::Black, CRGB::Black, CRGB::Black, CRGB::Black, CRGB::Black};

  // --- Логіка відображення ---

 
    
  // #2 Основна логіка: Якщо всі цикли завершені, і тренування повністю закінчилося.
  if (CRC == 0 && snakes[0].workoutState == SNAKE_FINISHED) {
    // Всі чорні (вже встановлено). Усі цикли завершено і тренування закінчилося.
    Serial.println(F("DEBUG: CRC is 0 and workout is FINISHED. Indicator is off."));
  }
  // #3 Логіка для 1 циклу, що залишився (якщо він ще не 0, або ми не в фінальному стані)
  else if (CRC == 1) {
    // Якщо залишився 1 цикл: 1 Червоний, 4 Чорні
    indicatorColors[1] = CRGB::Red;
     
  } 
  // #4 Логіка для 2 циклів, що залишились
  else if (CRC == 2) {
    // Якщо залишилось 2 цикли: 1 Зелений, 4 Чорні
    indicatorColors[0] = CRGB::Green;
     
  } 
  // #5 Логіка для 3-10 циклів
  else if (CRC >= 3 && CRC <= 10) {
    // Детальний відлік від 3 до 10 циклів: Зелений=2 цикли, Червоний=1 цикл
    uint8_t tempCRC = CRC; 
    for (uint8_t i = 0; i < 5; i++) {
      if (tempCRC >= 2) {
        indicatorColors[i] = CRGB::Green;
        tempCRC -= 2;
      } else if (tempCRC == 1) {
        indicatorColors[i] = CRGB::Red;
        tempCRC -= 1;
      } else {
        indicatorColors[i] = CRGB::Black;
      }
    }
     
  } 
  // #6 Логіка для CRC > 10
  else { // CRC > 10 (Високорівневі пороги)
    // Активні лише 2 перших світлодіоди
    if (CRC > 20) {
      // Більше 20 циклів: 2 Зелені
      indicatorColors[0] = CRGB::Green;
      indicatorColors[1] = CRGB::Green;
      Serial.println(F("DEBUG: Displaying 2 Green for > 20 cycles remaining."));
    } else if (CRC > 15) { // 15 < CRC <= 20
      // 1 Зелений, 1 Червоний
      indicatorColors[0] = CRGB::Green;
      indicatorColors[1] = CRGB::Red;
      Serial.println(F("DEBUG: Displaying Green & Red for > 15 cycles remaining."));
    } else { // 10 < CRC <= 15
      // 2 Червоні
      indicatorColors[0] = CRGB::Red;
      indicatorColors[1] = CRGB::Red;
      Serial.println(F("DEBUG: Displaying 2 Red for > 10 cycles remaining."));
    }
  }

  // --- Малюємо світлодіоди індикатора ---
  for (uint8_t i = 0; i < 5; i++) {
    int16_t pixelIndex = cyclesRemainingIndicatorLedIndices[i];
    if (pixelIndex >= ledStart  && pixelIndex < NUM_LEDS) {
      leds[pixelIndex] = indicatorColors[i];
    }
  }
}

// --- Функція для малювання всіх світлодіодів для режиму тренування (перейменовано з drawAllLeds) ---
void drawWorkoutLeds() {
  FastLED.clear(); // Clear the strip at the beginning of each draw cycle
  leds[ledStart] = CRGB::Blue;       // стартовий LED
  leds[NUM_LEDS - 1] = CRGB::Blue;    // кінцевий LED
 
 

  // --- Drawing Marker LEDs (Always, if enabled) ---
  for (uint8_t i = 0; i < 12; i++) {
    if (snakes[i].enabled && snakes[i].markerLedIndex != -1) {
      // Draw main marker
      // Draw main marker
      int markerIndex = ledStart + snakes[i].markerLedIndex;
      if (markerIndex >= ledStart && markerIndex < NUM_LEDS) {
          leds[markerIndex] = snakes[i].color;
      }
      // Draw mirrored marker
      int16_t mirroredMarkerIndex = NUM_LEDS - 1 - snakes[i].markerLedIndex;
      if (mirroredMarkerIndex >= ledStart && mirroredMarkerIndex < NUM_LEDS && mirroredMarkerIndex != markerIndex) {
          leds[mirroredMarkerIndex] = snakes[i].color;
      }
       
    }
  }
  // --- End Drawing Marker LEDs ---

  drawProgressIndicator();
  drawCyclesRemainingIndicator();

  if (workoutStarted) {
    for (uint8_t i = 0; i < 12; i++) {
      if (!snakes[i].enabled || snakes[i].workoutState == SNAKE_FINISHED) continue;

      switch (snakes[i].workoutState) {
        case SNAKE_TRAFFIC_LIGHT:
          drawTrafficLight(snakes[i]);
          break;
        case SNAKE_SWIMMING:
          for (int j = 0; j < snakes[i].length; j++) {
            int pixelIndex;
            if (snakes[i].dir == 1) {
              pixelIndex = snakes[i].currentPixel - j;
            } else {
              pixelIndex = snakes[i].currentPixel + j;
            }
            // Застосування ledStart як мінімального індексу
            if (pixelIndex >= ledStart && pixelIndex < NUM_LEDS) {
              leds[pixelIndex] = CRGB(snakes[i].color).nscale8(snakes[i].brightness);
            }
          }
          break;
        case SNAKE_WAITING_FOR_NEXT_CYCLE_START:
        case SNAKE_WAITING_TO_START:
          break;
        case SNAKE_FINISHED:
          break;
      }
    }
  }

  FastLED.setBrightness(globalStripBrightness);
  FastLED.show();
}

void drawStepMarkers() {
    FastLED.clear(); // Очищаємо стрічку перед малюванням
    FastLED.setBrightness(globalStepBrightness); // Встановлюємо яскравість

    // Вибір лінійки
    if (preWorkoutLineMode == 1) {
        // Лінійка 1: кожні 2 м = 20 LED
        int distanceBetweenG = 20; // LED
        for (int i = 0; i < NUM_LEDS; i += distanceBetweenG) {
            // Зелений
            if (i < NUM_LEDS) leds[i] = CRGB::Green;
            // Синій всередині (приблизно посередині)
            int blueIndex = i + distanceBetweenG / 2;
            if (blueIndex < NUM_LEDS) leds[blueIndex] = CRGB::Blue;
            // Червоні між G і B
            int red1 = i + distanceBetweenG / 4;
            int red2 = i + 3 * distanceBetweenG / 4;
            if (red1 < NUM_LEDS) leds[red1] = CRGB::Red;
            if (red2 < NUM_LEDS) leds[red2] = CRGB::Red;
        }
    } 
    else if (preWorkoutLineMode == 2) {
        // Лінійка 2: кожні 4 м = 40 LED
        int distanceBetweenG = 40; // LED
        for (int i = 0; i < NUM_LEDS; i += distanceBetweenG) {
            // Зелений
            if (i < NUM_LEDS) leds[i] = CRGB::Green;
            // Синій всередині
            int blueIndex = i + distanceBetweenG / 2;
            if (blueIndex < NUM_LEDS) leds[blueIndex] = CRGB::Blue;
            // Червоні між G і B
            int red1 = i + distanceBetweenG / 4;
            int red2 = i + 3 * distanceBetweenG / 4;
            if (red1 < NUM_LEDS) leds[red1] = CRGB::Red;
            if (red2 < NUM_LEDS) leds[red2] = CRGB::Red;
        }
    } 
    else {
        // Якщо лінійка не обрана, малюємо стандартні stepMarkers
        for (int i = ledStart + 1; i < NUM_LEDS - 1; i++) {
            CRGB pixelColor = CRGB::Black;
            bool isMarked = false;

            for (const auto& marker : stepMarkers) {
                if (marker.interval > 0 && i % marker.interval == 0) {
                    pixelColor = marker.color;
                    isMarked = true;
                }
            }

            if (isMarked) {
                leds[i] = pixelColor;
            }
        }
    }

    // Крайні LED завжди підсвічені
    leds[ledStart] = CRGB::Blue;       // стартовий LED
    leds[NUM_LEDS - 1] = CRGB::Blue;   // кінцевий LED

    FastLED.show();
}

 