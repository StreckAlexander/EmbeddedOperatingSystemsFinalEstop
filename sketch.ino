#include <STM32FreeRTOS.h>
#include <event_groups.h>

//---------------- Pins ----------------
const uint8_t ESTOP_PIN = 2;   // E-stop button (to GND), EXTI
const uint8_t RESET_PIN = 5;   // Reset button (to GND)
const uint8_t MOTOR_PIN = 3;   // PWM "motor" (green LED)
const uint8_t FAULT_LED = 4;   // Fault indicator (red LED)
const uint8_t TEST_PIN  = 7;   // Test jumper: wired D7 -> D2
#define POT_PIN A0             // Potentiometer = motor current

//---------------- Settings ----------------
#define OVERLOAD_THRESHOLD 800   // 10-bit ADC counts (0..1023)
#define OVERLOAD_SAMPLES   3     // consecutive samples above threshold
#define USE_IDLE_WFI       0     // 1 = CPU sleeps with __WFI() when no task is ready.
#define BOOT_DIAG          0     // 1 = print FreeRTOS config + heap numbers at boot (costs ~1 KB flash)

// 1 = full design 
// 0 = flash-saving build for the latency/jitter tests
#define ENABLE_SENSOR      1

// Heartbeat watchdog windows
#define MOTOR_HB_TICKS   4       // 40 ms  
#define SENSOR_HB_TICKS  10      // 100 ms 

// Pass limits from the proposal
#define LAT_LIMIT_US     100     
#define JIT_NOMINAL_MS   20
#define JIT_TOL_MS       2  

// Test switches (turn one on at a time; TEST_LOAD must be combined with TEST_LATENCY)
#define TEST_LATENCY 0   // 1 = inject 100 E-stops through D7 and print latency CSV + summary
#define TEST_LOAD    0   // 1 = also run CPU hog + log flood during the latency test
#define TEST_JITTER  0   // 1 = record 500 MotorTask periods and print them + summary
// Break-it test: type 'h' in the serial monitor -> MotorTask hangs on purpose.

#if TEST_LOAD && !TEST_LATENCY
#error "TEST_LOAD only runs during the latency test: set TEST_LATENCY to 1 as well"
#endif

// ---------------- Idle mode selection ----------------
// 0 = none, 1 = real idle hook, 2 = priority-0 sleep task (fallback)
#if USE_IDLE_WFI
  #if (configUSE_IDLE_HOOK == 1)
    #define IDLE_MODE 1
  #else
    #define IDLE_MODE 2
  #endif
#else
  #define IDLE_MODE 0
#endif

// ---------------- Event group bits ----------------
// stateBits
#define BIT_ESTOP   (1 << 0)
#define BIT_FAULT   (1 << 1)
#define BIT_ENABLED (1 << 2)   // supervisor enabled the motor (motor is OFF at boot)
// hbBits (heartbeat)
#define BIT_MOTOR_ALIVE  (1 << 0)
#define BIT_SENSOR_ALIVE (1 << 1)

// ---------------- Shared objects ----------------
EventGroupHandle_t stateBits, hbBits;
QueueHandle_t      logQ;
SemaphoreHandle_t  telemMutex;
TaskHandle_t       estopTaskH, motorTaskH, sensorTaskH;

enum LogType : uint8_t {
  LOG_BOOT, LOG_ESTOP, LOG_RESET, LOG_RESET_IGNORED, LOG_POLL_ESTOP,
  LOG_OVERLOAD, LOG_HB_LOST, LOG_LAT, LOG_LAT_SUM, LOG_JIT_DONE, LOG_FLOOD
};
struct LogMsg { LogType type; uint32_t a; uint32_t b; };

struct Telemetry { uint16_t adc; uint8_t duty; };
Telemetry telem = {0, 0};             // protected by telemMutex

volatile bool     estopLatched = false;   // fast flag set by ISR
volatile bool     hardFault    = false;   // hung task: needs power cycle
volatile bool     injected     = false;   // true when stop came from the test jumper
volatile bool     injectHang   = false;   // break-it test trigger
volatile bool     testDone     = false;
volatile uint32_t tInject = 0, tStopped = 0;
volatile uint32_t hangStartMs = 0;
volatile uint32_t lastLatencyUs = 0;      // single 32-bit write: no mutex needed, keeps EStopTask independent
volatile uint16_t droppedLogs = 0;

#if TEST_JITTER
#define JIT_N 500
uint8_t jitMs[JIT_N];
#endif

// ---------------- Helpers ----------------
// Never blocks (timeout 0). Counts drops instead.
void logEvent(LogType t, uint32_t a = 0, uint32_t b = 0) {
  LogMsg m = { t, a, b };
  if (xQueueSend(logQ, &m, 0) != pdPASS) droppedLogs++;
}

void setFault() {
  xEventGroupSetBits(stateBits, BIT_FAULT);
  digitalWrite(FAULT_LED, HIGH);
}

// Latch first, then cut the output: MotorTask checks estopLatched inside a
// critical section, so it can never turn the motor back on after this.
void forceStop() {
  estopLatched = true;
  analogWrite(MOTOR_PIN, 0);
  digitalWrite(FAULT_LED, HIGH);
}

void clearEstop() {
  // The ISR took the pin away from the PWM timer: hand it back (same sequence as setup())
  // BEFORE releasing the latch, so MotorTask can drive PWM again.
  pinMode(MOTOR_PIN, OUTPUT);
  analogWrite(MOTOR_PIN, 0);
  estopLatched = false;
  injected = false;
  digitalWrite(FAULT_LED, LOW);
  xEventGroupClearBits(stateBits, BIT_ESTOP | BIT_FAULT);
}

// ---------------- ISR: hard real-time path ----------------
// Cuts the output FIRST, then timestamps, then wakes EStopTask.
void estopISR() {
  // Direct register cut. analogWrite() goes through the HAL timer code (hundreds of us).
  // D3 = PB3 on the Nucleo-C031C6: drive it low, then switch the pin from PWM
  // (alternate function) to a plain output so the timer can no longer drive it.
  GPIOB->BSRR  = (1U << (3 + 16));
  GPIOB->MODER = (GPIOB->MODER & ~(3U << (3 * 2))) | (1U << (3 * 2));
  tStopped = micros();
  estopLatched = true;
  digitalWrite(FAULT_LED, HIGH);
  BaseType_t woke = pdFALSE;
  vTaskNotifyGiveFromISR(estopTaskH, &woke);
  portYIELD_FROM_ISR(woke);
}

// ---------------- Tasks ----------------
// Depends on nothing but the ISR notification: no mutex, no blocking calls.
void EStopTask(void *) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    xEventGroupSetBits(stateBits, BIT_ESTOP);
    uint32_t lat = injected ? (tStopped - tInject) : 0xFFFFFFFF;
    if (injected) lastLatencyUs = lat;
    logEvent(LOG_ESTOP, lat);
  }
}

void SupervisorTask(void *) {
  TickType_t last = xTaskGetTickCount();
  uint8_t motorDiv = 0, sensorDiv = 0;
  bool motorDead = false, sensorDead = false;
  bool resetPrev = false;

  xEventGroupSetBits(stateBits, BIT_ENABLED);   // boot self-check passed -> enable motor
  logEvent(LOG_BOOT, IDLE_MODE);

  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(10));

    EventBits_t s = xEventGroupGetBits(stateBits);
    bool stopped   = (s & (BIT_ESTOP | BIT_FAULT)) || estopLatched;
    bool resetDown = (digitalRead(RESET_PIN) == LOW);
    bool estopHeld = (digitalRead(ESTOP_PIN) == LOW);

    // Backup: E-stop level is low but the edge was missed (e.g. held during boot)
    if (estopHeld && !estopLatched) {
      forceStop();
      xEventGroupSetBits(stateBits, BIT_ESTOP);
    }

    // Reset interlock: needs a fresh press, E-stop released, no hard fault
    if (stopped && resetDown && !resetPrev) {
      if (hardFault)       logEvent(LOG_RESET_IGNORED, 2);
      else if (estopHeld)  logEvent(LOG_RESET_IGNORED, 1);
      else { clearEstop(); logEvent(LOG_RESET); }
    }
    resetPrev = resetDown;

    // Heartbeat watchdog, motor: every 40 ms (motor beats every 20 ms).
    // Worst case: the task hangs right after a beat -> caught one window later (<= 80 ms).
    if (++motorDiv >= MOTOR_HB_TICKS) {
      motorDiv = 0;
      EventBits_t hb = xEventGroupClearBits(hbBits, BIT_MOTOR_ALIVE);  // returns bits BEFORE clearing
      if (!(hb & BIT_MOTOR_ALIVE) && !motorDead) {
        motorDead = true;
        forceStop();
        setFault();
        hardFault = true;
        vTaskSuspend(motorTaskH);                 // frees CPU for lower tasks
        uint32_t dt = hangStartMs ? (millis() - hangStartMs) : 0;
        logEvent(LOG_HB_LOST, BIT_MOTOR_ALIVE, dt);
      }
    }

#if ENABLE_SENSOR
    // Heartbeat watchdog, sensor: every 100 ms (sensor beats every 50 ms).
    if (++sensorDiv >= SENSOR_HB_TICKS) {
      sensorDiv = 0;
      EventBits_t hb = xEventGroupClearBits(hbBits, BIT_SENSOR_ALIVE);
      if (!(hb & BIT_SENSOR_ALIVE) && !sensorDead) {
        sensorDead = true;
        forceStop();
        setFault();
        hardFault = true;
        vTaskSuspend(sensorTaskH);
        logEvent(LOG_HB_LOST, BIT_SENSOR_ALIVE, 0);
      }
    }
#endif
  }
}

void MotorTask(void *) {
  TickType_t last = xTaskGetTickCount();
  int16_t duty = 0;      // 0..250, ramps up and down (signed so the bounds checks are exact)
  int8_t dir = 5;
#if TEST_JITTER
  uint32_t prev = 0; uint16_t n = 0;
#endif

  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(20));
    xEventGroupSetBits(hbBits, BIT_MOTOR_ALIVE);

    if (injectHang) {              // break-it test: hang on purpose
      hangStartMs = millis();
      for (;;) { }
    }

#if TEST_JITTER
    uint32_t now = millis();
    if (prev && n < JIT_N) { jitMs[n++] = (uint8_t)(now - prev); if (n == JIT_N) logEvent(LOG_JIT_DONE); }
    prev = now;
#endif

    EventBits_t s = xEventGroupGetBits(stateBits);
    bool run = (s & BIT_ENABLED) && !(s & (BIT_ESTOP | BIT_FAULT));
    uint8_t out = 0;
    if (run) {
      duty += dir;
      if (duty >= 250)    { duty = 250; dir = -5; }
      else if (duty <= 0) { duty = 0;   dir = 5;  }
      out = (uint8_t)duty;
    }

    // Check + write must be atomic, otherwise the ISR can stop the motor
    // between the check and the write and we would turn it back on.
    taskENTER_CRITICAL();
    if (!estopLatched) analogWrite(MOTOR_PIN, out);
    taskEXIT_CRITICAL();

#if ENABLE_SENSOR
    if (xSemaphoreTake(telemMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      telem.duty = out;
      xSemaphoreGive(telemMutex);
    }
#endif
  }
}

#if ENABLE_SENSOR
void SensorTask(void *) {
  TickType_t last = xTaskGetTickCount();
  uint8_t over = 0;

  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(50));
    xEventGroupSetBits(hbBits, BIT_SENSOR_ALIVE);

    uint16_t v = analogRead(POT_PIN);
    if (xSemaphoreTake(telemMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      telem.adc = v;
      xSemaphoreGive(telemMutex);
    }

    if (v > OVERLOAD_THRESHOLD) {
      if (++over >= OVERLOAD_SAMPLES) {
        if (!(xEventGroupGetBits(stateBits) & BIT_FAULT)) {
          setFault();                       // FAULT bit + LED
          forceStop();                      // motor off NOW, not on MotorTask's next cycle
          logEvent(LOG_OVERLOAD, v, millis());
        }
        over = OVERLOAD_SAMPLES;
      }
    } else {
      over = 0;
    }
  }
}
#endif  // ENABLE_SENSOR

void LoggerTask(void *) {
  LogMsg m;
  for (;;) {
    if (xQueueReceive(logQ, &m, pdMS_TO_TICKS(500)) == pdPASS) {
      switch (m.type) {
        case LOG_BOOT:
          Serial.println(F("RUN"));
          break;
        case LOG_ESTOP:
          Serial.print(F("ESTOP"));
          if (m.a != 0xFFFFFFFF) { Serial.print(' '); Serial.print((unsigned long)m.a); }
          Serial.println(); break;
        case LOG_RESET:
          Serial.println(F("RESET")); break;
        case LOG_RESET_IGNORED:
          Serial.print(F("RI "));
          Serial.println((unsigned long)m.a); break;   // RI 1 = E-stop held, RI 2 = hard fault
        case LOG_OVERLOAD:
          Serial.print(F("OVL ")); Serial.print((unsigned long)m.a);
          Serial.print(' '); Serial.println((unsigned long)m.b); break;
        case LOG_HB_LOST:
          Serial.print(F("HB ")); Serial.print((unsigned long)m.a);
          Serial.print(' '); Serial.println((unsigned long)m.b); break;
#if TEST_LATENCY
        case LOG_LAT:
          Serial.print(F("LAT,")); Serial.print((unsigned long)m.a);
          Serial.print(','); Serial.println((unsigned long)m.b); break;
        case LOG_LAT_SUM:
          Serial.print(F("LAT_SUMMARY max_us=")); Serial.print((unsigned long)m.a);
          Serial.print(F(" within_limit=")); Serial.print((unsigned long)m.b);
          Serial.print(F("/100 -> "));
          Serial.println(m.b == 100 ? F("PASS") : F("FAIL")); break;
#endif
        case LOG_JIT_DONE:
#if TEST_JITTER
          {
            uint8_t mn = 255, mx = 0; uint16_t ok = 0;
            Serial.println(F("JITTER_MS"));
            for (uint16_t i = 0; i < JIT_N; i++) {
              uint8_t d = jitMs[i];
              Serial.println(d);
              if (d < mn) mn = d;
              if (d > mx) mx = d;
              if (d >= JIT_NOMINAL_MS - JIT_TOL_MS && d <= JIT_NOMINAL_MS + JIT_TOL_MS) ok++;
            }
            Serial.print(F("JITTER_SUMMARY min=")); Serial.print(mn);
            Serial.print(F(" max=")); Serial.print(mx);
            Serial.print(F(" within_limit=")); Serial.print(ok);
            Serial.print('/'); Serial.print(JIT_N);
            Serial.print(F(" -> "));
            Serial.println(ok == JIT_N ? F("PASS") : F("FAIL"));
          }
#endif
          break;
        default: break;   // LOG_FLOOD: discard
      }
    } else {
#if ENABLE_SENSOR
      // 500 ms timeout: periodic status from shared telemetry
      Telemetry t = telem;
      if (xSemaphoreTake(telemMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        t = telem;
        xSemaphoreGive(telemMutex);
      }
      Serial.print(t.adc); Serial.print(' ');
      Serial.println(t.duty);                       // status: adc duty
#endif
    }

    while (Serial.available()) {
      char c = Serial.read();
      if (c == 'h') injectHang = true;    // break-it test
    }
  }
}

// ---------------- Optional test tasks ----------------
#if TEST_LATENCY
uint16_t latUs[100];

void TestTask(void *) {
  vTaskDelay(pdMS_TO_TICKS(1000));          // let the system settle
  pinMode(TEST_PIN, OUTPUT);                // drive D7 for the whole test (don't press the E-stop
  digitalWrite(TEST_PIN, HIGH);             // button during it: it would short D2 against D7)
  for (uint8_t i = 0; i < 100; i++) {
    injected = true;
    tInject = micros();                     // timestamp right before the edge, no setup cost inside
    digitalWrite(TEST_PIN, LOW);            // falling edge on D2 via jumper
    vTaskDelay(pdMS_TO_TICKS(10));
    latUs[i] = estopLatched ? (uint16_t)(tStopped - tInject) : 0xFFFF;
    digitalWrite(TEST_PIN, HIGH);           // release: back to the idle (high) level
    vTaskDelay(pdMS_TO_TICKS(10));
    clearEstop();                           // test mode bypasses the RESET button
    vTaskDelay(pdMS_TO_TICKS(30));          // let MotorTask run again
  }
  testDone = true;                          // stops hog/flood tasks
  vTaskDelay(pdMS_TO_TICKS(200));

  uint16_t maxUs = 0; uint8_t ok = 0;
  for (uint8_t i = 0; i < 100; i++) {
    if (latUs[i] <= LAT_LIMIT_US) ok++;
    if (latUs[i] != 0xFFFF && latUs[i] > maxUs) maxUs = latUs[i];
  }

  for (uint8_t i = 0; i < 100; i++) {
    logEvent(LOG_LAT, i, latUs[i]);
    vTaskDelay(pdMS_TO_TICKS(15));
  }
  logEvent(LOG_LAT_SUM, maxUs, ok);         // "100 of 100" pass line
  vTaskSuspend(NULL);
}
#endif

#if TEST_LOAD
void HogTask(void *) {                      // burns CPU below Motor priority
  volatile uint32_t x = 0;
  for (;;) { x++; if (testDone) vTaskSuspend(NULL); }
}
void FloodTask(void *) {                    // keeps the log queue full
  for (;;) { logEvent(LOG_FLOOD); if (testDone) vTaskSuspend(NULL); }
}
#endif

// ---------------- Power plan: sleep when no task is ready ----------------
#if IDLE_MODE == 1
extern "C" void vApplicationIdleHook(void) { __WFI(); }
#elif IDLE_MODE == 2
// Fallback when the idle hook is not compiled in: priority 0 = same as the idle
// task, so it only runs when every real task is blocked.
void IdleSleepTask(void *) {
  for (;;) { __WFI(); }
}
#endif

// ---------------- Setup ----------------
void setup() {
  Serial.begin(115200);
  pinMode(ESTOP_PIN, INPUT_PULLUP);
  pinMode(RESET_PIN, INPUT_PULLUP);
  pinMode(MOTOR_PIN, OUTPUT);
  pinMode(FAULT_LED, OUTPUT);
  pinMode(TEST_PIN, INPUT);                 // high-Z so the button can never short D7
  analogWrite(MOTOR_PIN, 0);                // motor OFF at boot
  digitalWrite(FAULT_LED, LOW);

  stateBits  = xEventGroupCreate();
  hbBits     = xEventGroupCreate();
  logQ       = xQueueCreate(8, sizeof(LogMsg));
#if ENABLE_SENSOR
  telemMutex = xSemaphoreCreateMutex();
#endif

  // E-stop held while booting: start latched
  if (digitalRead(ESTOP_PIN) == LOW) {
    estopLatched = true;
    digitalWrite(FAULT_LED, HIGH);
    xEventGroupSetBits(stateBits, BIT_ESTOP);
  }

#if BOOT_DIAG
  Serial.print(F("heap after objects = "));
  Serial.println((unsigned long)xPortGetFreeHeapSize());
#endif

  // Stacks in 32-bit words (kept small: 12 KB RAM, scheduler needs heap left over)
  xTaskCreate(EStopTask,      "estop",  64, NULL, 5, &estopTaskH);
  xTaskCreate(SupervisorTask, "super",  96, NULL, 4, NULL);
  xTaskCreate(MotorTask,      "motor",  96, NULL, 3, &motorTaskH);
#if ENABLE_SENSOR
  xTaskCreate(SensorTask,     "sens",   96, NULL, 2, &sensorTaskH);
#endif
  xTaskCreate(LoggerTask,     "log",   128, NULL, 1, NULL);
#if IDLE_MODE == 2
  xTaskCreate(IdleSleepTask,  "sleep",  48, NULL, 0, NULL);
#endif
#if TEST_LATENCY
  xTaskCreate(TestTask,       "test",  128, NULL, 3, NULL);   // above hog so it can run under load
#endif
#if TEST_LOAD
  xTaskCreate(HogTask,        "hog",   96,  NULL, 2, NULL);
  xTaskCreate(FloodTask,      "flood", 96,  NULL, 2, NULL);
#endif

  attachInterrupt(digitalPinToInterrupt(ESTOP_PIN), estopISR, FALLING);

  vTaskStartScheduler();

  // Only reached if the scheduler could not start (out of heap): fail safe.
  // Busy-wait blink: delay() relies on a tick that may not run here.
  analogWrite(MOTOR_PIN, 0);
  for (;;) {
    digitalWrite(FAULT_LED, !digitalRead(FAULT_LED));
    for (volatile uint32_t k = 0; k < 300000; k++) { }
  }
}

void loop() {
  // unused: FreeRTOS tasks do all the work
}