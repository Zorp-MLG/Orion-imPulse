// Orion osc - screen 1 waveform (160x128 landscape, ST7735, TFT_eSPI)
// The STM32 samples the scope input and sends frames over UART.
// Frame format: 0xA5 0x5A, then 160 samples as uint16 little-endian (12-bit ADC).
// Grid is 10 x 8 divisions of 16 px, so 1 div = 16 px.

#include <TFT_eSPI.h>

TFT_eSPI tft = TFT_eSPI();
TFT_eSprite spr = TFT_eSprite(&tft);   // off-screen buffer, avoids flicker

#define SCREEN_W 160
#define SCREEN_H 128
#define DIV_PX   16
#define NUM_SAMPLES 160

// UART to STM32 (G9 receives STM32 TX, G10 sends to STM32 RX)
#define UART_RX_PIN 9
#define UART_TX_PIN 10
#define UART_BAUD   2000000

// Scope front end: ADC mid-scale (1.65 V) is 0 V at the BNC, gain is 1/11
const float VREF = 3.3f;
const float ATTEN = 11.0f;

// Volts/div steps (the encoder changes this index)
const float voltsPerDivTable[] = { 0.1f, 0.2f, 0.5f, 1.0f, 2.0f, 5.0f };
int voltsIdx = 3;   // 1 V/div

uint16_t samples[NUM_SAMPLES];
uint16_t newSamples[NUM_SAMPLES];
bool haveFrame = false;

uint16_t colGrid, colTrace, colMarker;

// ---------- Serial frame reader ----------
// Returns true when a full frame has been read into newSamples.
bool readFrame() {
  static uint8_t state = 0;          // 0 = wait 0xA5, 1 = wait 0x5A, 2 = data
  static uint16_t idx = 0;
  static uint8_t lo = 0;
  static bool haveLo = false;

  while (Serial1.available()) {
    uint8_t b = Serial1.read();
    switch (state) {
      case 0: if (b == 0xA5) state = 1; break;
      case 1: state = (b == 0x5A) ? 2 : 0; idx = 0; haveLo = false; break;
      case 2:
        if (!haveLo) { lo = b; haveLo = true; }
        else {
          newSamples[idx++] = lo | (b << 8);
          haveLo = false;
          if (idx >= NUM_SAMPLES) { state = 0; return true; }
        }
        break;
    }
  }
  return false;
}

// Convert a raw ADC value to input volts at the BNC
float adcToVolts(uint16_t raw) {
  float vAdc = raw * VREF / 4095.0f;
  return (vAdc - VREF / 2.0f) * ATTEN;
}

// Convert volts to a screen Y (0 V is the centre line)
int voltsToY(float v) {
  float divs = v / voltsPerDivTable[voltsIdx];
  int y = (SCREEN_H / 2) - (int)(divs * DIV_PX);
  if (y < 0) y = 0;
  if (y > SCREEN_H - 1) y = SCREEN_H - 1;
  return y;
}

// Rising-edge trigger at 0 V: start the trace at the first sample that crosses upward
int findTriggerIndex() {
  for (int i = 1; i < NUM_SAMPLES / 2; i++) {
    if (adcToVolts(samples[i - 1]) < 0 && adcToVolts(samples[i]) >= 0) return i;
  }
  return 0;
}

void drawGrid() {
  spr.fillSprite(TFT_BLACK);
  // Dotted grid, every 16 px
  for (int x = 0; x <= SCREEN_W; x += DIV_PX) {
    for (int y = 0; y < SCREEN_H; y += 2) spr.drawPixel(x, y, colGrid);
  }
  for (int y = 0; y <= SCREEN_H; y += DIV_PX) {
    for (int x = 0; x < SCREEN_W; x += 2) spr.drawPixel(x, y, colGrid);
  }
  // Brighter centre line (0 V)
  int cy = SCREEN_H / 2;
  for (int x = 0; x < SCREEN_W; x += 2) spr.drawPixel(x, cy, colMarker);
}

void drawMarkers() {
  // 0 V marker on the left edge
  int cy = SCREEN_H / 2;
  spr.fillTriangle(0, cy - 3, 0, cy + 3, 4, cy, colMarker);

  // Trigger arrow on the right edge (0 V trigger level)
  spr.fillTriangle(SCREEN_W - 1, cy - 3, SCREEN_W - 1, cy + 3, SCREEN_W - 5, cy, colTrace);
}

void drawTrace() {
  int start = findTriggerIndex();
  int prevY = voltsToY(adcToVolts(samples[start]));
  for (int x = 1; x < SCREEN_W; x++) {
    int idx = (start + x) % NUM_SAMPLES;
    int y = voltsToY(adcToVolts(samples[idx]));
    spr.drawLine(x - 1, prevY, x, y, colTrace);   // connect samples so fast edges look solid
    prevY = y;
  }
}

void render() {
  drawGrid();
  drawTrace();
  drawMarkers();
  spr.pushSprite(0, 0);
}

// Call from encoder code: turning changes volts/div
void encoderVoltsChange(int dir) {
  voltsIdx += (dir > 0) ? 1 : -1;
  if (voltsIdx < 0) voltsIdx = 0;
  if (voltsIdx > 5) voltsIdx = 5;
}

void setup() {
  Serial1.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);

  tft.init();
  tft.setRotation(1);                       // landscape: 160 x 128
  tft.fillScreen(TFT_BLACK);

  spr.createSprite(SCREEN_W, SCREEN_H);
  spr.setColorDepth(16);

  colGrid   = tft.color565(50, 50, 50);
  colMarker = tft.color565(110, 110, 110);
  colTrace  = TFT_YELLOW;

  for (int i = 0; i < NUM_SAMPLES; i++) samples[i] = 2048;   // flat 0 V until data arrives
}

void loop() {
  if (readFrame()) {
    memcpy(samples, newSamples, sizeof(samples));
    haveFrame = true;
  }

  static uint32_t lastDraw = 0;
  if (millis() - lastDraw >= 33) {          // ~30 fps is plenty for a 100 kHz scope UI
    lastDraw = millis();
    render();
  }
}
