#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>

// Pinos UART do LD2450
#define RADAR_RX_PIN 17
#define RADAR_TX_PIN 18

// Pinos I2C do OLED 128x64
#define OLED_SDA_PIN 8
#define OLED_SCL_PIN 9

// Escolha o controlador do seu OLED 128x64 (SSD1306 é o padrão 0.96", SH1106 é o de 1.3"):
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
// U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

struct Target {
  int16_t x;           // mm (- esquerda, + direita)
  int16_t y;           // mm (distância frontal)
  int16_t speed;       // cm/s
  uint16_t resolution; // mm
  bool valid;
};

Target targets[3];

int16_t decodeSigned16(uint8_t low, uint8_t high) {
  uint16_t raw = low | (high << 8);
  int16_t val = raw & 0x7FFF;
  return (raw & 0x8000) ? val : -val;
}

bool readRadarFrame() {
  static uint8_t buf[30];
  static uint8_t idx = 0;

  while (Serial1.available()) {
    uint8_t b = Serial1.read();

    if (idx == 0 && b != 0xAA) continue;
    if (idx == 1 && b != 0xFF) { idx = 0; continue; }
    if (idx == 2 && b != 0x03) { idx = 0; continue; }
    if (idx == 3 && b != 0x00) { idx = 0; continue; }

    buf[idx++] = b;

    if (idx == 30) {
      idx = 0;
      if (buf[28] == 0x55 && buf[29] == 0xCC) {
        for (int i = 0; i < 3; i++) {
          int offset = 4 + (i * 8);
          uint16_t rawX = buf[offset] | (buf[offset + 1] << 8);
          uint16_t rawY = buf[offset + 2] | (buf[offset + 3] << 8);

          if (rawX == 0 && rawY == 0) {
            targets[i].valid = false;
            continue;
          }

          targets[i].x          = decodeSigned16(buf[offset], buf[offset + 1]);
          targets[i].y          = decodeSigned16(buf[offset + 2], buf[offset + 3]);
          targets[i].speed      = decodeSigned16(buf[offset + 4], buf[offset + 5]);
          targets[i].resolution = buf[offset + 6] | (buf[offset + 7] << 8);
          targets[i].valid      = true;
        }
        return true;
      }
    }
  }
  return false;
}

void drawRadarScreen() {
  u8g2.clearBuffer();

  // --- Lado esquerdo: mapa polar (alcance máximo de 6000 mm = 6 m) ---
  const int cx = 32;      // Centro horizontal do radar na tela
  const int cy = 62;      // Base do radar (posição do sensor)
  const int maxR = 30;    // Raio em pixels equivalente a 6000 mm

  // Arcos de referência (2m, 4m, 6m) e linhas de ±60°
  u8g2.drawCircle(cx, cy, 10, U8G2_DRAW_UPPER_LEFT | U8G2_DRAW_UPPER_RIGHT);
  u8g2.drawCircle(cx, cy, 20, U8G2_DRAW_UPPER_LEFT | U8G2_DRAW_UPPER_RIGHT);
  u8g2.drawCircle(cx, cy, 30, U8G2_DRAW_UPPER_LEFT | U8G2_DRAW_UPPER_RIGHT);
  u8g2.drawLine(cx, cy, cx - 26, cy - 15); // -60°
  u8g2.drawLine(cx, cy, cx + 26, cy - 15); // +60°
  // u8g2.drawVLine(66, 0, 64);               // Divisória vertical

  // --- Lado direito: texto com X e Y dos 3 alvos ---
  u8g2.setFont(u8g2_font_6x10_mf);
  u8g2.drawStr(10, 8, "RADAR dist X|Y(m)");

  for (int i = 0; i < 3; i++) {
    int lineY = 22 + (i * 15);
    char line[20];

    if (targets[i].valid) {
      // Mapeia X (-6000..+6000 mm) e Y (0..6000 mm) para pixels
      int px = cx + map(constrain(targets[i].x, -6000, 6000), -6000, 6000, -maxR, maxR);
      int py = cy - map(constrain(targets[i].y, 0, 6000), 0, 6000, 0, maxR);

      u8g2.drawDisc(px, py, 2); // Ponto do alvo no mapa
      snprintf(line, sizeof(line), "%d=%.1f|%.1f", i + 1, targets[i].x / 1000.0f, targets[i].y / 1000.0f);
    } else {
      snprintf(line, sizeof(line), "%d= ---", i + 1);
    }
    u8g2.drawStr(64, lineY, line);
  }

  u8g2.sendBuffer();
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(256000, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);

  Wire.begin(OLED_SDA_PIN, OLED_SCL_PIN);
  Wire.setClock(400000); // I2C Fast Mode (400 kHz) para não atrasar a leitura UART
  u8g2.begin();
  drawRadarScreen();
}

void loop() {
  if (readRadarFrame()) {
    drawRadarScreen();
    for(int i = 0; i < 3; i++) {
      if (targets[i].valid) {
        Serial.printf("Target %d: X=%d mm, Y=%d mm, Speed=%d cm/s\n",
                      i + 1, targets[i].x, targets[i].y, targets[i].speed);
      }
    }
  }
}
