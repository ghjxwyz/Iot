// ============================================================================
// COLLECTE DE DONNÉES pour Edge Impulse (projet TinyML, Nœud principal)
// Basé sur le programme du TP 1 (M. Djemaa), adapté :
//   - le MPU6050 est sur le 2e bus I2C (GPIO 25 / 26), le même que le MAX30102,
//     car GPIO 21 / 22 servent à la liaison I2C avec le Nœud de diagnostic ;
//   - pas d'inférence : le programme envoie seulement accX,accY,accZ (m/s²)
//     à 62,5 Hz sur le port série, au format du Data forwarder d'Edge Impulse.
//
// Câblage MPU6050 : VCC -> 3V3, GND -> GND, SDA -> GPIO 25, SCL -> GPIO 26
//                   (AD0 non relié -> adresse 0x68). Le MAX30102 (0x57) peut
//                   rester branché sur les mêmes fils.
// Moniteur série / Data forwarder : 115200 bauds.
// ============================================================================

#include <Wire.h>

// --- Réglages -----------------------------------------------------------------
#define PIN_SDA       25      // 2e bus I2C (partagé avec le MAX30102)
#define PIN_SCL       26
#define ACC_RANGE_G   8       // plage : 2, 4, 8 ou 16 g (garder la même qu'au TP)
#define FREQUENCE_HZ  62.5f   // même fréquence que dans le TP

TwoWire I2C_2 = TwoWire(1);   // 2e contrôleur I2C de l'ESP32

// --- Registres du MPU6050 (identiques sur MPU6500 / MPU9250) -------------------
#define REG_CONFIG         0x1A
#define REG_ACCEL_CONFIG   0x1C
#define REG_ACCEL_CONFIG2  0x1D
#define REG_ACCEL_XOUT_H   0x3B
#define REG_PWR_MGMT_1     0x6B
#define REG_WHO_AM_I       0x75

const float G_TO_MS2 = 9.80665f;
const unsigned long INTERVAL_US = (unsigned long)(1000000.0f / FREQUENCE_HZ);  // 16 000 µs

uint8_t mpu_addr = 0;
float lsb_per_g = 4096.0f;
unsigned long last_sample_us = 0;

// --- Accès I2C (sur le 2e bus) ------------------------------------------------
bool write_reg(uint8_t reg, uint8_t value) {
  I2C_2.beginTransmission(mpu_addr);
  I2C_2.write(reg);
  I2C_2.write(value);
  return I2C_2.endTransmission() == 0;
}

bool read_regs(uint8_t reg, uint8_t *buf, size_t len) {
  I2C_2.beginTransmission(mpu_addr);
  I2C_2.write(reg);
  if (I2C_2.endTransmission(false) != 0) return false;
  if (I2C_2.requestFrom(mpu_addr, (uint8_t)len) != len) return false;
  for (size_t i = 0; i < len; i++) buf[i] = I2C_2.read();
  return true;
}

bool device_present(uint8_t addr) {
  I2C_2.beginTransmission(addr);
  return I2C_2.endTransmission() == 0;
}

bool mpu_init() {
  if (device_present(0x68))      mpu_addr = 0x68;
  else if (device_present(0x69)) mpu_addr = 0x69;
  else {
    Serial.println("ERREUR : aucun MPU6050 en 0x68 ni 0x69 (verifier SDA->25, SCL->26, 3V3, GND)");
    return false;
  }
  uint8_t id = 0;
  if (!read_regs(REG_WHO_AM_I, &id, 1)) return false;

  write_reg(REG_PWR_MGMT_1, 0x80);  // réinitialisation
  delay(100);
  write_reg(REG_PWR_MGMT_1, 0x01);  // réveil
  delay(50);

  uint8_t range_bits;
  switch (ACC_RANGE_G) {
    case 2:  range_bits = 0x00; lsb_per_g = 16384.0f; break;
    case 4:  range_bits = 0x08; lsb_per_g = 8192.0f;  break;
    case 16: range_bits = 0x18; lsb_per_g = 2048.0f;  break;
    default: range_bits = 0x10; lsb_per_g = 4096.0f;  break;  // 8 g
  }
  write_reg(REG_ACCEL_CONFIG, range_bits);
  write_reg(REG_CONFIG, 0x04);                         // filtre ~21 Hz
  if (id != 0x68) write_reg(REG_ACCEL_CONFIG2, 0x04);  // MPU6500 / MPU9250
  delay(50);
  return true;
}

bool mpu_read_accel(float &ax, float &ay, float &az) {
  uint8_t b[6];
  if (!read_regs(REG_ACCEL_XOUT_H, b, 6)) return false;
  int16_t rx = (int16_t)((b[0] << 8) | b[1]);
  int16_t ry = (int16_t)((b[2] << 8) | b[3]);
  int16_t rz = (int16_t)((b[4] << 8) | b[5]);
  ax = rx / lsb_per_g * G_TO_MS2;
  ay = ry / lsb_per_g * G_TO_MS2;
  az = rz / lsb_per_g * G_TO_MS2;
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  I2C_2.begin(PIN_SDA, PIN_SCL, 400000);

  if (!mpu_init()) {
    while (1) delay(1000);  // corriger le câblage puis appuyer sur EN (reset)
  }
  last_sample_us = micros();
}

void loop() {
  if (micros() - last_sample_us < INTERVAL_US) return;
  last_sample_us += INTERVAL_US;

  float ax, ay, az;
  if (!mpu_read_accel(ax, ay, az)) return;  // lecture ratée : on saute la mesure

  // Une ligne = une mesure : accX,accY,accZ  (format du Data forwarder)
  Serial.print(ax, 3); Serial.print(',');
  Serial.print(ay, 3); Serial.print(',');
  Serial.println(az, 3);
}
