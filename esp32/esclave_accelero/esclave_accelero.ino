// ============================================================================
// ESCLAVE ACCELEROMETRE : MPU6050 + TinyML (Edge Impulse) + esclave I2C 0x56
//
// - MPU6050 sur le bus I2C local (TwoWire(1)) : SDA = GPIO 25, SCL = GPIO 26
// - Liaison avec le Master : bus principal (Wire) en ESCLAVE, SDA = GPIO 21,
//   SCL = GPIO 22, adresse 0x56
// - Lit l'accelerometre a 62,5 Hz, garde les 2 dernieres secondes (125 x 3),
//   lance l'inference toutes les 500 ms
// - Serial Monitor (115200) : classe, confiance, temps d'inference (ms)
//
// Trame lue par le Master (5 octets) :
//   [0] compteur (augmente a chaque nouveau resultat)
//   [1] classe : 0 = repos, 1 = marche, 2 = effort_intense, 255 = pas pret
//   [2] confiance en % (0 a 100)
//   [3] temps d'inference en ms (DSP + classifieur, plafonne a 255)
//   [4] score d'anomalie x 10 (plafonne a 255)
// ============================================================================

#include <Wire.h>
#include <Rehab_Cardio_inferencing.h>

// --- Reglages -----------------------------------------------------------------
#define PIN_SDA_MPU      25
#define PIN_SCL_MPU      26
#define PIN_SDA_MASTER   21
#define PIN_SCL_MASTER   22
#define SLAVE_ADDR       0x56
#define ACC_RANGE_G      8        // meme plage que pour la collecte
#define FREQUENCE_HZ     62.5f
#define INFERENCE_TOUS_LES_MS 500

TwoWire I2C_2 = TwoWire(1);       // bus du MPU6050

// --- Registres MPU6050 --------------------------------------------------------
#define REG_CONFIG         0x1A
#define REG_ACCEL_CONFIG   0x1C
#define REG_ACCEL_CONFIG2  0x1D
#define REG_ACCEL_XOUT_H   0x3B
#define REG_PWR_MGMT_1     0x6B
#define REG_WHO_AM_I       0x75

const float G_TO_MS2 = 9.80665f;
const unsigned long INTERVAL_US = (unsigned long)(1000000.0f / FREQUENCE_HZ);  // 16000 us
const int N_VALEURS = EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;                      // 125 x 3 = 375
const int ECHANTILLONS_PAR_INFERENCE = (int)(FREQUENCE_HZ * INFERENCE_TOUS_LES_MS / 1000.0f);

uint8_t mpu_addr = 0;
float lsb_per_g = 4096.0f;
unsigned long last_us = 0;
int erreurs_lecture = 0;

static float tampon[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];
int remplis = 0;
int depuis_derniere_inference = 0;

volatile uint8_t trame[5] = {0, 255, 0, 0, 0};
uint8_t compteur = 0;

// --- Acces I2C du MPU6050 -----------------------------------------------------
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

  write_reg(REG_PWR_MGMT_1, 0x80);  // reinitialisation
  delay(100);
  write_reg(REG_PWR_MGMT_1, 0x01);  // reveil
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

// --- Reponse au Master (le Master lit les 5 octets de "trame") -----------------
void surDemandeDuMaster() {
  uint8_t copie[5];
  for (int i = 0; i < 5; i++) copie[i] = trame[i];
  Wire.write(copie, 5);
}

// --- Tampon glissant : on garde les 2 dernieres secondes -----------------------
void ajouter_mesure(float ax, float ay, float az) {
  memmove(tampon, tampon + 3, (N_VALEURS - 3) * sizeof(float));
  tampon[N_VALEURS - 3] = ax;
  tampon[N_VALEURS - 2] = ay;
  tampon[N_VALEURS - 1] = az;
  if (remplis < N_VALEURS) remplis += 3;
}

uint8_t id_classe(const char *label) {
  if (strcmp(label, "repos") == 0) return 0;
  if (strcmp(label, "marche") == 0) return 1;
  if (strcmp(label, "effort_intense") == 0) return 2;
  return 255;
}

void lancer_inference() {
  signal_t signal;
  int err = numpy::signal_from_buffer(tampon, N_VALEURS, &signal);
  if (err != 0) {
    Serial.printf("ERREUR signal_from_buffer : %d\n", err);
    return;
  }

  ei_impulse_result_t result = {0};
  EI_IMPULSE_ERROR r = run_classifier(&signal, &result, false);
  if (r != EI_IMPULSE_OK) {
    Serial.printf("ERREUR run_classifier : %d\n", (int)r);
    return;
  }

  // classe la plus probable
  int meilleur = 0;
  for (size_t i = 1; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
    if (result.classification[i].value > result.classification[meilleur].value) meilleur = i;
  }
  const char *label = result.classification[meilleur].label;
  float confiance = result.classification[meilleur].value;
  int temps_ms = result.timing.dsp + result.timing.classification;

  float anomalie = 0;
#if EI_CLASSIFIER_HAS_ANOMALY
  anomalie = result.anomaly;
#endif

  Serial.printf("classe=%s  confiance=%.2f  temps=%d ms (DSP %d + classif %d)  anomalie=%.2f\n",
                label, confiance, temps_ms, (int)result.timing.dsp,
                (int)result.timing.classification, anomalie);

  // mise a jour de la trame (le compteur est ecrit en dernier)
  trame[1] = id_classe(label);
  trame[2] = (uint8_t)constrain((int)(confiance * 100.0f + 0.5f), 0, 100);
  trame[3] = (uint8_t)constrain(temps_ms, 0, 255);
  trame[4] = (uint8_t)constrain((int)(anomalie * 10.0f), 0, 255);
  compteur++;
  trame[0] = compteur;
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("Esclave accelerometre : demarrage");
  Serial.printf("Modele : %d valeurs par fenetre, %.1f Hz, %d classes\n",
                N_VALEURS, (float)EI_CLASSIFIER_FREQUENCY, (int)EI_CLASSIFIER_LABEL_COUNT);
  if (N_VALEURS != 375) {
    Serial.println("ATTENTION : le modele n'attend pas 375 valeurs (125 x 3). Verifier l'impulse.");
  }

  I2C_2.begin(PIN_SDA_MPU, PIN_SCL_MPU, 400000);
  while (!mpu_init()) {
    delay(1000);  // corriger le cablage : on reessaie tout seul
  }

  // Liaison avec le Master : cette carte est ESCLAVE sur GPIO 21/22
  Wire.onRequest(surDemandeDuMaster);
  Wire.begin(0x56, 21, 22, 100000);

  last_us = micros();
  Serial.println("Pret. Les premiers resultats arrivent apres 2 secondes.");
}

void loop() {
  if (micros() - last_us < INTERVAL_US) return;
  last_us += INTERVAL_US;

  float ax, ay, az;
  if (!mpu_read_accel(ax, ay, az)) {
    erreurs_lecture++;
    if (erreurs_lecture >= 50) {       // fils lache ? on reessaie d'initialiser
      Serial.println("Lectures ratees : reinitialisation du MPU6050");
      mpu_init();
      erreurs_lecture = 0;
    }
    return;
  }
  erreurs_lecture = 0;

  ajouter_mesure(ax, ay, az);
  depuis_derniere_inference++;

  if (remplis >= N_VALEURS && depuis_derniere_inference >= ECHANTILLONS_PAR_INFERENCE) {
    depuis_derniere_inference = 0;
    lancer_inference();
  }
}
