// ============================================================================
// ESCLAVE MAX30102 : capteur DFRobot SEN0518 + TinyML pouls + esclave I2C 0x55
//
// - Capteur sur le bus local TwoWire(1) : SDA = GPIO 25, SCL = GPIO 26 (0x57)
// - Liaison avec le Master : Wire en ESCLAVE, SDA = GPIO 21, SCL = GPIO 22, 0x55
// - Une mesure (BPM, SpO2, temperature) toutes les 4 s
// - Le modele du pouls travaille sur une fenetre glissante de BPM
//   (fenetre de l'impulse Edge Impulse : 60 s a 0,25 Hz = 15 valeurs)
//
// Trame lue par le Master (8 octets). L'octet 0 est le code erreur, comme avant :
// un ancien Master qui lit 1 seul octet continue de fonctionner.
//   [0] code erreur (0 = aucune)
//   [1] compteur (augmente a chaque nouvelle mesure)
//   [2] classe pouls : 0 = repos, 1 = effort_modere, 2 = effort_intense,
//                      255 = pas de resultat (fenetre pas encore pleine ou mesure invalide)
//   [3] confiance en % (0 a 100)
//   [4] BPM  (0 si mesure invalide)
//   [5] SpO2 (0 si la SpO2 n'est pas disponible)
//   [6] temps d'inference en ms
//   [7] score d'anomalie x 10 (plafonne a 255)
// ============================================================================

#include "DFRobot_BloodOxygen_S.h"
#include "Wire.h"
#include <Rehab_Pouls_inferencing.h>

#define I2C_ADDRESS   0x57     // adresse du capteur
#define I2C_DEV_ADDR  0x55     // adresse de cet esclave pour le Master
#define PIN_SDA_MASTER 21
#define PIN_SCL_MASTER 22
#define PERIODE_MESURE_MS 4000

TwoWire I2C_2 = TwoWire(1);
DFRobot_BloodOxygen_S_I2C MAX30102(&I2C_2, I2C_ADDRESS);

// --- Codes erreur (inchanges) --------------------------------------------------
#define ERR_NONE              0
#define ERR_WIFI_LOST         1
#define ERR_SENSOR_DISCONNECT 2
#define ERR_SENSOR_READ       3
#define ERR_TEMP_LIMIT        4
#define ERR_LOW_VOLTAGE       5
#define ERR_SERIAL_LOST       6
#define ERR_LOW_MEMORY        7
#define ERR_I2C               8
#define ERR_WATCHDOG          9
#define ERR_UNKNOWN          10

uint8_t errorCode = ERR_NONE;

// --- Fenetre glissante de BPM ----------------------------------------------------
const int N_VALEURS = EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;   // 15 si 60 s a 0,25 Hz
static float tampon[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];
int remplis = 0;
int mesures_invalides = 0;

volatile uint8_t trame[8] = {0, 0, 255, 0, 0, 0, 0, 0};
uint8_t compteur = 0;

// --- I2C : reception d'une commande du Master -------------------------------------
void onReceive(int len) {
  while (Wire.available()) {
    Wire.read();   // les commandes ne sont pas utilisees pour l'instant
  }
}

// --- I2C : le Master lit la trame --------------------------------------------------
void onRequest() {
  uint8_t copie[8];
  for (int i = 0; i < 8; i++) copie[i] = trame[i];
  Wire.write(copie, 8);
}

// --- Aide ------------------------------------------------------------------------------
uint8_t id_classe(const char *label) {
  if (strcmp(label, "repos") == 0) return 0;
  if (strcmp(label, "effort_modere") == 0) return 1;
  if (strcmp(label, "effort_intense") == 0) return 2;
  return 255;
}

void ajouter_bpm(float bpm) {
  memmove(tampon, tampon + 1, (N_VALEURS - 1) * sizeof(float));
  tampon[N_VALEURS - 1] = bpm;
  if (remplis < N_VALEURS) remplis++;
}

// Lance le modele ; renvoie false si pas de resultat
bool lancer_inference(uint8_t &classe, uint8_t &confiance_pct, uint8_t &temps_ms, uint8_t &anomalie_x10) {
  signal_t signal;
  if (numpy::signal_from_buffer(tampon, N_VALEURS, &signal) != 0) {
    Serial.println("ERREUR signal_from_buffer");
    return false;
  }
  ei_impulse_result_t result = {0};
  EI_IMPULSE_ERROR r = run_classifier(&signal, &result, false);
  if (r != EI_IMPULSE_OK) {
    Serial.printf("ERREUR run_classifier : %d\n", (int)r);
    return false;
  }

  int meilleur = 0;
  for (size_t i = 1; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
    if (result.classification[i].value > result.classification[meilleur].value) meilleur = i;
  }
  const char *label = result.classification[meilleur].label;
  float confiance = result.classification[meilleur].value;
  int temps = result.timing.dsp + result.timing.classification;

  float anomalie = 0;
#if EI_CLASSIFIER_HAS_ANOMALY
  anomalie = result.anomaly;
#endif

  Serial.printf("  >> classe=%s  confiance=%.2f  temps=%d ms (DSP %d + classif %d)  anomalie=%.2f\n",
                label, confiance, temps, (int)result.timing.dsp,
                (int)result.timing.classification, anomalie);

  classe = id_classe(label);
  confiance_pct = (uint8_t)constrain((int)(confiance * 100.0f + 0.5f), 0, 100);
  temps_ms = (uint8_t)constrain(temps, 0, 255);
  anomalie_x10 = (uint8_t)constrain((int)(anomalie * 10.0f), 0, 255);
  return true;
}

// --- Initialisation ---------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("Esclave MAX30102 : demarrage");
  Serial.printf("Modele : %d valeurs par fenetre, %.2f Hz, %d classes\n",
                N_VALEURS, (float)EI_CLASSIFIER_FREQUENCY, (int)EI_CLASSIFIER_LABEL_COUNT);

  // 1. Initialise le bus avec les bons pins
  I2C_2.begin(25, 26, 100000);

  // 2. Contourne le begin() de la lib qui casse les pins
  //    On fait juste un test de présence
  I2C_2.beginTransmission(I2C_ADDRESS);
  if (I2C_2.endTransmission() != 0) {
    Serial.println("Capteur non detecte sur GPIO 25/26 !");
    while (1) {
      Serial.println("init fail!");
      delay(1000);
    }
  }
  Serial.println("init success!");
  Serial.println("start measuring...");
  MAX30102.sensorStartCollect();

  // 3. Bus esclave pour le Master (inchangé)
  Wire.onReceive(onReceive);
  Wire.onRequest(onRequest);
  Wire.begin(0x55, 21, 22, 100000);

  Serial.println("ESP32 Slave initialise (0x55)");
  Serial.printf("Premier resultat du modele dans %d s (fenetre a remplir)\n",
                N_VALEURS * PERIODE_MESURE_MS / 1000);
}

// --- Boucle principale ----------------------------------------------------------------------
void loop() {
  static unsigned long derniere_mesure = 0;
  if (millis() - derniere_mesure < PERIODE_MESURE_MS) return;
  derniere_mesure = millis();

  MAX30102.getHeartbeatSPO2();
  int bpm = MAX30102._sHeartbeatSPO2.Heartbeat;
  int spo2 = MAX30102._sHeartbeatSPO2.SPO2;
  float temperature = MAX30102.getTemperature_C();

  // Seul le BPM sert au modele : la SpO2 vaut parfois -1 alors que le BPM est bon
  bool valide = (bpm > 0);

  Serial.printf("SpO2 = %d %%  |  BPM = %d  |  Temperature = %.1f C  |  %s\n",
                spo2, bpm, temperature, valide ? "valide" : "INVALIDE (doigt bien pose ?)");

  uint8_t classe = 255, confiance = 0, temps = 0, anomalie = 0;

  if (valide) {
    mesures_invalides = 0;
    errorCode = ERR_NONE;
    ajouter_bpm((float)bpm);
    if (remplis >= N_VALEURS) {
      if (!lancer_inference(classe, confiance, temps, anomalie)) classe = 255;
    } else {
      Serial.printf("  fenetre : %d / %d valeurs\n", remplis, N_VALEURS);
    }
  } else {
    errorCode = ERR_SENSOR_READ;
    mesures_invalides++;
    if (mesures_invalides >= 3) {      // doigt retire : l'historique n'est plus fiable
      remplis = 0;
      run_classifier_init();           // remet aussi a zero l'etat interne du modele
    }
  }

  // mise a jour de la trame (compteur ecrit en dernier)
  trame[0] = errorCode;
  trame[2] = classe;
  trame[3] = confiance;
  trame[4] = valide ? (uint8_t)constrain(bpm, 0, 255) : 0;
  trame[5] = (spo2 > 0) ? (uint8_t)constrain(spo2, 0, 100) : 0;
  trame[6] = temps;
  trame[7] = anomalie;
  compteur++;
  trame[1] = compteur;
}
