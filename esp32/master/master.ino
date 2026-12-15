// =====================================================================
//  MASTER (ancien noeud diagnostic)
//
//  - Maitre I2C (SDA = GPIO 21, SCL = GPIO 22) relie a deux esclaves :
//      0x55 : esclave MAX30102 + TinyML pouls        (trame de 8 octets)
//      0x56 : esclave accelerometre + TinyML activite (trame de 5 octets)
//  - Publie en MQTT (broker du Raspberry) :
//      tinyml/activite   {"classe":"marche","confiance":0.94,"temps_ms":6,"anomalie":0.5}
//      tinyml/pouls      {"classe":"repos","confiance":0.99,"bpm":96,"spo2":98,"temps_ms":1}
//      tinyml/etat       {"activite":"ok","pouls":"attente"}                  (retenu)
//      principal/capteur {"bpm":96,"spo2":98,"temp":null,"valide":true}       (format partie 1)
//      principal/statut  {"code":0,"message":"...","rssi":-60,"heap":...,"uptime":...} (retenu)
//    Les deux topics "principal/..." gardent le format de la partie 1 :
//    l'onglet Node-RED de la partie 1 continue de marcher sans modification.
//  - Affiche le diagnostic des deux esclaves (et l'etat des deux modeles)
//    sur le Serial Monitor toutes les 2 s.
// =====================================================================

#include <WiFi.h>
#include <PubSubClient.h>
#include <Wire.h>

// ---------------- Reseau (memes valeurs que la partie 1) ----------------
const char *ssid        = "iot";
const char *password    = "MOT_DE_PASSE_WIFI";   // a recopier depuis noeud_principal.ino
const char *mqtt_server = "172.18.32.47";        // IP du Raspberry (broker)

const char *TOPIC_ACTIVITE = "tinyml/activite";
const char *TOPIC_POULS    = "tinyml/pouls";
const char *TOPIC_ETAT     = "tinyml/etat";
const char *TOPIC_CAPTEUR  = "principal/capteur";
const char *TOPIC_STATUT   = "principal/statut";

// ---------------- Esclaves I2C ----------------
#define PIN_SDA        21
#define PIN_SCL        22
#define ADDR_POULS     0x55
#define LEN_POULS      8
#define ADDR_ACTIVITE  0x56
#define LEN_ACTIVITE   5

#define PERIODE_ACTIVITE_MS  250    // l'esclave accelero produit un resultat toutes les 500 ms
#define PERIODE_POULS_MS     1000   // l'esclave pouls produit une mesure toutes les 4 s
#define PERIODE_AFFICHAGE_MS 2000

// ---------------- Table des codes erreur (identique aux autres noeuds) ----------------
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
#define ERR_UNKNOWN           10
#define ERR_MQTT_LOST         11

const char *getErrorMessage(uint8_t code) {
  switch (code) {
    case ERR_NONE:              return "Fonctionnement nominal : acquisition capteur en cours";
    case ERR_WIFI_LOST:         return "Impossible de se connecter au WiFi";
    case ERR_SENSOR_DISCONNECT: return "Probleme liaison capteur (capteur non connecte)";
    case ERR_SENSOR_READ:       return "Mesure invalide (doigt absent ou mal place)";
    case ERR_TEMP_LIMIT:        return "Temperature hors limites";
    case ERR_LOW_VOLTAGE:       return "Tension alimentation insuffisante";
    case ERR_SERIAL_LOST:       return "Perte communication serie";
    case ERR_LOW_MEMORY:        return "Memoire insuffisante";
    case ERR_I2C:               return "Erreur communication I2C";
    case ERR_WATCHDOG:          return "Watchdog declenche";
    case ERR_UNKNOWN:           return "Erreur systeme inconnue";
    case ERR_MQTT_LOST:         return "Broker MQTT injoignable";
    default:                    return "Code erreur non repertorie";
  }
}

// ---------------- Classes des deux modeles (meme ordre que dans les esclaves) ----------------
const char *CLASSES_ACTIVITE[] = {"repos", "marche", "effort_intense"};
const char *CLASSES_POULS[]    = {"repos", "effort_modere", "effort_intense"};

const char *nomClasse(const char **noms, uint8_t id) {
  return (id <= 2) ? noms[id] : nullptr;   // 255 = pas encore de resultat
}

// ---------------- Variables ----------------
WiFiClient espClient;
PubSubClient client(espClient);

// Esclave activite (0x56) : [compteur, classe, confiance %, temps ms, anomalie x10]
uint8_t trameAct[LEN_ACTIVITE] = {0, 255, 0, 0, 0};
bool actRepond = false;
bool actDejaLu = false;
uint8_t actCompteur = 0;
unsigned long actDernierNouveau = 0;

// Esclave pouls (0x55) : [code, compteur, classe, confiance %, BPM, SpO2, temps ms, anomalie x10]
uint8_t trameP[LEN_POULS] = {0, 0, 255, 0, 0, 0, 0, 0};
bool poulsRepond = false;
bool poulsDejaLu = false;
uint8_t poulsCompteur = 0;
unsigned long poulsDernierNouveau = 0;

uint8_t errorCode = ERR_NONE;
uint8_t lastPublishedCode = 255;
String  lastEtat = "";

unsigned long lastAct = 0, lastPouls = 0, lastAffichage = 0;
unsigned long lastStatus = 0, lastEtatPub = 0, lastMqttAttempt = 0;

// =====================================================================
//  Lecture I2C d'un esclave
// =====================================================================
bool lireEsclave(uint8_t adresse, uint8_t *buf, uint8_t len) {
  uint8_t n = Wire.requestFrom(adresse, len);
  if (n != len) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

// =====================================================================
//  Esclave activite (0x56)
// =====================================================================
void lireActivite(unsigned long now) {
  actRepond = lireEsclave(ADDR_ACTIVITE, trameAct, LEN_ACTIVITE);
  if (!actRepond) return;

  // Nouveau resultat seulement si le compteur a change
  if (actDejaLu && trameAct[0] == actCompteur) return;
  actDejaLu = true;
  actCompteur = trameAct[0];
  actDernierNouveau = now;

  const char *classe = nomClasse(CLASSES_ACTIVITE, trameAct[1]);
  if (classe == nullptr || !client.connected()) return;

  char json[128];
  snprintf(json, sizeof(json),
           "{\"classe\":\"%s\",\"confiance\":%.2f,\"temps_ms\":%u,\"anomalie\":%.1f}",
           classe, trameAct[2] / 100.0, trameAct[3], trameAct[4] / 10.0);
  client.publish(TOPIC_ACTIVITE, json);
}

// =====================================================================
//  Esclave pouls (0x55)
// =====================================================================
void lirePouls(unsigned long now) {
  poulsRepond = lireEsclave(ADDR_POULS, trameP, LEN_POULS);
  if (!poulsRepond) return;

  if (poulsDejaLu && trameP[1] == poulsCompteur) return;
  poulsDejaLu = true;
  poulsCompteur = trameP[1];
  poulsDernierNouveau = now;

  if (!client.connected()) return;

  uint8_t bpm  = trameP[4];
  uint8_t spo2 = trameP[5];
  bool valide = (bpm > 0 && spo2 > 0);

  // 1. Format de la partie 1 (onglet Node-RED existant) : -1 si pas de valeur
  char json[128];
  snprintf(json, sizeof(json),
           "{\"bpm\":%d,\"spo2\":%d,\"temp\":null,\"valide\":%s}",
           bpm > 0 ? bpm : -1, spo2 > 0 ? spo2 : -1, valide ? "true" : "false");
  client.publish(TOPIC_CAPTEUR, json);

  // 2. Resultat du modele pouls (seulement quand la fenetre de 15 valeurs est pleine)
  const char *classe = nomClasse(CLASSES_POULS, trameP[2]);
  if (classe != nullptr) {
    snprintf(json, sizeof(json),
             "{\"classe\":\"%s\",\"confiance\":%.2f,\"bpm\":%u,\"spo2\":%u,\"temps_ms\":%u}",
             classe, trameP[3] / 100.0, bpm, spo2, trameP[6]);
    client.publish(TOPIC_POULS, json);
  }
}

// =====================================================================
//  Etat des deux modeles (bonus : etat du modele remonte au diagnostic)
// =====================================================================
const char *etatActivite(unsigned long now) {
  if (!actRepond)                        return "absent";   // ne repond pas en I2C
  if (!actDejaLu || trameAct[1] > 2)     return "attente";  // pas encore de resultat
  if (now - actDernierNouveau > 3000)    return "fige";     // plus de nouveau resultat
  return "ok";
}

const char *etatPouls(unsigned long now) {
  if (!poulsRepond)                      return "absent";
  if (trameP[0] == ERR_SENSOR_READ)      return "doigt";    // mesure invalide
  if (trameP[2] > 2)                     return "attente";  // fenetre en cours de remplissage
  if (now - poulsDernierNouveau > 12000) return "fige";
  return "ok";
}

// =====================================================================
//  Statut (format partie 1) et etat TinyML
// =====================================================================
uint8_t calculerCode() {
  if (!poulsRepond)                   return ERR_I2C;
  if (WiFi.status() != WL_CONNECTED)  return ERR_WIFI_LOST;
  if (!client.connected())            return ERR_MQTT_LOST;
  return trameP[0];                   // code envoye par l'esclave MAX30102
}

void publierStatut() {
  if (!client.connected()) return;
  char json[200];
  snprintf(json, sizeof(json),
           "{\"code\":%u,\"message\":\"%s\",\"rssi\":%d,\"heap\":%u,\"uptime\":%lu}",
           errorCode, getErrorMessage(errorCode), WiFi.RSSI(),
           ESP.getFreeHeap(), millis() / 1000);
  client.publish(TOPIC_STATUT, json, true);   // retenu
  lastPublishedCode = errorCode;
}

void publierEtat(unsigned long now) {
  if (!client.connected()) return;
  char json[80];
  snprintf(json, sizeof(json), "{\"activite\":\"%s\",\"pouls\":\"%s\"}",
           etatActivite(now), etatPouls(now));
  if (lastEtat != json || now - lastEtatPub >= 10000) {
    client.publish(TOPIC_ETAT, json, true);   // retenu
    lastEtat = json;
    lastEtatPub = now;
  }
}

// =====================================================================
//  Affichage du diagnostic sur le Serial Monitor
// =====================================================================
void afficherDiagnostic(unsigned long now) {
  Serial.println("============== DIAGNOSTIC (Master) ==============");
  Serial.printf("Reseau  : WiFi %s", WiFi.status() == WL_CONNECTED ? "OK" : "KO");
  if (WiFi.status() == WL_CONNECTED) Serial.printf(" (%d dBm)", WiFi.RSSI());
  Serial.printf(" | MQTT %s\n", client.connected() ? "OK" : "KO");

  Serial.println("--- Esclave pouls (0x55) ---");
  if (!poulsRepond) {
    Serial.println("Etat    : AUCUNE REPONSE (liaison I2C, alimentation ou plantage)");
  } else {
    Serial.printf("Etat    : [%u] %s\n", trameP[0], getErrorMessage(trameP[0]));
    if (trameP[4] > 0) Serial.printf("Mesure  : %u BPM | SpO2 %u %%\n", trameP[4], trameP[5]);
    else               Serial.println("Mesure  : aucune mesure valide");
    const char *c = nomClasse(CLASSES_POULS, trameP[2]);
    if (c) Serial.printf("Modele  : %s (%u %%) en %u ms\n", c, trameP[3], trameP[6]);
    else   Serial.println("Modele  : fenetre de 15 valeurs en cours de remplissage");
  }
  Serial.printf("Statut modele pouls    : %s\n", etatPouls(now));

  Serial.println("--- Esclave activite (0x56) ---");
  if (!actRepond) {
    Serial.println("Etat    : AUCUNE REPONSE (liaison I2C, alimentation ou plantage)");
  } else {
    const char *c = nomClasse(CLASSES_ACTIVITE, trameAct[1]);
    if (c) Serial.printf("Modele  : %s (%u %%) en %u ms | anomalie %.1f\n",
                         c, trameAct[2], trameAct[3], trameAct[4] / 10.0);
    else   Serial.println("Modele  : pas encore de resultat");
  }
  Serial.printf("Statut modele activite : %s\n", etatActivite(now));
  Serial.println("=================================================\n");
}

// =====================================================================
//  MQTT
// =====================================================================
void handleMqtt(unsigned long now) {
  if (WiFi.status() != WL_CONNECTED) return;

  if (!client.connected()) {
    if (now - lastMqttAttempt < 5000) return;
    lastMqttAttempt = now;

    // Last Will : le broker publie "hors ligne" si le Master disparait
    if (client.connect("ESP32_Master", TOPIC_STATUT, 0, true,
                       "{\"code\":-1,\"message\":\"Master hors ligne\"}")) {
      Serial.println("MQTT connecte");
      lastPublishedCode = 255;   // force la republication du statut
      lastEtat = "";             // et de l'etat TinyML
    } else {
      Serial.printf("Connexion MQTT impossible, code %d\n", client.state());
      return;
    }
  }
  client.loop();
}

// =====================================================================
//  SETUP / LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  Wire.begin(PIN_SDA, PIN_SCL, 100000);   // maitre, 100 kHz

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, password);
  client.setServer(mqtt_server, 1883);
  lastMqttAttempt = millis() - 5000UL;

  Serial.println("Master initialise : esclaves 0x55 (pouls) et 0x56 (activite)");
}

void loop() {
  const unsigned long now = millis();

  handleMqtt(now);

  if (now - lastAct >= PERIODE_ACTIVITE_MS) {
    lastAct = now;
    lireActivite(now);
  }

  if (now - lastPouls >= PERIODE_POULS_MS) {
    lastPouls = now;
    lirePouls(now);
  }

  uint8_t nouveauCode = calculerCode();
  if (nouveauCode != errorCode) {
    errorCode = nouveauCode;
    Serial.printf("Nouvel etat : [%u] %s\n", errorCode, getErrorMessage(errorCode));
  }
  if (errorCode != lastPublishedCode || now - lastStatus >= 30000) {
    lastStatus = now;
    publierStatut();
  }

  publierEtat(now);

  if (now - lastAffichage >= PERIODE_AFFICHAGE_MS) {
    lastAffichage = now;
    afficherDiagnostic(now);
  }
}
