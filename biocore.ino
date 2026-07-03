// BioCore - Firmware ESP32
// Envia leituras via BLE e recebe comandos do servidor (notebook).
//
// Bibliotecas necessárias (Arduino IDE > Library Manager):
//   - ArduinoJson  (Benoit Blanchon)
//   - DHTesp       (beegee-tokyo)
//   - ESP32 BLE    (já inclusa no pacote esp32 do Arduino)

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <ArduinoJson.h>
#include <DHTesp.h>

// ─── Identificação BLE ────────────────────────────────────────────────────────
#define SERVICE_UUID       "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHAR_LEITURA_UUID  "beb5483e-36e1-4688-b7f5-ea07361b26a8"  // ESP32 → Notebook
#define CHAR_COMANDO_UUID  "beb5483e-36e1-4688-b7f5-ea07361b26a9"  // Notebook → ESP32

const char* DEVICE_ID = "esp32-biocore-01";

// ─── Pinos ────────────────────────────────────────────────────────────────────
const int LED_AZUL   = 2;   // LED embutido (aceso = cliente conectado)
const int PINO_BOMBA = 26;  // relé da bomba
const int PINO_SOLO  = 34;  // sensor de umidade do solo (ADC, input only)
const int PINO_LDR   = 35;  // sensor de luminosidade (ADC, input only)
const int PINO_DHT   = 27;  // DHT11 temperatura + umidade do ar

// ─── Limiares de umidade do solo (ADC bruto 0–4095) ──────────────────────────
const int SOLO_SECO  = 3200;  // acima disso → solo seco → liga bomba
const int SOLO_UMIDO = 1100;  // abaixo disso → solo úmido → desliga bomba

// ─── Intervalos ───────────────────────────────────────────────────────────────
const unsigned long INTERVALO_LEITURA  = 10000;  // envia leitura a cada 10s
const unsigned long BOMBA_TIMEOUT_MS   = 30000;  // segurança: desliga bomba após 30s sem comando
unsigned long ultimo_leitura = 0;

// ─── Estado ───────────────────────────────────────────────────────────────────
bool bomba_ligada      = false;
bool cliente_conectado = false;
bool controle_manual   = true;  // auto-irrigação desabilitada até receber {"auto":true}
unsigned long pulso_fim = 0;    // millis() quando o pulso termina (0 = sem pulso ativo)

BLECharacteristic* charLeitura;
DHTesp dht;


// ─── Callbacks de conexão BLE ─────────────────────────────────────────────────
class ServidorCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer* server) {
        cliente_conectado = true;
        digitalWrite(LED_AZUL, HIGH);
        Serial.println("[BLE] Cliente conectado.");
    }
    void onDisconnect(BLEServer* server) {
        cliente_conectado = false;
        digitalWrite(LED_AZUL, LOW);
        Serial.println("[BLE] Cliente desconectado. Aguardando reconexao...");
        server->startAdvertising();
    }
};


// ─── Callback de comando (Notebook → ESP32) ───────────────────────────────────
class ComandoCallbacks : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic* characteristic) {
        String valor = characteristic->getValue().c_str();
        Serial.printf("[Comando] Recebido: %s\n", valor.c_str());

        JsonDocument doc;
        if (deserializeJson(doc, valor) != DeserializationError::Ok) {
            Serial.println("[Comando] JSON invalido, ignorando.");
            return;
        }

        if (doc.containsKey("auto")) {
            controle_manual = !doc["auto"].as<bool>();
            Serial.printf("[Comando] Modo %s\n", controle_manual ? "MANUAL" : "AUTO");
        }
        if (doc.containsKey("pulso")) {
            int seg = doc["pulso"].as<int>();
            controle_manual = true;
            bomba_ligada = true;
            pulso_fim = millis() + (unsigned long)seg * 1000;
            digitalWrite(PINO_BOMBA, LOW);  // relé active-low
            Serial.printf("[Bomba] Pulso de %ds iniciado\n", seg);
        }
        if (doc.containsKey("bomba")) {
            controle_manual = true;
            bomba_ligada = doc["bomba"].as<bool>();
            // Ligar: define timeout de segurança — desliga sozinho se BLE cair
            // Desligar: cancela qualquer timer ativo
            pulso_fim = bomba_ligada ? millis() + BOMBA_TIMEOUT_MS : 0;
            digitalWrite(PINO_BOMBA, bomba_ligada ? LOW : HIGH);  // relé active-low
            Serial.printf("[Comando] Bomba %s\n", bomba_ligada ? "LIGADA (max 30s)" : "DESLIGADA");
        }

        if (doc.containsKey("reboot") && doc["reboot"].as<bool>()) {
            Serial.println("[Comando] Reiniciando ESP32...");
            delay(500);
            esp_restart();
        }
    }
};


// ──────────────────────────────────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    delay(500);

    pinMode(LED_AZUL,   OUTPUT);
    pinMode(PINO_BOMBA, OUTPUT);
    digitalWrite(LED_AZUL,   LOW);
    digitalWrite(PINO_BOMBA, HIGH);  // relé active-low: HIGH = desligado

    analogSetAttenuation(ADC_11db);  // faixa completa 0–3.3V nos pinos ADC
    pinMode(PINO_LDR, INPUT);
    dht.setup(PINO_DHT, DHTesp::DHT11);

    BLEDevice::init("BioCore");
    BLEServer* server = BLEDevice::createServer();
    server->setCallbacks(new ServidorCallbacks());

    BLEService* service = server->createService(SERVICE_UUID);

    charLeitura = service->createCharacteristic(
        CHAR_LEITURA_UUID,
        BLECharacteristic::PROPERTY_NOTIFY
    );
    charLeitura->addDescriptor(new BLE2902());

    BLECharacteristic* charComando = service->createCharacteristic(
        CHAR_COMANDO_UUID,
        BLECharacteristic::PROPERTY_WRITE
    );
    charComando->setCallbacks(new ComandoCallbacks());

    service->start();

    BLEAdvertising* advertising = BLEDevice::getAdvertising();
    advertising->addServiceUUID(SERVICE_UUID);
    advertising->setScanResponse(true);
    advertising->setMinPreferred(0x06);
    advertising->setMaxPreferred(0x12);
    BLEDevice::startAdvertising();

    Serial.println("========================================");
    Serial.println("BioCore ESP32 iniciando (modo BLE)...");
    Serial.println("Aguardando conexao do servidor...");
    Serial.println("[BLE] Visivel como 'BioCore'.");
    Serial.println("========================================");
}

void loop() {
    unsigned long agora = millis();

    // Desliga bomba ao fim do pulso
    if (pulso_fim > 0 && agora >= pulso_fim) {
        pulso_fim = 0;
        bomba_ligada = false;
        digitalWrite(PINO_BOMBA, HIGH);  // relé active-low
        Serial.println("[Bomba] Pulso concluido -> DESLIGADA");
    }

    if (agora - ultimo_leitura >= INTERVALO_LEITURA) {
        enviarLeitura();
        ultimo_leitura = agora;
    }
}


// ─── Leitura dos sensores ─────────────────────────────────────────────────────
int lerSolo() {
    return analogRead(PINO_SOLO);
}

float soloParaPercent(int bruto) {
    float pct = (float)(SOLO_SECO - bruto) / (SOLO_SECO - SOLO_UMIDO) * 100.0;
    return constrain(pct, 0.0, 100.0);
}

int lerLDR() {
    // Módulo com saída digital (DO): LOW = claro, HIGH = escuro (lógica invertida)
    return digitalRead(PINO_LDR);
}

float ldrParaPercent(int bruto) {
    // DO=LOW (0) → claro → 100% | DO=HIGH (1) → escuro → 0%
    return bruto == LOW ? 100.0 : 0.0;
}


// ─── Irrigação automática ─────────────────────────────────────────────────────
void atualizarBombaAutomatico(int solo_bruto) {
    if (controle_manual) return;  // modo manual — não sobrescrever o comando
    if (solo_bruto > SOLO_SECO && !bomba_ligada) {
        bomba_ligada = true;
        digitalWrite(PINO_BOMBA, LOW);   // relé active-low
        Serial.println("[Bomba] AUTO: solo seco → LIGADA");
    } else if (solo_bruto < SOLO_UMIDO && bomba_ligada) {
        bomba_ligada = false;
        digitalWrite(PINO_BOMBA, HIGH);  // relé active-low
        Serial.println("[Bomba] AUTO: solo umido → DESLIGADA");
    }
}


// ─── Monta JSON e envia via BLE ───────────────────────────────────────────────
void enviarLeitura() {
    int   solo_bruto  = lerSolo();
    float solo_pct    = soloParaPercent(solo_bruto);
    int   ldr_bruto   = lerLDR();
    float ldr_pct     = ldrParaPercent(ldr_bruto);

    TempAndHumidity th = dht.getTempAndHumidity();
    float temperatura  = dht.getStatus() == DHTesp::ERROR_NONE ? th.temperature : -1;
    float umidade_ar   = dht.getStatus() == DHTesp::ERROR_NONE ? th.humidity    : -1;

    atualizarBombaAutomatico(solo_bruto);

    Serial.printf("[Sensores] solo=%d (%.1f%%) ldr=%d (%.1f%%) temp=%.1f umidade=%.1f\n",
                  solo_bruto, solo_pct, ldr_bruto, ldr_pct, temperatura, umidade_ar);

    JsonDocument doc;
    doc["dispositivo_id"]       = DEVICE_ID;
    doc["umidade_solo_bruto"]   = solo_bruto;
    doc["umidade_solo_percent"] = solo_pct;
    doc["temperatura"]          = temperatura;
    doc["umidade_ar"]           = umidade_ar;
    doc["luminosidade_bruto"]   = ldr_bruto;
    doc["luminosidade_percent"] = ldr_pct;
    doc["bomba"]                = bomba_ligada;
    doc["modo_auto"]            = !controle_manual;

    String body;
    serializeJson(doc, body);

    if (cliente_conectado) {
        charLeitura->setValue(body.c_str());
        charLeitura->notify();
        Serial.printf("[Leitura] Enviada: %s\n", body.c_str());
    } else {
        Serial.println("[Leitura] Sem cliente BLE, aguardando...");
    }
}
