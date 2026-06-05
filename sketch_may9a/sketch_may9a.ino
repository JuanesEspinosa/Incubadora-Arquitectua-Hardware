// ============================================================
//  ESP32-S3 — BLE UART + Puente hacia Arduino Mega
//
//  Mensajes que recibe del Arduino (Serial2) y reenvía por BLE:
//    D:t1,h1,t2,h2,tp,hp        — temperatura y humedad (cada 2s)
//    E:corriente_A,potencia_W,estado  — electrico + estado bombillo (cada 5s)
//
//  Comandos que recibe del celular (BLE) y reenvía al Arduino:
//    "1" → LED ON   "0" → LED OFF
// ============================================================

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

#define SERVICE_UUID           "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_RX "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

#define RXD2 16
#define TXD2 17

BLEServer* pServer = nullptr;
BLECharacteristic* pTxCharacteristic = nullptr;
bool deviceConnected = false;

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) {
    deviceConnected = true;
    Serial.println("[BLE] Celular conectado");
  }
  void onDisconnect(BLEServer* pServer) {
    deviceConnected = false;
    Serial.println("[BLE] Desconectado — reanudando advertising");
    delay(500);
    BLEDevice::startAdvertising();
  }
};

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pCharacteristic) {
    String value = pCharacteristic->getValue();
    value.trim();
    if (value.length() == 0) return;
    Serial.print("[Celular→Arduino] ");
    Serial.println(value);
    Serial2.println(value);
  }
};

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("[ESP32] Arrancando...");

  Serial2.begin(115200, SERIAL_8N1, RXD2, TXD2);

  BLEDevice::init("Incubadora");

  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  BLEService* pService = pServer->createService(SERVICE_UUID);

  pTxCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID_TX,
    BLECharacteristic::PROPERTY_NOTIFY
  );
  pTxCharacteristic->addDescriptor(new BLE2902());

  BLECharacteristic* pRxCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID_RX,
    BLECharacteristic::PROPERTY_WRITE
  );
  pRxCharacteristic->setCallbacks(new RxCallbacks());

  pService->start();

  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);
  pAdvertising->setMaxPreferred(0x12);
  BLEDevice::startAdvertising();

  Serial.println("[ESP32] BLE listo. Buscame como: Incubadora");
}

// ─── Parseo y reenvio de mensajes del Arduino ────────────────
void procesarMensaje(const String& msg) {
  if (msg.startsWith("D:")) {
    Serial.print("[DHT]  "); Serial.println(msg.substring(2));
  } else if (msg.startsWith("E:")) {
    Serial.print("[ELEC] "); Serial.println(msg.substring(2));
  } else {
    Serial.print("[Arduino] "); Serial.println(msg);
  }

  if (deviceConnected) {
    pTxCharacteristic->setValue(msg.c_str());
    pTxCharacteristic->notify();
  }
}

void loop() {
  if (Serial2.available()) {
    String msg = Serial2.readStringUntil('\n');
    msg.trim();
    if (msg.length() > 0) {
      procesarMensaje(msg);
    }
  }
}
