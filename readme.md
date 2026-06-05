# Incubadora — Control inteligente de incubadora

Proyecto universitario para la materia **Arquitectura de Hardware**. Sistema embebido de monitoreo y control de una incubadora, compuesto por un Arduino Mega que lee sensores y controla actuadores, y una Raspberry Pi que sirve una interfaz web en tiempo real.

---

## Que hace

- Mide temperatura y humedad en dos puntos del interior (sensores DHT22)
- Controla la intensidad del bombillo de calor mediante un dimmer TRIAC BTA312 (regulación por ángulo de disparo, sin parpadeo)
- Detecta el estado del bombillo (ON / OFF / QUEMADO) por corriente con sensor ACS712
- Controla la velocidad de un ventilador PWM (4 pines, ~31 kHz)
- Opera un segundo ventilador constante (3 pines, 12V directo)
- Lee los tacómetros de ambos ventiladores y publica las RPM
- Muestra temperatura y humedad en pantalla OLED 0.96" (I2C)
- Expone todo lo anterior en una web app accesible desde la red local

---

## Arquitectura

```
[ Arduino Mega 2560 Pro Mini ]
        │
        │  USB Serial (115200 baud)
        │  Protocolo:
        │    D:t1,h1,t2,h2,tp,hp   → lecturas cada 2s
        │    E:corriente,potencia,estado → cada 5s
        │    F:rpm1,rpm2            → tacómetros
        │    Comandos: "1"/"0" (bombillo), "DIM:XX", "FAN:XX"
        │
[ Raspberry Pi ]
        │
        │  Flask + pyserial
        │
[ Navegador ]  ←  interfaz web con sliders, botones y datos en tiempo real
```

---

## Hardware

| Componente | Pin Arduino |
|---|---|
| DHT22 #1 | D5 |
| DHT22 #2 | D7 |
| OLED 0.96" I2C | SDA=D20, SCL=D21 (I2C addr 0x3C) |
| TRIAC BTA312 gate | D11 |
| Zero-crossing sync | D2 (INT0) |
| ACS712 5A | A2 |
| Fan 1 PWM (4 pines) | D9 (Timer2 ~31kHz) |
| Fan 1 tacómetro | D3 (INT1) |
| Fan 2 tacómetro | D18 (INT5) |

Fan 1 y Fan 2 se alimentan de una fuente externa 12V DC.

---

## Software

### Arduino (`sketch_mega/sketch_mega.ino`)
Escrito en Arduino C++. Requiere estas librerías instaladas en el IDE:
- DHT sensor library (Adafruit)
- Adafruit Unified Sensor
- Adafruit SSD1306
- Adafruit GFX Library

### Web app (`web/`)
Python 3 con Flask y pyserial.

```bash
cd web
pip install -r requirements.txt
./run.sh
```

La app queda disponible en `http://<IP-raspberry>:5000`.

> Cerrar el Serial Monitor del IDE antes de correr la web: ambos compiten por `/dev/ttyUSB0`.

---

## Estructura del repositorio

```
.
├── sketch_mega/
│   └── sketch_mega.ino      # Firmware Arduino Mega
├── web/
│   ├── app.py               # Servidor Flask
│   ├── run.sh               # Script de arranque
│   ├── requirements.txt     # Dependencias Python
│   └── templates/
│       └── index.html       # Interfaz web
└── readme.md
```
