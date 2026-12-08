# Smart Home Automation: Two-Node ESP32 System

A two-node home automation system built on ESP32 and running at my home.
System architecture and hardware were designed by me; the firmware was
developed with AI assistance and tested on real hardware.

## Nodes

**Terrace Node** (`Terrace_Node_TCP/`)
- Solar and general water-tank level (ultrasonic sensors)
- Soil moisture sensing and garden irrigation valve
- 4 valves (solar tank, general tank, irrigation, hot water) and 2 lights

**Kitchen Node** (`Kitchen_Node_TCP/`)
- Sump and bore motor control with a maximum-run timer
- Kitchen lights, chimney and fan
- DHT22 temperature and humidity sensor
- Physical push buttons for local control

## Features
- Node-to-node link over TCP with mDNS discovery (no static IP needed)
- HMAC-SHA256 message authentication, heartbeat and auto-reconnect (`NetLink.h`)
- Phone control and notifications through ESP RainMaker
- Wi-Fi provisioning and OTA firmware updates
- Watchdog timer, FreeRTOS tasks, crash and boot tracking

## Hardware
2 x ESP32, relay boards, ultrasonic sensors, soil moisture sensor, DHT22,
solenoid valves, motors, push buttons.

## Setup
1. Open each node folder in Arduino IDE with the ESP32 board package installed.
2. Install the ESP RainMaker and DHT sensor libraries.
3. Replace `NET_SECRET` (must be identical on both nodes) and the provisioning
   `pop` with your own values. The files contain placeholders only.
4. Flash both nodes.

## Photos
_Add photos of the relay box, valves and the phone app here._
