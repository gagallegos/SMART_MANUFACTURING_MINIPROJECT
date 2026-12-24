
# Files

## Figuras3
Images of the analysis of the ML

## nuevo
Main file for the code of the ML

## Pi
Code for the interface and gesture recognition


# Changing brokers

Rule: **ESP32, Node-RED, brazo_pc.py, and the dashboard use the SAME broker and the SAME prefix.**

| Component | How to change it |
|---|---|
| ESP32 | Serial monitor (115200): `ssid My Network` · `password xxxx` · `broker 192.168.1.50:1883` · `prefix robotarm/brazo01` · `net` (view) · `restart`. It is saved in flash; no recompilation is needed. `forget` clears the settings and restores the values from `lib/pswd/pswd.h` |
| brazo_pc.py | `python brazo_pc.py --broker 192.168.1.50 --prefix team7/arm --gestures` (or the BROKER / PREFIX environment variables) |
| Dashboard | Open `dashboard.html` on any PC; enter the WebSocket broker and prefix, then click Connect (the values are remembered). Alternative: `dashboard.html?b=ws://192.168.1.50:9001&p=team7/arm` |
| Node-RED | Change the host and port in the MQTT broker node. To pass through the KNN, the gesture output node must publish to `rob_arm/ai` (instead of `rob_arm/control`). `stop` continues through `rob_arm/control` |
| Interface3.3 (Pi) | `--broker <IP>` |

## Your own Mosquitto broker
`mosquitto -c mosquitto.conf` (Windows: open ports 1883 and 9001 in the firewall). Dashboard: `ws://<PC-IP>:9001`.
Public broker (HiveMQ): TCP `broker.hivemq.com:1883`, WebSocket `wss://broker.hivemq.com:8884/mqtt`.

## Important
- On a public broker, everyone can see and write: use a unique prefix. The `rob_arm/*` topics are global (another team could move your arm).
- If you open the dashboard from HTTPS, only `wss://` works.
- Remove your Wi-Fi password from `pswd.h`/`main.cpp` before sharing or handing over the project.
