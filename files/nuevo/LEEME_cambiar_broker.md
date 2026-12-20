# Cambiar de broker (tuyo, el de tu amigo o uno público)

Regla: **ESP32, Node-RED, brazo_pc.py y dashboard usan el MISMO broker y el MISMO prefijo.**

| Pieza | Cómo se cambia |
|---|---|
| ESP32 | Monitor serie (115200): `ssid Mi Red` · `clave xxxx` · `broker 192.168.1.50:1883` · `prefijo equipo7/brazo` · `net` (ver) · `reiniciar`. Se guarda en la flash; no recompila. `olvidar` borra y vuelve a los valores de `lib/pswd/pswd.h` |
| brazo_pc.py | `python brazo_pc.py --broker 192.168.1.50 --prefijo equipo7/brazo --gestos` (o variables de entorno BROKER / PREFIJO) |
| Dashboard | Abre `dashboard.html` en cualquier PC; escribe broker WebSocket y prefijo y pulsa Conectar (se recuerda). También `dashboard.html?b=ws://192.168.1.50:9001&p=equipo7/brazo` |
| Node-RED | En el nodo de broker MQTT cambia host/puerto. Para pasar por el KNN, el nodo de salida de gestos debe publicar en `rob_arm/ai` (en vez de `rob_arm/control`). `paro` sigue por `rob_arm/control` |
| Interface3.3 (Pi) | `--broker <IP>` |

## Mosquitto propio
`mosquitto -c mosquitto.conf` (Windows: abre en el firewall los puertos 1883 y 9001). Dashboard: `ws://<IP-de-la-PC>:9001`.
Broker público (HiveMQ): TCP `broker.hivemq.com:1883`, WebSocket `wss://broker.hivemq.com:8884/mqtt`.

## Ojo
- En un broker público todos ven y pueden escribir: usa un prefijo único. Los topics `rob_arm/*` son globales (otro equipo podría mover tu brazo).
- Si abres el dashboard desde https solo funciona `wss://`.
- Borra tu clave de WiFi de `pswd.h`/`main.cpp` antes de compartir o entregar.
