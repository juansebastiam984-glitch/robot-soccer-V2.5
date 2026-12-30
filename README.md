# Robot de fútbol RC V2.5 (ESP32 + DualShock 4 o celular)

Robot de fútbol radiocontrolado de 15x15 cm (categoría RoboFut). Se maneja con un mando **DualShock 4** o con el
**celular**, y usa un **giroscopio MPU6050** para ir recto aunque los dos motores no sean iguales.

> **EN PRUEBAS.**
> - **Comprobado:** compila, arranca en la placa y calibra el giroscopio. La memoria de rumbo, solo en simulación.
> - **Falta probar en el robot:** el mando, los motores, el rumbo en el suelo y el modo celular.

Versiones anteriores: [V1](https://github.com/juansebastiam984-glitch/robot-soccer-V1) y
[V2](https://github.com/juansebastiam984-glitch/robot-soccer-V2).

## Conexiones

Cada fila es un cable. Los pines **no son los del V2**. Los lados son vistos **desde atrás** del robot.

### Driver de motores TB6612FNG

| Pin del driver | Pin del ESP32 | Para qué sirve |
|---|---|---|
| STBY | GPIO 13 | Encender el driver |
| AIN1 | GPIO 26 | Sentido de la rueda **derecha** |
| AIN2 | GPIO 25 | Sentido de la rueda **derecha** |
| PWMA | GPIO 27 | Velocidad de la rueda **derecha** |
| BIN1 | GPIO 33 | Sentido de la rueda **izquierda** |
| BIN2 | GPIO 32 | Sentido de la rueda **izquierda** |
| PWMB | GPIO 14 | Velocidad de la rueda **izquierda** |

Alimentación y motores:

| Pin del driver | Va a | Para qué sirve |
|---|---|---|
| VM | Positivo (+) de las pilas, después del fusible y el interruptor | Corriente de los motores |
| VCC | 3V3 del ESP32 | Alimentar la lógica del driver |
| GND | GND común: ESP32 y negativo (-) de las pilas | |
| AO1 y AO2 | Los dos cables del motor **derecho** | |
| BO1 y BO2 | Los dos cables del motor **izquierdo** | |

El motor A es el derecho y el motor B el izquierdo.

### Giroscopio MPU6050

| Pin del MPU6050 | Pin del ESP32 |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO 21 |
| SCL | GPIO 22 |

### Botón, buzzer y LED

| Pieza | Pin del ESP32 | Nota |
|---|---|---|
| Botón de modo | GPIO 19 | La otra pata va a GND |
| Buzzer pasivo (señal) | GPIO 18 | |
| LED azul | GPIO 2 | Ya viene en la placa: no lleva cable |

### Alimentación

El reductor de voltaje **LM2596** baja el voltaje de las pilas para alimentar el ESP32:

**Pilas → LM2596 → VIN del ESP32**

El positivo (+) de las pilas pasa primero por un **fusible** y el interruptor. Después se separa en dos cables:

```
Pilas (+) ── FUSIBLE ── INTERRUPTOR ──┬── IN+ del LM2596
                                      └── VM del driver
```

- Pon el fusible lo más cerca posible del positivo de las pilas: el cable que va antes queda sin protección.
- Valor inicial: **5 A** (estimado, sin medir en el robot).

| Pin del LM2596 | Va a |
|---|---|
| IN+ | Positivo (+) de las pilas, después del fusible y el interruptor |
| IN- | Negativo (-) de las pilas |
| OUT+ | VIN del ESP32 |
| OUT- | GND del ESP32 |

- **Antes de conectar el ESP32**, mide la salida del LM2596 con un multímetro y ajústala a **5 V** con su tornillo.
- **Nunca conectes a la vez el USB y las pilas.** El interruptor de las pilas debe estar apagado al usar el USB.

La placa es un ESP32 clásico (ESP32-D0WD-V3, USB CP2102).

## Dos modos

Mantén el botón **4 segundos** con el robot parado: cambia de modo y se reinicia. El modo queda guardado.

| Modo | LED azul | Quién puede manejar |
|---|---|---|
| Mando PS4 | Parpadea lento | Solo el mando con la MAC de `config_robot.h` |
| Celular | Fijo | Quien mande el código de `secreto.h` |

Al encender, deja el robot **quieto y plano 2 s** para calibrar el giroscopio: 1 pitido corto = bien, 2 = falló.
Un pitido largo = mando conectado o código correcto. Pitidos de 1 s repetidos = buscando el mando.

### Mando PS4

| Botón | Acción |
|---|---|
| R2 / L2 | Adelante / atrás (proporcional) |
| Stick izquierdo (X) | Girar |
| X | Pito |
| L1 | Apagar / encender la corrección de rumbo (pitido corto = encendida, largo = apagada) |
| OPTIONS | Recalibrar el giroscopio (robot plano y quieto) |

Si pasan 200 ms sin datos del mando, los motores se paran.

### Celular

Con la app **BLE Controller**, conecta a `RobotV25` y manda tu código antes de 20 s. Después acepta estos textos:

| Texto | Acción |
|---|---|
| `UP` `DOWN` `LEFT` `RIGHT` | Moverse |
| `C` | Parar |
| `HORN` | Pito |
| `Speed_0` a `Speed_100` | Velocidad |

El código viaja sin cifrar: evita que otros manejen el robot por accidente, pero no es una protección fuerte.
Si el celular se queda sin señal, el robot sigue con la última orden hasta que se pierde la conexión Bluetooth.

## Corrección de rumbo

- Al ir recto, un **control PID** (KP 2.0, KI 1.0, KD 0.15) ajusta las ruedas para mantener el rumbo.
  Al tocar el stick manejas tú; al soltarlo se fija el rumbo nuevo.
- Lo aprendido se guarda en la flash con el robot parado, y al encender arranca ya compensado.
- La memoria cambia **como máximo 5 PWM por tramo recto**, para que un empujón torcido no la estropee.
  Al principio necesita varias pasadas rectas en cada sentido.

Esta prueba usa el código real con un robot simulado, en el PC:
```bash
bash pruebas/memoria_rumbo.sh
```

## Compilar y subir

Funciona desde una **terminal**: no hace falta Visual Studio. En Windows usa **PowerShell**.
Los comandos son iguales en Linux, Windows y Mac, salvo donde se indica.

> Solo está probado en Linux. Si algo falla en Windows o Mac, abre un *Issue* en este repositorio.

### 1. Instalar los programas (una sola vez)

Hacen falta **git** y **[uv](https://docs.astral.sh/uv/)**. uv descarga solo Python, PlatformIO y esptool.

**Linux** (git se instala con el gestor de paquetes de tu sistema):
```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
```

**Windows:**
```powershell
winget install --id Git.Git -e
winget install --id astral-sh.uv -e
```

**Mac:**
```bash
xcode-select --install
curl -LsSf https://astral.sh/uv/install.sh | sh
```

Cierra la terminal y ábrela de nuevo.

### 2. Descargar el proyecto

Usa una carpeta con una ruta corta y **sin espacios**. En Windows, por ejemplo:
```powershell
mkdir C:\esp
cd C:\esp
```

En los tres sistemas:
```bash
git clone https://github.com/juansebastiam984-glitch/robot-soccer-V2.5.git
cd robot-soccer-V2.5
```

Después descarga las dependencias.

**Linux y Mac:**
```bash
bash instalar_dependencias.sh
```

**Windows** (usa el bash que viene con git):
```powershell
git config --global core.longpaths true
& "C:\Program Files\Git\bin\bash.exe" instalar_dependencias.sh
```

### 3. Poner tus datos

```bash
cp main/config_robot.ejemplo.h main/config_robot.h
cp main/secreto.ejemplo.h main/secreto.h
```

Edita los dos archivos nuevos con cualquier editor de texto. Git los ignora, así que no se publican.

- `config_robot.h`: la MAC de tu mando. Si no la sabes, sube el programa con ceros y conecta el mando: el robot
  lo rechaza, pero muestra su MAC en el monitor serie (115200).
- `secreto.h`: tu código para el celular, de 4 a 20 letras o números. Con `CAMBIAME` el celular no maneja.

### 4. Compilar

```bash
uvx --python 3.13 --from platformio==6.1.18 platformio run -e esp32dev
```

La primera vez tarda más, porque descarga las herramientas. Al final debe decir `SUCCESS`.

### 5. Subir a la placa

Apaga las pilas y conecta por USB **solo la placa del robot**.

La **primera vez** hay que borrar la placa entera y subir las tres partes:
```bash
cd .pio/build/esp32dev
uvx esptool --chip esp32 --baud 115200 erase-flash
uvx esptool --chip esp32 --baud 115200 write-flash 0x1000 bootloader.bin 0x8000 partitions.bin 0x10000 firmware.bin
```

Las siguientes veces, después de compilar, basta con esto, que conserva lo aprendido:
```bash
cd .pio/build/esp32dev
uvx esptool --chip esp32 --baud 115200 write-flash 0x10000 firmware.bin
```

Para volver a la carpeta del proyecto: `cd ../../..`

### Si no encuentra la placa

esptool busca el puerto solo. Si no lo encuentra, agrega `--port` con el tuyo justo después de `esptool`:

| Sistema | Puerto | Cómo verlo | Causa habitual |
|---|---|---|---|
| Linux | `--port /dev/ttyUSB0` | `ls /dev/ttyUSB*` | Tu usuario no tiene permiso (grupo `dialout` o `uucp`) |
| Windows | `--port COM3` | Administrador de dispositivos → Puertos (COM y LPT) | Falta el [driver CP210x](https://www.silabs.com/developer-tools/usb-to-uart-bridge-vcp-drivers) |
| Mac | `--port /dev/cu.usbserial-0001` | `ls /dev/cu.*` | El cable es solo de carga, sin datos |

El número cambia en cada computador. Si dice `Failed to start stub flasher`, repite el comando. Si el puerto está
ocupado, cierra el monitor serie.

### Con VS Code (opcional)

Para editar con más comodidad, abre la carpeta en [VS Code](https://code.visualstudio.com/) con la extensión
**PlatformIO IDE**. Su terminal sirve para todos los comandos de arriba. Sube con `esptool`, como en el paso 5: el
botón *Upload* usa otra velocidad, y a 460800 la subida falló en el V2.

### Primera prueba: ruedas en el aire

- **R2:** las dos ruedas van hacia adelante. Si una gira al revés, cambia `INVERTIR_A` o `INVERTIR_B`.
- **Stick a la derecha:** la rueda izquierda va adelante y la derecha atrás. Si es al contrario, pon
  `INTERCAMBIAR_LADOS = true`.

No lo pongas en el suelo hasta que esto esté bien: con los lados cambiados, el giroscopio corrige al revés.
Si el monitor dice "robot inclinado" estando plano, copia el `arriba=(...)` que muestra en `ARRIBA_REF_*`.
Todo eso está en `main/sketch.cpp`.

## Créditos y licencia

Basado en la plantilla [esp-idf-arduino-bluepad32-template](https://github.com/ricardoquesada/esp-idf-arduino-bluepad32-template)
de Ricardo Quesada (su README original está en `README-plantilla-bluepad32.md`). Usa
[Arduino-ESP32](https://github.com/espressif/arduino-esp32) y [BTstack](https://github.com/bluekitchen/btstack), que se
descargan con `instalar_dependencias.sh`.

**Licencia: Apache 2.0** (ver `LICENSE`), © 2026 juansebastiam984-glitch. El detalle por partes está en `NOTICE`:
`bluepad32_arduino` es además LGPL-2.1, Arduino-ESP32 es LGPL-2.1, y BTstack tiene su propia licencia (libre solo
para uso no comercial).
