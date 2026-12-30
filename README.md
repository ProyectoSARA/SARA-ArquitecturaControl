# SARA

Software que corre en la ZED Box para controlar los 8 motores del robot SARA, leer sus sensores y comunicarse con la página web.

> **⚠ Antes de usarlo con una persona:** el programa principal no tiene ruta de parada, límites de ángulo por articulación ni lectura de la posición real de los motores. Ten siempre a mano un corte físico de energía y revisa primero las [consultas de seguridad](#consultas-pendientes).

## Contenido

1. [Qué programa usar](#qué-programa-usar)
2. [Cómo funciona el sistema](#cómo-funciona-el-sistema)
3. [Instalación y arranque](#instalación-y-arranque)
4. [Los programas uno por uno](#los-programas-uno-por-uno)
5. [Comandos útiles y solución de problemas](#comandos-útiles-y-solución-de-problemas)
6. [Consultas pendientes](#consultas-pendientes)

## Qué programa usar

| Archivo | Para qué sirve | ¿Mueve motores? | Puertos que ocupa |
|---|---|---|---|
| `sara_motores_sensores_unificado.py` | **Programa principal:** motores y sensores | **Sí**, directamente | HTTP 5000, WebSocket 8765, STM32, adaptador CAN |
| `serial_ws_sensores_v4_autoport.py` | Probar solo los sensores | No | WebSocket 8765, STM32 |
| `servidor_zedbox.py` | Probar que la web envía bien los datos | No, solo los muestra | HTTP 5000 |
| `servidor_zedbox_completo.py` | Reenviar el ejercicio a la STM32 como JSON | Depende del firmware | HTTP 5000, STM32 |
| `servidor_zedbox_final.py` | Reenviar el ejercicio a la STM32 como trama corta | Depende del firmware | HTTP 5000, STM32 |

**Ejecuta uno a la vez.** Todos comparten algún puerto con el unificado. La única pareja sin puertos en común es `serial_ws_sensores_v4_autoport.py` con `servidor_zedbox.py`, útil para probar la web sin movimiento.

A pesar de su nombre, `servidor_zedbox_final.py` no es la versión más completa: no envía qué articulación ni qué lado mover.

## Cómo funciona el sistema

El programa unificado hace dos trabajos en paralelo:

```text
Sensores:  STM32 ──USB 115200──> ZED Box ──WebSocket :8765──> página web
Motores:   página web ──HTTP :5000──> ZED Box ──Waveshare USB-CAN──> 8 motores
```

Los dos caminos son independientes: **los sensores solo se muestran, no corrigen ni detienen el movimiento**.

Los servidores `completo` y `final` usan otra arquitectura, en la que la STM32 tendría que mover los motores:

```text
página web ──HTTP :5000──> ZED Box ──USB serie──> STM32 ──> ¿motores?
```

### Motores

| Articulación | Derecha | Izquierda |
|---|---|---|
| Cadera lumbar | 1 | 2 |
| Cadera | 3 | 4 |
| Rodilla | 5 | 6 |
| Tobillo | 7 | 8 |

Los motores 1 y 2 solo se usan en la caminata.

## Instalación y arranque

```bash
pip install flask flask-cors pyserial numpy websockets
```

### Programa principal

Antes de arrancar:

1. Deja todas las articulaciones en su posición 0°. El programa supone que empiezan ahí.
2. Conecta la STM32 y el adaptador Waveshare. Sin el adaptador, el programa no arranca.
3. Comprueba que el adaptador aparezca con el nombre que espera el código: `ls -l /dev/ttyCH341USB0`.
4. Cierra los demás programas de SARA.

```bash
python3 sara_motores_sensores_unificado.py                # detecta la STM32
python3 sara_motores_sensores_unificado.py /dev/ttyACM1   # puerto de la STM32 elegido por ti
```

`Ctrl+C` cierra el programa e intenta desactivar los 8 motores. Sin energía, una articulación levantada puede caer.

### Programas de prueba

```bash
# Solo sensores
python3 serial_ws_sensores_v4_autoport.py

# Solo mostrar lo que envía la web
python3 servidor_zedbox.py

# Puentes hacia la STM32, en modo simulado
python3 servidor_zedbox_completo.py --no-serial
python3 servidor_zedbox_final.py --no-serial

# Puente con la STM32 real (funciona con una sola STLINK conectada)
python3 servidor_zedbox_completo.py --serial-port "$(ls /dev/serial/by-id/*STLINK-V3*-if02)"
```

En los dos puentes, indica siempre el puerto. Los predeterminados son `/dev/ttyUSB0` en `completo` y `/dev/ttyACM2` en `final`, y pueden no coincidir con el tuyo.

## Los programas uno por uno

### 1. `sara_motores_sensores_unificado.py`

**Sensores.** Es el mismo código de `serial_ws_sensores_v4_autoport.py`, explicado en el punto 2.

**Motores.** Partes principales:

| Función | Qué hace |
|---|---|
| `pack_cmd()` | Comprime posición, velocidad, `KP`, `KD` y torque en 8 bytes (protocolo MIT) |
| `configurar()` / `enviar()` | Preparan el adaptador Waveshare y envían cada trama CAN |
| `enter()` / `exit()` | Activan y desactivan un motor |
| `mover_interpolado()` | Divide el movimiento en pasos pequeños, unos 50 por segundo |
| `ejecutar_peticion()` | Elige la rutina según la articulación y el número de ejercicio |

`KP = 12` es la fuerza con que el motor busca la posición y `KD = 0.8` es el amortiguamiento.

**Rutinas:**

| Articulación y ejercicio | Qué hace |
|---|---|
| Tobillo 1 | Lleva cadera y rodilla a una posición fija y repite con el tobillo |
| Tobillo 3 (punta-talón) | Mueve ambos tobillos a flexión, dorsiflexión y 0° |
| Rodilla 4 | Lleva la cadera a una posición fija y repite con la rodilla |
| Cadera 5 (caminata) | Mueve los 8 motores; hoy responde error 400 si la web no envía una secuencia |
| Cadera 7 | Mueve juntas la cadera y la rodilla del mismo lado |
| Los demás | Mueve un motor al ángulo pedido y vuelve a 0° |

Ángulos fijos escritos en el código:

| Rutina | Lado derecho | Lado izquierdo |
|---|---|---|
| Tobillo 1 | Cadera +220°, rodilla −100° | Cadera −200°, rodilla +100° |
| Rodilla 4 | Cadera +220° | Cadera −220° |
| Cadera 7 | Rodilla −100° | Rodilla +100° |

**API:**

| Ruta | Función |
|---|---|
| `POST /api/recibir` | Inicia una rutina |
| `GET /api/estado` | Devuelve fase, porcentaje, repetición, error y posiciones enviadas |

Ejemplo de pedido. **Si el unificado está activo, este comando mueve el robot:**

```bash
curl -X POST http://localhost:5000/api/recibir \
  -H "Content-Type: application/json" \
  -d '{"articulacion":"tobillo","lado":"derecho","ejercicio":"Ejercicio 2","angulo":15,"repeticiones":5,"descanso":2,"velocidad":30}'
```

- `velocidad` está en grados por segundo y debe ser un número. Si falta, usa 30.
- Punta-talón usa `angulo_flexion` y `angulo_dorsiflexion` en vez de `angulo`, y no necesita `lado`.
- `modo` se muestra en la terminal, pero no cambia el movimiento.

| Respuesta | Significado |
|---|---|
| 202 | Rutina aceptada. Aún puede fallar: revisa `error` en `/api/estado` |
| 400 | Falta un dato o no es válido |
| 409 | Ya hay otra rutina en curso |

Las posiciones de `/api/estado` son las **enviadas**, no las medidas en el motor.

### 2. `serial_ws_sensores_v4_autoport.py`

1. Busca la STM32 en `/dev/serial/by-id/`. Si no la encuentra, usa el primer `/dev/ttyACM*`.
2. Inicia el WebSocket y abre el puerto a 115200 baudios.
3. Acumula bytes hasta encontrar la marca `0xAA55`, que indica el inicio de un paquete.
4. Convierte el paquete en números y lo publica en JSON.

**Formato del paquete** (117 bytes con todo activo, el byte menor va primero):

| Parte | Formato | Bytes | Contenido |
|---|---|---|---|
| Cabecera | `H B B I` | 8 | Marca, `flags`, tamaño de los datos y tiempo de la STM32 |
| IMU | `21f` | 84 | 3 IMU × 7 valores: giro x/y/z, aceleración x/y/z y temperatura |
| Presión | `12H B` | 25 | 12 sensores FSR y el indicador `stance` |

`flags` indica qué trae el paquete: `0x01` IMU, `0x02` FSR, `0x03` ambos. A 115200 baudios caben como máximo unos 98 paquetes completos por segundo.

**Cómo leer la terminal:**

| Lo que ves | Qué significa |
|---|---|
| `0 bytes/s` | No llega nada: revisa cable, puerto y firmware |
| Hay bytes, pero no líneas `[PKT]` | Probablemente no coinciden los baudios o el formato |
| `descartados_sync` sube sin parar | Se pierden o dañan datos; unos pocos al inicio son normales |
| `[WS][FATAL]` | Falló el WebSocket: se leen sensores, pero la web no recibe nada |

### 3. `servidor_zedbox.py`

Servidor de prueba. Recibe el ejercicio, lo muestra en la terminal y responde "Ejercicio recibido correctamente", pero **no mueve nada**. `ejecutar_ejercicio()` solo imprime los datos.

- `POST /api/recibir` recibe el ejercicio.
- `GET /api/estado` devuelve el último recibido.

### 4. `servidor_zedbox_completo.py`

Reenvía a la STM32 **el mismo JSON que recibe**, en una línea terminada en `\n`. Si falla el envío, reconecta y reintenta una vez.

| Ruta | Función |
|---|---|
| `POST /api/recibir` | Reenvía el ejercicio |
| `GET /api/estado` | Estado del puerto y último envío |
| `POST /api/stm32/enviar` | Envía un JSON de prueba |
| `POST /api/stm32/raw` | Envía texto, por ejemplo `{"raw":"LED_ON"}` |
| `POST /api/stm32/reconectar` | Reabre el puerto |
| `POST /api/stop` | Envía `{"cmd":"stop"}` más la hora |

Un "ok" solo confirma que los datos salieron por USB. El programa no lee ninguna respuesta de la STM32.

### 5. `servidor_zedbox_final.py`

Igual que el anterior, pero envía solo cuatro valores:

```text
<angulo,repeticiones,velocidad,modo>      ejemplo: <15,5,30,1>
```

- `modo` vale `1` si el texto contiene `Activo`, con A mayúscula. En cualquier otro caso vale `0`.
- No envía articulación, lado, número de ejercicio ni descanso.
- En punta-talón envía ángulo `0`, porque no lee `angulo_flexion` ni `angulo_dorsiflexion`.
- `/api/stop` envía `<0,0,0,0>`.
- No tiene `/api/stm32/enviar` ni reintenta el envío; reconecta en el siguiente pedido.

## Comandos útiles y solución de problemas

### Ver en qué puerto está la STM32

```bash
ls -l /dev/serial/by-id/
```

Al final de cada línea aparece el puerto actual, por ejemplo `-> ../../ttyACM0`. El número puede cambiar al reconectar; el nombre de `by-id` no.

### Error `[Errno 16] Device or resource busy`

Otro programa tiene abierto el puerto, por ejemplo el Serial Monitor.

```bash
readlink -f /dev/serial/by-id/*STLINK-V3*-if02   # muestra el puerto real
sudo lsof /dev/ttyACM0                           # muestra qué programa lo usa (COMMAND y PID)
sudo kill PID                                    # cierra ese programa
sudo fuser -v /dev/ttyACM0                       # si no muestra nada, el puerto está libre
```

Cambia `ttyACM0` por el puerto que muestre el primer comando y `PID` por el número que muestre `lsof`.

> **⚠ Mira qué programa es antes de usar `kill`.** Si es el unificado, ciérralo con `Ctrl+C` en su terminal. `kill` lo termina sin enviar a los motores la orden de desactivarse.

### Conectarse a una red wifi

```bash
nmcli device wifi list
sudo nmcli device wifi connect "NOMBRE_WIFI" password "CONTRASEÑA"
```

### Firefox no funciona

Guarda tu trabajo antes: el último comando reinicia el equipo.

```bash
sudo apt update
sudo apt install --reinstall snapd
sudo systemctl restart snapd
reboot
```

## Consultas pendientes

Marca cada casilla cuando esté resuelta y anota la respuesta al lado.

### Seguridad: resolver antes de usarlo con una persona

- [ ] **¿Cuál es el ángulo mínimo y máximo de cada articulación?** El unificado acepta hasta unos ±716° y no limita la velocidad ni las repeticiones.
- [ ] **¿Cómo se detiene una rutina en curso?** El unificado no tiene `/api/stop`. ¿Existe un botón físico que corte la energía?
- [ ] **¿Los motores informan su posición real?** El programa supone 0° al arrancar. Si no es así, el primer movimiento puede ser un salto brusco.
- [ ] **¿Qué hace el motor si deja de recibir órdenes?** Durante los descansos, o si se cierra el programa con `kill`, no se envía nada. Hay que saber si mantiene la posición o se suelta.
- [ ] **¿Qué debe pasar si una rutina falla a mitad de camino?** En Tobillo 3, Cadera 7 y las rutinas de un motor, los motores se desactivan donde estén, sin volver a 0°.
- [ ] **¿Quién puede conectarse a la red del robot?** Las API no piden contraseña: cualquiera en la misma red puede enviar órdenes.

### Hardware y firmware de la STM32

- [ ] **¿La STM32 solo envía sensores o también recibe ejercicios?** Si solo envía sensores, `completo` y `final` no hacen falta.
- [ ] **Si recibe ejercicios, ¿espera JSON o la trama `<...>`?** ¿Y cómo sabe qué articulación y lado mover?
- [ ] **¿Qué hace con `{"cmd":"stop"}` y con `<0,0,0,0>`?** El segundo podría significar "detente" o "ve a 0°".
- [ ] **¿Hay una o dos placas STM32?** Las notas mencionan ACM1 y ACM2, y los códigos usan puertos distintos.
- [ ] **¿El formato del paquete coincide con el firmware?** Falta confirmar el orden de los valores, las unidades y que el tiempo esté en milisegundos.
- [ ] **¿Dónde está cada IMU y cada FSR?** El código solo sugiere que la IMU 1 está en la pelvis. Falta también el significado de los valores de `stance`.
- [ ] **¿Qué modelo de motor se usa?** Hay que comparar con su manual los rangos del código: ±12,5 rad, ±30 rad/s y ±18 de torque.
- [ ] **¿El adaptador siempre aparece como `/dev/ttyCH341USB0`?** Está fijo en el código. En otro equipo puede aparecer como `/dev/ttyUSB0`.

### Movimientos

- [ ] **¿Por qué la cadera izquierda va a −200° en Tobillo 1 y a −220° en Rodilla 4?** La derecha usa +220° en ambos.
- [ ] **¿Los tobillos están montados en espejo?** Punta-talón envía el mismo signo a los dos. Si están en espejo, se moverían en sentidos opuestos.
- [ ] **¿Cuál es la secuencia validada de la caminata?** `SECUENCIA_CAMINATA` está vacía y necesita los ángulos de los 8 motores en cada fase.
- [ ] **¿El ejercicio de cadera y rodilla es el 6 o el 7?** El código usa el 7, pero un comentario y un mensaje de la terminal dicen 6.
- [ ] **¿`modo` debería cambiar el movimiento?** Hoy el unificado no lo usa.

### Página web

- [ ] **¿Envía los campos que espera el unificado?** Falta revisar el HTML, sobre todo `articulacion`, `lado` y los dos ángulos de punta-talón.
- [ ] **¿Envía `velocidad` como número o como texto?** `completo` contempla "baja", "media" y "alta", pero el unificado rechaza textos con error 400.

### Correcciones de código por decidir

- [ ] **Unificado:** si una rutina falla en movimiento, `/api/estado` puede mostrar `fase: "Error"` junto con 100 % y "completada correctamente" en el historial.
- [ ] **Sensores:** no se reconecta si se desconecta el USB, no verifica los datos con un CRC y puede seguir publicando el último valor de una IMU o FSR que dejó de llegar.
- [ ] **`servidor_zedbox.py`:** cambiar `debug=True` por `debug=False`, porque está abierto a toda la red. Un dato inválido como `"repeticiones": "abc"` da error 500 en vez de 400.
- [ ] **`servidor_zedbox_completo.py`:** `to_int`, `to_float` y `velocidad_a_nivel` no se usan. No valida los valores antes de enviarlos.
- [ ] **`servidor_zedbox_final.py`:** hay un `3` suelto en `parse_args()`. No causa error, pero conviene borrarlo. Tampoco valida los valores.
- [ ] **¿Qué archivos se conservan?** Si la STM32 no recibe ejercicios, convendría archivar `completo` y `final` para evitar confusiones.

---

**Cómo se revisó:** el contenido sale de leer los cinco códigos. Las respuestas de las API se probaron en simulación, sin robot, STM32 ni motores conectados. La lectura de sensores y todo lo que depende del hardware siguen sin comprobarse.
