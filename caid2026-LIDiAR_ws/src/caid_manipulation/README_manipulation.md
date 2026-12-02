cd ~/Escritorio/caid2026-LIDiAR/caid2026-LIDiAR_ws/src
cat > caid_manipulation/README.md << 'EOF'
# caid_manipulation

Paquete ROS 2 (Python) del equipo **LIDiAR** para la **CAID 2026**. Controla el **brazo de 3 GDL y la pinza** del robot Armadillo: recibe un pedido del tipo "agarrá el cubo que está en (x, y, z)" o "soltalo en el depósito", calcula los ángulos de cada servo con **cinemática inversa**, ejecuta la secuencia de movimientos, **verifica con la cámara** que el cubo quedó en la pinza y avisa si salió bien o mal.

No decide **cuándo** agarrar (eso es `caid_mission`) ni **dónde** está el cubo (eso es `caid_perception`).

---

## 1. Lugar en la arquitectura

Igual que el resto del sistema: **la PC piensa, la ESP32 ejecuta**. La ESP32 recibe ángulos y mueve servos; no sabe nada de cubos ni de geometría.

```
caid_mission ──(acción /pick_place)──▶ caid_manipulation ──(/arm/command)──▶ ESP32 (arm.c)
                                            ▲     ▲                              │
caid_perception ──(/perception/cube)────────┘     └────────(/arm/state)──────────┘
                                            ▲
caid_description ──(TF: robot_state_publisher)
```

---

## 2. Estructura

```
caid_manipulation/
├── package.xml
├── setup.py
├── setup.cfg
├── resource/caid_manipulation
├── caid_manipulation/
│   ├── __init__.py
│   ├── arm_kinematics.py      ← matemática pura (IK, FK, calibración de servos), sin ROS
│   └── manipulation_node.py   ← el nodo ROS: acción, secuencias, espera, verificación, TF
└── test/
    ├── test_kinematics.py     ← test de ida y vuelta IK → FK
    ├── test_flake8.py
    ├── test_pep257.py
    └── test_copyright.py
```

| Archivo | Qué tiene |
|---|---|
| `arm_kinematics.py` | Cinemática inversa y directa, conversión de ángulos a grados de servo. No importa nada de ROS: se testea sola y si hay un error se sabe que está en la cuenta, no en la comunicación. |
| `manipulation_node.py` | Servidor de la acción `/pick_place`, secuencias de PICK y PLACE, espera de llegada del brazo, verificación con cámara, transformación de coordenadas. |
| `test/test_kinematics.py` | Verifica que IK y FK son inversas entre sí y que un punto fuera de alcance da error. |
| `package.xml` | Dependencias: `rclpy`, `std_msgs`, `geometry_msgs`, `tf2_ros`, `tf2_geometry_msgs`, `caid_interfaces`. |
| `setup.py` | Registra el ejecutable `manipulation_node` en `entry_points`. |

> **Ojo:** los `.py` del código van en la carpeta **interna** `caid_manipulation/caid_manipulation/`. Los tests van en `test/`.

---

## 3. Interfaces

### 3.1 Acción `/pick_place` — contrato con `caid_mission`

Tipo: `caid_interfaces/action/PickPlace`

```
# Goal
uint8 PICK  = 0
uint8 PLACE = 1
uint8 mode
# PICK : posición del cubo (CubeDetection.position con su header)
# PLACE: posición de la bandeja (DepositDetection) o frame_id vacío = pose fija
geometry_msgs/PointStamped target
---
# Result
bool success
string message
---
# Feedback
string stage
```

**¿Por qué una acción y no un topic o un servicio?** Agarrar un cubo tarda varios segundos. Una acción permite:

- **Feedback** de la etapa actual ("bajando", "cerrando pinza"…), útil para depurar y para mostrar al jurado.
- **Cancelar** a mitad de camino.
- **Resultado** con éxito o motivo del fallo.

El nodo **rechaza** un goal nuevo si ya está ejecutando otro.

**¿Por qué `PointStamped`?** El punto viaja con el **frame** en el que está expresado. Percepción da la posición en `base_link` y el nodo la transforma solo a la base del brazo (ver sección 5.5).

### 3.2 Topics con la ESP32

| Topic | Dirección | Tipo | Contenido |
|---|---|---|---|
| `/arm/command` | PC → ESP32 | `std_msgs/Float32MultiArray` | `[base, hombro, codo, pinza]` en **grados de servo** |
| `/arm/state` | ESP32 → PC | `std_msgs/Float32MultiArray` | Ángulos actuales de los servos (mismo orden) |

Se usa `Float32MultiArray` y no `sensor_msgs/JointState` porque `JointState` lleva strings con los nombres de las articulaciones, y en micro-ROS eso consume memoria y complica la ESP32.

> **Para `arm.c`:** en micro-ROS el `Float32MultiArray` necesita el buffer reservado antes de suscribirse (`msg.data.data = buf; msg.data.capacity = 4;`). Si no, llega vacío o la placa se reinicia.

### 3.3 Topic de percepción

| Topic | Tipo | Uso |
|---|---|---|
| `/perception/cube` | `caid_interfaces/CubeDetection` | Verificar que el cubo quedó en la pinza |

Se usan `found`, `confidence` y el bounding box (`u`, `v`, `width`, `height`) para calcular el centro del cubo en la imagen.

---

## 4. Cinemática (`arm_kinematics.py`)

### 4.1 El problema

Queremos llevar la punta de la pinza a un punto (x, y, z). El brazo tiene 3 articulaciones:

- **Base:** gira todo el brazo en el plano horizontal.
- **Hombro:** sube/baja el primer segmento (largo `l1`).
- **Codo:** dobla el segundo segmento (largo `l2`).

Hay que encontrar los 3 ángulos que llevan la punta a ese punto.

**Convención de ángulos (en radianes):**

| Articulación | 0 rad | Positivo |
|---|---|---|
| base | mira hacia +x del frame del brazo | hacia +y |
| hombro | segmento horizontal | hacia arriba |
| codo | brazo estirado (relativo al segmento 1) | hacia arriba |

### 4.2 Paso 1 — Base: de 3D a 2D

La base es la única articulación que gira de costado; hombro y codo siempre se mueven en un plano vertical. Entonces la base tiene que **apuntar al cubo**:

```
base = atan2(y, x)
```

Con la base apuntando, el problema queda en ese plano vertical, con dos coordenadas:

```
r = √(x² + y²) − shoulder_offset     (distancia horizontal hombro → cubo)
h = z − shoulder_height               (altura del cubo respecto al hombro)
```

### 4.3 Paso 2 — Codo: teorema del coseno

Hombro, codo y punta forman un **triángulo** del que conocemos los tres lados:

```
            codo
            /\
       l1  /  \  l2
          /    \
   hombro ────── punta
         √(r² + h²)
```

Por el teorema del coseno:

```
cos(codo) = (r² + h² − l1² − l2²) / (2 · l1 · l2)
```

Si ese valor queda **fuera de [−1, 1]**, ningún triángulo con esos lados llega: el punto está **fuera de alcance** y el código lanza `IKError`.

### 4.4 Paso 3 — Codo arriba o codo abajo

`acos` da dos soluciones (±): el codo doblado hacia arriba o hacia abajo. Usamos **codo arriba** (`elbow_up: true`), que es lo natural para agarrar del piso: la pinza baja desde arriba y el brazo no choca con el piso ni con el chasis.

### 4.5 Paso 4 — Hombro

El hombro apunta hacia el cubo, corregido por cuánto desvía el segundo segmento:

```
hombro = atan2(h, r) − atan2(l2 · sin(codo), l1 + l2 · cos(codo))
```

### 4.6 Cinemática directa (verificación)

`forward_kinematics()` hace la cuenta al revés: dados los ángulos, dónde queda la punta. El test calcula ángulos con la IK, los pasa por la FK y comprueba que vuelve al mismo punto. Si coincide, la IK está bien.

### 4.7 Paso 5 — De ángulo a grados de servo

La IK da ángulos matemáticos, pero un servo va de 0° a 180° y cómo esté montado cambia todo. Cada articulación tiene una **calibración**:

```
grados_servo = offset_deg + sign × grados(ángulo)
```

| Campo | Significado |
|---|---|
| `offset_deg` | Grados que marca el servo cuando la articulación está en 0 rad |
| `sign` | +1 o −1 según el sentido de montaje |
| `min_deg`, `max_deg` | Límites físicos del servo |

Si el resultado queda fuera de los límites, **falla en vez de recortar**. Si recortara, el brazo iría a otra posición sin avisar y cerraría la pinza en el aire; es preferible que falle y la misión sepa que no pudo.

---

## 5. El nodo (`manipulation_node.py`)

### 5.1 Secuencia PICK

```
1. Abrir pinza
2. Pre-agarre   → ir a approach_height (4 cm) ARRIBA del cubo
3. Bajar        → ir a la altura del cubo
4. Cerrar pinza
5. Subir        → volver al pre-agarre (subida vertical)
6. Carry        → pose de transporte, con el cubo a la vista de la cámara
7. Verificar    → ¿la cámara ve el cubo en la pinza?
```

- **El pre-agarre** existe para que la pinza baje **vertical** sobre el cubo. Si fuera directo, podría llegar de costado y empujarlo.
- **Las dos posiciones (pre-agarre y agarre) se calculan antes de mover nada.** Si el cubo está fuera de alcance, falla sin que el brazo se mueva.
- **`grasp_z_offset`:** percepción proyecta la posición del cubo **al piso** (z ≈ 0). El centro del cubo de 20 mm está a 1 cm, por eso el offset por defecto es `0.01`.
- **Reintentos:** si la verificación falla, repite hasta `max_attempts`. El reglamento da 15 pts si se recoge en el 2do intento. Si sigue fallando, abre la pinza, vuelve a home y devuelve error. Si el cubo se movió al caerse, conviene que la misión vuelva a detectarlo y mande un goal nuevo.

### 5.2 Secuencia PLACE

```
1. Ir sobre el depósito → si el goal trae target: IK a place_height sobre la bandeja
                          si target.header.frame_id está vacío: pose fija poses.place
2. Abrir pinza
3. Volver a home
```

### 5.3 Espera de llegada del brazo

Después de mandar un comando, el nodo espera a que el brazo llegue antes del paso siguiente:

| Situación | Comportamiento |
|---|---|
| Hay `/arm/state` | Compara ángulos reportados con los pedidos (base, hombro, codo). Si difieren menos de `tolerance_deg`, llegó; espera `settle_time` para que se estabilice. Si pasa `timeout` sin llegar (brazo trabado), falla. |
| No hay `/arm/state` | Espera `fallback_time` y sigue. Aparece el warning `Sin /arm/state, avanzo por tiempo`. |
| Pinza | Siempre por tiempo (`gripper.time`): al cerrar sobre el cubo, el cubo la frena y nunca llegaría al ángulo pedido. |

### 5.4 Verificación con cámara

Tras levantar, el brazo va a **carry**, donde el cubo queda frente a la cámara. El nodo escucha `/perception/cube` y comprueba si, **después de llegar a carry**, percepción detectó un cubo (con `confidence ≥ min_confidence`) cuyo **centro** cae dentro de la **ROI** (rectángulo de la imagen donde aparece el cubo cuando está en la pinza).

- Lo ve en la ROI dentro de `verify.window` segundos → agarre confirmado.
- No lo ve → se cayó o no se agarró → reintento.

Se puede desactivar con `verify.enabled: false` para probar sin percepción.

> **Para quien hace percepción:** tiene que seguir publicando `found: true` cuando el cubo está en la pinza, aunque se vea mucho más grande y en otra zona de la imagen. Si filtran por tamaño máximo o región, la verificación falla siempre.

### 5.5 Transformación de coordenadas (TF)

Percepción da la posición del cubo en `base_link` (centro del robot), pero la IK necesita la posición respecto a la **base del brazo** (`arm_base_link`). El nodo usa **tf2** para transformar el `PointStamped` del goal al frame `arm_frame`. Esa transformación sale del URDF de `caid_description` publicado por `robot_state_publisher`.

Si el goal ya viene en `arm_base_link`, no transforma nada (útil para probar sin TF).

### 5.6 Executor multihilo

Mientras ejecuta la acción, el nodo está esperando que el brazo llegue. Con el executor normal (un solo hilo) **no podría recibir** `/arm/state` ni las detecciones durante esa espera. Por eso usa un `MultiThreadedExecutor` y el servidor de la acción está en un `ReentrantCallbackGroup`: la acción corre en un hilo y las suscripciones siguen recibiendo en otro.

### 5.7 Manejo de errores

| Error | Causa | Resultado |
|---|---|---|
| `punto fuera de alcance` | La IK no tiene solución | `ABORTED`, el brazo no se mueve |
| `servo fuera de rango` | La IK tiene solución pero algún servo no llega | `ABORTED`, el brazo no se mueve |
| `el brazo no llegó a …` | `/arm/state` no alcanzó el objetivo a tiempo | `ABORTED` |
| `TransformException` | No hay TF entre el frame del goal y `arm_base_link` | `ABORTED` |
| `no pude verificar el agarre` | Se agotaron los intentos | `ABORTED`, pinza abierta y brazo en home |
| Cancelación | La misión canceló | `CANCELED`, el brazo queda donde está |

---

## 6. Parámetros

Se cargan desde `caid_bringup/config/caid_params.yaml`, bajo `manipulation_node: ros__parameters:`. Calibrar = editar el yaml y reiniciar el nodo, sin tocar
## Agarre frontal con postura fija (`grasp.mode: pose`, el que se usa)

Ángulos de servo en orden **base, hombro, codo, pinza** (medidos en el robot):

| | Base | Hombro | Codo | Pinza |
|---|---|---|---|---|
| Rango | 0 (der.) – 170 (izq.), **sin 65–120** salvo 90 | 70 (arriba) – 160 (abajo) | 30 (arriba) – 70 (abajo) | 85 (cerrada) – 150 (abierta) |
| Inicial (`poses.home`) | 90 | 70 | 70 | 150 |
| Agarre (`poses.grasp`) | 90 | 120 | 70 | 150 → 85 |

Entre 65 y 120 la base tapa la ESP32-CAM: el firmware lleva esos ángulos al borde,
salvo 90 (al frente; con hombro y codo arriba la pinza pasa por encima de la cámara).

1. La navegación deja el cubo a **6.0–6.5 cm del ultrasónico frontal** (con la cámara
   se acerca; el ajuste fino lo hace la ESP a pulsos: `approach.use_front`).
2. Si la pinza no está abierta, la abre primero.
3. Base, hombro y codo **de a un servo por vez** (`motion.order`) hasta `poses.grasp`.
4. Cierra la pinza (85) y vuelve a `poses.carry`.

Llevar (`poses.carry`): 90, 70, 70 con la pinza cerrada (85). Dejar (`poses.place`):
baja a 90, 120, 70 de a un servo con la pinza cerrada, abre a 150 y vuelve a la inicial.
`verify.enabled: false` hasta medir `verify.roi` (zona de la imagen donde se ve el cubo
en la pinza); si no, todo agarre se da por fallido.
