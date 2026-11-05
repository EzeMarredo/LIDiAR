# caid_simulation

Paquete ROS 2 (CMake) del equipo **LIDiAR** para la **CAID 2026**. Guarda los **laberintos** y las herramientas para generarlos, pasarlos a Gazebo, probarlos y verlos en RViz.

## Estructura

```
caid_simulation/
├── CMakeLists.txt
├── package.xml
├── mazes/        ← laberintos en JSON (la fuente)
│   ├── laberinto_caminos.json   9 x 7 celdas (el original)
│   ├── laberinto_2.json         11 x 9, preset "media"
│   └── laberinto_3.json         13 x 10, preset "alta"
├── worlds/       ← mundos de Gazebo generados a partir de los JSON
│   ├── caid_laberinto.world     ← laberinto_caminos.json
│   ├── caid_laberinto_2.world   ← laberinto_2.json
│   └── caid_laberinto_3.world   ← laberinto_3.json
├── rviz/
│   └── caid_maze.rviz           config de RViz (la genera caid_05_rviz.py)
└── scripts/
    ├── caid_04_a_world.py            JSON -> .world (SDF de Gazebo)
    ├── caid_05_generar_laberinto.py  genera laberintos nuevos (JSON)
    ├── caid_05_rviz.py               publica un .world en RViz (markers + /map)
    └── caid_06_probar_laberinto.py   verifica un .world contra el reglamento
```

## Uso

Los scripts usan rutas relativas por defecto, así que conviene correrlos desde la carpeta del paquete y pasar las rutas:

```bash
cd caid2026-LIDiAR_ws/src/caid_simulation

# 1. Generar un laberinto nuevo
python3 scripts/caid_05_generar_laberinto.py --preset media --semilla 7 --salida mazes/laberinto_4.json

# 2. Pasarlo a Gazebo
python3 scripts/caid_04_a_world.py --entrada mazes/laberinto_4.json --flechas-auto --salida worlds/caid_laberinto_4.world

# 3. Probarlo
python3 scripts/caid_06_probar_laberinto.py worlds/caid_laberinto_4.world

# 4. Abrirlo
gz sim -r worlds/caid_laberinto_4.world
```

Ver un mundo en RViz:

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/caid_05_rviz.py --world worlds/caid_laberinto_2.world --rviz rviz/caid_maze.rviz
rviz2 -d rviz/caid_maze.rviz
```

Después de `colcon build`, los mundos quedan en `$(find-pkg-share caid_simulation)/worlds/` para usarlos desde un launch.

## Ojo

- Guardar en git **el JSON y el .world**: el JSON es la fuente y el .world deja abrir el mundo sin correr los scripts.
- `caid_05_rviz.py` publica en `/map`. Si corre junto con un SLAM u otro nodo que use `/map`, hay que remapearlo.
- `ALTURA_CHASIS` (0.08 m) y `DEPOSITO_LADO` (0.10 m) en `caid_04_a_world.py` son **valores supuestos**: medir el robot y ajustar.
