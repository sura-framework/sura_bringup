# SURA bringup

## Robot description profiles

Bringup loads `config/bringup_description.yaml` from `<robot_namespace>_description`.
Use `description_profile:=single_bravo` to select `config/bringup_description_single_bravo.yaml`.
The existing Alpha layout strings, such as `dual` and `single_alpha`, still work.
Robots can also declare their arms with a mapping.

```yaml
description:
  arms:
    layout: dual
    family: bravo
    prefixes: [bravo_left/, bravo_right/]
    manager_namespace: bravo/controller
    topic_prefix: bravo
    controllers:
      - joint_state_broadcaster
```

`layout` accepts `dual`, `single`, or `auv` (arm-free). `family` defaults to
`alpha`. The joint prefixes default to the selected family and layout,
`manager_namespace` defaults to `<family>/controller`, and `topic_prefix` defaults to
`<family>`. List the arm controllers from the selected `ros2_control` parameter
file in spawn order. Broadcasters start first and active, other controllers start
inactive, and `task_priority_controller` is loaded only. Omitting `controllers`
uses the standard Alpha list for Alpha layouts and an empty list for Bravo.

## Control de vehículo y Alpha

El vehículo usa `/<robot>/controller/controller_manager`. Con `arms=single`
o `arms=dual`, Alpha usa `/<robot>/alpha/controller/controller_manager`.
Cada manager recibe exclusivamente sus componentes `ros2_control`; ambos
conservan el modelo cinemático completo. Los estados de articulaciones se
publican en `/<robot>/joint_states`, con componentes distintos por manager.
Los comandos y acciones de los brazos están bajo `/<robot>/alpha/controller`.

En el perfil dual, `task_priority_controller` se carga en el manager Alpha.
Su salida de vehículo usa `base_command_mode: topic` y publica `Twist` en
`/<robot>/controller/body_velocity/setpoint`; el modo `interfaces` sigue siendo
el valor por defecto para configuraciones con un único manager. Sus topics, servicios y
acciones viven en `/<robot>/alpha/controller/task_priority/...` (sin remapeos).
La GUI debe apuntar al nodo `/<robot>/alpha/controller/task_priority_controller`.

Para los experimentos con perturbaciones, exportar `SURA_DISTURBANCE_ENABLED=1`
antes del launch. También se aceptan `true`, `True` y `yes`. Si el perfil incluye
`task_priority_controller`, el YAML de arranque establece `disturbance.enabled: true`
y `disturbance.kinematic: false` antes de cargar el controlador. Si la variable
no está definida o tiene otro valor, el YAML se genera sin estos overrides.

El servidor de trayectorias configura task priority cuando es necesario,
activa `body_velocity` en el manager del vehículo y después activa task priority
en Alpha. Si Alpha rechaza el cambio, restaura los controladores del vehículo.
Teleop observa el estado `~/active` de task priority y deja de publicar consignas
al vehículo mientras está activo. Al solicitar control manual, lo desactiva
antes de cambiar los controladores del vehículo.

Los perfiles Alpha configuran `navigator_timeout` y `setpoint_timeout` a 0.5 s
para poner a cero consignas cuando dejan de llegar datos. En otras
configuraciones, estos timeouts valen 0 (deshabilitados) por defecto.


## GCS con vehículo real y Alpha en otro ordenador

```bash
ros2 launch sura_bringup sura_gcs.launch.py teleop:=real
```

Arrancar previamente el vehículo en navigator y `alpha_controllers.launch.py`
en alphas. El perfil `real` del GCS arranca RViz y el mando, y lee el URDF publicado
por `/cirtesub/robot_state_publisher` para evitar diferencias de límites y montaje con
el modelo local del simulador. Puede cambiarse con
`robot_description_source_node:=/nombre_del_nodo`. Usa los límites articulares
reales y no arranca planificadores ni RQT. Mantener una sola instancia del mando.
Sin `teleop:=real`, el GCS usa el perfil y el modelo local de simulación.

En ARM (L3), RB+Y coordina la entrada/salida de task priority entre ambos gestores;
los botones se describen en el README de `sura_teleop`.

Los perfiles `*_real.yaml` de manipulación y `joint_limits_real.yaml` limitan B
al máximo 3,22 rad del modelo real y B-E a 0,5 rad/s, conservando el intervalo
[1,57, 4,71] rad de E. En alphas deben usarse los mismos límites. Los modelos
cinemáticos de alphas y GCS proceden del publicador del vehículo, mientras el
modelo de hardware de alphas se genera localmente con sus puertos serie.

Desde la raíz del workspace GCS, compilar los paquetes cambiados con:

```bash
colcon build --packages-select sura_manipulation_actions cirtesub_description sura_bringup
source install/setup.bash
```

La guía con el orden de arranque, compilación de los otros equipos y
comprobaciones físicas está en `sura_bringup/README.md` del workspace de alphas.
