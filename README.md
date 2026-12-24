# QuadcopterSim.jl

Simulador interactivo de un quadcopter de 6 grados de libertad desarrollado en Julia. El proyecto integra adquisición de joystick por UDP, procesamiento de entrada, control en cascada, dinámica de cuerpo rígido y visualización 3D en tiempo real.

La arquitectura mantiene separadas las responsabilidades principales:

```text
UDP / joystick
      ↓
  input.jl
      ↓
 control.jl
      ↓
simulation.jl
      ↓
 render.jl
```

`main.jl` inicializa los componentes, conecta los bloques y ejecuta el scheduler.

## Estado actual

La primera versión incluye:

- recepción UDP concurrente con retención del último paquete válido, o ZOH;
- normalización de cuatro ejes de joystick;
- deadzone central, zona de precisión y supresión suave entre ejes;
- controlador de actitud y velocidad angular en cascada;
- mixer para quadcopter en configuración X;
- modelo dinámico 6DOF con cuaterniones;
- dinámica de primer orden para los motores;
- IMU ideal con acelerómetro y giroscopio;
- simulación física a 4 kHz;
- control e IMU a 1 kHz;
- render 3D a 30 FPS;
- cámaras libre, tercera persona y primera persona;
- telemetría de rendimiento, estado, comandos y PWM.

## Estructura del proyecto

```text
QuadcopterSim/
├── main.jl
├── input.jl
├── simulation.jl
├── control.jl
├── render.jl
└── README.md
```

### `input.jl`

Gestiona la entrada del usuario:

- socket UDP;
- decodificación de paquetes;
- almacenamiento ZOH del último comando;
- normalización de ejes;
- deadzone y mapeo de sensibilidad;
- soft axis-lock para reducir movimientos laterales involuntarios.

### `simulation.jl`

Contiene la planta física:

- parámetros y estado del quadcopter;
- cuaterniones y transformaciones de coordenadas;
- fuerzas y momentos de los rotores;
- dinámica translacional y rotacional;
- integración temporal;
- modelo de motores;
- IMU simulada.

### `control.jl`

Contiene el sistema de control:

- referencias de roll, pitch y yaw;
- lazo externo de actitud;
- lazo interno de velocidad angular;
- acción PI y anti-windup básico;
- asignación de empuje por rotor;
- conversión de empuje a PWM.

### `render.jl`

Contiene la visualización:

- modelo 3D del quadcopter;
- rotores y brazos;
- plano de referencia y ejes globales;
- trayectoria;
- telemetría;
- cámaras libre, tercera persona y primera persona.

### `main.jl`

Gestiona:

- configuración general;
- inicialización de estados y parámetros;
- conexión entre entrada, control, simulación y render;
- scheduler multirrate;
- pacing en tiempo real;
- diagnóstico de velocidad, lag, paquetes UDP y overruns.

## Requisitos

- Julia 1.12 o posterior recomendada.
- Backend gráfico compatible con OpenGL para `GLMakie`.
- Una aplicación o dispositivo capaz de transmitir los cuatro ejes mediante UDP.

El proyecto fue desarrollado y probado inicialmente con Julia 1.12.6 en Windows.

## Librerías utilizadas

### Paquetes externos

| Paquete | Uso |
|---|---|
| `StaticArrays` | Vectores y matrices pequeñas de tamaño fijo para estados, cuaterniones, fuerzas, momentos e inercia. |
| `GLMakie` | Render 3D, geometría, cámaras, trayectoria y telemetría gráfica. |

### Librerías estándar de Julia

| Librería | Uso |
|---|---|
| `Sockets` | Recepción de paquetes UDP. |
| `LinearAlgebra` | Norma, producto cruz, inversión de matrices y operaciones vectoriales. |
| `Printf` | Formato de telemetría y diagnóstico en terminal. |

Las librerías estándar forman parte de Julia y no requieren instalación separada.

## Instalación

Desde la carpeta del proyecto, iniciar Julia con el entorno local:

```bash
julia --project=.
```

Dentro del REPL, instalar los paquetes externos:

```julia
using Pkg
Pkg.add(["StaticArrays", "GLMakie"])
```

También se puede realizar directamente desde una terminal:

```bash
julia --project=. -e 'using Pkg; Pkg.add(["StaticArrays", "GLMakie"])'
```

Una vez creado `Project.toml`, las siguientes instalaciones pueden restaurarse con:

```bash
julia --project=. -e 'using Pkg; Pkg.instantiate()'
```

## Ejecución

Desde la carpeta del proyecto:

```bash
julia --project=. main.jl
```

El simulador abrirá el puerto UDP configurado, creará la ventana 3D y comenzará la ejecución en tiempo real.

La configuración predeterminada usa:

```text
Puerto UDP: 25000
Física:     4000 Hz
Control:    1000 Hz
Render:       30 Hz
Reporte:       1 Hz
```

## Formato UDP

Cada paquete debe contener exactamente 16 caracteres ASCII numéricos:

```text
AAAABBBBCCCCDDDD
```

Cada bloque representa un eje de cuatro dígitos, normalmente entre `1000` y `2000`.

Ejemplo con todos los ejes centrados:

```text
1500150015001500
```

Mapeo provisional:

```text
Eje 1 → roll
Eje 2 → pitch
Eje 3 → yaw
Eje 4 → throttle
```

Los paquetes inválidos son descartados y el simulador conserva el último paquete válido recibido.

## Convenciones de coordenadas

La simulación utiliza:

### Marco de navegación NED

```text
X → norte / adelante
Y → este / derecha
Z → abajo
```

### Marco del cuerpo FRD

```text
X → frente
Y → derecha
Z → abajo
```

El cuaternión `q_nb` rota vectores desde el marco del cuerpo hacia el marco NED.

Para el render, el eje vertical se invierte para representar altura positiva hacia arriba.

## Orden de motores

Vista superior del quadcopter:

```text
                 Frente (+X)

             M4             M1
          front-left     front-right

             M3             M2
           rear-left      rear-right
```

Los motores `M1` y `M3` comparten un sentido de giro, mientras `M2` y `M4` utilizan el sentido opuesto para generar el momento de yaw.

## Modos de cámara

El modo se selecciona en `main.jl`:

```julia
camera_mode = :free
camera_mode = :third_person
camera_mode = :first_person
```

- `:free`: cámara controlada manualmente por Makie.
- `:third_person`: sigue al quadcopter desde atrás y arriba.
- `:first_person`: se orienta según el marco del cuerpo.

## Parámetros principales

Los valores iniciales están definidos en `main.jl` y son provisionales:

```text
Masa:                    1.4 kg
Distancia centro-motor:  0.283 m
Relación empuje/peso:    2.5
Constante de motor:      0.030 s
Altura inicial:          1.0 m
```

Las inercias, coeficientes de empuje, torque de yaw y ganancias del controlador deben ajustarse cuando se disponga de un modelo físico objetivo.

## Limitaciones actuales

La versión inicial todavía no incluye:

- colisión con el suelo;
- resistencia aerodinámica;
- viento o perturbaciones ambientales;
- efecto suelo;
- saturación eléctrica detallada;
- modelo completo de batería, ESC, motor y hélice;
- ruido, bias y deriva en la IMU;
- estimador de actitud;
- controlador de posición o altitud;
- integrador de alto orden definitivo.

Actualmente se utiliza Euler como integrador inicial para validar signos, fuerzas, momentos y conexión de la arquitectura. El integrador está encapsulado para poder reemplazarlo posteriormente por RK4 o Gauss–Legendre implícito sin modificar el controlador.

## Flujo de ejecución

```text
Paquete UDP
    ↓
Decodificación y ZOH
    ↓
Mapeo de joystick
    ↓
Control de actitud y velocidad
    ↓
Mixer y PWM
    ↓
Modelo de motores
    ↓
Dinámica 6DOF
    ↓
IMU y estado
    ↓
Render y telemetría
```

## Próximos pasos

1. Verificar los signos de roll, pitch y yaw mediante pulsos pequeños.
2. Ajustar el mixer y los sentidos de giro de los motores.
3. Validar hover sin deriva numérica apreciable.
4. Ajustar ganancias del controlador.
5. Incorporar ruido y errores de IMU.
6. Reemplazar Euler por el integrador definitivo.
7. Añadir dinámica ambiental y modelos físicos más detallados.

## Licencia

Este proyecto se distribuye bajo la licencia MIT.

Se permite utilizar, modificar y redistribuir el software, incluso con fines comerciales, conforme a los términos de dicha licencia.

Consulta el archivo [LICENSE](LICENSE) para más información.
