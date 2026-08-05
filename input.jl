using Sockets


# ============================================================
# Estados
# ============================================================

mutable struct JoystickState
    axes::Vector{Float64}   # Valores crudos: 1000–2000
    packets::Int
end

JoystickState() = JoystickState(
    fill(1500.0, 4),
    0
)


mutable struct ControlInput
    roll::Float64
    pitch::Float64
    yaw::Float64
    throttle::Float64
end

ControlInput() = ControlInput(
    0.0,
    0.0,
    0.0,
    0.0
)


# ============================================================
# Configuración del mapeo
# ============================================================

struct InputConfig
    center::Float64
    half_range::Float64

    # Deadzone central radial
    deadzone::Float64

    # Zona central de control preciso
    precision_radius::Float64
    precision_output::Float64

    # Supresión suave de movimiento transversal
    axis_lock_hard::Float64
    axis_lock_soft::Float64
    axis_lock_power::Float64
end


InputConfig() = InputConfig(
    1500.0,   # Centro del joystick
    500.0,    # 1000–2000 corresponde a ±500

    0.05,     # Deadzone central
    0.35,     # Fin de la zona precisa
    0.15,     # Salida al terminar la zona precisa

    0.04,     # Región transversal totalmente anulada
    0.12,     # Fin de la transición transversal
    1.5       # Curvatura de la cruz 2D
)


# ============================================================
# UDP
# ============================================================

function decode_joystick!(joystick, bytes)

    length(bytes) == 16 || return false

    # Verificar caracteres ASCII '0'–'9'
    @inbounds for byte in bytes
        0x30 <= byte <= 0x39 || return false
    end

    # Cada eje ocupa cuatro caracteres
    @inbounds for axis in 1:4

        i = 4 * (axis - 1)

        joystick.axes[axis] =
            1000.0 * (bytes[i + 1] - 0x30) +
             100.0 * (bytes[i + 2] - 0x30) +
              10.0 * (bytes[i + 3] - 0x30) +
                      (bytes[i + 4] - 0x30)
    end

    joystick.packets += 1

    return true
end


function receive_udp!(socket, joystick)

    while isopen(socket)

        try
            _, bytes = recvfrom(socket)
            decode_joystick!(joystick, bytes)

        catch error

            # Cerrar el socket interrumpe recvfrom.
            if isopen(socket)
                rethrow(error)
            end

            break
        end
    end

    return nothing
end


function start_udp!(joystick; port = 25000)

    socket = UDPSocket()

    bind(socket, ip"0.0.0.0", port) ||
        error("No se pudo abrir el puerto UDP $port")

    task = errormonitor(
        @async receive_udp!(socket, joystick)
    )

    # Permite que la Task entre inmediatamente en recvfrom.
    yield()

    println("Escuchando UDP en 0.0.0.0:$port")

    return socket, task
end


function stop_udp!(socket, task)

    if isopen(socket)
        close(socket)
    end

    try
        wait(task)
    catch
        # El cierre del socket puede interrumpir recvfrom.
    end

    return nothing
end


# ============================================================
# Normalización
# ============================================================

normalize_axis(value, config) =
    clamp(
        (value - config.center) / config.half_range,
        -1.0,
        1.0
    )


# ============================================================
# Funciones auxiliares
# ============================================================

smoothstep(x) = x^2 * (3.0 - 2.0x)


function limit_to_circle(x, y)

    radius = hypot(x, y)

    if radius > 1.0
        x /= radius
        y /= radius
    end

    return x, y
end


# ============================================================
# Soft cross-axis deadband
#
# Cerca de X se atenúa Y.
# Cerca de Y se atenúa X.
#
# La transición disminuye hacia el borde del joystick.
# ============================================================

function secondary_axis_gain(
    dominant,
    secondary,
    config
)

    shape =
        (1.0 - dominant)^config.axis_lock_power

    hard_limit =
        config.axis_lock_hard * shape

    soft_limit =
        config.axis_lock_soft * shape

    if secondary <= hard_limit
        return 0.0
    end

    if secondary >= soft_limit
        return 1.0
    end

    transition =
        (secondary - hard_limit) /
        (soft_limit - hard_limit)

    return smoothstep(transition)
end


function soft_axis_lock(x, y, config)

    abs_x = abs(x)
    abs_y = abs(y)

    if abs_x >= abs_y

        gain = secondary_axis_gain(
            abs_x,
            abs_y,
            config
        )

        y *= gain

    else

        gain = secondary_axis_gain(
            abs_y,
            abs_x,
            config
        )

        x *= gain
    end

    return x, y
end


# ============================================================
# Deadzone radial + zona de precisión
#
# Solo modifica la magnitud del vector.
# El ángulo se mantiene después del axis-lock.
# ============================================================

function radial_mapping(x, y, config)

    radius = hypot(x, y)

    if radius <= config.deadzone
        return 0.0, 0.0
    end

    mapped_radius = 0.0

    if radius <= config.precision_radius

        mapped_radius =
            config.precision_output *
            (radius - config.deadzone) /
            (config.precision_radius - config.deadzone)

    else

        mapped_radius =
            config.precision_output +
            (1.0 - config.precision_output) *
            (radius - config.precision_radius) /
            (1.0 - config.precision_radius)
    end

    scale = mapped_radius / radius

    return x * scale, y * scale
end


# ============================================================
# Procesamiento de un joystick 2D
# ============================================================

function map_stick(x, y, config)

    # Limita el dominio cuadrado al círculo unitario
    x, y = limit_to_circle(x, y)

    # Corrige movimientos laterales involuntarios
    x, y = soft_axis_lock(x, y, config)

    # Deadzone y sensibilidad central
    x, y = radial_mapping(x, y, config)

    return x, y
end


# ============================================================
# Mapeo de los cuatro ejes
#
# Por ahora:
#
# axes[1], axes[2] → roll, pitch
# axes[3], axes[4] → yaw, throttle
# ============================================================

function map_controls!(
    control,
    joystick,
    config
)

    axis_1 = normalize_axis(
        joystick.axes[1],
        config
    )

    axis_2 = normalize_axis(
        joystick.axes[2],
        config
    )

    axis_3 = normalize_axis(
        joystick.axes[3],
        config
    )

    axis_4 = normalize_axis(
        joystick.axes[4],
        config
    )

    roll, pitch = map_stick(
        axis_1,
        axis_2,
        config
    )

    yaw, throttle = map_stick(
        axis_3,
        axis_4,
        config
    )

    control.roll = roll
    control.pitch = pitch
    control.yaw = yaw
    control.throttle = throttle

    return nothing
end