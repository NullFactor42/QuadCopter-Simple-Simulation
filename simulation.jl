using LinearAlgebra
using StaticArrays


# ============================================================
# Tipos numéricos pequeños
# ============================================================

const Vec3 = SVector{3, Float64}
const Vec4 = SVector{4, Float64}
const Mat3 = SMatrix{3, 3, Float64, 9}


# ============================================================
# Convención de coordenadas
#
# Navegación NED:
#   X → norte / adelante
#   Y → este / derecha
#   Z → abajo
#
# Cuerpo FRD:
#   X → frente
#   Y → derecha
#   Z → abajo
#
# q_nb rota vectores desde BODY hacia NED.
#
# Orden de motores, vistos desde arriba:
#
#                 Frente (+X)
#
#             M4             M1
#          front-left     front-right
#
#             M3             M2
#           rear-left      rear-right
#
# M1 y M3: signo positivo de torque yaw
# M2 y M4: signo negativo de torque yaw
# ============================================================


# ============================================================
# Parámetros físicos
# ============================================================

struct QuadParams
    mass::Float64
    gravity::Float64
    arm::Float64

    inertia::Mat3
    inverse_inertia::Mat3

    max_rotor_speed::Float64
    thrust_coefficient::Float64
    drag_coefficient::Float64
    max_rotor_thrust::Float64

    motor_time_constant::Float64
end


function QuadParams(;
    mass = 1.4,
    gravity = 9.80665,
    arm = 0.283,

    # Valores iniciales aproximados.
    inertia_diagonal = (0.020, 0.020, 0.035),

    # Empuje total máximo / peso.
    thrust_to_weight = 2.5,

    # Velocidad máxima mecánica simulada.
    max_rotor_speed = 1000.0,

    # Q/T del rotor, expresado como longitud equivalente.
    yaw_torque_ratio = 0.020,

    # Respuesta mecánica del motor + hélice.
    motor_time_constant = 0.030
)

    jx, jy, jz = Float64.(inertia_diagonal)

    inertia = @SMatrix [
        jx   0.0  0.0
        0.0  jy   0.0
        0.0  0.0  jz
    ]

    max_rotor_thrust =
        Float64(thrust_to_weight) *
        Float64(mass) *
        Float64(gravity) / 4.0

    thrust_coefficient =
        max_rotor_thrust / Float64(max_rotor_speed)^2

    drag_coefficient =
        Float64(yaw_torque_ratio) * thrust_coefficient

    return QuadParams(
        Float64(mass),
        Float64(gravity),
        Float64(arm),

        inertia,
        inv(inertia),

        Float64(max_rotor_speed),
        thrust_coefficient,
        drag_coefficient,
        max_rotor_thrust,

        Float64(motor_time_constant)
    )
end


# ============================================================
# Estado físico
# ============================================================

mutable struct QuadState
    position_n::Vec3
    velocity_n::Vec3

    # Quaternion [w, x, y, z], BODY → NED.
    q_nb::Vec4

    # Velocidad angular expresada en BODY.
    omega_b::Vec3

    # Velocidad física de los cuatro rotores [rad/s].
    rotor_speed::Vec4
end


function QuadState(
    params::QuadParams;
    motors_at_hover = true
)

    initial_rotor_speed = if motors_at_hover
        sqrt(
            params.mass * params.gravity /
            (4.0 * params.thrust_coefficient)
        )
    else
        0.0
    end

    return QuadState(
        Vec3(0.0, 0.0, 0.0),
        Vec3(0.0, 0.0, 0.0),

        Vec4(1.0, 0.0, 0.0, 0.0),

        Vec3(0.0, 0.0, 0.0),

        Vec4(
            initial_rotor_speed,
            initial_rotor_speed,
            initial_rotor_speed,
            initial_rotor_speed
        )
    )
end


# ============================================================
# IMU ideal
# ============================================================

mutable struct IMUState
    specific_force_b::Vec3
    gyro_b::Vec3
end


IMUState() = IMUState(
    Vec3(0.0, 0.0, 0.0),
    Vec3(0.0, 0.0, 0.0)
)


# ============================================================
# Derivada completa del estado
# ============================================================

struct QuadDerivative
    position_n::Vec3
    velocity_n::Vec3
    q_nb::Vec4
    omega_b::Vec3
    rotor_speed::Vec4
end


# ============================================================
# Cuaterniones
# ============================================================

function normalize_quaternion(q::Vec4)

    magnitude = norm(q)

    if magnitude <= eps(Float64)
        return Vec4(1.0, 0.0, 0.0, 0.0)
    end

    return q / magnitude
end


function quaternion_product(
    q₁::Vec4,
    q₂::Vec4
)

    w₁, x₁, y₁, z₁ = q₁
    w₂, x₂, y₂, z₂ = q₂

    return Vec4(
        w₁*w₂ - x₁*x₂ - y₁*y₂ - z₁*z₂,
        w₁*x₂ + x₁*w₂ + y₁*z₂ - z₁*y₂,
        w₁*y₂ - x₁*z₂ + y₁*w₂ + z₁*x₂,
        w₁*z₂ + x₁*y₂ - y₁*x₂ + z₁*w₂
    )
end


function quaternion_derivative(
    q_nb::Vec4,
    omega_b::Vec3
)

    angular_quaternion = Vec4(
        0.0,
        omega_b[1],
        omega_b[2],
        omega_b[3]
    )

    return 0.5 * quaternion_product(
        q_nb,
        angular_quaternion
    )
end


function body_to_ned_matrix(q_raw::Vec4)

    q = normalize_quaternion(q_raw)

    w, x, y, z = q

    return @SMatrix [
        1.0 - 2.0*(y*y + z*z)   2.0*(x*y - w*z)         2.0*(x*z + w*y)
        2.0*(x*y + w*z)         1.0 - 2.0*(x*x + z*z)   2.0*(y*z - w*x)
        2.0*(x*z - w*y)         2.0*(y*z + w*x)         1.0 - 2.0*(x*x + y*y)
    ]
end


function euler_angles(q_raw::Vec4)

    q = normalize_quaternion(q_raw)

    w, x, y, z = q

    roll = atan(
        2.0 * (w*x + y*z),
        1.0 - 2.0 * (x*x + y*y)
    )

    pitch_argument =
        clamp(
            2.0 * (w*y - z*x),
            -1.0,
            1.0
        )

    pitch = asin(pitch_argument)

    yaw = atan(
        2.0 * (w*z + x*y),
        1.0 - 2.0 * (y*y + z*z)
    )

    return roll, pitch, yaw
end


# ============================================================
# Modelo de rotores
# ============================================================

function hover_rotor_speed(params::QuadParams)

    return sqrt(
        params.mass * params.gravity /
        (4.0 * params.thrust_coefficient)
    )
end


function hover_pwm(params::QuadParams)

    return hover_rotor_speed(params) /
           params.max_rotor_speed
end


function rotor_thrusts(
    state::QuadState,
    params::QuadParams
)

    omega_squared =
        state.rotor_speed .* state.rotor_speed

    return params.thrust_coefficient .* omega_squared
end


# ============================================================
# Fuerza y momento total en BODY
# ============================================================

function body_wrench(
    state::QuadState,
    params::QuadParams
)

    thrust = rotor_thrusts(state, params)

    t₁, t₂, t₃, t₄ = thrust

    total_thrust = t₁ + t₂ + t₃ + t₄

    # El empuje apunta hacia arriba.
    # Como BODY-Z apunta hacia abajo, la fuerza es negativa en Z.
    force_b = Vec3(
        0.0,
        0.0,
        -total_thrust
    )

    a = params.arm / sqrt(2.0)

    roll_moment =
        a * (-t₁ - t₂ + t₃ + t₄)

    pitch_moment =
        a * (t₁ - t₂ - t₃ + t₄)

    omega_squared =
        state.rotor_speed .* state.rotor_speed

    yaw_moment =
        params.drag_coefficient *
        (
            omega_squared[1] -
            omega_squared[2] +
            omega_squared[3] -
            omega_squared[4]
        )

    moment_b = Vec3(
        roll_moment,
        pitch_moment,
        yaw_moment
    )

    return force_b, moment_b, thrust
end


# ============================================================
# Dinámica 6DOF
# ============================================================

function state_derivative(
    state::QuadState,
    pwm::Vec4,
    params::QuadParams
)

    pwm_limited = clamp.(pwm, 0.0, 1.0)

    target_rotor_speed =
        params.max_rotor_speed .* pwm_limited

    rotor_speed_derivative =
        (
            target_rotor_speed -
            state.rotor_speed
        ) / params.motor_time_constant

    force_b, moment_b, _ =
        body_wrench(state, params)

    rotation_nb =
        body_to_ned_matrix(state.q_nb)

    gravity_n = Vec3(
        0.0,
        0.0,
        params.gravity
    )

    acceleration_n =
        rotation_nb * force_b / params.mass +
        gravity_n

    angular_momentum_b =
        params.inertia * state.omega_b

    gyroscopic_term =
        cross(
            state.omega_b,
            angular_momentum_b
        )

    angular_acceleration_b =
        params.inverse_inertia *
        (
            moment_b -
            gyroscopic_term
        )

    return QuadDerivative(
        state.velocity_n,
        acceleration_n,
        quaternion_derivative(
            state.q_nb,
            state.omega_b
        ),
        angular_acceleration_b,
        rotor_speed_derivative
    )
end


# ============================================================
# Integración
#
# Euler queda encapsulado aquí. Después se puede cambiar por
# RK4 o GLRK sin modificar control.jl ni main.jl.
# ============================================================

function step_simulation!(
    state::QuadState,
    pwm::Vec4,
    params::QuadParams,
    dt::Float64
)

    derivative =
        state_derivative(state, pwm, params)

    state.position_n =
        state.position_n +
        dt * derivative.position_n

    state.velocity_n =
        state.velocity_n +
        dt * derivative.velocity_n

    state.q_nb =
        normalize_quaternion(
            state.q_nb +
            dt * derivative.q_nb
        )

    state.omega_b =
        state.omega_b +
        dt * derivative.omega_b

    state.rotor_speed =
        clamp.(
            state.rotor_speed +
            dt * derivative.rotor_speed,
            0.0,
            params.max_rotor_speed
        )

    return nothing
end


# ============================================================
# IMU ideal
#
# El acelerómetro mide fuerza específica, no aceleración
# gravitacional directa.
# ============================================================

function update_imu!(
    imu::IMUState,
    state::QuadState,
    params::QuadParams
)

    force_b, _, _ =
        body_wrench(state, params)

    imu.specific_force_b =
        force_b / params.mass

    imu.gyro_b =
        state.omega_b

    return nothing
end