using StaticArrays


# ============================================================
# Configuración del controlador
#
# Arquitectura inicial:
#
# roll/pitch stick
#       ↓
# referencia angular
#       ↓
# controlador P de actitud
#       ↓
# referencia de velocidad angular
#       ↓
# controlador PI de velocidad
#       ↓
# momento deseado
#
# yaw entra directamente como referencia de velocidad.
#
# throttle está centrado en hover:
#
#   throttle =  0 → hover
#   throttle = +1 → ascenso
#   throttle = -1 → descenso fuerte
# ============================================================

struct ControlParams
    max_tilt::Float64
    max_yaw_rate::Float64

    throttle_authority::Float64

    angle_kp::SVector{2, Float64}

    rate_kp::Vec3
    rate_ki::Vec3

    integral_limit::Vec3
    moment_limit::Vec3
end


function ControlParams(;
    max_tilt = deg2rad(30.0),
    max_yaw_rate = deg2rad(120.0),

    # T = mg * (1 + authority * throttle)
    throttle_authority = 0.90,

    angle_kp = (5.0, 5.0),

    rate_kp = (0.12, 0.12, 0.08),
    rate_ki = (0.04, 0.04, 0.02),

    integral_limit = (0.30, 0.30, 0.20),
    moment_limit = (0.60, 0.60, 0.25)
)

    return ControlParams(
        Float64(max_tilt),
        Float64(max_yaw_rate),

        Float64(throttle_authority),

        SVector{2, Float64}(
            Float64(angle_kp[1]),
            Float64(angle_kp[2])
        ),

        Vec3(Float64.(rate_kp)),
        Vec3(Float64.(rate_ki)),

        Vec3(Float64.(integral_limit)),
        Vec3(Float64.(moment_limit))
    )
end


# ============================================================
# Estado interno del controlador
# ============================================================

mutable struct ControlState
    rate_integral::Vec3
end


ControlState() = ControlState(
    Vec3(0.0, 0.0, 0.0)
)


function reset_control!(
    state::ControlState
)

    state.rate_integral =
        Vec3(0.0, 0.0, 0.0)

    return nothing
end


# ============================================================
# Salida hacia la simulación
# ============================================================

mutable struct ActuatorCommand
    pwm::Vec4

    rotor_thrust_reference::Vec4

    collective_thrust_reference::Float64
    moment_reference_b::Vec3
    rate_reference_b::Vec3
end


ActuatorCommand() = ActuatorCommand(
    Vec4(0.0, 0.0, 0.0, 0.0),

    Vec4(0.0, 0.0, 0.0, 0.0),

    0.0,
    Vec3(0.0, 0.0, 0.0),
    Vec3(0.0, 0.0, 0.0)
)


# ============================================================
# Utilidades
# ============================================================

wrap_pi(angle) =
    mod(angle + π, 2.0 * π) - π


# ============================================================
# Matriz de asignación para configuración X
#
# Entrada:
#
#   [T, τx, τy, τz]
#
# Salida:
#
#   [T1, T2, T3, T4]
#
# Cada Ti es empuje positivo hacia arriba.
# ============================================================

function allocation_matrix(
    params::QuadParams
)

    a =
        params.arm / sqrt(2.0)

    yaw_ratio =
        params.drag_coefficient /
        params.thrust_coefficient

    return @SMatrix [
         1.0         1.0         1.0         1.0
        -a           -a           a           a
         a           -a          -a           a
         yaw_ratio   -yaw_ratio   yaw_ratio   -yaw_ratio
    ]
end


function allocate_rotor_thrust(
    collective_thrust::Float64,
    moment_b::Vec3,
    params::QuadParams
)

    desired_wrench = Vec4(
        collective_thrust,
        moment_b[1],
        moment_b[2],
        moment_b[3]
    )

    return allocation_matrix(params) \
           desired_wrench
end


# ============================================================
# Cálculo del momento de control
# ============================================================

function rate_control_moment(
    rate_error::Vec3,
    rate_integral::Vec3,
    config::ControlParams
)

    moment =
        config.rate_kp .* rate_error +
        config.rate_ki .* rate_integral

    return clamp.(
        moment,
        -config.moment_limit,
        config.moment_limit
    )
end


# ============================================================
# Control principal
# ============================================================

function update_control!(
    actuator::ActuatorCommand,
    controller_state::ControlState,

    quad_state::QuadState,
    input::ControlInput,

    quad_params::QuadParams,
    control_params::ControlParams,

    dt::Float64
)

    roll, pitch, _ =
        euler_angles(quad_state.q_nb)

    # --------------------------------------------------------
    # Referencias de actitud
    # --------------------------------------------------------

    roll_reference =
        control_params.max_tilt *
        clamp(input.roll, -1.0, 1.0)

    pitch_reference =
        control_params.max_tilt *
        clamp(input.pitch, -1.0, 1.0)

    roll_error =
        wrap_pi(roll_reference - roll)

    pitch_error =
        wrap_pi(pitch_reference - pitch)

    # --------------------------------------------------------
    # Lazo externo de actitud
    # --------------------------------------------------------

    rate_reference_b = Vec3(
        control_params.angle_kp[1] *
        roll_error,

        control_params.angle_kp[2] *
        pitch_error,

        control_params.max_yaw_rate *
        clamp(input.yaw, -1.0, 1.0)
    )

    # --------------------------------------------------------
    # Lazo interno de velocidad angular
    # --------------------------------------------------------

    rate_error =
        rate_reference_b -
        quad_state.omega_b

    integral_candidate =
        clamp.(
            controller_state.rate_integral +
            dt * rate_error,

            -control_params.integral_limit,
            control_params.integral_limit
        )

    moment_reference_b =
        rate_control_moment(
            rate_error,
            integral_candidate,
            control_params
        )

    # --------------------------------------------------------
    # Collective thrust
    #
    # El joystick está centrado en hover.
    # --------------------------------------------------------

    hover_thrust =
        quad_params.mass *
        quad_params.gravity

    throttle =
        clamp(input.throttle, -1.0, 1.0)

    collective_thrust_reference =
        hover_thrust *
        (
            1.0 +
            control_params.throttle_authority *
            throttle
        )

    max_total_thrust =
        4.0 * quad_params.max_rotor_thrust

    collective_thrust_reference =
        clamp(
            collective_thrust_reference,
            0.0,
            max_total_thrust
        )

    # --------------------------------------------------------
    # Mixer
    # --------------------------------------------------------

    raw_rotor_thrust =
        allocate_rotor_thrust(
            collective_thrust_reference,
            moment_reference_b,
            quad_params
        )

    saturated =
        any(raw_rotor_thrust .< 0.0) ||
        any(
            raw_rotor_thrust .>
            quad_params.max_rotor_thrust
        )

    # Antiwindup inicial:
    # si el mixer satura, no se integra durante este ciclo.
    if saturated

        integral_candidate =
            controller_state.rate_integral

        moment_reference_b =
            rate_control_moment(
                rate_error,
                integral_candidate,
                control_params
            )

        raw_rotor_thrust =
            allocate_rotor_thrust(
                collective_thrust_reference,
                moment_reference_b,
                quad_params
            )
    end

    controller_state.rate_integral =
        integral_candidate

    rotor_thrust_reference =
        clamp.(
            raw_rotor_thrust,
            0.0,
            quad_params.max_rotor_thrust
        )

    # --------------------------------------------------------
    # Empuje deseado → PWM
    #
    # T = kf * ω²
    # ω_target = PWM * ωmax
    #
    # Por lo tanto:
    #
    # PWM = sqrt(T / Tmax)
    # --------------------------------------------------------

    pwm =
        sqrt.(
            rotor_thrust_reference /
            quad_params.max_rotor_thrust
        )

    actuator.pwm =
        clamp.(pwm, 0.0, 1.0)

    actuator.rotor_thrust_reference =
        rotor_thrust_reference

    actuator.collective_thrust_reference =
        collective_thrust_reference

    actuator.moment_reference_b =
        moment_reference_b

    actuator.rate_reference_b =
        rate_reference_b

    return nothing
end