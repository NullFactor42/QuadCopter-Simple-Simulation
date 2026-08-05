using Printf


# ============================================================
# Archivos del proyecto
# ============================================================

include(
    joinpath(
        @__DIR__,
        "input.jl"
    )
)

include(
    joinpath(
        @__DIR__,
        "simulation.jl"
    )
)

include(
    joinpath(
        @__DIR__,
        "control.jl"
    )
)

include(
    joinpath(
        @__DIR__,
        "render.jl"
    )
)


# ============================================================
# Configuración general
# ============================================================

struct RuntimeConfig
    physics_hz::Int
    control_hz::Int
    render_hz::Float64

    report_hz::Float64

    udp_port::Int

    initial_altitude::Float64
    camera_mode::Symbol
end


function RuntimeConfig(;
    physics_hz = 4000,
    control_hz = 1000,
    render_hz = 30.0,

    report_hz = 1.0,

    udp_port = 25000,

    initial_altitude = 1.0,
    camera_mode = :third_person
)

    physics_hz > 0 ||
        error("physics_hz debe ser positivo")

    control_hz > 0 ||
        error("control_hz debe ser positivo")

    physics_hz % control_hz == 0 ||
        error(
            "physics_hz debe ser múltiplo entero de control_hz"
        )

    render_hz > 0.0 ||
        error("render_hz debe ser positivo")

    report_hz > 0.0 ||
        error("report_hz debe ser positivo")

    return RuntimeConfig(
        Int(physics_hz),
        Int(control_hz),
        Float64(render_hz),

        Float64(report_hz),

        Int(udp_port),

        Float64(initial_altitude),
        camera_mode
    )
end


# ============================================================
# Métricas de ejecución
# ============================================================

mutable struct RuntimeStats
    speed::Float64
    lag_ms::Float64
    udp_rate::Float64

    overruns::Int
end


RuntimeStats() = RuntimeStats(
    1.0,
    0.0,
    0.0,
    0
)


# ============================================================
# Espera hasta un instante monotónico
#
# Para 4 kHz no conviene usar solamente sleep(0.00025),
# porque la resolución del scheduler del SO puede ser mayor.
#
# yield() permite que se ejecuten:
#   - la tarea UDP;
#   - eventos de GLMakie;
#   - otras tareas cooperativas.
# ============================================================

function wait_until_ns(
    target_ns::UInt64
)

    while true

        current_ns =
            time_ns()

        current_ns >= target_ns &&
            return nothing

        remaining_ns =
            target_ns - current_ns

        if remaining_ns > 2_000_000

            # Dormir una parte del intervalo largo y conservar
            # margen antes del objetivo.
            sleep(
                Float64(
                    remaining_ns -
                    1_000_000
                ) / 1e9
            )

        else

            # En intervalos cortos, ceder ejecución sin pedir
            # un sleep completo al sistema operativo.
            yield()
        end
    end
end


# ============================================================
# Loop principal
# ============================================================

function run_simulation!(
    runtime::RuntimeConfig,

    joystick::JoystickState,
    input_config::InputConfig,
    control_input::ControlInput,

    quad_params::QuadParams,
    quad_state::QuadState,

    imu::IMUState,

    control_params::ControlParams,
    controller_state::ControlState,
    actuator::ActuatorCommand,

    renderer::RenderState
)

    physics_dt =
        1.0 / runtime.physics_hz

    control_dt =
        1.0 / runtime.control_hz

    render_dt =
        1.0 / runtime.render_hz

    control_divider =
        runtime.physics_hz ÷
        runtime.control_hz

    physics_period_ns =
        round(
            UInt64,
            1e9 / runtime.physics_hz
        )

    report_period_ns =
        round(
            UInt64,
            1e9 / runtime.report_hz
        )

    stats =
        RuntimeStats()

    step_index = 0
    simulation_time = 0.0

    next_render_time = 0.0

    start_wall_ns =
        time_ns()

    last_report_ns =
        start_wall_ns

    last_report_simulation_time =
        0.0

    last_packet_count =
        joystick.packets

    println()
    println("Simulación iniciada")
    println(
        "Physics: ",
        runtime.physics_hz,
        " Hz | Control: ",
        runtime.control_hz,
        " Hz | Render: ",
        runtime.render_hz,
        " Hz"
    )
    println(
        "Cámara: ",
        renderer.camera_mode
    )
    println()

    while isopen(renderer.figure.scene)

        # ----------------------------------------------------
        # Control e IMU
        # ----------------------------------------------------

        if step_index % control_divider == 0

            # Lectura ZOH del último paquete válido.
            map_controls!(
                control_input,
                joystick,
                input_config
            )

            update_imu!(
                imu,
                quad_state,
                quad_params
            )

            update_control!(
                actuator,
                controller_state,

                quad_state,
                control_input,

                quad_params,
                control_params,

                control_dt
            )
        end

        # ----------------------------------------------------
        # Física
        # ----------------------------------------------------

        step_simulation!(
            quad_state,
            actuator.pwm,
            quad_params,
            physics_dt
        )

        step_index += 1

        simulation_time =
            step_index *
            physics_dt

        # ----------------------------------------------------
        # Render
        #
        # No exige que 4000/30 sea entero. El acumulador
        # alternará automáticamente entre 133 y 134 pasos.
        # ----------------------------------------------------

        if simulation_time >=
           next_render_time

            update_render!(
                renderer,

                quad_state,
                quad_params,

                actuator,
                control_input,

                simulation_time;

                speed = stats.speed,
                lag_ms = stats.lag_ms,
                udp_rate = stats.udp_rate,
                overruns = stats.overruns
            )

            next_render_time +=
                render_dt
        end

        # ----------------------------------------------------
        # Diagnóstico
        # ----------------------------------------------------

        current_ns =
            time_ns()

        if current_ns -
           last_report_ns >=
           report_period_ns

            wall_interval =
                Float64(
                    current_ns -
                    last_report_ns
                ) / 1e9

            simulation_interval =
                simulation_time -
                last_report_simulation_time

            current_packet_count =
                joystick.packets

            stats.speed =
                simulation_interval /
                wall_interval

            stats.udp_rate =
                (
                    current_packet_count -
                    last_packet_count
                ) / wall_interval

            total_wall_time =
                Float64(
                    current_ns -
                    start_wall_ns
                ) / 1e9

            stats.lag_ms =
                (
                    total_wall_time -
                    simulation_time
                ) * 1000.0

            @printf(
                "\rSim %7.2f s | Wall %7.2f s | Speed %6.3fx | Lag %+8.2f ms | UDP %6.1f pkt/s | Overruns %d",
                simulation_time,
                total_wall_time,
                stats.speed,
                stats.lag_ms,
                stats.udp_rate,
                stats.overruns
            )

            flush(stdout)

            last_report_ns =
                current_ns

            last_report_simulation_time =
                simulation_time

            last_packet_count =
                current_packet_count
        end

        # ----------------------------------------------------
        # Pacing
        # ----------------------------------------------------

        target_ns =
            start_wall_ns +
            UInt64(step_index) *
            physics_period_ns

        current_ns =
            time_ns()

        # Un overrun requiere estar atrasado más de un periodo
        # físico completo. Un pequeño error sub-periodo solo
        # aparece como jitter normal del scheduler.
        if current_ns >
           target_ns +
           physics_period_ns

            stats.overruns += 1

            # Como no existe espera en este caso, ceder una vez
            # evita bloquear la tarea UDP durante el catch-up.
            yield()

        else

            wait_until_ns(
                target_ns
            )
        end
    end

    println()
    println("Ventana cerrada. Simulación detenida.")

    return nothing
end


# ============================================================
# Inicialización
# ============================================================

function main()

    runtime =
        RuntimeConfig(
            physics_hz = 4000,
            control_hz = 1000,
            render_hz = 30.0,

            report_hz = 1.0,

            udp_port = 25000,

            initial_altitude = 1.0,

            # :free
            # :third_person
            # :first_person
            camera_mode = :third_person
        )

    # --------------------------------------------------------
    # Entrada
    # --------------------------------------------------------

    joystick =
        JoystickState()

    input_config =
        InputConfig()

    control_input =
        ControlInput()

    # --------------------------------------------------------
    # Planta física
    # --------------------------------------------------------

    quad_params =
        QuadParams(
            mass = 1.4,
            arm = 0.283,

            inertia_diagonal = (
                0.020,
                0.020,
                0.035
            ),

            thrust_to_weight = 2.5,

            max_rotor_speed = 1000.0,

            yaw_torque_ratio = 0.020,

            motor_time_constant = 0.030
        )

    quad_state =
        QuadState(
            quad_params;
            motors_at_hover = true
        )

    # En NED, una posición Z negativa significa estar sobre
    # el origen del mundo.
    quad_state.position_n =
        Vec3(
            0.0,
            0.0,
            -runtime.initial_altitude
        )

    imu =
        IMUState()

    # --------------------------------------------------------
    # Controlador
    # --------------------------------------------------------

    control_params =
        ControlParams(
            max_tilt = deg2rad(30.0),

            max_yaw_rate =
                deg2rad(120.0),

            throttle_authority = 0.90,

            angle_kp = (
                5.0,
                5.0
            ),

            rate_kp = (
                0.12,
                0.12,
                0.08
            ),

            rate_ki = (
                0.04,
                0.04,
                0.02
            ),

            integral_limit = (
                0.30,
                0.30,
                0.20
            ),

            moment_limit = (
                0.60,
                0.60,
                0.25
            )
        )

    controller_state =
        ControlState()

    actuator =
        ActuatorCommand()

    # Calcular la primera salida antes de iniciar la física.
    update_imu!(
        imu,
        quad_state,
        quad_params
    )

    update_control!(
        actuator,
        controller_state,

        quad_state,
        control_input,

        quad_params,
        control_params,

        1.0 / runtime.control_hz
    )

    # --------------------------------------------------------
    # Renderer
    # --------------------------------------------------------

    render_config =
        RenderConfig(
            render_hz =
                runtime.render_hz,

            trajectory_seconds =
                20.0,

            rotor_radius =
                0.12,

            rotor_segments =
                32,

            camera_mode =
                runtime.camera_mode,

            third_person_distance =
                2.5,

            third_person_height =
                1.2,

            first_person_forward =
                0.15,

            first_person_height =
                0.08
        )

    renderer =
        create_render(
            quad_params;
            config = render_config
        )

    # --------------------------------------------------------
    # UDP
    # --------------------------------------------------------

    socket, udp_task =
        start_udp!(
            joystick;
            port = runtime.udp_port
        )

    try

        display(
            renderer.figure
        )

        # Permite que GLMakie abra y registre la ventana antes
        # de comprobar isopen.
        yield()

        update_render!(
            renderer,

            quad_state,
            quad_params,

            actuator,
            control_input,

            0.0
        )

        GC.gc()

        run_simulation!(
            runtime,

            joystick,
            input_config,
            control_input,

            quad_params,
            quad_state,

            imu,

            control_params,
            controller_state,
            actuator,

            renderer
        )

    catch error

        if error isa InterruptException

            println()
            println(
                "Simulación interrumpida por el usuario."
            )

        else

            println()
            println(
                "Error durante la simulación:"
            )

            showerror(
                stderr,
                error,
                catch_backtrace()
            )

            println()

            rethrow(error)
        end

    finally

        stop_udp!(
            socket,
            udp_task
        )
    end

    return nothing
end


main()