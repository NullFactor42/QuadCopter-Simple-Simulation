using GLMakie
using LinearAlgebra
using Printf


# ============================================================
# Configuración
# ============================================================

struct RenderConfig
    render_hz::Float64

    trajectory_seconds::Float64

    rotor_radius::Float64
    rotor_segments::Int

    camera_mode::Symbol

    third_person_distance::Float64
    third_person_height::Float64

    first_person_forward::Float64
    first_person_height::Float64
end


function RenderConfig(;
    render_hz = 30.0,

    trajectory_seconds = 20.0,

    rotor_radius = 0.12,
    rotor_segments = 32,

    camera_mode = :third_person,

    third_person_distance = 2.5,
    third_person_height = 1.2,

    first_person_forward = 0.15,
    first_person_height = 0.08
)

    camera_mode in (
        :free,
        :third_person,
        :first_person
    ) || error(
        "camera_mode debe ser :free, :third_person o :first_person"
    )

    return RenderConfig(
        Float64(render_hz),

        Float64(trajectory_seconds),

        Float64(rotor_radius),
        Int(rotor_segments),

        camera_mode,

        Float64(third_person_distance),
        Float64(third_person_height),

        Float64(first_person_forward),
        Float64(first_person_height)
    )
end


# ============================================================
# Estado del renderer
# ============================================================

mutable struct RenderState
    figure
    scene

    config::RenderConfig
    camera_mode::Symbol

    arms
    motors
    body_center
    front_indicator

    rotors

    trajectory
    trajectory_limit::Int

    telemetry
end


# ============================================================
# Conversión de coordenadas
#
# Simulación:
#   NED → X norte, Y este, Z abajo
#
# Render:
#   X, Y horizontales, Z arriba
# ============================================================

@inline function ned_to_render_vector(vector_n)

    return Vec3f(
        Float32(vector_n[1]),
        Float32(vector_n[2]),
        Float32(-vector_n[3])
    )
end


@inline function ned_to_render_point(vector_n)

    return Point3f(
        Float32(vector_n[1]),
        Float32(vector_n[2]),
        Float32(-vector_n[3])
    )
end


function body_to_render_point(
    state::QuadState,
    point_b::Vec3,
    rotation_nb = body_to_ned_matrix(state.q_nb)
)

    point_n =
        state.position_n +
        rotation_nb * point_b

    return ned_to_render_point(point_n)
end


# ============================================================
# Geometría estática
# ============================================================

function create_ground_grid!(
    scene;
    span = 10.0,
    spacing = 1.0
)

    points = Point3f[]

    for coordinate in -span:spacing:span

        push!(
            points,
            Point3f(-span, coordinate, 0.0),
            Point3f( span, coordinate, 0.0)
        )

        push!(
            points,
            Point3f(coordinate, -span, 0.0),
            Point3f(coordinate,  span, 0.0)
        )
    end

    linesegments!(
        scene,
        points;
        color = (:gray, 0.35),
        linewidth = 1
    )

    # Ejes globales
    world_axes = Point3f[
        Point3f(0, 0, 0),
        Point3f(1, 0, 0),

        Point3f(0, 0, 0),
        Point3f(0, 1, 0),

        Point3f(0, 0, 0),
        Point3f(0, 0, 1)
    ]

    linesegments!(
        scene,
        world_axes;
        color = [
            :red, :red,
            :green, :green,
            :blue, :blue
        ],
        linewidth = 3
    )

    return nothing
end


# ============================================================
# Creación del renderer
# ============================================================

function create_render(
    params::QuadParams;
    config = RenderConfig()
)

    GLMakie.activate!()

    figure = Figure(
        size = (1200, 800)
    )

    scene = LScene(
        figure[1, 1];

        show_axis = false,

        scenekw = (
            camera = cam3d!,
            backgroundcolor = RGBf(0.94, 0.96, 0.98),
            clear = true
        )
    )

    create_ground_grid!(
        scene;
        span = 10.0,
        spacing = 1.0
    )

    origin = Point3f(0, 0, 1)

    # --------------------------------------------------------
    # Observables
    # --------------------------------------------------------

    arms = Observable(
        fill(origin, 8)
    )

    motors = Observable(
        fill(origin, 4)
    )

    body_center = Observable(
        [origin]
    )

    front_indicator = Observable(
        fill(origin, 2)
    )

    rotors = ntuple(
        _ -> Observable(
            fill(
                origin,
                config.rotor_segments + 1
            )
        ),
        4
    )

    trajectory = Observable(
        Point3f[origin]
    )

    telemetry = Observable(
        "Inicializando simulación..."
    )

    # --------------------------------------------------------
    # Cuerpo del quadcopter
    # --------------------------------------------------------

    linesegments!(
        scene,
        arms;
        linewidth = 7,
        color = :gray25
    )

    cube = Rect3f(
        Vec3f(-0.5, -0.5, -0.5),
        Vec3f(1.0, 1.0, 1.0)
    )

    meshscatter!(
        scene,
        body_center;
        marker = cube,
        markersize = Vec3f(0.18, 0.12, 0.07),
        color = :gray15
    )

    meshscatter!(
        scene,
        motors;
        marker = cube,
        markersize = Vec3f(0.075, 0.075, 0.035),

        # M1/M3 y M2/M4 representan los dos sentidos
        # de rotación.
        color = [
            :red,
            :blue,
            :red,
            :blue
        ]
    )

    lines!(
        scene,
        front_indicator;
        linewidth = 8,
        color = :orange
    )

    # --------------------------------------------------------
    # Rotores
    # --------------------------------------------------------

    lines!(
        scene,
        rotors[1];
        linewidth = 3,
        color = (:red, 0.8)
    )

    lines!(
        scene,
        rotors[2];
        linewidth = 3,
        color = (:blue, 0.8)
    )

    lines!(
        scene,
        rotors[3];
        linewidth = 3,
        color = (:red, 0.8)
    )

    lines!(
        scene,
        rotors[4];
        linewidth = 3,
        color = (:blue, 0.8)
    )

    # --------------------------------------------------------
    # Trayectoria
    # --------------------------------------------------------

    lines!(
        scene,
        trajectory;
        linewidth = 2,
        color = (:black, 0.55)
    )

    # --------------------------------------------------------
    # Telemetría
    # --------------------------------------------------------

    Label(
        figure[2, 1],
        telemetry;

        tellwidth = false,
        halign = :left,
        justification = :left,
        fontsize = 17,
        padding = (12, 12, 8, 8)
    )

    rowgap!(figure.layout, 8)

    trajectory_limit = max(
        2,
        round(
            Int,
            config.trajectory_seconds *
            config.render_hz
        )
    )

    renderer = RenderState(
        figure,
        scene,

        config,
        config.camera_mode,

        arms,
        motors,
        body_center,
        front_indicator,

        rotors,

        trajectory,
        trajectory_limit,

        telemetry
    )

    # Cámara inicial
    update_cam!(
        scene.scene,

        Vec3f(3.0, -4.0, 2.5),
        Vec3f(0.0, 0.0, 0.8),
        Vec3f(0.0, 0.0, 1.0)
    )

    return renderer
end


# ============================================================
# Selección de cámara
# ============================================================

function set_camera_mode!(
    renderer::RenderState,
    mode::Symbol
)

    mode in (
        :free,
        :third_person,
        :first_person
    ) || error(
        "Modo de cámara inválido: $mode"
    )

    renderer.camera_mode = mode

    return nothing
end


function update_camera!(
    renderer::RenderState,
    state::QuadState
)

    mode = renderer.camera_mode

    mode == :free && return nothing

    rotation_nb =
        body_to_ned_matrix(state.q_nb)

    center =
        ned_to_render_vector(
            state.position_n
        )

    forward =
        ned_to_render_vector(
            rotation_nb *
            Vec3(1.0, 0.0, 0.0)
        )

    body_up =
        ned_to_render_vector(
            rotation_nb *
            Vec3(0.0, 0.0, -1.0)
        )

    forward_norm = norm(forward)

    if forward_norm > 1e-8
        forward /= forward_norm
    else
        forward = Vec3f(1.0, 0.0, 0.0)
    end

    body_up_norm = norm(body_up)

    if body_up_norm > 1e-8
        body_up /= body_up_norm
    else
        body_up = Vec3f(0.0, 0.0, 1.0)
    end

    if mode == :third_person

        # La cámara usa la dirección horizontal para que no
        # salte excesivamente al inclinar el quad.
        horizontal_forward = Vec3f(
            forward[1],
            forward[2],
            0.0
        )

        horizontal_norm =
            norm(horizontal_forward)

        if horizontal_norm > 1e-8
            horizontal_forward /=
                horizontal_norm
        else
            horizontal_forward =
                Vec3f(1.0, 0.0, 0.0)
        end

        eye =
            center -
            Float32(
                renderer.config.third_person_distance
            ) * horizontal_forward +
            Vec3f(
                0.0,
                0.0,
                Float32(
                    renderer.config.third_person_height
                )
            )

        lookat =
            center +
            0.35f0 * forward

        update_cam!(
            renderer.scene.scene,
            eye,
            lookat,
            Vec3f(0.0, 0.0, 1.0)
        )

    elseif mode == :first_person

        eye =
            center +
            Float32(
                renderer.config.first_person_forward
            ) * forward +
            Float32(
                renderer.config.first_person_height
            ) * body_up

        lookat =
            eye +
            2.0f0 * forward

        update_cam!(
            renderer.scene.scene,
            eye,
            lookat,
            body_up
        )
    end

    return nothing
end


# ============================================================
# Actualización de geometría
# ============================================================

function update_render_geometry!(
    renderer::RenderState,
    state::QuadState,
    params::QuadParams
)

    rotation_nb =
        body_to_ned_matrix(state.q_nb)

    center =
        ned_to_render_point(
            state.position_n
        )

    arm_coordinate =
        params.arm / sqrt(2.0)

    motor_positions_b = (
        # M1: front-right
        Vec3(
             arm_coordinate,
             arm_coordinate,
             0.0
        ),

        # M2: rear-right
        Vec3(
            -arm_coordinate,
             arm_coordinate,
             0.0
        ),

        # M3: rear-left
        Vec3(
            -arm_coordinate,
            -arm_coordinate,
             0.0
        ),

        # M4: front-left
        Vec3(
             arm_coordinate,
            -arm_coordinate,
             0.0
        )
    )

    motor_points = ntuple(
        index -> body_to_render_point(
            state,
            motor_positions_b[index],
            rotation_nb
        ),
        4
    )

    # --------------------------------------------------------
    # Brazos
    # --------------------------------------------------------

    arm_data = renderer.arms[]

    @inbounds for motor in 1:4

        arm_data[2*motor - 1] =
            center

        arm_data[2*motor] =
            motor_points[motor]
    end

    notify(renderer.arms)

    # --------------------------------------------------------
    # Centros de motores
    # --------------------------------------------------------

    motor_data = renderer.motors[]

    @inbounds for motor in 1:4
        motor_data[motor] =
            motor_points[motor]
    end

    notify(renderer.motors)

    # --------------------------------------------------------
    # Centro del cuerpo
    # --------------------------------------------------------

    renderer.body_center[][1] =
        center

    notify(renderer.body_center)

    # --------------------------------------------------------
    # Indicador frontal
    # --------------------------------------------------------

    front_point =
        body_to_render_point(
            state,
            Vec3(
                0.75 * params.arm,
                0.0,
                0.0
            ),
            rotation_nb
        )

    front_data =
        renderer.front_indicator[]

    front_data[1] = center
    front_data[2] = front_point

    notify(renderer.front_indicator)

    # --------------------------------------------------------
    # Círculos de los rotores
    # --------------------------------------------------------

    rotor_radius =
        renderer.config.rotor_radius

    rotor_segments =
        renderer.config.rotor_segments

    @inbounds for motor in 1:4

        rotor_data =
            renderer.rotors[motor][]

        motor_position_b =
            motor_positions_b[motor]

        for index in 0:rotor_segments

            angle =
                2.0 * π *
                index /
                rotor_segments

            rotor_point_b =
                motor_position_b +
                Vec3(
                    rotor_radius * cos(angle),
                    rotor_radius * sin(angle),
                    0.0
                )

            rotor_data[index + 1] =
                body_to_render_point(
                    state,
                    rotor_point_b,
                    rotation_nb
                )
        end

        notify(
            renderer.rotors[motor]
        )
    end

    return center
end


# ============================================================
# Trayectoria
# ============================================================

function update_trajectory!(
    renderer::RenderState,
    center::Point3f
)

    points =
        renderer.trajectory[]

    push!(
        points,
        center
    )

    if length(points) >
       renderer.trajectory_limit

        deleteat!(
            points,
            1
        )
    end

    notify(
        renderer.trajectory
    )

    return nothing
end


# ============================================================
# Telemetría
# ============================================================

function update_telemetry!(
    renderer::RenderState,

    state::QuadState,
    actuator::ActuatorCommand,
    input::ControlInput,

    simulation_time::Float64;

    speed = 1.0,
    lag_ms = 0.0,
    udp_rate = 0.0,
    overruns = 0
)

    roll, pitch, yaw =
        euler_angles(state.q_nb)

    altitude =
        -state.position_n[3]

    renderer.telemetry[] = @sprintf(
    """Sim: %7.2f s   Speed: %5.3fx   Lag: %+7.2f ms   UDP: %6.1f pkt/s   Overruns: %d
    Posición NED: [%+7.3f, %+7.3f, %+7.3f] m   Altitud: %+7.3f m
    Actitud: roll=%+7.2f°  pitch=%+7.2f°  yaw=%+7.2f°   ω=[%+6.2f, %+6.2f, %+6.2f] rad/s
    Input: roll=%+5.2f  pitch=%+5.2f  yaw=%+5.2f  throttle=%+5.2f
    PWM: [%5.3f, %5.3f, %5.3f, %5.3f]   Cámara: %s""",

        simulation_time,
        speed,
        lag_ms,
        udp_rate,
        overruns,

        state.position_n[1],
        state.position_n[2],
        state.position_n[3],
        altitude,

        rad2deg(roll),
        rad2deg(pitch),
        rad2deg(yaw),

        state.omega_b[1],
        state.omega_b[2],
        state.omega_b[3],

        input.roll,
        input.pitch,
        input.yaw,
        input.throttle,

        actuator.pwm[1],
        actuator.pwm[2],
        actuator.pwm[3],
        actuator.pwm[4],

        string(renderer.camera_mode)
    )

    return nothing
end


# ============================================================
# Actualización principal del render
# ============================================================

function update_render!(
    renderer::RenderState,

    state::QuadState,
    params::QuadParams,

    actuator::ActuatorCommand,
    input::ControlInput,

    simulation_time::Float64;

    speed = 1.0,
    lag_ms = 0.0,
    udp_rate = 0.0,
    overruns = 0
)

    center =
        update_render_geometry!(
            renderer,
            state,
            params
        )

    update_trajectory!(
        renderer,
        center
    )

    update_camera!(
        renderer,
        state
    )

    update_telemetry!(
        renderer,

        state,
        actuator,
        input,

        simulation_time;

        speed = speed,
        lag_ms = lag_ms,
        udp_rate = udp_rate,
        overruns = overruns
    )

    return nothing
end