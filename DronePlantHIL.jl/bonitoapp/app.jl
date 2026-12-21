#!/usr/bin/env julia
"""Plotly dashboard for the planar Drone HIL runtime."""

using SRTBonito

config = AppConfig(
    title="Drone HIL",
    port=8070,
    endpoints=[
        EndpointConfig(name=:plant, param_port=9100, stream_port=9101),
        EndpointConfig(name=:controller, param_port=9300, stream_port=9301,
            ready_when=Dict("input_fresh"=>1.0),
            stopped_when=Dict("can_thrust.T1"=>0.0, "can_thrust.T2"=>0.0)),
    ],
    experiment=ExperimentConfig(duration=300.0),
    include_reset=true,
    params=[
        ParamDef(endpoint=:plant, key="m", label="m [kg]", min=0.1, max=10.0, step=0.1, default=1.0, group="Parameters"),
        ParamDef(endpoint=:plant, key="I", label="I [kg*m²]", min=0.001, max=1.0, step=0.001, default=0.01, group="Parameters"),
        ParamDef(endpoint=:plant, key="g", label="g [m/s²]", min=0.1, max=20.0, step=0.01, default=9.81, group="Parameters"),
        ParamDef(endpoint=:plant, key="d", label="d [m]", min=0.01, max=1.0, step=0.01, default=0.2, group="Parameters"),
        ParamDef(endpoint=:plant, key="y_0", label="Y₀ [m]", min=-10.0, max=10.0, step=0.1, default=0.0, group="Initial Conditions"),
        ParamDef(endpoint=:plant, key="z_0", label="Z₀ [m]", min=0.0, max=20.0, step=0.1, default=0.0, group="Initial Conditions"),
        ParamDef(endpoint=:plant, key="theta_0", label="θ₀ [rad]", min=-3.14, max=3.14, step=0.01, default=0.0, group="Initial Conditions"),
        ParamDef(endpoint=:plant, key="vy_0", label="Vy₀ [m/s]", min=-10.0, max=10.0, step=0.1, default=0.0, group="Initial Conditions"),
        ParamDef(endpoint=:plant, key="vz_0", label="Vz₀ [m/s]", min=-10.0, max=10.0, step=0.1, default=0.0, group="Initial Conditions"),
        ParamDef(endpoint=:plant, key="omega_0", label="ω₀ [rad/s]", min=-10.0, max=10.0, step=0.1, default=0.0, group="Initial Conditions"),
        ParamDef(endpoint=:plant, key="duration", label="Duration [s]", min=1.0, max=600.0, step=1.0, default=300.0, group="Experiment"),
        ParamDef(endpoint=:controller, key="kp_z", label="Vertical gain", min=0.0, max=20.0, step=0.1, default=5.0, group="Controller"),
        ParamDef(endpoint=:controller, key="z_ref", label="Target Z [m]", min=0.0, max=20.0, step=0.1, default=5.0, group="Controller"),
    ],
    plots=[
        PlotDef(
            graph_id="drone-trajectory",
            title="Drone Trajectory",
            traces=[TraceDef(endpoint=:plant, signal="can_state.Z", label="Y–Z path", mode=:linesscatter)],
            x_signal="can_state.Y",
            xaxis="Horizontal position Y [m]",
            yaxis="Vertical position Z [m]",
        ),
        PlotDef(
            graph_id="drone-altitude",
            title="Altitude",
            x_signal="elapsed",
            traces=[
                TraceDef(endpoint=:plant, signal="can_state.Z", label="Actual"),
                TraceDef(endpoint=:controller, signal="z_ref", label="Reference", linestyle=:dash),
            ],
            yaxis="Height [m]",
        ),
        PlotDef(
            graph_id="drone-velocities",
            title="Velocities",
            x_signal="elapsed",
            traces=[
                TraceDef(endpoint=:plant, signal="can_state.Vy", label="Vy"),
                TraceDef(endpoint=:plant, signal="can_state.Vz", label="Vz"),
                TraceDef(endpoint=:plant, signal="can_state.Omega", label="ω"),
            ],
            yaxis="Velocity",
        ),
        PlotDef(
            graph_id="drone-thrusts",
            title="Applied Thrusts",
            x_signal="elapsed",
            traces=[
                TraceDef(endpoint=:plant, signal="can_thrust.T1", label="T₁"),
                TraceDef(endpoint=:plant, signal="can_thrust.T2", label="T₂"),
            ],
            yaxis="Thrust [N]",
        ),
    ],
)

if abspath(PROGRAM_FILE) == @__FILE__
    wait(serve_app(config))
end
