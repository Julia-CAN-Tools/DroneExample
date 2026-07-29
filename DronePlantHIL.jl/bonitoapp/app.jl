#!/usr/bin/env julia
"""Plotly dashboard for the planar DronePlantHIL runtime."""

using SRTBonito

config = AppConfig(
    title="DronePlantHIL",
    port=8070,
    stream_port=9101,
    param_port=9100,
    include_reset=true,
    params=[
        ParamDef(key="m", label="m [kg]", min=0.1, max=10.0, step=0.1, default=1.0, group="Parameters"),
        ParamDef(key="I", label="I [kg*m²]", min=0.001, max=1.0, step=0.001, default=0.01, group="Parameters"),
        ParamDef(key="g", label="g [m/s²]", min=0.1, max=20.0, step=0.01, default=9.81, group="Parameters"),
        ParamDef(key="d", label="d [m]", min=0.01, max=1.0, step=0.01, default=0.2, group="Parameters"),
        ParamDef(key="y_0", label="Y₀ [m]", min=-10.0, max=10.0, step=0.1, default=0.0, group="Initial Conditions"),
        ParamDef(key="z_0", label="Z₀ [m]", min=0.0, max=20.0, step=0.1, default=0.0, group="Initial Conditions"),
        ParamDef(key="theta_0", label="θ₀ [rad]", min=-3.14, max=3.14, step=0.01, default=0.0, group="Initial Conditions"),
        ParamDef(key="vy_0", label="Vy₀ [m/s]", min=-10.0, max=10.0, step=0.1, default=0.0, group="Initial Conditions"),
        ParamDef(key="vz_0", label="Vz₀ [m/s]", min=-10.0, max=10.0, step=0.1, default=0.0, group="Initial Conditions"),
        ParamDef(key="omega_0", label="ω₀ [rad/s]", min=-10.0, max=10.0, step=0.1, default=0.0, group="Initial Conditions"),
        ParamDef(key="duration", label="Duration [s]", min=1.0, max=600.0, step=1.0, default=300.0, group="Experiment"),
    ],
    plots=[
        PlotDef(
            graph_id="drone-trajectory",
            title="Drone Trajectory",
            traces=[TraceDef(signal="can_state.Z", label="Y–Z path", mode=:linesscatter)],
            x_signal="can_state.Y",
            xaxis="Horizontal position Y [m]",
            yaxis="Vertical position Z [m]",
        ),
        PlotDef(
            graph_id="drone-pitch",
            title="Pitch Angle",
            traces=[TraceDef(signal="can_state.Theta", label="θ")],
            yaxis="Angle [rad]",
        ),
        PlotDef(
            graph_id="drone-velocities",
            title="Velocities",
            traces=[
                TraceDef(signal="can_state.Vy", label="Vy"),
                TraceDef(signal="can_state.Vz", label="Vz"),
                TraceDef(signal="can_state.Omega", label="ω"),
            ],
            yaxis="Velocity",
        ),
        PlotDef(
            graph_id="drone-thrusts",
            title="Applied Thrusts",
            traces=[
                TraceDef(signal="can_thrust.T1", label="T₁"),
                TraceDef(signal="can_thrust.T2", label="T₂"),
            ],
            yaxis="Thrust [N]",
        ),
    ],
)

server = serve_app(config)
wait(server)
