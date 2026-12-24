# Run this application with the SRTBonito project activated.
# The local MIL telemetry endpoint is read-only.
using SRTBonito
using Bonito
using Observables

const PLOTS = [
    PlotDef(graph_id="drone-trajectory", title="Drone trajectory",
            x_signal="y", xaxis="Horizontal position [m]", yaxis="Altitude [m]",
            traces=[TraceDef(signal="z",label="Y–Z path",mode=:linesscatter)]),
    PlotDef(graph_id="drone-altitude", title="Altitude tracking",
            x_signal="elapsed", yaxis="Altitude [m]",
            traces=[TraceDef(signal="z",label="Actual"),
                    TraceDef(signal="z_ref",label="Reference",linestyle=:dash)]),
    PlotDef(graph_id="drone-velocities", title="State velocities",
            x_signal="elapsed", yaxis="Velocity [m/s, rad/s]",
            traces=[TraceDef(signal="vy",label="Vy"),TraceDef(signal="vz",label="Vz"),
                    TraceDef(signal="omega",label="Angular velocity")]),
    PlotDef(graph_id="drone-thrusts", title="Rotor thrust",
            x_signal="elapsed", yaxis="Thrust [N]",
            traces=[TraceDef(signal="T1",label="T₁"),TraceDef(signal="T2",label="T₂")]),
]

function dashboard()
    client = TcpClient(host="127.0.0.1",stream_port=9101,param_port=0,maxlen=12500)
    app = App() do session::Session
        status = Observable("Waiting for local simulation")
        status_class = Observable("srt-status srt-status-idle")
        sidebar = DOM.div(
            DOM.h3("Drone • local MIL"),
            DOM.p("Live model-in-the-loop telemetry";style="font-size: 13px; color: #a0a0b0"),
            DOM.hr(),
            DOM.div(status; class=status_class),
            DOM.hr(),
            DOM.p("Reference: Y = 1 m, Z = 5 m";style="font-size: 13px"),
            DOM.p("100 Hz simulation • read-only plots";style="font-size: 13px; margin-top: 12px"),
            class="srt-sidebar")
        panels = [SRTBonito.build_plotly_panel(session, definition) for definition in PLOTS]
        grid = DOM.div((p[1] for p in panels)...; class="srt-plot-grid")
        Base.errormonitor(@async begin
            while !isready(session)
                sleep(0.05)
                session.status === Bonito.CLOSED && return
            end
            while isopen(session)
                try
                    SRTBonito.ensure_connected!(client)
                    for (_,panel) in panels
                        SRTBonito.update_plotly_panel!(panel,client;maxpoints=12500)
                    end
                    if get_latest(client,"elapsed") !== nothing
                        SRTBonito.update_status_obs!(client,status,status_class)
                    end
                    sleep(0.2)
                catch error
                    error isa InterruptException && rethrow()
                    @warn "Dashboard update failed" exception=error
                    sleep(0.5)
                end
            end
        end)
        DOM.div(SRTBonito.PLOTLY_JS,SRTBonito.dashboard_layout(sidebar,grid))
    end
    # Connect on server startup and retain the trace for a later browser session.
    timedwait(() -> SRTBonito.ensure_connected!(client),30.0;pollint=0.2) == :ok ||
        @warn "Telemetry unavailable at startup; the dashboard will retry when opened"
    server = Bonito.Server(app,"127.0.0.1",8070)
    @info "Drone dashboard" url="http://127.0.0.1:8070"
    try
        wait(server)
    finally
        SRTBonito.close!(client)
        close(server)
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    Base.exit_on_sigint(false)
    try
        dashboard()
    catch error
        error isa InterruptException || rethrow()
    end
end
