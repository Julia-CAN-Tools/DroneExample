using SRTGateway.Profiles
units = Dict("y"=>"m","z"=>"m","theta"=>"rad","vy"=>"m/s","vz"=>"m/s",
    "omega"=>"rad/s","T1"=>"N","T2"=>"N","z_ref"=>"m","elapsed"=>"s",
    "running"=>"1","duration"=>"s")
save(joinpath(@__DIR__, "studio.json"), Dashboard("drone","Drone position control",units,[
    Metric("height","Altitude","z"), Metric("speed","Vertical velocity","vz"),
    Metric("error","Tracking error","z_ref","z"), Metric("tilt","Attitude","theta"),
    Scene("flight","Flight view","y","z","theta","T1","T2","z_ref";model="rotor",target=1.0),
    Series("alt","Altitude tracking","z","z_ref"), Trajectory("path","Flight path","y","z"),
    Series("force","Rotor thrust","T1","T2"), Series("vel","Linear velocity","vy","vz"),
    Series("rate","Angular velocity","omega")]))
