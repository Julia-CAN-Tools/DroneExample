# Model adapters and simulation factories.
struct Controller <: AbstractSystem
    command::DC.ThrustCommand
    reference::DC.DroneReference
    params::DC.DroneControllerParams
end
function SystemSimulator.control_step!(c::Controller,x,u,params,dt)
    state = (y=x[1],z=x[2],theta=x[3],vy=x[4],vz=x[5],omega=x[6])
    DC.control!(c.command,state,c.reference,c.params)
    u[1],u[2] = c.command.T1,c.command.T2
    nothing
end

struct Plant{I} <: AbstractSystem
    integrator::I
end
function SystemSimulator.control_step!(p::Plant,u,x,params,dt)
    DP.set_thrust!(p.integrator,u[1],u[2])
    DP.step!(p.integrator)
    copyto!(x.values,p.integrator.u)
    nothing
end

make_controller(c) = Controller(DC.ThrustCommand(),
    DC.DroneReference(y=c.reference.y,z=c.reference.z),c.controller)
make_plant(c) = Plant(DP.init_integrator(state=c.initial_state,parameters=c.plant,dt=c.dt))
