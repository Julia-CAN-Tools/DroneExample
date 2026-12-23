# Ordered model and transport signal definitions shared by all processes.
const REGISTRY = SignalRegistry([
    SignalGroup(:plant_state,:plant,["y","z","theta","vy","vz","omega"],
                ["m","m","rad","m/s","m/s","rad/s"]),
    SignalGroup(:controller_command,:controller,["T1","T2"],["N","N"]),
    SignalGroup(:reference,:scenario,["ref_y","ref_z"],["m","m"])
])

# A host needs only two groups: its own output and one received input. The
# received schema matches the peer's output, but its owner is the local gateway.
function role_groups(role)
    role == :plant && return (:plant_state, :controller_command_rx)
    role == :controller && return (:controller_command, :plant_state_rx)
    throw(ArgumentError("role must be :plant or :controller"))
end

function deployment_registry(role)
    output, input = role_groups(role)
    remote = role == :plant ? :controller_command : :plant_state
    local_group = only(g for g in REGISTRY.groups if g.name == output)
    remote_group = only(g for g in REGISTRY.groups if g.name == remote)
    received = SignalGroup(input, :gateway, remote_group.names, remote_group.units)
    SignalRegistry([local_group, received])
end

const DEPLOYMENT_CAPACITY = 1024

create_session(role) = SharedMemoryBus(deployment_registry(role); capacity=DEPLOYMENT_CAPACITY)
attach_session(role,path,session) =
    attach_bus(path,deployment_registry(role),session; capacity=DEPLOYMENT_CAPACITY)
