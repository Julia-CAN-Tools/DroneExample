module DroneControllerHIL

import CANInterface as CI
import DroneController as DC
import J1939Parser as CP
import SystemSimulator as SS

include("catalogs.jl")
include("watchdog.jl")
include("system.jl")
include("runtime.jl")

export THRUST_CMD_MESSAGES,
       STATE_OUTPUT_MESSAGES,
       SequenceWatchdog,
       DroneControllerSystem,
       ControllerHILConfig,
       build_runtime,
       prepare_safe_output!,
       safe_shutdown!,
       run!

end
