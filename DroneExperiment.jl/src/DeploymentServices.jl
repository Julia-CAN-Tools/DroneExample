const COMMAND_CATALOG = THRUST_CMD_MESSAGES
# The default deployment cap is the nominal 1 kg drone controller limit
# (5 * 1 kg * 9.81 m/s²). Configure the same cap on both gateways if changed.
const DEFAULT_LIMITS = (0.0, 49.05)

gateway_routes(bus,role;limits=DEFAULT_LIMITS) =
    SRTExperiments.gateway_routes(bus,role;role_groups,state_catalog=STATE_OUTPUT_MESSAGES,
                                  command_catalog=COMMAND_CATALOG,limits)

run_gateway!(bus,role;limits=DEFAULT_LIMITS,kwargs...) =
    SRTExperiments.run_gateway!(bus,role;role_groups,state_catalog=STATE_OUTPUT_MESSAGES,
                                command_catalog=COMMAND_CATALOG,limits,kwargs...)
