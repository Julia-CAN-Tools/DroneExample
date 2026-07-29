# DronePlant

The planar drone equations use the standard DifferentialEquations integrator
interface:

```julia
using DronePlant

p = DroneParameters()
hover = ThrustInput(T1=p.m * p.g / 2, T2=p.m * p.g / 2)
integrator = init_integrator(thrust=hover, parameters=p, dt=0.001)

step!(integrator)
state = integrator.u
```

`state` has the named fields `y`, `z`, `theta`, `vy`, `vz`, and `omega`.
