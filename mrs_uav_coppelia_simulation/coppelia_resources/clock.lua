-- CoppeliaSim simulation script - publishes /clock using the simROS2 plugin API.

sim = require('sim') -- used by simROS2.getSimulationTime()
simROS2 = require('simROS2')

function sysCall_init()

    publisher_clock = simROS2.createPublisher('/clock', 'rosgraph_msgs/msg/Clock')
end

function sysCall_sensing()

    simROS2.publish(publisher_clock, {clock = simROS2.getSimulationTime()})
end
