-- CoppeliaSim simulation script - UAV controller.
--
-- Requires the simROS2 plugin compiled with the mrs_msgs/msg/HwApi*Cmd interfaces (see README).

sim = require('sim')
simROS2 = require('simROS2')

-- | -------------------------- gains ------------------------- |

local attitude_gains = {8.0, 8.0, 8.0}
local attitude_rate_gains = {4.0, 4.0, 4.0}

-- | ----------------------- uav params ----------------------- |

local arm_length = 0.5
local body_height = 0.1

-- | -------------------------- mixer ------------------------- |

local allocation_matrix = {
    {-0.70711, -0.70711, -1, 1},
    {0.70711, 0.70711, -1, 1},
    {0.70711, -0.70711, 1, 1},
    {-0.70711, 0.70711, 1, 1},
}

-- the order matches the rows of the allocation matrix
local propeller_indices = {3, 1, 0, 2}
local rotor_dirs = {-1.0, -1.0, 1.0, 1.0}

-- | ----------------------- propulsion ----------------------- |

local force_constant = 0.0000049000
local torque_constant = 0.07
local rpm_min = 0
local rpm_max = 1000

-- | ------------------------ commands ------------------------ |

local cmd_types = {
    actuators_cmd = 'HwApiActuatorCmd',
    control_group_cmd = 'HwApiControlGroupCmd',
    attitude_rate_cmd = 'HwApiAttitudeRateCmd',
    attitude_cmd = 'HwApiAttitudeCmd',
    acceleration_hdg_rate_cmd = 'HwApiAccelerationHdgRateCmd',
    velocity_hdg_rate_cmd = 'HwApiVelocityHdgRateCmd',
}

-- #{ PID

local PID = {}
PID.__index = PID

function PID.new(kp, ki, kd)
    return setmetatable({kp = kp, ki = ki, kd = kd, last_error = 0, integral = 0}, PID)
end

function PID:control(reference, state, dt)

    local error = reference - state

    self.integral = self.integral + error * dt

    local difference = (error - self.last_error) / dt
    self.last_error = error

    return self.kp * error + self.kd * difference + self.ki * self.integral
end

-- #} end of PID

-- #{ linear algebra (3x3 matrices as R[row][col], 3-vectors as {x, y, z})

local function matTVec(R, v)
    return {
        R[1][1] * v[1] + R[2][1] * v[2] + R[3][1] * v[3],
        R[1][2] * v[1] + R[2][2] * v[2] + R[3][2] * v[3],
        R[1][3] * v[1] + R[2][3] * v[2] + R[3][3] * v[3],
    }
end

-- A^T * B
local function matTMat(A, B)
    local C = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}
    for i = 1, 3 do
        for j = 1, 3 do
            C[i][j] = A[1][i] * B[1][j] + A[2][i] * B[2][j] + A[3][i] * B[3][j]
        end
    end
    return C
end

local function cross(a, b)
    return {a[2] * b[3] - a[3] * b[2], a[3] * b[1] - a[1] * b[3], a[1] * b[2] - a[2] * b[1]}
end

local function dot(a, b)
    return a[1] * b[1] + a[2] * b[2] + a[3] * b[3]
end

local function scale(v, s)
    return {v[1] * s, v[2] * s, v[3] * s}
end

local function normalize(v)
    return scale(v, 1 / math.sqrt(dot(v, v)))
end

local function column(R, j)
    return {R[1][j], R[2][j], R[3][j]}
end

local function fromColumns(c1, c2, c3)
    return {
        {c1[1], c2[1], c3[1]},
        {c1[2], c2[2], c3[2]},
        {c1[3], c2[3], c3[3]},
    }
end

local function quatToMat(x, y, z, w)
    local n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return {
        {1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
        {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
        {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)},
    }
end

-- #} end of linear algebra

-- #{ getSensorData()

local function getSensorData()

    pose = sim.getObjectPose(uav_handle, sim.handle_world) -- {x, y, z, qx, qy, qz, qw}
    R = quatToMat(pose[4], pose[5], pose[6], pose[7])

    -- world frame, handleflag_axis is needed for the angular velocity to be the absolute rotation axis
    local lin, ang = sim.getObjectVelocity(uav_handle + sim.handleflag_axis)
    acc_world = vel_world and {(lin[1] - vel_world[1]) / dt, (lin[2] - vel_world[2]) / dt, (lin[3] - vel_world[3]) / dt} or {0, 0, 0}
    vel_world = lin
    vel_body = matTVec(R, lin)
    attitude_rate = matTVec(R, ang)
end

-- #} end of getSensorData()

-- --------------------------------------------------------------
-- |                     controller methods                     |
-- --------------------------------------------------------------

-- #{ velocityController()

local function velocityController(cmd)

    return {
        acceleration = {
            x = pid_vel_x:control(cmd.velocity.x, vel_world[1], dt),
            y = pid_vel_y:control(cmd.velocity.y, vel_world[2], dt),
            z = pid_vel_z:control(cmd.velocity.z, vel_world[3], dt),
        },
        heading_rate = cmd.heading_rate,
    }
end

-- #} end of velocityController()

-- #{ accelerationController()

local function accelerationController(cmd)

    local des_acc = cmd.acceleration

    local des_force = {des_acc.x * uav_mass, des_acc.y * uav_mass, (des_acc.z + 9.81) * uav_mass}

    local des_F_scalar = math.max(0, dot(des_force, column(R, 3)) / 4.0)

    local des_rpm = math.sqrt(des_F_scalar / force_constant)

    local des_throttle = (des_rpm - rpm_min) / (rpm_max - rpm_min)

    return des_force, cmd.heading_rate, des_throttle
end

-- #} end of accelerationController()

-- #{ so3Transform()

local function so3Transform(body_z, heading)

    local des_heading_vec = {math.cos(heading), math.sin(heading), 0}

    local z = normalize(body_z)
    local y = normalize(cross(z, des_heading_vec))
    local x = normalize(cross(y, z))

    return fromColumns(x, y, z)
end

-- #} end of so3Transform()

-- #{ attitudeErrorRates()

-- shared part of the attitude and the tilt controllers
local function attitudeErrorRates(des_R)

    -- the error 0.5 * (A - A^T) is antisymmetric, A = des_R^T * R
    local A = matTMat(des_R, R)

    return {
        attitude_gains[1] * (A[2][3] - A[3][2]) / 2.0,
        attitude_gains[2] * (A[3][1] - A[1][3]) / 2.0,
        attitude_gains[3] * (A[1][2] - A[2][1]) / 2.0,
    }
end

-- #} end of attitudeErrorRates()

-- #{ attitudeController()

local function attitudeController(cmd)

    local o = cmd.orientation
    local des_rate = attitudeErrorRates(quatToMat(o.x, o.y, o.z, o.w))

    return {
        body_rate = {x = des_rate[1], y = des_rate[2], z = des_rate[3]},
        throttle = cmd.throttle,
    }
end

-- #} end of attitudeController()

-- #{ tiltHdgRateController()

local function tiltHdgRateController(tilt, hdg_rate, throttle)

    local cur_heading = math.atan(R[2][1], R[1][1])

    local des_rate = attitudeErrorRates(so3Transform(tilt, cur_heading))

    -- TODO the heading rate should be converted to the intrinsic yaw rate
    return {
        body_rate = {x = des_rate[1], y = des_rate[2], z = des_rate[3] + hdg_rate},
        throttle = throttle,
    }
end

-- #} end of tiltHdgRateController()

-- #{ attitudeRateController()

local function attitudeRateController(cmd)

    local rate = cmd.body_rate

    return {
        roll = (rate.x - attitude_rate[1]) * attitude_rate_gains[1] * uav_inertia[1],
        pitch = (rate.y - attitude_rate[2]) * attitude_rate_gains[2] * uav_inertia[2],
        yaw = (rate.z - attitude_rate[3]) * attitude_rate_gains[3] * uav_inertia[3],
        throttle = cmd.throttle,
    }
end

-- #} end of attitudeRateController()

-- #{ mixer()

local function allocate(ctrl)
    local motors = {}
    for i = 1, 4 do
        local a = allocation_matrix[i]
        motors[i] = a[1] * ctrl[1] + a[2] * ctrl[2] + a[3] * ctrl[3] + a[4] * ctrl[4]
    end
    return motors
end

local function mixer(cmd)

    local ctrl = {cmd.roll, cmd.pitch, cmd.yaw, cmd.throttle}

    local motors = allocate(ctrl)

    local minimum = math.min(motors[1], motors[2], motors[3], motors[4])

    if minimum < 0.0 then
        for i = 1, 4 do
            motors[i] = motors[i] - minimum
        end
    end

    local maximum = math.max(motors[1], motors[2], motors[3], motors[4])

    -- desaturation
    if maximum > 1.0 then

        if ctrl[4] > 0.05 then

            local mean = (motors[1] + motors[2] + motors[3] + motors[4]) / 4.0

            for i = 1, 3 do
                ctrl[i] = ctrl[i] / (mean / ctrl[4])
            end

            motors = allocate(ctrl)

        else

            for i = 1, 4 do
                motors[i] = motors[i] / maximum
            end
        end
    end

    return {motors = motors}
end

-- #} end of mixer()

-- #{ control()

-- each command is turned into the lower-level one, down to the motor signals
local function control()

    if cmd.velocity_hdg_rate_cmd then
        cmd.acceleration_hdg_rate_cmd = velocityController(cmd.velocity_hdg_rate_cmd)
    end

    if cmd.acceleration_hdg_rate_cmd then
        cmd.attitude_rate_cmd = tiltHdgRateController(accelerationController(cmd.acceleration_hdg_rate_cmd))
    end

    if cmd.attitude_cmd then
        cmd.attitude_rate_cmd = attitudeController(cmd.attitude_cmd)
    end

    if cmd.attitude_rate_cmd then
        cmd.control_group_cmd = attitudeRateController(cmd.attitude_rate_cmd)
    end

    if cmd.control_group_cmd then
        cmd.actuators_cmd = mixer(cmd.control_group_cmd)
    end
end

-- #} end of control()

-- #{ applyMotorSignals()

local function applyMotorSignals()

    if not cmd.actuators_cmd then
        return
    end

    local body_z = column(R, 3)
    local motors = cmd.actuators_cmd.motors

    for i = 1, math.min(#motors, 4) do

        local rpm = motors[i] * (rpm_max - rpm_min) + rpm_min
        local force = force_constant * rpm * rpm
        local torque = torque_constant * force

        sim.addForceAndTorque(propeller_handles[i], scale(body_z, force), scale(body_z, rotor_dirs[i] * torque))
    end
end

-- #} end of applyMotorSignals()

-- #{ publishOdometry()

local function publishOdometry(stamp)

    simROS2.publish(publisher_odom, {
        header = {stamp = stamp, frame_id = 'world'},
        child_frame_id = 'fcu',
        pose = {
            pose = {
                position = {x = pose[1], y = pose[2], z = pose[3]},
                orientation = {x = pose[4], y = pose[5], z = pose[6], w = pose[7]},
            },
        },
        twist = {
            twist = {
                linear = {x = vel_body[1], y = vel_body[2], z = vel_body[3]},
                angular = {x = attitude_rate[1], y = attitude_rate[2], z = attitude_rate[3]},
            },
        },
    })
end

-- #} end of publishOdometry()

-- #{ publishImu()

local function publishImu(stamp)

    -- specific force, as measured by an accelerometer
    local acc = matTVec(R, {acc_world[1], acc_world[2], acc_world[3] + 9.81})

    simROS2.publish(publisher_imu, {
        header = {stamp = stamp, frame_id = 'fcu'},
        angular_velocity = {x = attitude_rate[1], y = attitude_rate[2], z = attitude_rate[3]},
        linear_acceleration = {x = acc[1], y = acc[2], z = acc[3]},
        orientation = {x = pose[4], y = pose[5], z = pose[6], w = pose[7]},
    })
end

-- #} end of publishImu()

-- --------------------------------------------------------------
-- |                     Coppelia callbacks                     |
-- --------------------------------------------------------------

-- #{ sysCall_init()

function sysCall_init()

    uav_handle = sim.getObject('..')

    local topic_prefix = '/coppelia_simulator/' .. sim.getObjectAlias(uav_handle) .. '/'

    propeller_handles = {}
    for i, idx in ipairs(propeller_indices) do
        propeller_handles[i] = sim.getObject('../propeller[' .. idx .. ']/respondable')
    end

    pid_vel_x = PID.new(1.0, 0.0, 0.1)
    pid_vel_y = PID.new(1.0, 0.0, 0.1)
    pid_vel_z = PID.new(1.0, 0.0, 0.1)

    dt = sim.getSimulationTimeStep()

    -- | ------------------------ dynamics ------------------------ |

    uav_mass = sim.getShapeMass(uav_handle) + 4 * sim.getShapeMass(propeller_handles[1])

    local inertia_xy = uav_mass * (3.0 * arm_length * arm_length + body_height * body_height) / 12.0
    uav_inertia = {inertia_xy, inertia_xy, (uav_mass * arm_length * arm_length) / 2.0}

    -- | -------------------------- ROS --------------------------- |

    -- a new command replaces all others, except that a velocity command
    -- keeps the acceleration command (it is overwritten by the velocity controller)
    for topic, msg_type in pairs(cmd_types) do
        simROS2.createSubscription(topic_prefix .. topic, 'mrs_msgs/msg/' .. msg_type, function(msg)
            if topic == 'velocity_hdg_rate_cmd' then
                cmd = {acceleration_hdg_rate_cmd = cmd.acceleration_hdg_rate_cmd, velocity_hdg_rate_cmd = msg}
            else
                cmd = {[topic] = msg}
            end
        end)
    end

    publisher_odom = simROS2.createPublisher(topic_prefix .. 'odometry', 'nav_msgs/msg/Odometry')
    publisher_imu = simROS2.createPublisher(topic_prefix .. 'imu', 'sensor_msgs/msg/Imu')

    -- zero-velocity command after start
    cmd = {velocity_hdg_rate_cmd = {velocity = {x = 0.0, y = 0.0, z = 0.0}, heading_rate = 0.0}}
end

-- #} end of sysCall_init()

-- #{ sysCall_actuation()

function sysCall_actuation()

    getSensorData()

    control()
    applyMotorSignals()

    local stamp = simROS2.getSimulationTime()

    publishImu(stamp)
    publishOdometry(stamp)
end

-- #} end of sysCall_actuation()
