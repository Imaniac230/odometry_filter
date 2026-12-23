# Odometry Filter

A simple node that republishes the `input_odometry` topic to the `output_odometry` topic only if all `joint_states` topic velocities are below the `joint_velocity_threshold` parameter.
