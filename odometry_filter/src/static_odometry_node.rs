use rclrs::{
    log_error, log_info, Context, CreateBasicExecutor, Executor, Publisher, RclrsErrorFilter,
    SpinOptions, WorkerSubscription,
};

pub struct StaticOdometryNode {
    _odometry_publisher: Publisher<nav_msgs::msg::Odometry>,
    _odometry_subscription: WorkerSubscription<nav_msgs::msg::Odometry, bool>,
    _joint_states_subscription: WorkerSubscription<sensor_msgs::msg::JointState, bool>,
}
impl StaticOdometryNode {
    fn new(executor: &Executor) -> anyhow::Result<Self> {
        let node = executor.create_node("static_odometry")?;
        log_info!(node.logger(), "Starting the '{}' node.", node.name());

        let joint_velocity_threshold = node
            .declare_parameter("joint_velocity_threshold")
            .default(0.1)
            .mandatory()?
            .get();

        let worker = node.create_worker(bool::default());

        log_info!(node.logger(), "Creating odometry re-publisher.");
        let _odometry_publisher = node.create_publisher("output_odometry")?;

        log_info!(node.logger(), "Creating subscribers.");
        let _odometry_subscription = worker.create_subscription("input_odometry", {
            let node = node.clone();
            let _odometry_publisher = _odometry_publisher.clone();
            move |data: &mut bool, msg: nav_msgs::msg::Odometry| {
                if *data {
                    if let Err(err) = _odometry_publisher.publish(msg) {
                        log_error!(
                            node.logger(),
                            "Failed to re-publish odometry (err: {}).",
                            err
                        );
                    }
                }
            }
        })?;
        let _joint_states_subscription = worker.create_subscription("joint_states", {
            move |data: &mut bool, msg: sensor_msgs::msg::JointState| {
                *data = msg
                    .velocity
                    .iter()
                    .all(|v| v.abs() <= joint_velocity_threshold);
            }
        })?;

        log_info!(node.logger(), "Node configured.");

        Ok(Self {
            _odometry_publisher,
            _odometry_subscription,
            _joint_states_subscription,
        })
    }
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let mut executor = Context::default_from_env()?.create_basic_executor();

    let _node = StaticOdometryNode::new(&executor)?;

    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}
