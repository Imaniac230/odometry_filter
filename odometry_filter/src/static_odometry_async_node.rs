use rclrs::{
    log_error, log_info, Context, CreateBasicExecutor, Executor, Publisher, RclrsErrorFilter,
    SpinOptions, Subscription,
};

pub struct StaticOdometryNode {
    _odometry_publisher: Publisher<nav_msgs::msg::Odometry>,
    _odometry_subscription: Subscription<nav_msgs::msg::Odometry>,
    _joint_states_subscription: Subscription<sensor_msgs::msg::JointState>,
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
        let _odometry_subscription =
            node.create_async_subscription::<nav_msgs::msg::Odometry, _>("input_odometry", {
                let node = node.clone();
                let worker = worker.clone();
                let _odometry_publisher = _odometry_publisher.clone();
                move |msg: nav_msgs::msg::Odometry| {
                    let node = node.clone();
                    let worker = worker.clone();
                    let _odometry_publisher = _odometry_publisher.clone();
                    async move {
                        if let Err(err) = worker
                            .run({
                                let node = node.clone();
                                move |data: &mut bool| {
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
                            })
                            .await
                        {
                            log_error!(
                                node.logger(),
                                "Failed to re-publish odometry (err: {}).",
                                err
                            );
                        }
                    }
                }
            })?;
        let _joint_states_subscription = node.create_async_subscription("joint_states", {
            let node = node.clone();
            let worker = worker.clone();
            move |msg: sensor_msgs::msg::JointState| {
                let node = node.clone();
                let worker = worker.clone();
                async move {
                    if let Err(err) = worker
                        .run({
                            move |data: &mut bool| {
                                *data = msg
                                    .velocity
                                    .iter()
                                    .all(|v| v.abs() <= joint_velocity_threshold);
                            }
                        })
                        .await
                    {
                        log_error!(
                            node.logger(),
                            "Failed to update joint state status (err: {}).",
                            err
                        );
                    }
                }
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
