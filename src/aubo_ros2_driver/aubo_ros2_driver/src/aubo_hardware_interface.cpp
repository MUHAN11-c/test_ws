#include "aubo_hardware_interface.h"
#include <pluginlib/class_list_macros.hpp>
#include "rclcpp/rclcpp.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include <ctime>
namespace aubo_driver {

/**
 * @brief AuboHardwareInterface 类的析构函数。
 *
 * 在对象销毁时调用 stopServoMode() 来停止伺服模式。
 */
AuboHardwareInterface::~AuboHardwareInterface()
{
    stopServoMode();
}

/**
 * @brief 激活硬件接口，连接并初始化机器人。
 *
 * @return 如果初始化成功，则返回 true；否则返回 false。
 */
bool AuboHardwareInterface::OnActive()
{
    // 从硬件参数中获取机器人 IP 地址
    const std::string robot_ip_ = info_.hardware_parameters["robot_ip"];
    // 创建 RPC 客户端实例
    rpc_client_ = std::make_shared<RpcClient>();

    // 设置 RPC 请求超时时间
    rpc_client_->setRequestTimeout(1000);
    // 连接到 RPC 服务
    rpc_client_->connect(robot_ip_, 30004);
    // 登录 RPC 服务
    rpc_client_->login("aubo", "123456");

    // 创建 RTDE 客户端实例
    rtde_client_ = std::make_shared<RtdeClient>();
    // 连接到 RTDE 服务
    rtde_client_->connect(robot_ip_, 30010);
    // 登录 RTDE 服务
    rtde_client_->login("aubo", "123456");
    // 设置 RTDE 主题以接收机器人消息
    int topic = rtde_client_->setTopic(false, { "R1_message" }, 200, 0);
    if (topic < 0) {
        std::cout << "Set topic fail!" << std::endl;
    }
    // 订阅主题并处理接收到的消息
    rtde_client_->subscribe(topic, [](InputParser &parser) {
        arcs::common_interface::RobotMsgVector msgs;
        msgs = parser.popRobotMsgVector();
        for (size_t i = 0; i < msgs.size(); i++) {
            // auto &msg = msgs[i];
        }
    });
    // 获取机器人名称
    robot_name_ = rpc_client_->getRobotNames().front();

    // 设置机器人硬件自定义参数
    rpc_client_->getRobotInterface(robot_name_)
    ->getRobotConfig()
    ->setHardwareCustomParameters("[joint_func] \n vff_enable = false\n");

    std::cout << "vff_enable = false" << std::endl;

    // 设置 RTDE 输入
    setInput(rtde_client_);

    // 配置 RTDE 订阅
    configSubscribe(rtde_client_);

    // 启动伺服模式
    startServoMode();

    return true;
}

/**
 * @brief ros2_control 的初始化函数。
 *
 * @param system_info 包含硬件信息的结构体。
 * @return 如果初始化成功，则返回 CallbackReturn::SUCCESS；否则返回 CallbackReturn::ERROR。
 */
hardware_interface::CallbackReturn AuboHardwareInterface::on_init(
    const hardware_interface::HardwareInfo &system_info)
{
    // 调用基类的 on_init 函数
    if (hardware_interface::SystemInterface::on_init(system_info) !=
        hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    info_ = system_info;
    initialized_ = false;

    // 检查每个关节的命令和状态接口是否符合预期
    for (const hardware_interface::ComponentInfo &joint : info_.joints) {
        // 检查命令接口数量
        if (joint.command_interfaces.size() != 2) {
            RCLCPP_FATAL(
                rclcpp::get_logger("RRBotSystemPositionOnlyHardware"),
                "Joint '%s' has %zu command interfaces found. 1 expected.",
                joint.name.c_str(), joint.command_interfaces.size());
            return hardware_interface::CallbackReturn::ERROR;
        }

        // 检查命令接口的名称是否为 "position"
        if (joint.command_interfaces[0].name !=
            hardware_interface::HW_IF_POSITION) {
            RCLCPP_FATAL(
                rclcpp::get_logger("RRBotSystemPositionOnlyHardware"),
                "Joint '%s' have %s command interfaces found. '%s' expected.",
                joint.name.c_str(), joint.command_interfaces[0].name.c_str(),
                hardware_interface::HW_IF_POSITION);
            return hardware_interface::CallbackReturn::ERROR;
        }

        // 检查状态接口数量
        if (joint.state_interfaces.size() != 2) {
            RCLCPP_FATAL(rclcpp::get_logger("RRBotSystemPositionOnlyHardware"),
                         "Joint '%s' has %zu state interface. 1 expected.",
                         joint.name.c_str(), joint.state_interfaces.size());
            return hardware_interface::CallbackReturn::ERROR;
        }

        // 检查状态接口的名称是否为 "position"
        if (joint.state_interfaces[0].name !=
            hardware_interface::HW_IF_POSITION) {
            RCLCPP_FATAL(rclcpp::get_logger("RRBotSystemPositionOnlyHardware"),
                         "Joint '%s' have %s state interface. '%s' expected.",
                         joint.name.c_str(),
                         joint.state_interfaces[0].name.c_str(),
                         hardware_interface::HW_IF_POSITION);
            return hardware_interface::CallbackReturn::ERROR;
        }
    }

    return hardware_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief ros2_control 的激活函数。
 *
 * @param previous_state 先前的生命周期状态。
 * @return 如果激活成功，则返回 CallbackReturn::SUCCESS。
 */
hardware_interface::CallbackReturn AuboHardwareInterface::on_activate(
    const rclcpp_lifecycle::State &previous_state)
{
    RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"),
                "Starting ...please wait...");
    // 激活硬件，连接机器人
    OnActive();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    // 读取机器人实际关节位置
    readActualQ();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // 如果尚未初始化，则将当前关节位置设置为指令位置
    if (!initialized_) {
        aubo_position_commands_ = actual_q_copy_;
        initialized_ = true;
    }
    return hardware_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief 导出状态接口。
 *
 * @return 包含关节位置和速度的状态接口向量。
 */
std::vector<hardware_interface::StateInterface>
AuboHardwareInterface::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> state_interfaces;
    for (std::size_t i = 0; i < info_.joints.size(); ++i) {
        // 导出位置状态接口
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            info_.joints[i].name, hardware_interface::HW_IF_POSITION,
            &actual_q_copy_[i]));
        // 导出速度状态接口
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            info_.joints[i].name, hardware_interface::HW_IF_VELOCITY,
            &joint_velocity_copy_[i]));
    }

    return state_interfaces;
}

/**
 * @brief 导出命令接口。
 *
 * @return 包含关节位置和速度的命令接口向量。
 */
std::vector<hardware_interface::CommandInterface>
AuboHardwareInterface::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> command_interfaces;
    for (std::size_t i = 0; i < info_.joints.size(); ++i) {
        // 导出位置命令接口
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            info_.joints[i].name, hardware_interface::HW_IF_POSITION,
            &aubo_position_commands_[i]));
        // 导出速度命令接口
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            info_.joints[i].name, hardware_interface::HW_IF_VELOCITY,
            &aubo_velocity_commands_[i]));
    }

    return command_interfaces;
}

/**
 * @brief ros2_control 的读取函数。
 *
 * @param time 当前时间。
 * @param period 控制周期。
 * @return 返回 return_type::OK。
 */
hardware_interface::return_type AuboHardwareInterface::read(
    const rclcpp::Time &time, const rclcpp::Duration &period)
{
    // 读取机器人实际关节位置
    readActualQ();
    // 如果尚未初始化，则将当前关节位置设置为指令位置
    if (!initialized_) {
        aubo_position_commands_ = actual_q_copy_;
        initialized_ = true;
    }

    return hardware_interface::return_type::OK;
}

/**
 * @brief ros2_control 的写入函数。
 *
 * @param time 当前时间。
 * @param period 控制周期。
 * @return 如果写入成功，则返回 return_type::OK；否则返回 return_type::ERROR。
 */
hardware_interface::return_type AuboHardwareInterface::write(
    const rclcpp::Time &time, const rclcpp::Duration &period)
{
    // 检查机器人是否处于可以接收运动指令的有效状态
    if (robot_mode_ == RobotModeType::Running && (safety_mode_ == 
        SafetyModeType::Normal || safety_mode_ == SafetyModeType::ReducedMode)) {
        try {
            // 发送伺服关节指令
            Servoj(aubo_position_commands_);
        } catch (const std::exception &e) {
        }
    }else{
        // 机器人状态异常，记录警告信息
        RCLCPP_WARN_STREAM(
            rclcpp::get_logger("AuboHardwareInterface"),
            "Robot not in valid state for motion command. Plz check&fix robot status firstly then restart driver"
            << "robot_mode_: " << static_cast<int>(robot_mode_)
            << ", safety_mode_: " << static_cast<int>(safety_mode_));

        return hardware_interface::return_type::ERROR;
    }

    return hardware_interface::return_type::OK;
}

/**
 * @brief 从 RTDE 数据中读取实际的关节位置和速度。
 */
void AuboHardwareInterface::readActualQ()
{
    // 使用互斥锁保护对共享数据的访问
    {
        std::unique_lock<std::mutex> lck(rtde_mtx_);
        // 复制关节位置
        actual_q_copy_[0] = actual_q_[0];
        actual_q_copy_[1] = actual_q_[1];
        actual_q_copy_[2] = actual_q_[2];
        actual_q_copy_[3] = actual_q_[3];
        actual_q_copy_[4] = actual_q_[4];
        actual_q_copy_[5] = actual_q_[5];

        // 复制关节速度
        joint_velocity_copy_[0] = joint_velocity_[0];
        joint_velocity_copy_[1] = joint_velocity_[1];
        joint_velocity_copy_[2] = joint_velocity_[2];
        joint_velocity_copy_[3] = joint_velocity_[3];
        joint_velocity_copy_[4] = joint_velocity_[4];
        joint_velocity_copy_[5] = joint_velocity_[5];
    }
}

/**
 * @brief 检查伺服模式是否已启动。
 *
 * @return 如果伺服模式已启动，则返回 true。
 */
bool AuboHardwareInterface::isServoModeStart()
{
    return servo_mode_start_;
}

/**
 * @brief 启动伺服模式。
 *
 * @return 如果成功，则返回 0；如果失败，则返回 -1。
 */
int AuboHardwareInterface::startServoMode()
{
    if (servo_mode_start_) {
        return 0;
    }
    // 获取机器人名称
    auto robot_name = rpc_client_->getRobotNames().front();

    // 开启伺服模式
    rpc_client_->getRobotInterface(robot_name)
        ->getMotionControl()
        ->setServoModeSelect(1);
    int i = 0;
    // 等待伺服模式成功开启
    while (!rpc_client_->getRobotInterface(robot_name)
                ->getMotionControl()
                ->getServoModeSelect()) {
        if (i++ > 5) {
            std::cout << "Servo Mode enable fail! Servo Mode is "
                      << rpc_client_->getRobotInterface(robot_name)
                             ->getMotionControl()
                             ->getServoModeSelect()
                      << std::endl;
            return -1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    servo_mode_start_ = true;
    return 0;
}

/**
 * @brief 停止伺服模式。
 *
 * @return 如果成功，则返回 0；如果失败，则返回 -1。
 */
int AuboHardwareInterface::stopServoMode()
{
    if (!servo_mode_start_) {
        return 0;
    }
    // 获取机器人名称
    auto robot_name = rpc_client_->getRobotNames().front();

    // 等待机器人状态稳定
    while (!rpc_client_->getRobotInterface(robot_name)
                ->getRobotState()
                ->isSteady()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    // 关闭伺服模式
    int i = 0;
    rpc_client_->getRobotInterface(robot_name)
        ->getMotionControl()
        ->setServoModeSelect(0);
    // 等待伺服模式成功关闭
    while (rpc_client_->getRobotInterface(robot_name)
               ->getMotionControl()
               ->getServoModeSelect()) {
        if (i++ > 5) {
            std::cout << "Servo Mode disable fail! Servo Mode is "
                      << rpc_client_->getRobotInterface(robot_name)
                             ->getMotionControl()
                             ->getServoModeSelect()
                      << std::endl;
            return -1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    std::cout << "Servoj end" << std::endl;
    servo_mode_start_ = false;
    return 0;
}

/**
 * @brief 发送伺服关节指令。
 *
 * @param joint_position_command 目标关节位置指令。
 * @return 总是返回 0。
 */
int AuboHardwareInterface::Servoj(
    const std::array<double, 6> joint_position_command)
{
    // 获取机器人名称
    auto robot_name = rpc_client_->getRobotNames().front();

    std::vector<double> traj(6, 0);
    for (size_t i = 0; i < traj.size(); i++) {
        traj[i] = joint_position_command[i];
    }
    
    // 如果伺服模式未开启，则先开启
    if(!rpc_client_->getRobotInterface(robot_name)
                ->getMotionControl()
                ->getServoModeSelect()){
                
        rpc_client_->getRobotInterface(robot_name)
        ->getMotionControl()
        ->setServoModeSelect(1);           
    }
    // 循环发送 servoJoint 指令，直到成功
    while (true) {
        int servoJoint_num = rpc_client_->getRobotInterface(robot_name)
                                ->getMotionControl()
                                ->servoJoint(traj, 0.2, 0.2, 0.01, 0.1, 200);
        if(servoJoint_num != 2){
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    return 0;
}

/**
 * @brief 设置 RTDE 输入。
 *
 * @param cli RTDE 客户端指针。
 */
void AuboHardwareInterface::setInput(RtdeClientPtr cli)
{
    // 设置并发布整数和位寄存器输入
    int topic4 = cli->setTopic(
        true,
        { "input_bit_registers0_to_31", "input_bit_registers32_to_63",
          "input_bit_registers64_to_127", "input_int_registers_0" },
        1, 5);
    RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"), "topic4: %d", topic4);

    std::vector<int> value = { 0x00ff, 0x00, 0x00, 44 };
    cli->publish(
        5, [value](arcs::aubo_sdk::OutputBuilder &ro) { ro.push(value); });

    // 设置并发布浮点数和双精度浮点数输入
    int topic5 = cli->setTopic(
        true, { "input_float_registers_0", "input_double_registers_1" }, 1, 6);
    RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"), "topic5: %d", topic5);

    std::vector<double> value2 = { 3.1, 4.1 };
    cli->publish(
        6, [value2](arcs::aubo_sdk::OutputBuilder &ro) { ro.push(value2); });
}

/**
 * @brief 配置 RTDE 订阅以接收机器人状态。
 *
 * @param cli RTDE 客户端指针。
 */
void AuboHardwareInterface::configSubscribe(RtdeClientPtr cli)
{
    // 设置要订阅的 RTDE 主题
    int topic1 = cli->setTopic(
        false,
        { "R1_actual_q", "R1_actual_qd", "R1_robot_mode", "R1_safety_mode",
          "runtime_state", "line_number", "R1_actual_TCP_pose" },
        500, 0);
    // 订阅主题并设置回调函数来处理接收到的数据
    cli->subscribe(topic1, [this](InputParser &parser) {
        std::unique_lock<std::mutex> lck(rtde_mtx_);
        actual_q_ = parser.popVectorDouble();
        joint_velocity_ = parser.popVectorDouble();
        robot_mode_ = parser.popRobotModeType();
        safety_mode_ = parser.popSafetyModeType();
        runtime_state_ = parser.popRuntimeState();
        line_ = parser.popInt32();
        actual_TCP_pose_ = parser.popVectorDouble();
    });
}
} // namespace aubo_driver

// 将 AuboHardwareInterface 类导出为 ros2_control 的 SystemInterface 插件
PLUGINLIB_EXPORT_CLASS(aubo_driver::AuboHardwareInterface,
                       hardware_interface::SystemInterface)