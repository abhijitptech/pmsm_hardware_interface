#ifndef PMSM_HW_INTERFACE_PMSM_SYS_HPP
#define PMSM_HW_INTERFACE_PMSM_SYS_HPP

#include <map>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include "gz_ros2_control/gz_system_interface.hpp"

namespace pmsm_hw_interface
{
    using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

    class PmsmSysHw: public gz_ros2_control::GazeboSimSystemInterface
    {
        public:

            CallbackReturn on_init(const hardware_interface::HardwareInfo & system_info) override;

            CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

            std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

            std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

            bool initSim(
                rclcpp::Node::SharedPtr & model_nh,
                std::map<std::string, sim::Entity> & joints,
                const hardware_interface::HardwareInfo & hardware_info,
                sim::EntityComponentManager & _ecm,
                unsigned int update_rate) override;

            hardware_interface::return_type read(
                const rclcpp::Time & time,
                const rclcpp::Duration & period) override;

            hardware_interface::return_type write(
                const rclcpp::Time & time,
                const rclcpp::Duration & period) override;

            CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

        private:
            std::vector<double> hw_commands_vel_;
            std::vector<double> hw_filtered_vel_;
            std::vector<double> hw_states_pos_;
            std::vector<double> hw_states_vel_;
            std::vector<double> prev_quantized_pos_;
            std::vector<gz::sim::Entity> joint_entities_;
            gz::sim::EntityComponentManager * ecm_{nullptr};

            double tau_pmsm_{0.08};
            double max_wheel_vel_{15.0};
            double deadband_vel_{0.15};
            double encoder_ppr_{1024};
    };
}

#endif //PMSM_HW_INTERFACE_PMSM_SYS_HPP
