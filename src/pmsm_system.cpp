#include "pmsm_hardware_interface/pmsm_system.hpp"

#include <algorithm>
#include <cmath>

#include "gz/sim/components/JointPosition.hh"
#include "gz/sim/components/JointVelocityCmd.hh"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace pmsm_hw_interface
{
    CallbackReturn PmsmSysHw::on_init(const hardware_interface::HardwareInfo & system_info)
    {

        if (gz_ros2_control::GazeboSimSystemInterface::on_init(system_info) != CallbackReturn::SUCCESS)
            {
                return CallbackReturn::ERROR;
            }

        if(info_.hardware_parameters.count("tau_pmsm"))
            {
                tau_pmsm_ = std::stod(info_.hardware_parameters.at("tau_pmsm"));
            }

        if(info_.hardware_parameters.count("max_wheel_vel"))
            {
                max_wheel_vel_ = std::stod(info_.hardware_parameters.at("max_wheel_vel"));
            }

        if(info_.hardware_parameters.count("deadband_vel"))
            {
                deadband_vel_ = std::stod(info_.hardware_parameters.at("deadband_vel"));
            }

        if(info_.hardware_parameters.count("encoder_ppr"))
            {
                encoder_ppr_ = std::stod(info_.hardware_parameters.at("encoder_ppr"));
            }

        hw_commands_vel_.resize(info_.joints.size());
        hw_filtered_vel_.resize(info_.joints.size());
        hw_states_pos_.resize(info_.joints.size());
        hw_states_vel_.resize(info_.joints.size());
        joint_entities_.resize(info_.joints.size());
        prev_quantized_pos_.resize(info_.joints.size());

        return CallbackReturn::SUCCESS;
    }

    std::vector<hardware_interface::StateInterface> PmsmSysHw::export_state_interfaces()
    {
        std::vector<hardware_interface::StateInterface> state_interfaces;

        for (size_t i=0; i<info_.joints.size(); ++i)
        {
            state_interfaces.emplace_back(
                info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_states_pos_[i]
            );
            state_interfaces.emplace_back(
                info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_states_vel_[i]
            );
        }

        return state_interfaces;
    }

    std::vector<hardware_interface::CommandInterface> PmsmSysHw::export_command_interfaces()
    {
        std::vector<hardware_interface::CommandInterface> command_interfaces;

        for (size_t i=0; i<info_.joints.size(); ++i)
        {
            command_interfaces.emplace_back(
                info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_vel_[i]
            );
        }

        return command_interfaces;
    }

    bool PmsmSysHw::initSim(
        rclcpp::Node::SharedPtr & model_nh,
        std::map<std::string, sim::Entity> & joints,
        const hardware_interface::HardwareInfo & hardware_info,
        sim::EntityComponentManager & _ecm,
        unsigned int update_rate)
        {

            ecm_ = &_ecm;
            joint_entities_.resize(hardware_info.joints.size());

            for (size_t i=0; i<hardware_info.joints.size(); ++i )
                {
                    const std::string & name = hardware_info.joints[i].name;
                    if (joints.find(name) == joints.end())
                        {
                            RCLCPP_ERROR(model_nh->get_logger(), "Joint [%s] not found in Gazebo", name.c_str());
                            return false;
                        }

                    joint_entities_[i]=joints.at(name);

                    if (!ecm_->EntityHasComponentType(joint_entities_[i], gz::sim::components::JointPosition::typeId))
                        {
                            ecm_->CreateComponent(joint_entities_[i], gz::sim::components::JointPosition());
                        }

                    if (!ecm_->EntityHasComponentType(joint_entities_[i], gz::sim::components::JointVelocityCmd::typeId))
                        {
                            ecm_->CreateComponent(joint_entities_[i], gz::sim::components::JointVelocityCmd({0.0}));
                        }
                }

            return true;
        }

    hardware_interface::return_type PmsmSysHw::read(
        const rclcpp::Time & time,
        const rclcpp::Duration & period)
        {
            double dT = period.seconds();
            double tick_to_rad = (2.0 * M_PI) / (4.0 * encoder_ppr_);

            for (size_t i=0; i<info_.joints.size(); ++i)
            {
                auto pos_comp = ecm_->Component<gz::sim::components::JointPosition>(joint_entities_[i]);

                if (pos_comp && !pos_comp->Data().empty())
                {
                    double raw_pos = pos_comp->Data()[0];

                    double quantized_pos = std::round(raw_pos / tick_to_rad) * tick_to_rad;

                    hw_states_pos_[i] = quantized_pos;

                    if (dT > 1e-6)
                    {
                        hw_states_vel_[i] = (quantized_pos - prev_quantized_pos_[i])/dT;
                    }

                    prev_quantized_pos_[i] = quantized_pos;
                }
            }

            return hardware_interface::return_type::OK;
        }

    hardware_interface::return_type PmsmSysHw::write(
        const rclcpp::Time & time,
        const rclcpp::Duration & period)    
        {
            double dT = period.seconds();
            double alpha = dT/(dT + tau_pmsm_);

            for (size_t i=0; i<info_.joints.size(); ++i)
            {
                double cmd = hw_commands_vel_[i];

                if (std::abs(cmd) < deadband_vel_) cmd = 0.0;

                if (cmd > max_wheel_vel_) cmd = max_wheel_vel_;

                if (cmd < -max_wheel_vel_) cmd = -max_wheel_vel_;

                hw_filtered_vel_[i] = hw_filtered_vel_[i] + alpha*(cmd - hw_filtered_vel_[i]);

                ecm_->SetComponentData<gz::sim::components::JointVelocityCmd>(
                    joint_entities_[i], {hw_filtered_vel_[i]}
                );
            }

            return hardware_interface::return_type::OK;
        }

    CallbackReturn PmsmSysHw::on_activate(const rclcpp_lifecycle::State & previous_state)
    {
        std::fill(hw_commands_vel_.begin(), hw_commands_vel_.end(), 0.0);
        std::fill(hw_filtered_vel_.begin(), hw_filtered_vel_.end(), 0.0);
        std::fill(hw_states_pos_.begin(), hw_states_pos_.end(), 0.0);
        std::fill(hw_states_vel_.begin(), hw_states_vel_.end(), 0.0);
        std::fill(prev_quantized_pos_.begin(), prev_quantized_pos_.end(), 0.0);

        return CallbackReturn::SUCCESS;
    }

    CallbackReturn PmsmSysHw::on_deactivate(const rclcpp_lifecycle::State & previous_state)
    {
        std::fill(hw_commands_vel_.begin(), hw_commands_vel_.end(), 0.0);
        std::fill(hw_filtered_vel_.begin(), hw_filtered_vel_.end(), 0.0);
        std::fill(hw_states_pos_.begin(), hw_states_pos_.end(), 0.0);
        std::fill(hw_states_vel_.begin(), hw_states_vel_.end(), 0.0);
        std::fill(prev_quantized_pos_.begin(), prev_quantized_pos_.end(), 0.0);

        return CallbackReturn::SUCCESS;
    }

    CallbackReturn PmsmSysHw::on_configure(const rclcpp_lifecycle::State & previous_state)
    {
        std::fill(hw_commands_vel_.begin(), hw_commands_vel_.end(), 0.0);
        std::fill(hw_filtered_vel_.begin(), hw_filtered_vel_.end(), 0.0);
        std::fill(hw_states_pos_.begin(), hw_states_pos_.end(), 0.0);
        std::fill(hw_states_vel_.begin(), hw_states_vel_.end(), 0.0);
        std::fill(prev_quantized_pos_.begin(), prev_quantized_pos_.end(), 0.0);

        return CallbackReturn::SUCCESS;      
    }
}

PLUGINLIB_EXPORT_CLASS(
    pmsm_hw_interface::PmsmSysHw,
    gz_ros2_control::GazeboSimSystemInterface)
