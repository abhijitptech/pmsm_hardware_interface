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
        return state_interfaces;
    }

    std::vector<hardware_interface::CommandInterface> PmsmSysHw::export_command_interfaces()
    {
        std::vector<hardware_interface::CommandInterface> command_interfaces;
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
                }

            return true;
        }

    hardware_interface::return_type PmsmSysHw::read(
        const rclcpp::Time & time,
        const rclcpp::Duration & period)
        {
            hardware_interface::return_type status;
            return status;
        }

    hardware_interface::return_type PmsmSysHw::write(
        const rclcpp::Time & time,
        const rclcpp::Duration & period)    
        {
            hardware_interface::return_type status;
            return status;
        }

    CallbackReturn PmsmSysHw::on_activate(const rclcpp_lifecycle::State & previous_state)
    {
        CallbackReturn cbr;
        return cbr;
    }

    CallbackReturn PmsmSysHw::on_deactivate(const rclcpp_lifecycle::State & previous_state)
    {
        CallbackReturn cbr;
        return cbr;
    }
}

