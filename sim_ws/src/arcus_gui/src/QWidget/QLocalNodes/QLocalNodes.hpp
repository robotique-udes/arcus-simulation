#ifndef Q_LOCAL_NODES_WIDGET_HPP
#define Q_LOCAL_NODES_WIDGET_HPP

#include "UI_LocalNodes.h"

#include <rclcpp/rclcpp.hpp>
#include <QtWidgets/QWidget>
#include "Global/Helper/QProcessHandler/QProcessHandler.hpp"

class QLocalNodesWidget : public QWidget
{
    Q_OBJECT

    static constexpr const char* VISUALIZATION_PROCESS_CMD = "source /opt/ros/jazzy/setup.bash && rviz2 -d $(ros2 pkg prefix roboracer_bridge)/share/roboracer_bridge/rviz/zed.rviz";
    static constexpr const char* CONTROLLER_DRIVER = "source /opt/ros/jazzy/setup.bash && ros2 launch drive_controller drive_controller.launch.py";
    static constexpr const char* SOCKET_ADAPTER = "source /opt/ros/jazzy/setup.bash && ros2 launch socket_adapter socket.launch.py";

  public:
    QLocalNodesWidget(std::shared_ptr<rclcpp::Node> node_, QWidget* parent_);

  signals:

  private:
    void setupUI(void);

    std::shared_ptr<rclcpp::Node> _node;

    QProcessHandler _visualizationProcess;
    QProcessHandler _controllerDriver;
    QProcessHandler _socketAdapterProcess;

    Ui::LocalNodes _ui;
};

#endif  // Q_LOCAL_NODES_WIDGET_HPP
