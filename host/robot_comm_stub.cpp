
#include "robot_comm.hpp"

struct RobotComm::Impl {};

RobotComm::RobotComm() : impl(std::make_unique<Impl>()) {}

RobotComm::~RobotComm() = default;

bool RobotComm::connect(const std::string&, unsigned int) {
    return false;
}

void RobotComm::disconnect() {}

bool RobotComm::isConnected() const {
    return false;
}

bool RobotComm::sendCommand(const std::string&) {
    return false;
}

bool RobotComm::receiveMessage(std::string&) {
    return false;
}
