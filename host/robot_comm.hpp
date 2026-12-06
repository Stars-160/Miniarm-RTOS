#pragma once

#include<string>
#include<memory>

class RobotComm {
    private:
        struct Impl;
        std::unique_ptr<Impl> imple;

    public:
        RobotComm();
        ~RobotComm();
        bool connect(const std::string& port, unsigned int baudRate);
        void disconnect();
        bool isConnected() const;
        bool sendCommand(const std::string& command);
        bool receiveMessage(std::string& response);
};